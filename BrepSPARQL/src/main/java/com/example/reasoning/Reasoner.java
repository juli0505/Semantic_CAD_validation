package com.example.reasoning;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.JsonNodeFactory;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.LongAdder;
import java.util.concurrent.locks.LockSupport;
import java.util.function.Supplier;

/**
 * A scope owns a table of completed Boolean calls. Failures supply no premises.
 * B1 reuses ordered operands. B2 and B3 also ask {@link PaperCertificates}
 * for conclusions supported by the available facts.
 *
 * The separate ON and INLINE modes run the general rules. In ON mode a single
 * worker processes new table entries and never calls JNI. A computed value
 * replaces an inference. Conflicting descendants are counted and retained.
 * The caller serializes evaluation and close through GeometryQueryScope.
 */
public final class Reasoner implements AutoCloseable {
    /** Operators whose native result is Boolean. */
    public static final Set<String> BOOLEAN_OPERATIONS = Set.of(
            "parallel", "orthogonal", "concentric", "coplanar", "intersects", "skew", "in", "tangent",
            "convex", "concave", "connected", "projOverlap", "withinZone", "hasEqualGap", "asymptotic");
    static final int EXAMPLE_LIMIT = 200;
    /** Rule ID of the paper's GR1 (symmetry) for connected, active from B2. */
    public static final String GR1_CONNECTED = "GR1_CONNECTED";
    static final long JOIN_TIMEOUT_MS = 10_000;
    private static final System.Logger LOG = System.getLogger(Reasoner.class.getName());

    /** A table entry: a fact version and whether it was already reasoned over. */
    private static final class Slot {
        final Fact fact;
        final AtomicBoolean reasoned = new AtomicBoolean();

        Slot(Fact fact) { this.fact = fact; }
    }
    private record IndexKey(String operation, FactKey.Operand operand) {}

    private final long queryId;
    private final ReasoningSwitch.Mode mode;
    private final boolean audit;
    private final List<Rule> rules;
    private final long joinTimeoutMs;
    private final ConcurrentHashMap<FactKey, Slot> table = new ConcurrentHashMap<>();
    private record Answer(JsonNode term, String error) {
        JsonNode replay() {
            if (error != null) throw new IllegalStateException(error);
            return term.deepCopy();
        }
    }
    // GeometryQueryScope serializes evaluation and close. Paper modes start no worker.
    private final Map<FactKey, Answer> answers;
    private PaperCertificates certificates;
    /** True while the reasoning thread runs a round (from consuming a signal until its passes claim nothing). */
    private final AtomicBoolean running = new AtomicBoolean();
    /** Set by the query thread after each computation, consumed by the reasoning thread. */
    private final AtomicBoolean signal = new AtomicBoolean();
    private final AtomicBoolean closed = new AtomicBoolean();
    /** The query's reasoning thread; started and replaced only by the query thread. */
    private volatile Thread worker;
    /** Every reasoning thread started for this query (normally one), joined at close. */
    private final Set<Thread> workers = ConcurrentHashMap.newKeySet();
    private final AtomicLong sequence = new AtomicLong();
    /** Reasoned-over unit-factor binary keys by operation and first / second operand (join index of the rules). */
    private final ConcurrentHashMap<IndexKey, Set<FactKey>> byFirst = new ConcurrentHashMap<>(),
            bySecond = new ConcurrentHashMap<>();
    /** Sequences of inferred fact versions that a computed value of the opposite value replaced. */
    private final Set<Long> overwrittenVersions = ConcurrentHashMap.newKeySet();
    private volatile long invalidatedAtClose = -1;
    private final Rule.Context context = new Rule.Context() {
        @Override public void infer(FactKey key, boolean value, String rule, Rule.Premise... premises) {
            Reasoner.this.infer(key, value, rule, premises);
        }
        @Override public List<Rule.Premise> withFirst(String operation, boolean value, FactKey.Operand first) {
            return lookup(byFirst, operation, value, first);
        }
        @Override public List<Rule.Premise> withSecond(String operation, boolean value, FactKey.Operand second) {
            return lookup(bySecond, operation, value, second);
        }
    };
    /** Per rule ID: inferences inserted, query hits on them, audit outcomes and conflict events. */
    private final ConcurrentHashMap<String, LongAdder> inferredByRule = new ConcurrentHashMap<>(),
            hitsByRule = new ConcurrentHashMap<>(), auditAgreeByRule = new ConcurrentHashMap<>(),
            auditDifferentByRule = new ConcurrentHashMap<>(), auditErrorByRule = new ConcurrentHashMap<>(),
            conflictsByRule = new ConcurrentHashMap<>();
    private final Set<FactKey> conflictKeys = ConcurrentHashMap.newKeySet();
    private volatile boolean cancelled;
    private volatile Throwable workerFailure;

    private final LongAdder nativeCalls = new LongAdder(), nativeErrors = new LongAdder(), nativeNanos = new LongAdder(),
            bypassCalls = new LongAdder(), hitsComputed = new LongAdder(), hitsInferred = new LongAdder(),
            computedFacts = new LongAdder(), inferredFacts = new LongAdder(), overwrittenInferences = new LongAdder(),
            lateInferences = new LongAdder(), inferenceDuringNativeCall = new LongAdder(), conflictEvents = new LongAdder(),
            processedEntries = new LongAdder(), staleEntries = new LongAdder(), stalePremises = new LongAdder(),
            triggerAttempts = new LongAdder(), threadStarts = new LongAdder(), startFailures = new LongAdder(),
            alreadyRunning = new LongAdder(), workerCycles = new LongAdder(), threadStartNanos = new LongAdder(),
            workerFailures = new LongAdder(), joinTimeouts = new LongAdder(), latencySum = new LongAdder(),
            auditAgree = new LongAdder(), auditDifferent = new LongAdder(), auditNativeError = new LongAdder(),
            auditNanos = new LongAdder(), unprocessedAtClose = new LongAdder(), latencyCount = new LongAdder();
    private final AtomicLong threadNumber = new AtomicLong(), latencyMax = new AtomicLong();
    private final List<String> conflictExamples = java.util.Collections.synchronizedList(new ArrayList<>()),
            auditExamples = java.util.Collections.synchronizedList(new ArrayList<>());
    private final AtomicInteger conflictExampleCount = new AtomicInteger(), auditExampleCount = new AtomicInteger();

    /** The rule set of the current phase. */
    public static List<Rule> defaultRules() {
        return List.of(new SymmetryRule(), new DihedralExclusionRule(), new ContainmentTransitivityRule(),
                new ContainmentIntersectionRule(), new ParallelTransitivityRule());
    }

    /** Returns null when the switch is OFF, so the caller keeps the unchanged path. */
    public static Reasoner forNewQuery(long queryId) {
        ReasoningSwitch.Mode mode = ReasoningSwitch.mode();
        if (mode == ReasoningSwitch.Mode.OFF) return null;
        List<Rule> rules = defaultRules();
        if (mode == ReasoningSwitch.Mode.ON_WITHOUT_GR2)
            rules = rules.stream().filter(rule -> !(rule instanceof DihedralExclusionRule)).toList();
        if (mode == ReasoningSwitch.Mode.ON_WITHOUT_CONNECTED_REVERSE)
            rules = rules.stream().map(rule -> rule instanceof SymmetryRule ? new SymmetryRule(false) : rule).toList();
        return new Reasoner(queryId, mode, ReasoningSwitch.audit(), rules);
    }

    public Reasoner(long queryId, ReasoningSwitch.Mode mode, boolean audit, List<Rule> rules) {
        this(queryId, mode, audit, rules, JOIN_TIMEOUT_MS);
    }

    Reasoner(long queryId, ReasoningSwitch.Mode mode, boolean audit, List<Rule> rules, long joinTimeoutMs) {
        if (mode == null || mode == ReasoningSwitch.Mode.OFF)
            throw new IllegalArgumentException("A reasoner requires mode ON, TABLE_ONLY or INLINE");
        if (joinTimeoutMs <= 0) throw new IllegalArgumentException("join timeout must be positive");
        this.queryId = queryId;
        this.mode = mode;
        boolean memoize=mode==ReasoningSwitch.Mode.B1||mode==ReasoningSwitch.Mode.B2||mode==ReasoningSwitch.Mode.B3;
        this.answers = memoize ? new HashMap<>() : null;
        this.certificates=(mode==ReasoningSwitch.Mode.B2 || mode==ReasoningSwitch.Mode.B3)
                ? new PaperCertificates(mode==ReasoningSwitch.Mode.B3,64) : null;
        this.audit = audit;
        this.rules = List.copyOf(rules);
        this.joinTimeoutMs = joinTimeoutMs;
    }

    /**
     * Returns the known value of a Boolean call, or computes it natively and records it.
     * Numeric operators are passed through unchanged. Exceptions of the native call propagate.
     */
    public JsonNode evaluate(FactKey key, Supplier<JsonNode> nativeCall) {
        if (closed.get()) throw new IllegalStateException("Query is closing");
        if (mode == ReasoningSwitch.Mode.B0) return computeNatively(nativeCall);
        if (answers != null) return memoized(key, nativeCall);
        if (!BOOLEAN_OPERATIONS.contains(key.operation())) {
            bypassCalls.increment();
            return nativeCall.get();
        }
        Fact known = current(key);
        if (known != null) {
            if (known.origin() == Fact.Origin.COMPUTED) hitsComputed.increment();
            else {
                hitsInferred.increment();
                count(hitsByRule, known.rule());
                if (audit) audit(key, known.value(), known.rule(), known.premises(), nativeCall);
            }
            return booleanResult(known.value());
        }
        JsonNode result = computeNatively(nativeCall);
        JsonNode value = result.path("value");
        if (result.path("type").asText().equals("boolean") && value.isBoolean()) {
            recordComputed(key, value.booleanValue(), result.path("signedTraversalVerified").isBoolean()
                    && result.path("signedTraversalVerified").booleanValue());
            afterComputation();
        }
        return result;
    }

    private JsonNode memoized(FactKey key, Supplier<JsonNode> nativeCall) {
        Answer known = answers.get(key);
        if (known != null) {
            hitsComputed.increment();
            return known.replay();
        }
        boolean connected = key.operation().equals("connected");
        if (certificates != null && key.isUnitBinary() && (connected || certificates.mayReverse(key))) {
            FactKey reverse = key.swapped();
            Answer mirrored = answers.get(reverse);
            if (mirrored != null && mirrored.error() == null && mirrored.term().path("value").isBoolean()
                    && (!connected || mirrored.term().path("orderInvariant").asBoolean(false))) {
                String rule = connected ? GR1_CONNECTED : "GR1_SYMMETRY";
                if (audit) audit(key, mirrored.term().path("value").booleanValue(), rule, List.of(reverse), nativeCall);
                hitsInferred.increment();
                count(hitsByRule, rule);
                answers.put(key, mirrored);
                return mirrored.replay();
            }
        }
        if(collectsGeometryFacts()){
            var proof=certificates.lookup(key);
            if(proof.isPresent()){
                var conclusion=proof.get();
                if (audit) audit(key, conclusion.value(), conclusion.rule(), conclusion.premises(), nativeCall);
                hitsInferred.increment();
                count(hitsByRule,conclusion.rule());
                JsonNode term=booleanResult(conclusion.value());
                answers.put(key,new Answer(term.deepCopy(),null));
                return term;
            }
        }
        JsonNode result;
        try {
            result = computeNatively(nativeCall);
        } catch (IllegalStateException ex) {
            // JNI marks operator domain errors with this prefix. Solver and infrastructure
            // failures are retried. Resolution and graph lookup happen before this method.
            if (ex.getMessage() != null && (ex.getMessage().startsWith("TypeError: ")
                    || (key.operation().equals("orthogonal") && ex.getMessage().equals(
                    "IndeterminateGeometry: singleton direction property of the trimmed free-form carriers is not established"))))
                answers.put(key, new Answer(null, ex.getMessage()));
            throw ex;
        }
        JsonNode value = result.path("value");
        String type = result.path("type").asText();
        if (("boolean".equals(type) && value.isBoolean())
                || ("double".equals(type) && value.isNumber() && Double.isFinite(value.doubleValue())))
        {
            answers.put(key, new Answer(result.deepCopy(), null));
            JsonNode measured = result.path("measuredMinAngle");
            if (key.operation().equals("orthogonal") && key.isUnitBinary() && measured.isNumber()
                    && Double.isFinite(measured.doubleValue())) {
                var angle = JsonNodeFactory.instance.objectNode().put("type", "double");
                angle.set("value", measured);
                if (result.has("exactPlaneQuarterTurns")) angle.set("exactPlaneQuarterTurns", result.get("exactPlaneQuarterTurns"));
                answers.putIfAbsent(FactKey.binary("minAngle", key.first(), key.second()), new Answer(angle, null));
            }
            if(collectsGeometryFacts())certificates.observe(key,result);
        }
        return result;
    }

    public void registerPaperOperand(String model, com.example.occ.GeometryInstance.ObjectRef object){
        if(certificates!=null && ("Point".equals(object.kind())||"Direction".equals(object.kind())
                || (mode == ReasoningSwitch.Mode.B3 && ("Edge".equals(object.kind()) || "Face".equals(object.kind())))))
            certificates.registerOperand(new FactKey.Operand(model,object.id()),object);
    }

    static JsonNode booleanResult(boolean value) {
        return JsonNodeFactory.instance.objectNode().put("type", "boolean").put("value", value);
    }

    private JsonNode computeNatively(Supplier<JsonNode> nativeCall) {
        long start = System.nanoTime();
        nativeCalls.increment();
        try {
            return nativeCall.get();
        } catch (RuntimeException | Error e) {
            nativeErrors.increment();
            throw e;
        } finally {
            nativeNanos.add(System.nanoTime() - start);
        }
    }

    private void recordComputed(FactKey key, boolean value, boolean signedTraversalVerified) {
        if (closed.get()) return;
        Fact fact = new Fact(value, Fact.Origin.COMPUTED, null, List.of(), List.of(), sequence.incrementAndGet(), System.nanoTime(), signedTraversalVerified);
        Slot replaced = table.put(key, new Slot(fact));
        computedFacts.increment();
        Fact previous = replaced == null ? null : replaced.fact;
        if (replaced != null && replaced.reasoned.compareAndSet(false, true))
            staleEntries.increment(); // replaced before it was reasoned over; the new version is
        if (previous != null) {
            if (previous.origin() == Fact.Origin.INFERRED) {
                overwrittenInferences.increment();
                if (previous.value() == value) inferenceDuringNativeCall.increment();
                else overwrittenVersions.add(previous.sequence());
            }
            if (previous.value() != value) conflict("computed overrides " + previous.origin(), key, previous, fact, previous.rule());
        }
    }

    private void afterComputation() {
        switch (mode) {
            case ON, ON_WITHOUT_GR2, ON_WITHOUT_CONNECTED_REVERSE -> trigger();
            case INLINE -> drain();
            default -> { }
        }
    }

    /**
     * Query thread only (evaluate is serialised by the caller). The new fact is already in the table;
     * setting the signal afterwards makes the reasoning thread see it, and unpark before park is not lost.
     */
    private void trigger() {
        triggerAttempts.increment();
        if (cancelled) return;
        signal.set(true);
        if (running.get()) alreadyRunning.increment(); // the thread is in a round and will run another one
        Thread current = worker;
        if (current != null && current.isAlive()) {
            LockSupport.unpark(current);
            return;
        }
        // First computation of the query, or the previous start failed: start the query's thread.
        long start = System.nanoTime();
        try {
            Thread started = new Thread(this::work, "brep-reasoner-q" + queryId + "-" + threadNumber.incrementAndGet());
            started.setDaemon(true);
            workers.add(started);
            started.start();
            worker = started;
            threadStarts.increment();
        } catch (VirtualMachineError e) {
            throw e;
        } catch (Throwable e) {
            startFailures.increment(); // the signal stays set; the next computation tries again
            failed(e);
        } finally {
            threadStartNanos.add(System.nanoTime() - start);
        }
    }

    /** The reasoning thread: one round per consumed signal, parked in between, ends when cancelled. */
    private void work() {
        while (!cancelled) {
            if (!signal.getAndSet(false)) {
                // Cancellation is the cancelled flag, never an interrupt. A set interrupt flag (e.g. restored
                // by a rule) would make park return at once and spin, so it is cleared before parking.
                Thread.interrupted();
                LockSupport.park(this); // returns on unpark, on a permit left by an earlier unpark, or spuriously
                continue;
            }
            running.set(true);
            workerCycles.increment();
            try {
                drain();
            } catch (Throwable e) {
                failed(e);
            } finally {
                running.set(false);
            }
        }
    }

    /**
     * Semi-naive reasoning over the table: claims every unmarked entry (each fact version exactly
     * once) and gives it to every rule, pass after pass, until a pass claims nothing. A claimed version
     * that was replaced meanwhile only yields inferences whose premise check fails. Rule failures are
     * isolated. Only one thread runs this at a time.
     */
    private void drain() {
        while (!cancelled) {
            boolean claimed = false;
            for (Map.Entry<FactKey, Slot> entry : table.entrySet()) {
                if (cancelled) return;
                Slot slot = entry.getValue();
                if (!slot.reasoned.compareAndSet(false, true)) continue;
                claimed = true;
                processedEntries.increment();
                index(entry.getKey());
                for (Rule rule : rules) {
                    try {
                        rule.apply(entry.getKey(), slot.fact, context);
                    } catch (VirtualMachineError e) {
                        throw e;
                    } catch (Throwable e) {
                        failed(e);
                    }
                }
            }
            if (!claimed) return;
        }
    }

    /** Whether the table holds a fact version that was not reasoned over yet. */
    private boolean hasUnreasoned() {
        for (Slot slot : table.values()) if (!slot.reasoned.get()) return true;
        return false;
    }

    private Fact current(FactKey key) {
        Slot slot = table.get(key);
        return slot == null ? null : slot.fact;
    }

    /** Adds a processed key to the join index once; the value is read from the table at lookup. */
    private void index(FactKey key) {
        if (!key.isUnitBinary()) return;
        byFirst.computeIfAbsent(new IndexKey(key.operation(), key.first()), k -> ConcurrentHashMap.newKeySet()).add(key);
        bySecond.computeIfAbsent(new IndexKey(key.operation(), key.second()), k -> ConcurrentHashMap.newKeySet()).add(key);
    }

    private List<Rule.Premise> lookup(ConcurrentHashMap<IndexKey, Set<FactKey>> index, String operation,
                                      boolean value, FactKey.Operand operand) {
        Set<FactKey> keys = index.get(new IndexKey(operation, operand));
        if (keys == null) return List.of();
        List<Rule.Premise> out = new ArrayList<>();
        for (FactKey k : keys) {
            Fact current = current(k);
            if (current != null && current.value() == value) out.add(new Rule.Premise(k, current));
        }
        return out;
    }

    private static void count(ConcurrentHashMap<String, LongAdder> map, String rule) {
        map.computeIfAbsent(rule == null ? "computed" : rule, k -> new LongAdder()).increment();
    }

    private static Map<String, Long> sums(ConcurrentHashMap<String, LongAdder> map) {
        Map<String, Long> out = new java.util.TreeMap<>();
        map.forEach((k, v) -> out.put(k, v.sum()));
        return out;
    }

    private void infer(FactKey key, boolean value, String rule, Rule.Premise... premises) {
        if (cancelled) return;
        long premiseNs = Long.MIN_VALUE, premiseSequence = Long.MIN_VALUE;
        List<FactKey> keys = new ArrayList<>(premises.length);
        List<Long> versions = new ArrayList<>(premises.length);
        for (Rule.Premise premise : premises) {
            if (current(premise.key()) != premise.fact()) {
                stalePremises.increment(); // the newer version of the premise is processed separately
                return;
            }
            premiseNs = Math.max(premiseNs, premise.fact().createdNs());
            premiseSequence = Math.max(premiseSequence, premise.fact().sequence());
            keys.add(premise.key());
            versions.add(premise.fact().sequence());
        }
        long now = System.nanoTime();
        long attempt = sequence.incrementAndGet(); // one sequence per non-stale attempt, inserted or not
        // Atomic first writer, as putIfAbsent, but the Fact and Slot are built only when the key is absent.
        // Sequences are unique per query, so the resolved
        // fact carries this attempt's sequence exactly when this attempt inserted it; accounting uses only
        // that resolved fact, never a later table read.
        Fact resolved = table.computeIfAbsent(key, k ->
                new Slot(new Fact(value, Fact.Origin.INFERRED, rule, keys, versions, attempt, now, false))).fact;
        Fact previous = resolved.sequence() == attempt ? null : resolved;
        if (previous == null) {
            inferredFacts.increment();
            count(inferredByRule, rule);
            if (premises.length > 0) {
                long latency = Math.max(0, now - premiseNs);
                latencySum.add(latency);
                latencyCount.increment();
                latencyMax.accumulateAndGet(latency, Math::max);
            }
        } else if (previous.value() != value) {
            conflict(rule + " differs from " + previous.origin(), key, previous,
                    new Fact(value, Fact.Origin.INFERRED, rule, keys, versions, attempt, now, false), rule);
        } else if (previous.origin() == Fact.Origin.COMPUTED && previous.sequence() > premiseSequence) {
            // Computed natively after the premise was known: the inference arrived too late to save the call.
            lateInferences.increment();
        }
    }

    private void audit(FactKey key, boolean expected, String rule, List<FactKey> premises, Supplier<JsonNode> nativeCall) {
        long start = System.nanoTime();
        try {
            JsonNode result = nativeCall.get();
            JsonNode value = result.path("value");
            if (result.path("type").asText().equals("boolean") && value.isBoolean() && value.booleanValue() == expected) {
                auditAgree.increment();
                count(auditAgreeByRule, rule);
            } else {
                auditDifferent.increment();
                count(auditDifferentByRule, rule);
                example(auditExamples, auditExampleCount, "value " + key + " inferred=" + expected
                        + " by " + rule + " from " + premises + " native=" + result);
            }
        } catch (VirtualMachineError e) {
            throw e;
        } catch (Throwable e) {
            auditNativeError.increment();
            count(auditErrorByRule, rule);
            example(auditExamples, auditExampleCount, "error " + key + " inferred=" + expected
                    + " by " + rule + " from " + premises + " native=" + e.getMessage());
        } finally {
            auditNanos.add(System.nanoTime() - start);
        }
    }

    private void conflict(String kind, FactKey key, Fact previous, Fact attempted, String rule) {
        conflictEvents.increment();
        count(conflictsByRule, rule);
        conflictKeys.add(key);
        example(conflictExamples, conflictExampleCount, kind + ": " + key + " previous=" + previous.value()
                + " (" + previous.origin() + ") attempted=" + attempted.value() + " (" + attempted.origin() + ")");
    }

    private static void example(List<String> list, AtomicInteger count, String text) {
        if (count.getAndIncrement() < EXAMPLE_LIMIT) list.add(text);
    }

    private void failed(Throwable e) {
        workerFailures.increment();
        if (workerFailure == null) workerFailure = e;
    }

    /** The first failure of a rule or of a thread start, if any. Facts known before it remain valid. */
    public Throwable workerFailure() { return workerFailure; }

    /**
     * Evaluation and tests: waits until every fact was reasoned over and the reasoning thread is not in
     * a round (it stays alive, parked, until close). Call it only while no computation runs. Reading
     * {@code running} after the table: a round that claimed the last entries but may still infer is
     * still running then; a round that starts later finds nothing to claim. The table and the fact
     * counters are then final; {@code workerCycles} may still grow by such an empty round.
     */
    public boolean awaitQuiescence(long timeoutMs) {
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (System.nanoTime() < deadline) {
            if ((mode == ReasoningSwitch.Mode.TABLE_ONLY || !hasUnreasoned()) && !running.get()) return true;
            LockSupport.parkNanos(100_000);
        }
        return false;
    }

    /** Evaluation and tests: copy of the current table. */
    public Map<FactKey, Fact> snapshot() {
        Map<FactKey, Fact> out = new java.util.HashMap<>();
        table.forEach((k, slot) -> out.put(k, slot.fact));
        return Map.copyOf(out);
    }

    public boolean collectsGeometryFacts() { return mode == ReasoningSwitch.Mode.B3; }
    /** Paper B1 and its extensions B2/B3: the kernel reuses interior samples of immutable faces within the scope. */
    public boolean reusesIntermediates() { return answers != null; }
    public boolean auditsInferences() { return audit; }

    public ReasoningSwitch.Mode mode() { return mode; }

    /**
     * Inferred facts in the table whose derivation used a premise version that a computed value of
     * the opposite value later replaced, directly or through another such inference that is still
     * in the table. A premise version replaced by a computed value of the same value ends the chain:
     * its value is confirmed. A premise is always older (smaller sequence) than the fact derived from
     * it, so one pass in sequence order propagates invalidity along every derivation chain.
     */
    private long invalidatedInferences() {
        if (overwrittenVersions.isEmpty()) return 0;
        List<Fact> facts = new ArrayList<>();
        for (Slot slot : table.values()) facts.add(slot.fact);
        facts.sort(java.util.Comparator.comparingLong(Fact::sequence));
        Set<Long> invalid = new java.util.HashSet<>(overwrittenVersions);
        long count = 0;
        for (Fact f : facts) {
            if (f.origin() != Fact.Origin.INFERRED) continue;
            for (long premise : f.premiseSequences())
                if (invalid.contains(premise)) {
                    invalid.add(f.sequence());
                    count++;
                    break;
                }
        }
        return count;
    }

    private long conflictPairs() {
        Set<List<FactKey.Operand>> pairs = new java.util.HashSet<>();
        for (FactKey k : conflictKeys) {
            List<FactKey.Operand> ops = new ArrayList<>(k.operands());
            ops.sort(java.util.Comparator.comparing(FactKey.Operand::model).thenComparing(FactKey.Operand::id));
            List<FactKey.Operand> tagged = new ArrayList<>(ops);
            tagged.add(0, new FactKey.Operand(k.operation(), Long.toString(k.factorBits())));
            pairs.add(tagged);
        }
        return pairs.size();
    }

    public ReasoningStats stats() {
        return new ReasoningStats(queryId, mode, audit, nativeCalls.sum(), nativeErrors.sum(), nativeNanos.sum(),
                bypassCalls.sum(), hitsComputed.sum(), hitsInferred.sum(), computedFacts.sum(), inferredFacts.sum(),
                overwrittenInferences.sum(), lateInferences.sum(), inferenceDuringNativeCall.sum(), conflictKeys.size(),
                conflictPairs(), conflictEvents.sum(), processedEntries.sum(), staleEntries.sum(), unprocessedAtClose.sum(),
                stalePremises.sum(),
                triggerAttempts.sum(), threadStarts.sum(), startFailures.sum(), alreadyRunning.sum(),
                workerCycles.sum(), threadStartNanos.sum(), workerFailures.sum(), joinTimeouts.sum(),
                joinTimeouts.sum() > 0, latencySum.sum(), latencyMax.get(), auditAgree.sum(), auditDifferent.sum(),
                auditNativeError.sum(), auditNanos.sum(), copy(conflictExamples), copy(auditExamples),
                sums(inferredByRule), sums(hitsByRule), sums(auditAgreeByRule), sums(auditDifferentByRule),
                sums(auditErrorByRule), sums(conflictsByRule), latencyCount.sum(),
                invalidatedAtClose >= 0 ? invalidatedAtClose : invalidatedInferences());
    }

    private static List<String> copy(List<String> list) {
        synchronized (list) {
            return new ArrayList<>(list);
        }
    }

    /**
     * Stops reasoning for this query: no further rule application, every reasoning thread is
     * joined until the shared deadline (a thread still alive afterwards is counted as a join
     * timeout and marks the report incomplete), the table is discarded, failures are logged as a
     * warning and the statistics go to the report sink, if one is set.
     */
    @Override public void close() {
        if (!closed.compareAndSet(false, true)) return;
        cancelled = true;
        for (Thread parked : workers) LockSupport.unpark(parked); // a parked thread wakes, sees the cancellation and ends
        long deadline = System.nanoTime() + joinTimeoutMs * 1_000_000L;
        boolean interrupted = false;
        for (Thread thread : workers) {
            while (thread.isAlive()) {
                long leftMs = (deadline - System.nanoTime()) / 1_000_000L;
                if (leftMs <= 0) break;
                try {
                    thread.join(leftMs);
                } catch (InterruptedException e) {
                    interrupted = true;
                }
            }
            if (thread.isAlive()) joinTimeouts.increment();
        }
        if (interrupted) Thread.currentThread().interrupt();
        if (mode != ReasoningSwitch.Mode.TABLE_ONLY) // cancelled before the thread reached them
            for (Slot slot : table.values()) if (!slot.reasoned.get()) unprocessedAtClose.increment();
        invalidatedAtClose = invalidatedInferences();
        table.clear();
        if (answers != null) answers.clear();
        certificates=null;
        workers.clear();
        byFirst.clear();
        bySecond.clear();
        overwrittenVersions.clear();
        ReasoningStats stats = stats();
        if (stats.workerFailures() > 0 || stats.joinTimeouts() > 0)
            LOG.log(System.Logger.Level.WARNING, "Geometric reasoning of query " + queryId + ": " + stats.workerFailures()
                    + " rule/thread failures, " + stats.joinTimeouts() + " join timeouts; first failure", workerFailure);
        var sink = ReasoningSwitch.reportSink();
        if (sink != null) sink.accept(stats);
    }
}
