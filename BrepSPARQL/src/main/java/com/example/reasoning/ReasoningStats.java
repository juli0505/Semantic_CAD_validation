package com.example.reasoning;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Statistics of one query scope's reasoner. Per query; nothing is shared between queries.
 *
 * <ul>
 *   <li>nativeCalls/nativeErrors/nativeNanos: native calls of Boolean operators made by the query
 *       (time includes JSON parsing); audit calls are counted only in audit*.</li>
 *   <li>inferredFacts: inferred insertions; overwrittenInferences of them were later overwritten
 *       by a computed value (the inference arrived during that native call).</li>
 *   <li>lateInferences: inference found its target already computed after the premise existed.
 *       inferenceDuringNativeCall: inference landed while its target was being computed.
 *       Both are inferences that saved no native call.</li>
 *   <li>conflicts: distinct keys with a disagreement; conflictPairs: distinct unordered binary pairs;
 *       conflictEvents: every disagreement event.</li>
 *   <li>processedEntries + staleEntries + unprocessedAtClose == computedFacts + inferredFacts in ON and
 *       INLINE: every fact version written into the table is claimed exactly once, either reasoned over
 *       (processedEntries), replaced before that (staleEntries), or still unmarked when the query closed
 *       and cancelled reasoning (unprocessedAtClose).</li>
 *   <li>Thread (mode ON, one persistent reasoning thread per query): triggerAttempts = computations that
 *       signalled the thread; threadStarts = threads started (one per query unless a start failed);
 *       startFailures = failed starts (the next computation retries); alreadyRunning = signals set while
 *       the thread was in a round; workerCycles = rounds run (one per consumed signal).</li>
 *   <li>incomplete: a reasoning thread was still alive after the join timeout.</li>
 *   <li>inference latency: from the newest premise to the insertion (inferenceLatencyCount
 *       inferences; every active rule has fact premises).</li>
 *   <li>invalidatedInferences: inferred facts in the table at close (or now, before close) whose
 *       derivation used a premise version later replaced by a computed value of the opposite value,
 *       directly or through inferences still in the table (a premise confirmed by a computed value of
 *       the same value ends the chain). They are kept, not retracted.</li>
 *   <li>*ByRule: the same counters split by the rule that produced the inferred fact; a conflict
 *       between a computed value and an inference is attributed to the rule of the inference.</li>
 * </ul>
 */
public record ReasoningStats(
        long queryId,
        ReasoningSwitch.Mode mode,
        boolean audit,
        long nativeCalls,
        long nativeErrors,
        long nativeNanos,
        long bypassCalls,
        long hitsComputed,
        long hitsInferred,
        long computedFacts,
        long inferredFacts,
        long overwrittenInferences,
        long lateInferences,
        long inferenceDuringNativeCall,
        long conflicts,
        long conflictPairs,
        long conflictEvents,
        long processedEntries,
        long staleEntries,
        long unprocessedAtClose,
        long stalePremises,
        long triggerAttempts,
        long threadStarts,
        long startFailures,
        long alreadyRunning,
        long workerCycles,
        long threadStartNanos,
        long workerFailures,
        long joinTimeouts,
        boolean incomplete,
        long inferenceLatencySumNanos,
        long inferenceLatencyMaxNanos,
        long auditAgree,
        long auditDifferentValue,
        long auditNativeError,
        long auditNanos,
        List<String> conflictExamples,
        List<String> auditExamples,
        Map<String, Long> inferredByRule,
        Map<String, Long> inferredHitsByRule,
        Map<String, Long> auditAgreeByRule,
        Map<String, Long> auditDifferentByRule,
        Map<String, Long> auditErrorByRule,
        Map<String, Long> conflictsByRule,
        long inferenceLatencyCount,
        long invalidatedInferences) {

    public ReasoningStats {
        conflictExamples = List.copyOf(conflictExamples);
        auditExamples = List.copyOf(auditExamples);
        inferredByRule = Map.copyOf(inferredByRule);
        inferredHitsByRule = Map.copyOf(inferredHitsByRule);
        auditAgreeByRule = Map.copyOf(auditAgreeByRule);
        auditDifferentByRule = Map.copyOf(auditDifferentByRule);
        auditErrorByRule = Map.copyOf(auditErrorByRule);
        conflictsByRule = Map.copyOf(conflictsByRule);
    }

    public Map<String, Object> toMap() {
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("queryId", queryId);
        out.put("mode", mode.name());
        out.put("audit", audit);
        out.put("nativeCalls", nativeCalls);
        out.put("nativeErrors", nativeErrors);
        out.put("nativeMs", nativeNanos / 1e6);
        out.put("bypassCalls", bypassCalls);
        out.put("hitsComputed", hitsComputed);
        out.put("hitsInferred", hitsInferred);
        out.put("computedFacts", computedFacts);
        out.put("inferredFacts", inferredFacts);
        out.put("overwrittenInferences", overwrittenInferences);
        out.put("lateInferences", lateInferences);
        out.put("inferenceDuringNativeCall", inferenceDuringNativeCall);
        out.put("conflicts", conflicts);
        out.put("conflictPairs", conflictPairs);
        out.put("conflictEvents", conflictEvents);
        out.put("processedEntries", processedEntries);
        out.put("staleEntries", staleEntries);
        out.put("unprocessedAtClose", unprocessedAtClose);
        out.put("stalePremises", stalePremises);
        out.put("triggerAttempts", triggerAttempts);
        out.put("threadStarts", threadStarts);
        out.put("startFailures", startFailures);
        out.put("alreadyRunning", alreadyRunning);
        out.put("workerCycles", workerCycles);
        out.put("threadStartMs", threadStartNanos / 1e6);
        out.put("workerFailures", workerFailures);
        out.put("joinTimeouts", joinTimeouts);
        out.put("incomplete", incomplete);
        out.put("inferenceLatencyMeanMs", inferenceLatencyCount == 0 ? 0.0 : inferenceLatencySumNanos / 1e6 / inferenceLatencyCount);
        out.put("inferenceLatencyCount", inferenceLatencyCount);
        out.put("inferenceLatencyMaxMs", inferenceLatencyMaxNanos / 1e6);
        out.put("auditAgree", auditAgree);
        out.put("auditDifferentValue", auditDifferentValue);
        out.put("auditNativeError", auditNativeError);
        out.put("auditMs", auditNanos / 1e6);
        out.put("conflictExamples", conflictExamples);
        out.put("auditExamples", auditExamples);
        out.put("inferredByRule", new java.util.TreeMap<>(inferredByRule));
        out.put("inferredHitsByRule", new java.util.TreeMap<>(inferredHitsByRule));
        out.put("auditAgreeByRule", new java.util.TreeMap<>(auditAgreeByRule));
        out.put("auditDifferentByRule", new java.util.TreeMap<>(auditDifferentByRule));
        out.put("auditErrorByRule", new java.util.TreeMap<>(auditErrorByRule));
        out.put("conflictsByRule", new java.util.TreeMap<>(conflictsByRule));
        out.put("invalidatedInferences", invalidatedInferences);
        return out;
    }
}
