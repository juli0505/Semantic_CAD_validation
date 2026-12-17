package com.example.pipeline;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.Set;
import java.util.TreeMap;

/**
 * Resolves the length and plane-angle units that apply to each STEP instance
 * through the representation that owns it, instead of searching the file text.
 *
 * <p>Chain (ISO 10303-41/43): representation.context_of_items ->
 * GLOBAL_UNIT_ASSIGNED_CONTEXT.units -> NAMED_UNIT (LENGTH_UNIT /
 * PLANE_ANGLE_UNIT) -> SI_UNIT(prefix, name) or
 * CONVERSION_BASED_UNIT(name, MEASURE_WITH_UNIT(value, unit)) resolved
 * recursively. Display names and whitespace never influence the result.
 *
 * <p>Ownership: every instance reachable from a representation's items gets
 * that representation's context. Traversal stops at representations,
 * contexts and representation maps; REPRESENTATION_MAP.mapping_origin is
 * owned by the mapped representation and ITEM_DEFINED_TRANSFORMATION items by
 * the representations of the relationship that uses them. Styled-item
 * targets are only used when no structural owner exists. Instances reached
 * from contexts with different factors are reported as conflicts; instances
 * reached by no context are unresolved. Neither case receives a default.
 *
 * <p>Normalized meaning: lengths in millimetres, plane angles in radians.
 */
public final class StepUnitContext {

    /** Resolution outcome for one unit quantity of one instance. */
    public enum Status { RESOLVED, NO_CONTEXT, NO_UNIT, UNSUPPORTED, CONFLICT }

    /** Factor to the normalized unit, or the reason none applies. */
    public record Factor(Status status, double value, String detail) {
        public boolean resolved() { return status == Status.RESOLVED; }
        static Factor ok(double v, String detail) {
            return Double.isFinite(v) && v > 0.0 ? new Factor(Status.RESOLVED, v, detail)
                    : fail(Status.UNSUPPORTED, "invalid non-positive/nonfinite unit factor " + v + ": " + detail);
        }
        static Factor fail(Status s, String detail) { return new Factor(s, Double.NaN, detail); }
    }

    /** Unit assignment of one representation context. */
    public record ContextUnits(String contextId, Integer dimension, Factor length, Factor angle) {}

    /** Quantity selected by an explicit measure value, independently of geometry ownership. */
    public enum MeasureKind { LENGTH, PLANE_ANGLE, SOLID_ANGLE, OTHER, UNKNOWN }

    /**
     * Source measure and its explicit unit conversion. Missing values are NaN;
     * absent names are empty and absent unit references are null. A failed
     * factor retains the reason and never supplies a normalized value.
     */
    public record ExplicitMeasure(String sourceId, String name, MeasureKind kind,
                                  double sourceValue, double normalizedValue,
                                  String unitId, Factor factor) {
        public boolean resolved() {
            return factor.resolved() && Double.isFinite(sourceValue) && Double.isFinite(normalizedValue);
        }
    }

    private final Map<String, ContextUnits> contexts;
    private final Map<String, Set<String>> ownerContexts;   // instance id -> context ids
    private final Map<String, Factor> lengthByInstance = new HashMap<>();
    private final Map<String, Factor> angleByInstance = new HashMap<>();
    private final Factor uniformLength;
    private final Factor uniformAngle;
    private final String basis;
    private Set<String> requiredGeometry = Set.of();
    /** Dependencies of retained 3D topology, excluding the representation of a discarded pcurve. */
    private Set<String> retainedTopologyGeometry = Set.of();
    /** PARAMETRIC_REPRESENTATION_CONTEXTs without GLOBAL_UNIT_ASSIGNED_CONTEXT (parameter spaces). */
    private Set<String> parameterContexts = Set.of();
    private final Map<String, ExplicitMeasure> explicitMeasures = new HashMap<>();
    private final Map<String, Double> lengthUncertaintyByContext = new HashMap<>();
    // Keep only PMI source records after resolution, never the full geometry AST.
    final Map<String, List<Part>> pmiParts = new HashMap<>();
    private static final Set<String> SOURCE_PMI_TYPES = Set.of(
            "SHAPE_ASPECT_RELATIONSHIP", "DIMENSIONAL_LOCATION", "DIRECTED_DIMENSIONAL_LOCATION",
            "ANGULAR_LOCATION", "DIMENSIONAL_SIZE", "ANGULAR_SIZE", "PLUS_MINUS_TOLERANCE",
            "TOLERANCE_VALUE", "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION", "SHAPE_DIMENSION_REPRESENTATION",
            "COMPOUND_REPRESENTATION_ITEM", "DESCRIPTIVE_REPRESENTATION_ITEM",
            "QUALIFIED_REPRESENTATION_ITEM", "TYPE_QUALIFIER");

    private StepUnitContext(Map<String, ContextUnits> contexts, Map<String, Set<String>> ownerContexts,
                            Factor uniformLength, Factor uniformAngle, String basis) {
        this.contexts = contexts;
        this.ownerContexts = ownerContexts;
        this.uniformLength = uniformLength;
        this.uniformAngle = uniformAngle;
        this.basis = basis;
    }

    /**
     * One explicit factor pair for every instance. Used by adapters whose
     * source carries no STEP representation contexts (JT). The basis text is
     * recorded so that the assumption stays visible in reports.
     */
    public static StepUnitContext uniform(double lengthMm, double angleRad, String basis) {
        if (!Double.isFinite(lengthMm) || lengthMm <= 0 || !Double.isFinite(angleRad) || angleRad <= 0)
            throw new IllegalArgumentException("Uniform length and plane-angle factors must be finite and positive");
        return new StepUnitContext(Map.of(), Map.of(),
                Factor.ok(lengthMm, basis), Factor.ok(angleRad, basis), basis);
    }

    /** Resolve units for every instance of a complete Part 21 exchange structure. */
    public static StepUnitContext resolve(String content) {
        Map<String, List<Part>> entities = Part21.parse(content);
        Map<String, ContextUnits> contexts = new TreeMap<>(StepUnitContext::compareIds);
        UnitResolver units = new UnitResolver(entities);
        for (Map.Entry<String, List<Part>> e : entities.entrySet()) {
            Part gua = part(e.getValue(), "GLOBAL_UNIT_ASSIGNED_CONTEXT");
            if (gua == null) continue;
            Integer dim = null;
            Part grc = part(e.getValue(), "GEOMETRIC_REPRESENTATION_CONTEXT");
            if (grc != null && !grc.args.isEmpty() && grc.args.get(0) instanceof Num n) dim = (int) n.value;
            List<Factor> lengths = new ArrayList<>();
            List<Factor> angles = new ArrayList<>();
            List<String> unsupported = new ArrayList<>();
            if (!gua.args.isEmpty() && gua.args.get(0) instanceof Lst l) {
                for (Value v : l.items) {
                    if (!(v instanceof Ref r)) { unsupported.add("non-reference unit"); continue; }
                    Unit u = units.resolve(r.id);
                    switch (u.kind) {
                        case LENGTH -> lengths.add(u.factor);
                        case PLANE_ANGLE -> angles.add(u.factor);
                        case UNKNOWN -> unsupported.add("#" + r.id + ": " + u.factor.detail);
                        default -> { }
                    }
                }
            }
            contexts.put(e.getKey(), new ContextUnits(e.getKey(), dim,
                    single(lengths, "length", unsupported), single(angles, "plane angle", unsupported)));
        }

        Ownership ownership = new Ownership(entities, contexts.keySet());
        Map<String, Set<String>> owners = ownership.assign();
        StepUnitContext result = new StepUnitContext(contexts, owners, null, null, "representation contexts");
        for (String id : contexts.keySet()) {
            Part assignment = part(entities.get(id), "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT");
            if (assignment == null || assignment.args.size() != 1 || !(assignment.args.get(0) instanceof Lst values)
                    || values.items.size() != 1 || !(values.items.get(0) instanceof Ref ref)) continue;
            Part measure = part(entities.getOrDefault(ref.id, List.of()), "UNCERTAINTY_MEASURE_WITH_UNIT");
            if (measure == null || measure.args.size() != 4 || !(measure.args.get(0) instanceof Typed value)
                    || measureKind(value.name) != MeasureKind.LENGTH || value.args.size() != 1
                    || !(value.args.get(0) instanceof Num number) || !(measure.args.get(1) instanceof Ref unitId)
                    || !(measure.args.get(2) instanceof Str name)
                    || !(name.text.isBlank() || name.text.equalsIgnoreCase("distance_accuracy_value"))) continue;
            Unit unit = units.resolveExplicit(unitId.id);
            double mm = number.value * unit.factor.value;
            if (unit.kind == Kind.LENGTH && unit.factor.resolved() && Double.isFinite(mm) && mm > 0)
                result.lengthUncertaintyByContext.put(id, mm);
        }
        Set<String> parameterContexts = new HashSet<>();
        for (Map.Entry<String, List<Part>> e : entities.entrySet())
            if (!contexts.containsKey(e.getKey()) && part(e.getValue(), "PARAMETRIC_REPRESENTATION_CONTEXT") != null)
                parameterContexts.add(e.getKey());
        result.parameterContexts = Set.copyOf(parameterContexts);
        result.retainedTopologyGeometry = ownership.requiredTopologyGeometry(true);
        Set<String> required = new HashSet<>(ownership.requiredGeometry());
        required.removeIf(result::parameterSpaceOnly); // parameter-space items are not ontology geometry
        result.requiredGeometry = Set.copyOf(required);
        for (Map.Entry<String, List<Part>> e : entities.entrySet()) {
            if (e.getValue().stream().anyMatch(p -> SOURCE_PMI_TYPES.contains(p.name)))
                result.pmiParts.put(e.getKey(), List.copyOf(e.getValue()));
            ExplicitMeasure measure = readExplicitMeasure(e.getKey(), e.getValue(), units);
            if (measure != null) result.explicitMeasures.put(e.getKey(), measure);
        }
        for (Map.Entry<String, Set<String>> e : owners.entrySet()) {
            result.lengthByInstance.put(e.getKey(), result.combine(e.getValue(), true));
            result.angleByInstance.put(e.getKey(), result.combine(e.getValue(), false));
        }
        return result;
    }

    /** Millimetres per source length unit for the instance, or the reason it is unavailable. */
    public Factor length(String instanceId) {
        if (uniformLength != null) return uniformLength;
        return lengthByInstance.getOrDefault(instanceId,
                Factor.fail(Status.NO_CONTEXT, "#" + instanceId + " is not reached by any representation context"));
    }

    /** Radians per source plane-angle unit for the instance, or the reason it is unavailable. */
    public Factor angle(String instanceId) {
        if (uniformAngle != null) return uniformAngle;
        return angleByInstance.getOrDefault(instanceId,
                Factor.fail(Status.NO_CONTEXT, "#" + instanceId + " is not reached by any representation context"));
    }

    /**
     * Explicit MEASURE_WITH_UNIT data, including unresolved source measures.
     * Geometry context factors are never substituted for a missing explicit unit.
     * Adapters created with {@link #uniform(double, double, String)} have none.
     */
    public Optional<ExplicitMeasure> explicitMeasure(String instanceId) {
        return Optional.ofNullable(explicitMeasures.get(instanceId));
    }

    /** Source precision in mm only when every owning context declares the same length uncertainty. */
    public OptionalDouble lengthUncertaintyMm(String instanceId) {
        Set<String> owners = ownerContexts.getOrDefault(instanceId, Set.of());
        Double value = null;
        for (String context : owners) {
            Double next = lengthUncertaintyByContext.get(context);
            if (next == null || (value != null && !value.equals(next))) return OptionalDouble.empty();
            value = next;
        }
        return value == null ? OptionalDouble.empty() : OptionalDouble.of(value);
    }

    /** Typed source fields for PMI roles, including inherited complex components. */
    List<Part> sourcePmiParts(String instanceId) {
        return pmiParts.getOrDefault(instanceId, List.of());
    }

    private static boolean measurePart(String name) {
        return name.equals("MEASURE_WITH_UNIT") || name.equals("MEASURE_REPRESENTATION_ITEM")
                || name.equals("LENGTH_MEASURE_WITH_UNIT") || name.equals("PLANE_ANGLE_MEASURE_WITH_UNIT")
                || name.equals("SOLID_ANGLE_MEASURE_WITH_UNIT");
    }

    private static MeasureKind measureKind(String name) {
        return switch (name) {
            case "LENGTH_MEASURE", "POSITIVE_LENGTH_MEASURE", "NON_NEGATIVE_LENGTH_MEASURE",
                    "LENGTH_MEASURE_WITH_UNIT" -> MeasureKind.LENGTH;
            case "PLANE_ANGLE_MEASURE", "POSITIVE_PLANE_ANGLE_MEASURE",
                    "PLANE_ANGLE_MEASURE_WITH_UNIT" -> MeasureKind.PLANE_ANGLE;
            case "SOLID_ANGLE_MEASURE", "SOLID_ANGLE_MEASURE_WITH_UNIT" -> MeasureKind.SOLID_ANGLE;
            default -> MeasureKind.OTHER;
        };
    }

    private static ExplicitMeasure readExplicitMeasure(String id, List<Part> parts, UnitResolver units) {
        boolean candidate = false;
        String name = "";
        MeasureKind declared = MeasureKind.UNKNOWN;
        String error = null;
        Part payload = null;
        int offset = 0;
        for (Part p : parts) {
            if (p.name.equals("REPRESENTATION_ITEM") && p.args.size() == 1 && p.args.get(0) instanceof Str s)
                name = s.text;
            if (!measurePart(p.name)) continue;
            candidate = true;
            if (!p.name.equals("MEASURE_WITH_UNIT") && !p.name.equals("MEASURE_REPRESENTATION_ITEM")) {
                MeasureKind k = measureKind(p.name);
                if (declared != MeasureKind.UNKNOWN && declared != k) error = "conflicting measure subtypes";
                declared = k;
            }
            // Complex instances split inherited fields across components; an
            // empty subtype component is a marker, never another value source.
            if (p.args.isEmpty()) continue;
            if (payload != null) error = "several explicit measure payloads";
            payload = p;
            offset = p.name.equals("MEASURE_REPRESENTATION_ITEM") ? 1 : 0;
            if (offset == 1 && p.args.get(0) instanceof Str s) name = s.text;
        }
        if (!candidate) return null;
        Value value = payload != null && payload.args.size() > offset ? payload.args.get(offset) : null;
        Value unitValue = payload != null && payload.args.size() > offset + 1 ? payload.args.get(offset + 1) : null;
        String unitId = unitValue instanceof Ref r ? r.id : null;
        MeasureKind kind = value instanceof Typed t ? measureKind(t.name) : declared;
        double source = value instanceof Typed t && t.args.size() == 1 && t.args.get(0) instanceof Num n
                ? n.value : Double.NaN;
        if (payload == null || payload.args.size() != offset + 2
                || (offset == 1 && !(payload.args.get(0) instanceof Str)))
            error = "malformed explicit measure layout";
        else if (!(value instanceof Typed) || !Double.isFinite(source))
            error = "explicit measure requires one finite typed numeric value";
        else if (declared != MeasureKind.UNKNOWN && declared != kind)
            error = "measure subtype " + declared + " disagrees with typed value " + kind;
        else if (kind == MeasureKind.OTHER || kind == MeasureKind.UNKNOWN)
            error = "unsupported explicit measure kind " + kind;
        else if (unitId == null) error = "explicit measure has no unit reference";

        Factor factor;
        double normalized = Double.NaN;
        if (error != null) factor = Factor.fail(Status.UNSUPPORTED, "#" + id + " " + error);
        else {
            Unit unit = units.resolveExplicit(unitId);
            if (!unit.factor.resolved()) factor = unit.factor;
            else if (!unit.kind.name().equals(kind.name()))
                factor = Factor.fail(Status.CONFLICT, "#" + id + " " + kind + " uses " + unit.kind + " unit #" + unitId);
            else {
                normalized = source * unit.factor.value;
                if (!Double.isFinite(normalized))
                    factor = Factor.fail(Status.UNSUPPORTED, "#" + id + " normalized measure is not finite");
                else if (source != 0.0 && normalized == 0.0)
                    factor = Factor.fail(Status.UNSUPPORTED, "#" + id + " normalized measure underflows to zero");
                else factor = unit.factor;
                if (!factor.resolved()) normalized = Double.NaN;
            }
        }
        return new ExplicitMeasure(id, name, kind, source, normalized, unitId, factor);
    }

    /**
     * Key that must be equal before two textually identical instances may be
     * merged: identical literals in different unit contexts mean different geometry.
     */
    public String unitKey(String instanceId) {
        Factor l = length(instanceId), a = angle(instanceId);
        return key(l) + "/" + key(a);
    }

    public Map<String, ContextUnits> contexts() { return contexts; }

    public Set<String> owningContexts(String instanceId) {
        return ownerContexts.getOrDefault(instanceId, Set.of());
    }

    public String basis() { return basis; }

    /** A structured normalization failure; source identity is retained before deduplication. */
    public record NormalizationIssue(String instanceId, String quantity, Factor factor) {
        @Override public String toString() {
            return "#" + instanceId + " " + quantity + " " + factor.status() + ": " + factor.detail();
        }
    }
    public static final class IncompleteNormalizationException extends IllegalArgumentException {
        private final List<NormalizationIssue> issues;
        private IncompleteNormalizationException(List<NormalizationIssue> issues) {
            super("Required STEP geometry normalization failed:\n" + String.join("\n", issues.stream().map(Object::toString).toList()));
            this.issues = List.copyOf(issues);
        }
        public List<NormalizationIssue> issues() { return issues; }
    }
    private final List<NormalizationIssue> unavailable = new ArrayList<>();

    /** Record that a value of the instance was omitted because its unit factor is unavailable. */
    public synchronized void recordUnavailable(String instanceId, String quantity, Factor f) {
        unavailable.add(new NormalizationIssue(instanceId, quantity, f));
    }

    /** Values omitted during emission, in emission order. */
    public synchronized List<String> unavailableUses() { return unavailable.stream().map(Object::toString).toList(); }
    public Set<String> requiredGeometryInstances() { return requiredGeometry; }

    /**
     * Whether every context owning the instance is a PARAMETRIC_REPRESENTATION_CONTEXT without units.
     * Such instances are the 2D parameter-space representation of a surface or curve, for
     * example the LINE/VECTOR/DIRECTION/CARTESIAN_POINT of a PCURVE's DEFINITIONAL_REPRESENTATION. The
     * ontology carries no pcurves, so they are neither required geometry nor emitted; their parameter units
     * depend on the chart (length on a plane, angle along a cylinder) and are not guessed. An instance that
     * is also owned by any other context keeps its previous treatment. A dependency reached directly
     * from retained topology is never discarded merely because its declared owner is parametric:
     * inconsistent ownership must still produce its missing-unit diagnostic.
     */
    public boolean parameterSpaceOnly(String instanceId) {
        Set<String> owning = ownerContexts.get(instanceId);
        return owning != null && !owning.isEmpty() && parameterContexts.containsAll(owning)
                && !retainedTopologyGeometry.contains(instanceId);
    }
    public synchronized List<NormalizationIssue> normalizationIssues() { return List.copyOf(unavailable); }

    /**
     * The normal file-conversion boundary requires all values in structural
     * representation items and source face/shell/solid dependency closures.
     * Unreferenced orphan/presentation-only values are not promoted to required geometry.
     * The exception retains the complete ledger for affected required source instances.
     */
    public synchronized void requireCompleteNormalization() {
        List<NormalizationIssue> required = unavailable.stream()
                .filter(issue -> requiredGeometry.contains(issue.instanceId())).toList();
        if (!required.isEmpty()) throw new IncompleteNormalizationException(required);
    }

    private static String key(Factor f) {
        return f.resolved() ? Double.toString(f.value) : f.status.name();
    }

    private Factor combine(Set<String> ctxIds, boolean length) {
        Factor first = null;
        for (String c : ctxIds) {
            ContextUnits cu = contexts.get(c);
            Factor f = cu == null
                    ? Factor.fail(Status.NO_UNIT, "context #" + c + " assigns no units")
                    : (length ? cu.length : cu.angle);
            if (first == null) { first = f; continue; }
            if (!sameMeaning(first, f)) {
                return Factor.fail(Status.CONFLICT, "contexts " + ctxIds + " assign different "
                        + (length ? "length" : "plane angle") + " units: " + first + " vs " + f);
            }
        }
        return first;
    }

    private static boolean sameMeaning(Factor a, Factor b) {
        if (a.status != b.status) return false;
        if (!a.resolved()) return true;
        return Math.abs(a.value - b.value) <= 1e-12 * Math.max(Math.abs(a.value), Math.abs(b.value));
    }

    private static Factor single(List<Factor> fs, String what, List<String> unsupported) {
        if (fs.isEmpty()) {
            return unsupported.isEmpty()
                    ? Factor.fail(Status.NO_UNIT, "context assigns no " + what + " unit")
                    : Factor.fail(Status.UNSUPPORTED, "no resolvable " + what + " unit; unsupported " + unsupported);
        }
        Factor first = fs.get(0);
        for (Factor f : fs) {
            if (!f.resolved()) return f;
            if (!sameMeaning(first, f))
                return Factor.fail(Status.CONFLICT, "context assigns several " + what + " units: " + fs);
        }
        return first;
    }

    static int compareIds(String a, String b) {
        int c = Integer.compare(a.length(), b.length());
        return c != 0 ? c : a.compareTo(b);
    }

    // -----------------------------------------------------------------------
    // Unit resolution
    // -----------------------------------------------------------------------

    private enum Kind { LENGTH, PLANE_ANGLE, SOLID_ANGLE, OTHER, UNKNOWN }

    private record Unit(Kind kind, Factor factor) {}

    private static final Map<String, Double> SI_PREFIX = Map.ofEntries(
            Map.entry("EXA", 1e18), Map.entry("PETA", 1e15), Map.entry("TERA", 1e12),
            Map.entry("GIGA", 1e9), Map.entry("MEGA", 1e6), Map.entry("KILO", 1e3),
            Map.entry("HECTO", 1e2), Map.entry("DECA", 1e1), Map.entry("DECI", 1e-1),
            Map.entry("CENTI", 1e-2), Map.entry("MILLI", 1e-3), Map.entry("MICRO", 1e-6),
            Map.entry("NANO", 1e-9), Map.entry("PICO", 1e-12), Map.entry("FEMTO", 1e-15),
            Map.entry("ATTO", 1e-18));

    private static final class UnitResolver {
        private final Map<String, List<Part>> entities;
        private final Map<String, Unit> cache = new HashMap<>();
        private final Map<String, Unit> explicitCache = new HashMap<>();
        private final Set<String> active = new HashSet<>();

        UnitResolver(Map<String, List<Part>> entities) { this.entities = entities; }

        Unit resolve(String id) {
            Unit cached = cache.get(id);
            if (cached != null) return cached;
            if (!active.add(id)) return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "cyclic unit #" + id));
            Unit u = compute(id);
            active.remove(id);
            cache.put(id, u);
            return u;
        }

        /** Extra typed-measure checks for PMI; geometry context resolution stays unchanged. */
        Unit resolveExplicit(String id) {
            Unit cached = explicitCache.get(id);
            if (cached != null) return cached;
            Unit unit = resolve(id);
            if (unit.factor.resolved()) {
                Part cb = part(entities.get(id), "CONVERSION_BASED_UNIT");
                if (cb != null && cb.args.size() == 2 && cb.args.get(1) instanceof Ref r) {
                    List<Part> definition = entities.get(r.id);
                    ExplicitMeasure conversion = definition == null ? null : readExplicitMeasure(r.id, definition, this);
                    if (conversion == null || !conversion.resolved())
                        unit = new Unit(unit.kind, conversion == null
                                ? Factor.fail(Status.UNSUPPORTED, "#" + id + " has no supported explicit conversion measure")
                                : conversion.factor);
                    else if (!conversion.kind.name().equals(unit.kind.name()))
                        unit = new Unit(unit.kind, Factor.fail(Status.CONFLICT,
                                "#" + id + " " + unit.kind + " conversion uses " + conversion.kind + " measure #" + r.id));
                }
            }
            explicitCache.put(id, unit);
            return unit;
        }

        private Unit compute(String id) {
            List<Part> parts = entities.get(id);
            if (parts == null) return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "missing unit #" + id));
            Kind declared = null;
            if (part(parts, "LENGTH_UNIT") != null) declared = Kind.LENGTH;
            if (part(parts, "PLANE_ANGLE_UNIT") != null) declared = merge(declared, Kind.PLANE_ANGLE);
            if (part(parts, "SOLID_ANGLE_UNIT") != null) declared = merge(declared, Kind.SOLID_ANGLE);
            if (declared == Kind.UNKNOWN)
                return new Unit(Kind.UNKNOWN, Factor.fail(Status.CONFLICT, "#" + id + " declares several unit kinds"));

            Part si = part(parts, "SI_UNIT");
            Part cb = part(parts, "CONVERSION_BASED_UNIT");
            if (si != null && cb == null) return siUnit(id, si, declared);
            if (cb != null && si == null) return conversionBased(id, cb, declared);
            if (part(parts, "CONTEXT_DEPENDENT_UNIT") != null)
                return new Unit(declared == null ? Kind.UNKNOWN : declared,
                        Factor.fail(Status.UNSUPPORTED, "#" + id + " is a context-dependent unit"));
            if (declared == null) return new Unit(Kind.OTHER, Factor.fail(Status.UNSUPPORTED, "#" + id + " is not a length/angle unit"));
            return new Unit(declared, Factor.fail(Status.UNSUPPORTED, "#" + id + " has no SI or conversion-based definition"));
        }

        private Unit siUnit(String id, Part si, Kind declared) {
            if (si.args.size() != 2 || !(si.args.get(1) instanceof Enm name))
                return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "#" + id + " malformed SI_UNIT"));
            double prefix = 1.0;
            if (si.args.get(0) instanceof Enm p) {
                Double f = SI_PREFIX.get(p.name);
                if (f == null) return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "#" + id + " unknown SI prefix " + p.name));
                prefix = f;
            } else if (!(si.args.get(0) instanceof Omitted)) {
                return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "#" + id + " malformed SI prefix"));
            }
            Kind kind;
            double base;
            switch (name.name) {
                case "METRE" -> { kind = Kind.LENGTH; base = 1000.0; }
                case "RADIAN" -> { kind = Kind.PLANE_ANGLE; base = 1.0; }
                case "STERADIAN" -> { kind = Kind.SOLID_ANGLE; base = 1.0; }
                default -> { kind = Kind.OTHER; base = Double.NaN; }
            }
            if (declared != null && kind != Kind.OTHER && declared != kind)
                return new Unit(Kind.UNKNOWN, Factor.fail(Status.CONFLICT,
                        "#" + id + " declared " + declared + " but SI name is " + name.name));
            if (kind == Kind.OTHER)
                return new Unit(declared == null ? Kind.OTHER : Kind.UNKNOWN,
                        Factor.fail(Status.UNSUPPORTED, "#" + id + " SI unit " + name.name));
            String prefixName = si.args.get(0) instanceof Enm p ? p.name + " " : "";
            return new Unit(kind, Factor.ok(prefix * base, "#" + id + " SI " + prefixName + name.name));
        }

        private Unit conversionBased(String id, Part cb, Kind declared) {
            if (cb.args.size() != 2 || !(cb.args.get(1) instanceof Ref measure))
                return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "#" + id + " malformed CONVERSION_BASED_UNIT"));
            List<Part> mparts = entities.get(measure.id);
            Part mwu = null;
            if (mparts != null) {
                for (Part p : mparts) {
                    if (p.name.endsWith("MEASURE_WITH_UNIT") && p.args.size() == 2 && p.args.get(1) instanceof Ref) {
                        mwu = p;
                        break;
                    }
                }
            }
            if (mwu == null)
                return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "#" + id + " conversion factor #" + measure.id + " is not a measure with unit"));
            double value;
            Value vc = mwu.args.get(0);
            if (vc instanceof Typed t && t.args.size() == 1 && t.args.get(0) instanceof Num n) value = n.value;
            else if (vc instanceof Num n) value = n.value;
            else return new Unit(Kind.UNKNOWN, Factor.fail(Status.UNSUPPORTED, "#" + id + " non-numeric conversion factor"));
            Unit base = resolve(((Ref) mwu.args.get(1)).id);
            if (!base.factor.resolved()) return new Unit(declared == null ? base.kind : declared, base.factor);
            Kind kind = declared != null ? declared : base.kind;
            if (base.kind != kind)
                return new Unit(Kind.UNKNOWN, Factor.fail(Status.CONFLICT,
                        "#" + id + " " + kind + " defined through " + base.kind + " unit #" + ((Ref) mwu.args.get(1)).id));
            return new Unit(kind, Factor.ok(value * base.factor.value,
                    "#" + id + " = " + value + " x (" + base.factor.detail + ")"));
        }

        private static Kind merge(Kind a, Kind b) { return a == null ? b : Kind.UNKNOWN; }
    }

    // -----------------------------------------------------------------------
    // Ownership of instances by representation contexts
    // -----------------------------------------------------------------------

    private static final class Ownership {
        private final Map<String, List<Part>> entities;
        private final Set<String> contextIds = new HashSet<>();
        private final Map<String, String> representationContext = new HashMap<>();
        private final Map<String, Set<String>> owners = new HashMap<>();
        private Set<String> structural = Set.of();

        Ownership(Map<String, List<Part>> entities, Set<String> unitContexts) {
            this.entities = entities;
            for (Map.Entry<String, List<Part>> e : entities.entrySet()) {
                for (Part p : e.getValue()) {
                    if (p.name.endsWith("REPRESENTATION_CONTEXT") || p.name.equals("GLOBAL_UNIT_ASSIGNED_CONTEXT")) {
                        contextIds.add(e.getKey());
                        break;
                    }
                }
            }
            contextIds.addAll(unitContexts);
            for (Map.Entry<String, List<Part>> e : entities.entrySet()) {
                for (Part p : e.getValue()) {
                    // representation(name, items, context_of_items) in any subtype or complex instance
                    if (p.args.size() == 3 && p.args.get(1) instanceof Lst && p.args.get(2) instanceof Ref r
                            && contextIds.contains(r.id)) {
                        representationContext.put(e.getKey(), r.id);
                        break;
                    }
                }
            }
        }

        Map<String, Set<String>> assign() {
            // Pass 1: structural ownership, not crossing styled-item targets.
            for (Map.Entry<String, String> rc : representationContext.entrySet()) {
                Part rep = representationPart(rc.getKey());
                for (Value v : ((Lst) rep.args.get(1)).items) {
                    if (v instanceof Ref r) walk(r.id, rc.getValue(), false);
                }
            }
            for (Map.Entry<String, List<Part>> e : entities.entrySet()) {
                Part map = part(e.getValue(), "REPRESENTATION_MAP");
                if (map != null && map.args.size() == 2 && map.args.get(0) instanceof Ref origin
                        && map.args.get(1) instanceof Ref mapped && representationContext.containsKey(mapped.id)) {
                    walk(origin.id, representationContext.get(mapped.id), false);
                }
                Part rel = part(e.getValue(), "REPRESENTATION_RELATIONSHIP");
                Part rrwt = part(e.getValue(), "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
                // Simple subtype includes the four inherited attributes; complex
                // encoding carries them in the separate supertype component.
                if (rrwt != null && rrwt.args.size() == 5) {
                    rel = new Part("REPRESENTATION_RELATIONSHIP", rrwt.args.subList(0, 4));
                    rrwt = new Part(rrwt.name, rrwt.args.subList(4, 5));
                }
                if (rel != null && rrwt != null && rel.args.size() == 4 && rrwt.args.size() == 1
                        && rrwt.args.get(0) instanceof Ref t && rel.args.get(2) instanceof Ref r1
                        && rel.args.get(3) instanceof Ref r2) {
                    Part idt = part(entities.getOrDefault(t.id, List.of()), "ITEM_DEFINED_TRANSFORMATION");
                    if (idt != null && idt.args.size() == 4) {
                        if (idt.args.get(2) instanceof Ref i1 && representationContext.containsKey(r1.id))
                            walk(i1.id, representationContext.get(r1.id), false);
                        if (idt.args.get(3) instanceof Ref i2 && representationContext.containsKey(r2.id))
                            walk(i2.id, representationContext.get(r2.id), false);
                    }
                }
            }
            // Pass 2: instances reachable only through styled/annotation items.
            structural = new HashSet<>(owners.keySet());
            Map<String, Set<String>> presentational = new HashMap<>();
            Map<String, Set<String>> saved = new HashMap<>(owners);
            owners.clear();
            for (Map.Entry<String, String> rc : representationContext.entrySet()) {
                Part rep = representationPart(rc.getKey());
                for (Value v : ((Lst) rep.args.get(1)).items) {
                    if (v instanceof Ref r) walk(r.id, rc.getValue(), true);
                }
            }
            for (Map.Entry<String, Set<String>> e : owners.entrySet()) {
                if (!structural.contains(e.getKey())) presentational.put(e.getKey(), e.getValue());
            }
            owners.clear();
            owners.putAll(saved);
            owners.putAll(presentational);
            return owners;
        }

        Set<String> requiredGeometry() {
            Set<String> required = new HashSet<>(structural);
            required.addAll(requiredTopologyGeometry(false));
            return Set.copyOf(required);
        }

        /**
         * Retained model-space paths stop at PCURVE.reference_to_curve, whose representation contains
         * chart coordinates rather than model geometry. The pcurve's basis_surface is still visited.
         * A second, direct path from a face/edge to one of those items therefore protects it, even
         * when its context incorrectly declares it as parameter-space-only.
         */
        Set<String> requiredTopologyGeometry(boolean retainedOnly) {
            Set<String> required = new HashSet<>();
            Set<String> roots = Set.of("ADVANCED_FACE", "FACE_SURFACE", "OPEN_SHELL", "CLOSED_SHELL",
                    "MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "FACETED_BREP", "FACETED_BREP_AND_BREP_WITH_VOIDS",
                    "SHELL_BASED_SURFACE_MODEL", "FACE_BASED_SURFACE_MODEL");
            Deque<String> pending = new ArrayDeque<>();
            for (var e : entities.entrySet())
                if (e.getValue().stream().anyMatch(p -> roots.contains(p.name))) pending.push(e.getKey());
            Set<String> seen = new HashSet<>();
            while (!pending.isEmpty()) {
                String id = pending.pop();
                if (contextIds.contains(id) || !seen.add(id)) continue;
                required.add(id);
                for (Part p : entities.getOrDefault(id, List.of())) {
                    for (int i = 0; i < p.args.size(); i++) {
                        // Simple inherited fields, or the local PCURVE component of a complex instance.
                        int chartRepresentation = p.args.size() == 3 ? 2 : p.args.size() == 2 ? 1 : -1;
                        if (retainedOnly && p.name.equals("PCURVE") && i == chartRepresentation) continue;
                        collectRefs(p.args.get(i), pending);
                    }
                }
            }
            return Set.copyOf(required);
        }

        private Part representationPart(String id) {
            for (Part p : entities.get(id)) {
                if (p.args.size() == 3 && p.args.get(1) instanceof Lst && p.args.get(2) instanceof Ref) return p;
            }
            throw new IllegalStateException("#" + id);
        }

        private void walk(String start, String ctx, boolean throughStyles) {
            Deque<String> stack = new ArrayDeque<>();
            stack.push(start);
            while (!stack.isEmpty()) {
                String id = stack.pop();
                if (contextIds.contains(id) || representationContext.containsKey(id)) continue;
                List<Part> parts = entities.get(id);
                if (parts == null) continue;
                if (!owners.computeIfAbsent(id, k -> new LinkedHashSet<>()).add(ctx)) continue;
                if (part(parts, "REPRESENTATION_MAP") != null) continue;
                for (Part p : parts) {
                    for (int i = 0; i < p.args.size(); i++) {
                        // styled_item(name, styles, item): the item is owned by its own representation
                        if (!throughStyles && i == styledItemTargetIndex(p)) continue;
                        collectRefs(p.args.get(i), stack);
                    }
                }
            }
        }

        private static int styledItemTargetIndex(Part p) {
            return switch (p.name) {
                case "STYLED_ITEM" -> p.args.size() == 2 ? 1 : 2; // complex local / simple inherited
                case "OVER_RIDING_STYLED_ITEM", "CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM" ->
                        p.args.size() >= 4 ? 2 : -1; // complex local components have no item field
                default -> -1;
            };
        }
    }

    private static void collectRefs(Value v, Deque<String> out) {
        if (v instanceof Ref r) out.push(r.id);
        else if (v instanceof Lst l) for (Value x : l.items) collectRefs(x, out);
        else if (v instanceof Typed t) for (Value x : t.args) collectRefs(x, out);
    }

    private static Part part(List<Part> parts, String name) {
        for (Part p : parts) if (p.name.equals(name)) return p;
        return null;
    }

    // -----------------------------------------------------------------------
    // Minimal ISO 10303-21 DATA section parser
    // -----------------------------------------------------------------------

    sealed interface Value permits Ref, Num, Str, Enm, Omitted, Lst, Typed {}
    record Ref(String id) implements Value {}
    record Num(double value) implements Value {}
    record Str(String text) implements Value {}
    record Enm(String name) implements Value {}
    record Omitted() implements Value {}
    record Lst(List<Value> items) implements Value {}
    record Typed(String name, List<Value> args) implements Value {}
    record Part(String name, List<Value> args) {}

    static final class Part21 {
        private final String s;
        private int i;

        private Part21(String s) { this.s = s; }

        static Map<String, List<Part>> parse(String content) {
            Map<String, List<Part>> out = new LinkedHashMap<>();
            for (String statement : StepPart21.instances(content)) {
                Part21 p = new Part21(statement + ";");
                p.parseData(out);
            }
            return out;
        }

        private void parseData(Map<String, List<Part>> out) {
            while (true) {
                skip();
                if (i >= s.length()) return;
                char c = s.charAt(i);
                if (c == '#') {
                    i++;
                    String id = digits();
                    skip();
                    if (id.isEmpty() || i >= s.length() || s.charAt(i) != '=')
                        throw new IllegalArgumentException("Malformed STEP instance at offset " + i);
                    i++;
                    skip();
                    List<Part> parts = new ArrayList<>();
                    if (i < s.length() && s.charAt(i) == '(') {
                        i++;
                        while (true) {
                            skip();
                            if (i >= s.length()) throw new IllegalArgumentException("Unterminated complex STEP instance #" + id);
                            if (s.charAt(i) == ')') { i++; break; }
                            String kw = keyword();
                            if (kw.isEmpty())
                                throw new IllegalArgumentException("Malformed complex instance #" + id + " at offset " + i);
                            parts.add(new Part(kw, args()));
                        }
                    } else {
                        String kw = keyword();
                        if (kw.isEmpty()) throw new IllegalArgumentException("Missing STEP entity type #" + id);
                        parts.add(new Part(kw, args()));
                    }
                    skip();
                    if (i >= s.length() || s.charAt(i) != ';')
                        throw new IllegalArgumentException("Unexpected trailing STEP instance content #" + id);
                    i++;
                    if (out.putIfAbsent(id, parts) != null)
                        throw new IllegalArgumentException("Duplicate STEP instance #" + id);
                } else if (s.startsWith("ENDSEC", i)) {
                    return;
                } else {
                    skipStatement();
                }
            }
        }

        private void skipStatement() {
            while (i < s.length() && s.charAt(i) != ';') {
                if (s.charAt(i) == '\'') string(); else i++;
            }
            i++;
        }

        private List<Value> args() {
            skip();
            List<Value> args = new ArrayList<>();
            if (i >= s.length() || s.charAt(i) != '(')
                throw new IllegalArgumentException("Expected STEP argument list at offset " + i);
            i++;
            while (true) {
                skip();
                if (i >= s.length()) throw new IllegalArgumentException("Unterminated STEP argument list");
                char c = s.charAt(i);
                if (c == ')') { i++; return args; }
                if (c == ',') { i++; continue; }
                args.add(value());
            }
        }

        private Value value() {
            skip();
            char c = s.charAt(i);
            if (c == '#') { i++; return new Ref(digits()); }
            if (c == '\'') return new Str(string());
            if (c == '"') { int e = s.indexOf('"', i + 1); String t = s.substring(i, e + 1); i = e + 1; return new Str(t); }
            if (c == '$' || c == '*') { i++; return new Omitted(); }
            if (c == '.') {
                int e = s.indexOf('.', i + 1);
                String name = s.substring(i + 1, e).trim().toUpperCase(Locale.ROOT);
                i = e + 1;
                return new Enm(name);
            }
            if (c == '(') return new Lst(args());
            if (c == '-' || c == '+' || Character.isDigit(c)) {
                int st = i;
                i++;
                while (i < s.length() && "0123456789.eE+-".indexOf(s.charAt(i)) >= 0) i++;
                String literal = normalizeNumber(s.substring(st, i));
                double number = Double.parseDouble(literal);
                if (!Double.isFinite(number))
                    throw new IllegalArgumentException("STEP numeric value is not finite at offset " + st);
                if (number == 0.0 && new java.math.BigDecimal(literal).signum() != 0)
                    throw new IllegalArgumentException("Nonzero STEP value underflows supported numeric precision at offset " + st);
                return new Num(number);
            }
            String kw = keyword();
            if (kw.isEmpty())
                throw new IllegalArgumentException("Unexpected '" + c + "' at offset " + i + " in STEP DATA section");
            return new Typed(kw, args());
        }

        private static String normalizeNumber(String t) {
            // Part 21 permits "1." and "1.E2"
            return t.replaceAll("\\.([eE]|$)", ".0$1");
        }

        private String keyword() {
            skip();
            int st = i;
            while (i < s.length() && (Character.isLetterOrDigit(s.charAt(i)) || s.charAt(i) == '_' || s.charAt(i) == '!')) i++;
            return s.substring(st, i).toUpperCase(Locale.ROOT);
        }

        private String digits() {
            int st = i;
            while (i < s.length() && Character.isDigit(s.charAt(i))) i++;
            return s.substring(st, i);
        }

        private String string() {
            StringBuilder b = new StringBuilder();
            i++;
            while (i < s.length()) {
                char c = s.charAt(i++);
                if (c == '\'') {
                    if (i < s.length() && s.charAt(i) == '\'') { b.append('\''); i++; continue; }
                    break;
                }
                b.append(c);
            }
            return b.toString();
        }

        private void skip() {
            while (i < s.length()) {
                char c = s.charAt(i);
                if (Character.isWhitespace(c)) i++;
                else if (c == '/' && i + 1 < s.length() && s.charAt(i + 1) == '*') {
                    int e = s.indexOf("*/", i + 2);
                    i = e < 0 ? s.length() : e + 2;
                } else return;
            }
        }
    }
}
