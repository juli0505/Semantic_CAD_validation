package com.example.reasoning;

import com.example.occ.GeometryInstance;
import com.fasterxml.jackson.databind.JsonNode;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;

/**
 * Demand-driven, query-local paper B2/B3 certificates. Registration consumes metadata from the
 * actual resolved native object, never guesses eligibility from RDF types or re-decodes a literal.
 * GR2 compares the native axes used by concentric. GR3 uses curvature or a signed
 * dihedral class for the original ordered operands. B3 adds the angular rule GR4.
 * All calls are synchronized; no native handle or mutable JsonNode is retained.
 */
public final class PaperCertificates {
    private record Point(double x, double y, double z) {
        boolean coincides(Point p) { return x == p.x && y == p.y && z == p.z; }
    }

    /** Symbolic angle endpoints in units of pi/2; no rounded approximation of pi is stored. */
    public record AngleInterval(int lower, int upper) {
        public AngleInterval {
            if (lower < 0 || upper > 1 || lower > upper)
                throw new IllegalArgumentException("Expected 0 <= lower <= upper <= 1");
        }

        /** Paper equation (6), exact integer arithmetic for this discrete domain. */
        public AngleInterval through(AngleInterval other) {
            return new AngleInterval(Math.max(0, Math.max(lower - other.upper, other.lower - upper)),
                    Math.min(1, upper + other.upper));
        }

        /** Valid for the native exact Direction parallel family, not arbitrary threshold predicates. */
        public Optional<Boolean> parallel() {
            if (upper == 0) return Optional.of(true);
            if (lower == 1) return Optional.of(false);
            return Optional.empty();
        }
    }

    /** Reviewable direct-premise witness; bounds are present for GR4. */
    public record Conclusion(boolean value, String rule, List<FactKey> premises, AngleInterval angleBounds) {
        public Conclusion { premises = List.copyOf(premises); }
    }
    private record AngleFact(FactKey key, AngleInterval bounds) {}

    private final boolean anglesEnabled;
    private final int maxPremises;
    private final Map<FactKey.Operand, Point> points = new HashMap<>();
    private final Map<FactKey.Operand, Integer> axes = new HashMap<>();
    private enum AngularKind { EDGE, PLANE }
    private final Map<FactKey.Operand, AngularKind> angularShapes = new HashMap<>();
    private final Set<FactKey.Operand> validatedPlanes = new HashSet<>();
    private record Axis(String key, FactKey source) {
        boolean coordinate() { return key.charAt(0) != 'r'; }
    }
    private record AxisPair(String first, String second) {}
    private record AxisResult(boolean value, FactKey source) {}
    private record Turn(String kind, FactKey source) {}

    private final Map<FactKey.Operand, Axis> carrierAxes = new HashMap<>();
    private final Map<AxisPair, AxisResult> concentric = new HashMap<>();
    private final Map<List<FactKey.Operand>, Turn> turns = new HashMap<>();
    private final Map<FactKey.Operand, Map<FactKey.Operand, AngleFact>> angles = new HashMap<>();

    public PaperCertificates(boolean anglesEnabled, int maxPremises) {
        if (maxPremises <= 0) throw new IllegalArgumentException("Premise budget must be positive");
        this.anglesEnabled = anglesEnabled;
        this.maxPremises = maxPremises;
    }

    /**
     * Register resolved native metadata before observing/evaluating an operand. The caller supplies
     * its actual model content key. Direction sourceDirection must be exported before gp_Dir
     * normalization; the unit-axis restriction makes normalization exact and nondegenerate.
     */
    public synchronized void registerOperand(FactKey.Operand operand, GeometryInstance.ObjectRef object) {
        if (!operand.id().equals(object.id())) throw new IllegalArgumentException("Mismatched native object ID");
        if (object.kind().equals("Point")) {
            double[] xyz = triple(object.metadata().path("coordinates"));
            if (xyz != null) {
                Point point = new Point(xyz[0], xyz[1], xyz[2]);
                Point prior = points.putIfAbsent(operand, point);
                if (prior != null && !prior.coincides(point)) throw new IllegalStateException("Point changed inside query");
            }
        } else if (anglesEnabled && object.shapeHandle() != 0 && object.kind().equals("Edge")) {
            angularShapes.put(operand, AngularKind.EDGE);
        } else if (anglesEnabled && object.shapeHandle() != 0 && object.kind().equals("Face")
                && object.metadata().path("plane").isArray() && object.metadata().path("plane").size() == 6) {
            // GeometryHierarchy sets this property only for a native Geom_Plane.
            angularShapes.put(operand, AngularKind.PLANE);
        } else if (object.kind().equals("Direction")) {
            double[] xyz = triple(object.metadata().path("sourceDirection"));
            if (xyz == null) return;
            int axis = -1;
            for (int i = 0; i < 3; i++) {
                if (xyz[i] == 0) continue;
                if (Math.abs(xyz[i]) != 1 || axis >= 0) return;
                axis = i;
            }
            if (axis >= 0) {
                Integer prior = axes.putIfAbsent(operand, axis);
                if (prior != null && prior != axis) throw new IllegalStateException("Direction changed inside query");
            }
        }
    }

    /** Domains in which B2 and B3 may reuse a reverse Boolean without a per-call certificate. */
    public synchronized boolean mayReverse(FactKey key) {
        if (!key.isUnitBinary()) return false;
        if (key.operation().equals("parallel")) return angle(key.first(), key.second()).isPresent();
        return (key.operation().equals("in") || key.operation().equals("intersects"))
                && coincidentPoints(key.first(), key.second());
    }

    /** Seed only from successful direct calls. A rounded angle alone supplies no interval. */
    public synchronized void observe(FactKey key, JsonNode result) {
        if (key.factorBits() != FactKey.UNIT_FACTOR) return;
        if ("boolean".equals(result.path("type").asText()) && result.path("value").isBoolean()) {
            if (turnOperation(key)) {
                String kind = result.path("turnClass").asText("");
                if (("neither".equals(kind) || "convex".equals(kind) || "concave".equals(kind)
                        || (key.isUnitBinary() && "tangent".equals(kind)))
                        && kind.equals(key.operation()) == result.get("value").booleanValue())
                    turns.putIfAbsent(key.operands(), new Turn(kind, key));
            }
            if (key.isUnitBinary() && (key.operation().equals("concentric") || key.operation().equals("coplanar"))) {
                String first = observeAxis(key.first(), result.path("axisFirst"), key);
                String second = observeAxis(key.second(), result.path("axisSecond"), key);
                if (key.operation().equals("concentric") && first != null && second != null
                        && (first.charAt(0) == 'r') == (second.charAt(0) == 'r'))
                    concentric.putIfAbsent(new AxisPair(first, second), new AxisResult(result.get("value").booleanValue(), key));
            }
        }
        if (!key.isUnitBinary()) return;
        if (anglesEnabled && (key.operation().equals("minAngle") || key.operation().equals("orthogonal"))
                && angularShapes.get(key.first()) == AngularKind.PLANE
                && angularShapes.get(key.second()) == AngularKind.PLANE) {
            var quarter = result.path("exactPlaneQuarterTurns");
            if (quarter.isInt() && (quarter.intValue() == 0 || quarter.intValue() == 1)) {
                var interval = new AngleInterval(quarter.intValue(), quarter.intValue());
                rememberAngle(key, interval);
            }
            return;
        }
        if (!result.path("type").asText().equals("boolean")
                || !result.path("value").isBoolean()) return;
        boolean value = result.path("value").booleanValue();
        if (anglesEnabled && key.operation().equals("parallel")) {
            // Native parallel validates both shapes before returning true or false. An angle
            // computation on a plane alone does not establish that its trimmed face is valid.
            if (angularShapes.get(key.first()) == AngularKind.PLANE) validatedPlanes.add(key.first());
            if (angularShapes.get(key.second()) == AngularKind.PLANE) validatedPlanes.add(key.second());
            var interval = angle(key.first(), key.second());
            AngularKind kind = angularShapes.get(key.first());
            if (value && kind != null && kind == angularShapes.get(key.second())) {
                // ParallelRelation.cpp checks each carrier and compatible roles before directionEqual.
                // Its true branch requires an exactly zero cross product of nonzero vectors.
                // For edges both premises also certify the same role through their common operand.
                interval = Optional.of(new AngleInterval(0, 0));
            }
            if (interval.isEmpty()) return;
            if (interval.get().parallel().orElseThrow() != value)
                throw new IllegalStateException("Native parallel result contradicts angle certificate: " + key);
            rememberAngle(key, interval.get());
        }
    }

    private String observeAxis(FactKey.Operand operand, JsonNode field, FactKey key) {
        String value = field.textValue();
        if (value == null || value.length() < 3 || value.charAt(1) != ':'
                || "123r".indexOf(value.charAt(0)) < 0) return null;
        Axis prior = carrierAxes.putIfAbsent(operand, new Axis(value, key));
        if (prior != null && !prior.key.equals(value))
            throw new IllegalStateException("Native axis changed inside query: " + operand);
        return value;
    }

    private static boolean turnOperation(FactKey key) {
        return switch (key.operation()) {
            case "convex", "concave" -> key.arity() == 1 || key.arity() == 2;
            case "tangent" -> key.arity() == 2;
            default -> false;
        };
    }

    private void rememberAngle(FactKey key, AngleInterval interval) {
        AngleFact fact = new AngleFact(key, interval);
        put(angles, key.first(), key.second(), fact);
        put(angles, key.second(), key.first(), fact);
    }

    /**
     * Bounded two-premise joins on demand. Empty means direct evaluation, including budget
     * exhaustion. Each inspected first premise consumes one unit; its second lookup is O(1).
     * No inferred conclusion is retained as a premise, so no stale inference chain is created.
     */
    public synchronized Optional<Conclusion> lookup(FactKey key) {
        if (key.factorBits() != FactKey.UNIT_FACTOR) return Optional.empty();
        if (turnOperation(key)) {
            Turn turn = turns.get(key.operands());
            if (turn != null) return Optional.of(new Conclusion(turn.kind.equals(key.operation()),
                    "GR3_FACE_CLASS", List.of(turn.source), null));
        }
        if (!key.isUnitBinary()) return Optional.empty();
        if (key.operation().equals("concentric")) {
            Axis x = carrierAxes.get(key.first()), y = carrierAxes.get(key.second());
            if (x != null && y != null && x.coordinate() == y.coordinate()) {
                AxisResult prior = concentric.get(new AxisPair(x.key, y.key));
                if (prior != null) return Optional.of(new Conclusion(prior.value, "GR2_AXIS",
                        List.of(x.source, y.source, prior.source), null));
                if (x.coordinate() && (x.key.equals(y.key) || x.key.charAt(0) != y.key.charAt(0)))
                    return Optional.of(new Conclusion(x.key.equals(y.key), "GR2_AXIS", List.of(x.source, y.source), null));
            }
        }
        int inspected = 0;
        if (anglesEnabled && key.operation().equals("parallel")) {
            var first = angles.get(key.first());
            if (first != null) for (var candidate : first.entrySet()) {
                if (inspected++ >= maxPremises) break;
                AngleFact second = angles.getOrDefault(candidate.getKey(), Map.of()).get(key.second());
                if (second == null) continue;
                if (angularShapes.containsKey(key.first()) && candidate.getValue().key.equals(second.key)) continue;
                boolean sideAngle = !candidate.getValue().key.operation().equals("parallel")
                        || !second.key.operation().equals("parallel");
                if (sideAngle && !(validatedPlanes.contains(key.first()) && validatedPlanes.contains(key.second()))) continue;
                AngleInterval bounds = candidate.getValue().bounds.through(second.bounds);
                var value = bounds.parallel();
                String rule = sideAngle ? "PAPER_GR4_PLANE_ANGLES"
                        : angularShapes.containsKey(key.first()) ? "PAPER_GR4_PARALLEL_SHAPES" : "PAPER_B3_AXIS";
                if (value.isPresent()) return Optional.of(new Conclusion(value.get(), rule,
                        List.of(candidate.getValue().key, second.key), bounds));
            }
        }
        return Optional.empty();
    }

    private boolean coincidentPoints(FactKey.Operand left, FactKey.Operand right) {
        Point a = points.get(left), b = points.get(right);
        return a != null && b != null && a.coincides(b);
    }

    private Optional<AngleInterval> angle(FactKey.Operand left, FactKey.Operand right) {
        Integer a = axes.get(left), b = axes.get(right);
        if (a == null || b == null) return Optional.empty();
        int angle = a.equals(b) ? 0 : 1;
        return Optional.of(new AngleInterval(angle, angle));
    }

    private static <T> void put(Map<FactKey.Operand, Map<FactKey.Operand, T>> table,
                               FactKey.Operand first, FactKey.Operand second, T value) {
        table.computeIfAbsent(first, ignored -> new LinkedHashMap<>()).put(second, value);
    }
    private static double[] triple(JsonNode values) {
        if (!values.isArray() || values.size() != 3) return null;
        double[] xyz = new double[3];
        for (int i = 0; i < 3; i++) {
            if (!values.get(i).isNumber()) return null;
            xyz[i] = values.get(i).doubleValue();
            if (!Double.isFinite(xyz[i])) return null;
        }
        return xyz;
    }
}
