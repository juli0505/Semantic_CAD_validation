package com.example.pipeline;

import com.example.pmi.ToleranceInterval;
import org.eclipse.rdf4j.model.IRI;
import org.eclipse.rdf4j.model.Literal;
import org.eclipse.rdf4j.model.Model;
import org.eclipse.rdf4j.model.Resource;
import org.eclipse.rdf4j.model.Value;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.model.vocabulary.RDF;

import java.math.BigDecimal;
import java.util.*;
import java.util.function.Function;

/**
 * Numeric STEP dimension metadata, independent of geometry normalization.
 * This profile records explicit quantities and source roles; it does not assert
 * complete PMI coverage, a variation model, or readiness for tolerance analysis.
 */
public final class PmiDimensionNormalizer {
    private static final String NS = StepToRdfConverter.NS_PMI;
    private static final SimpleValueFactory VF = SimpleValueFactory.getInstance();
    private final Model model;
    private final IRI graph;
    private final Map<String, List<String>> dict;
    private final StepUnitContext units;
    private final Function<String, IRI> ids;
    private final Map<IRI, String> statuses = new LinkedHashMap<>();
    private final Set<IRI> explicitNominals = new HashSet<>();

    private PmiDimensionNormalizer(Model model, IRI graph, Map<String, List<String>> dict,
                                   StepUnitContext units, Function<String, IRI> ids) {
        this.model = model;
        this.graph = graph;
        this.dict = dict;
        this.units = units;
        this.ids = ids;
    }

    public static void emit(Model model, IRI graph, Map<String, List<String>> dict,
                            StepUnitContext units, Function<String, IRI> ids) {
        new PmiDimensionNormalizer(model, graph, dict, units, ids).emit();
    }

    private void emit() {
        add(graph, "dimensionNormalizationProfile", text("pmi-dimensions-1"));
        Map<String, List<String>> representations = new LinkedHashMap<>();
        for (var e : dict.entrySet()) {
            List<String> f = e.getValue();
            if (type(f).equals("PLUS_MINUS_TOLERANCE")) plusMinus(e.getKey(), f);
            if (type(f).equals("DIMENSIONAL_CHARACTERISTIC_REPRESENTATION")) {
                String dimension = at(f, 1);
                if (reference(dimension))
                    representations.computeIfAbsent(dimension, k -> new ArrayList<>()).add(e.getKey());
                else issue(ids.apply(e.getKey()), "incomplete", "missing dimension reference");
            }
        }
        for (var e : representations.entrySet()) {
            boolean ambiguous = e.getValue().size() > 1;
            if (ambiguous) issue(ids.apply(e.getKey()), "conflicting",
                    "multiple dimensional characteristic representations: " + String.join(",", e.getValue()));
            for (String relation : e.getValue()) representation(e.getKey(), relation, ambiguous);
        }
        emitToleranceLiterals();
        for (var e : statuses.entrySet()) add(e.getKey(), "normalizationStatus", text(e.getValue()));
    }

    /** Join each source tolerance to its own nominal after all representations have been read. */
    private void emitToleranceLiterals() {
        var links = List.copyOf(model.filter(null, iri("hasTolerancedDimension"), null, graph));
        for (var link : links) {
            if (!(link.getSubject() instanceof IRI tolerance) || !(link.getObject() instanceof IRI dimension)
                    || !"numbers-normalized".equals(statuses.get(tolerance))
                    || !"numbers-normalized".equals(statuses.get(dimension))
                    || (!explicitNominals.contains(dimension)
                        && model.contains(dimension, iri("hasRepresentationQualifier"), null, graph))) continue;
            BigDecimal nominal = normalizedQuantity(dimension, "hasNominalValue");
            if (nominal == null) continue;

            BigDecimal lower, upper;
            if (model.contains(tolerance, RDF.TYPE, iri("LimitsTolerance"), graph)) {
                lower = normalizedQuantity(tolerance, "hasLowerLimit");
                upper = normalizedQuantity(tolerance, "hasUpperLimit");
            } else {
                BigDecimal lo = normalizedQuantity(tolerance, "hasLowerDeviation");
                BigDecimal hi = normalizedQuantity(tolerance, "hasUpperDeviation");
                if (lo == null || hi == null) continue;
                lower = nominal.add(lo);
                upper = nominal.add(hi);
            }
            // STEP permits limits on one side of nominal. Definition 3 cannot encode these.
            if (lower == null || upper == null || lower.compareTo(nominal) > 0 || upper.compareTo(nominal) < 0
                    || !Double.isFinite(lower.doubleValue()) || !Double.isFinite(upper.doubleValue())) continue;
            var interval = new ToleranceInterval(upper.doubleValue(), lower.doubleValue(), nominal.doubleValue());
            add(tolerance, "hasToleranceValue", VF.createLiteral(interval.lexical(), iri("tolerance")));
        }
    }

    private BigDecimal normalizedQuantity(IRI owner, String property) {
        var nodes = model.filter(owner, iri(property), null, graph).objects();
        if (nodes.size() != 1 || !(nodes.iterator().next() instanceof Resource measure)) return null;
        var numbers = model.filter(measure, iri("numericValue"), null, graph).objects();
        if (numbers.size() != 1 || !(numbers.iterator().next() instanceof Literal number)) return null;
        return number.decimalValue();
    }

    private void plusMinus(String id, List<String> f) {
        IRI owner = ids.apply(id);
        typed(owner, "SizeTolerance");
        source(owner, "PLUS_MINUS_TOLERANCE", id);
        status(owner, "numbers-normalized");
        String dimension = at(f, 2);
        if (!reference(dimension)) {
            issue(owner, "incomplete", "missing toleranced dimension reference");
            return;
        }
        add(owner, "hasTolerancedDimension", ids.apply(dimension));
        StepUnitContext.MeasureKind expected = expectedKind(dimension, owner);
        List<String> value = dict.get(at(f, 1));
        if (type(value).equals("LIMITS_AND_FITS")) {
            typed(owner, "LimitsAndFitsTolerance");
            add(owner, "hasSourceToleranceValue", ids.apply(at(f, 1)));
            issue(owner, "unsupported", "LIMITS_AND_FITS requires a declared fit interpretation");
            return;
        }
        if (!type(value).equals("TOLERANCE_VALUE") || value.size() != 3) {
            issue(owner, "incomplete", "missing or malformed TOLERANCE_VALUE(lower,upper)");
            return;
        }
        add(owner, "hasSourceToleranceValue", ids.apply(at(f, 1)));
        var lower = measure(at(value, 1), owner, expected);
        var upper = measure(at(value, 2), owner, expected);
        if (!compatible(owner, lower, upper)) return;
        if (lower.normalizedValue() > upper.normalizedValue()) {
            issue(owner, "conflicting", "lower deviation exceeds upper deviation");
            return;
        }
        quantity(owner, "hasLowerDeviation", lower, lower.normalizedValue());
        quantity(owner, "hasUpperDeviation", upper, upper.normalizedValue());
    }

    private void representation(String dimension, String relation, boolean ambiguous) {
        IRI owner = ids.apply(dimension);
        status(owner, "numbers-normalized");
        List<String> dcr = dict.get(relation);
        String rep = at(dcr, 2);
        List<String> f = dict.get(rep);
        add(owner, "hasSourceDimensionRepresentation", ids.apply(relation));
        if (!type(f).equals("SHAPE_DIMENSION_REPRESENTATION") || f.size() < 3) {
            issue(owner, "incomplete", "missing or malformed SHAPE_DIMENSION_REPRESENTATION for #" + relation);
            return;
        }
        StepUnitContext.MeasureKind expected = expectedKind(dimension, owner);
        LinkedHashSet<String> measures = new LinkedHashSet<>();
        Set<String> visited = new HashSet<>();
        // The final flattened field is context_of_items, never a measure item.
        for (int i = 2; i < f.size() - 1; i++) visit(at(f, i), owner, measures, visited);
        List<StepUnitContext.ExplicitMeasure> nominal = new ArrayList<>();
        List<StepUnitContext.ExplicitMeasure> lower = new ArrayList<>();
        List<StepUnitContext.ExplicitMeasure> upper = new ArrayList<>();
        List<StepUnitContext.ExplicitMeasure> other = new ArrayList<>();
        for (String measure : measures) {
            var m = units.explicitMeasure(measure).orElseThrow();
            add(owner, "hasSourceMeasure", ids.apply(measure));
            switch (role(m.name())) {
                case "nominal" -> nominal.add(m);
                case "lower" -> lower.add(m);
                case "upper" -> upper.add(m);
                default -> other.add(m);
            }
        }
        StepUnitContext.ExplicitMeasure n = null;
        if (nominal.size() == 1) n = nominal.get(0);
        else if (nominal.size() > 1) issue(owner, "conflicting", "multiple measures declare the nominal role");
        // Only a sole unnamed representation measure is the implicit nominal.
        // A named but unknown role must never be reinterpreted as a nominal.
        else if (other.size() == 1 && other.get(0).name().isBlank() && measures.size() == 1)
            n = other.get(0);
        else if (other.size() > 1) issue(owner, "conflicting", "ambiguous nominal: multiple unnamed or unrecognized measure roles");
        else issue(owner, "incomplete", "no unambiguous nominal measure");
        for (var unselected : other) {
            if (unselected != n) issue(owner, "unsupported",
                    "uninterpreted measure role #" + unselected.sourceId() + " '" + unselected.name() + "'");
        }
        if (n != null) n = measure(n.sourceId(), owner, expected);
        if (n != null && !ambiguous) {
            quantity(owner, "hasNominalValue", n, n.normalizedValue());
            if (nominal.size() == 1) explicitNominals.add(owner);
        }

        if (lower.isEmpty() && upper.isEmpty()) return;
        IRI limits = VF.createIRI(owner.stringValue() + "_limits_" + relation);
        typed(limits, "LimitsTolerance");
        source(limits, "SHAPE_DIMENSION_REPRESENTATION", rep);
        add(limits, "hasSourceDimensionRepresentation", ids.apply(relation));
        add(limits, "hasTolerancedDimension", owner);
        status(limits, "numbers-normalized");
        if (lower.size() != 1 || upper.size() != 1) {
            String state = lower.size() > 1 || upper.size() > 1 ? "conflicting" : "incomplete";
            issue(limits, state, "absolute limits require exactly one lower and one upper measure");
            issue(owner, state, "missing or ambiguous absolute limit roles");
            return;
        }
        var lo = measure(lower.get(0).sourceId(), limits, expected);
        var hi = measure(upper.get(0).sourceId(), limits, expected);
        if (!compatible(limits, lo, hi)) {
            issue(owner, statuses.getOrDefault(limits, "incomplete"), "absolute limit normalization failed");
            return;
        }
        if (lo.normalizedValue() > hi.normalizedValue()) {
            issue(limits, "conflicting", "lower absolute limit exceeds upper absolute limit");
            issue(owner, "conflicting", "reversed absolute limits");
            return;
        }
        quantity(limits, "hasLowerLimit", lo, lo.normalizedValue());
        quantity(limits, "hasUpperLimit", hi, hi.normalizedValue());
        if (ambiguous) {
            issue(limits, "conflicting", "multiple representations prevent unambiguous nominal association");
        } else if (n == null) {
            issue(limits, "incomplete", "nominal unavailable; signed deviations were not derived");
        } else if (n.kind() != lo.kind()) {
            issue(limits, "conflicting", "nominal and absolute limits have incompatible quantity kinds");
            issue(owner, "conflicting", "nominal and absolute limits have incompatible quantity kinds");
        } else {
            BigDecimal nominalValue = BigDecimal.valueOf(n.normalizedValue());
            BigDecimal lowDeviation = BigDecimal.valueOf(lo.normalizedValue()).subtract(nominalValue);
            BigDecimal highDeviation = BigDecimal.valueOf(hi.normalizedValue()).subtract(nominalValue);
            if (!Double.isFinite(lowDeviation.doubleValue()) || !Double.isFinite(highDeviation.doubleValue())) {
                issue(limits, "unsupported", "derived deviation exceeds supported numeric range");
                return;
            }
            IRI lowNode = quantity(limits, "hasLowerDeviation", lo, lowDeviation);
            IRI highNode = quantity(limits, "hasUpperDeviation", hi, highDeviation);
            for (IRI node : List.of(lowNode, highNode)) {
                add(node, "hasSourceNominalMeasure", ids.apply(n.sourceId()));
                add(node, "normalizationDerivation", text("absolute limit minus nominal"));
            }
        }
    }

    /** Follow only representation item/qualifier fields, never arbitrary numeric tokens or unit graphs. */
    private void visit(String id, IRI dimension, Set<String> measures, Set<String> visited) {
        if (!reference(id) || !visited.add(id)) return;
        List<String> f = dict.get(id);
        if (f == null) {
            issue(dimension, "incomplete", "missing representation item #" + id);
            return;
        }
        if (units.explicitMeasure(id).isPresent()) measures.add(id);
        boolean recognized = units.explicitMeasure(id).isPresent();
        int compound = f.indexOf("COMPOUND_REPRESENTATION_ITEM");
        if (compound >= 0) {
            recognized = true;
            var part = units.sourcePmiParts(id).stream()
                    .filter(p -> p.name().equals("COMPOUND_REPRESENTATION_ITEM")).findFirst();
            if (part.isPresent()) {
                var args = part.get().args();
                int first = !args.isEmpty() && args.get(0) instanceof StepUnitContext.Str ? 1 : 0;
                for (int i = first; i < args.size(); i++)
                    visitCompoundValue(args.get(i), dimension, measures, visited);
            } else {
                // Uniform adapters lack the typed STEP source. Preserve the simple
                // legacy aggregate but never skip an unknown component silently.
                int begin = compound + 1;
                if (at(f, begin).startsWith("'")) begin++;
                for (int i = begin; i < f.size(); i++) {
                    String token = at(f, i);
                    if (component(token)) {
                        issue(dimension, "unsupported", "compound representation requires typed source: " + token);
                        break;
                    }
                    if (reference(token)) visit(token, dimension, measures, visited);
                }
            }
        }
        int descriptive = f.indexOf("DESCRIPTIVE_REPRESENTATION_ITEM");
        if (descriptive >= 0) {
            recognized = true;
            // Complex encodings split inherited representation_item.name from description.
            boolean splitName = f.contains("REPRESENTATION_ITEM");
            String name = splitName ? representationName(f) : unquote(at(f, descriptive + 1));
            String value = unquote(at(f, descriptive + (splitName ? 1 : 2)));
            qualifier(dimension, id, "DESCRIPTIVE_REPRESENTATION_ITEM", name + ": " + value);
        }
        int qualified = f.indexOf("QUALIFIED_REPRESENTATION_ITEM");
        if (qualified >= 0) {
            recognized = true;
            for (int i = qualified + 1; i < f.size() && !component(at(f, i)); i++) {
                String ref = at(f, i);
                if (!reference(ref)) continue;
                List<String> q = dict.get(ref);
                if (type(q).equals("TYPE_QUALIFIER"))
                    qualifier(dimension, ref, "TYPE_QUALIFIER", unquote(at(q, 1)));
                else if (type(q).equals("VALUE_FORMAT_TYPE_QUALIFIER")) {
                    // AP242 qualified_measure 4.4.14: presentation of the number.
                    // Preserve it separately from qualifiers that change its meaning.
                    IRI format=ids.apply(ref);
                    add(dimension,"hasSourceValueFormat",format);
                    add(format,"sourceKind",text(type(q)));
                    add(format,"sourceValueFormat",text(unquote(at(q,1))));
                }
                else {
                    qualifier(dimension, ref, type(q).isEmpty() ? "UNKNOWN_QUALIFIER" : type(q),
                            "unsupported qualifier #" + ref);
                }
            }
        }
        if (!recognized) issue(dimension, "unsupported", "unsupported representation item #" + id + " " + type(f));
    }

    /** Decode only the compound_item_definition select, not arbitrary typed wrappers. */
    private void visitCompoundValue(StepUnitContext.Value value, IRI dimension,
                                    Set<String> measures, Set<String> visited) {
        if (value instanceof StepUnitContext.Ref ref) visit(ref.id(), dimension, measures, visited);
        else if (value instanceof StepUnitContext.Lst list)
            list.items().forEach(v -> visitCompoundValue(v, dimension, measures, visited));
        else if (value instanceof StepUnitContext.Typed typed &&
                Set.of("SET_REPRESENTATION_ITEM", "LIST_REPRESENTATION_ITEM").contains(typed.name()))
            typed.args().forEach(v -> visitCompoundValue(v, dimension, measures, visited));
        else issue(dimension, "unsupported", "unsupported compound representation value " + value);
    }

    private void qualifier(IRI owner, String id, String kind, String label) {
        add(owner, "hasRepresentationQualifier", text(label));
        add(owner, "hasSourceQualifier", ids.apply(id));
        IRI qualifier = ids.apply(id);
        add(qualifier, "sourceKind", text(kind));
        // Numeric normalization never establishes semantics for this qualifier.
        add(owner, "normalizationIssue", text("qualifier interpretation unsupported: " + kind + " " + label));
    }

    private StepUnitContext.MeasureKind expectedKind(String dimension, IRI owner) {
        List<String> f = dict.get(dimension);
        String kind = type(f);
        if (kind.startsWith("ANGULAR_") || (f != null && (f.contains("ANGULAR_SIZE") || f.contains("ANGULAR_LOCATION"))))
            return StepUnitContext.MeasureKind.PLANE_ANGLE;
        if (f != null && f.stream().anyMatch(Set.of("DIMENSIONAL_SIZE", "DIMENSIONAL_LOCATION",
                "DIRECTED_DIMENSIONAL_LOCATION", "LINEAR_SIZE")::contains))
            return StepUnitContext.MeasureKind.LENGTH;
        issue(owner, "unsupported", "unknown source dimension kind " + kind);
        return null;
    }

    private StepUnitContext.ExplicitMeasure measure(String id, IRI owner, StepUnitContext.MeasureKind expected) {
        var result = units.explicitMeasure(id);
        if (result.isEmpty()) {
            issue(owner, "incomplete", "no explicit measure at #" + id);
            return null;
        }
        var m = result.get();
        add(owner, "hasSourceMeasure", ids.apply(id));
        if (!m.resolved()) {
            issue(owner, m.factor().status() == StepUnitContext.Status.CONFLICT ? "conflicting" : "incomplete",
                    "unresolved measure #" + id + ": " + m.factor().detail());
            return null;
        }
        if (expected == null) {
            issue(owner, "unsupported", "measure role cannot be checked without a known dimension kind");
            return null;
        }
        if (m.kind() != expected) {
            issue(owner, "conflicting", "measure #" + id + " " + m.kind() + " disagrees with dimension " + expected);
            return null;
        }
        return m;
    }

    private boolean compatible(IRI owner, StepUnitContext.ExplicitMeasure lower, StepUnitContext.ExplicitMeasure upper) {
        if (lower == null || upper == null) return false;
        if (lower.kind() != upper.kind()) {
            issue(owner, "conflicting", "lower and upper quantities are incompatible");
            return false;
        }
        return true;
    }

    private IRI quantity(IRI owner, String property, StepUnitContext.ExplicitMeasure m, double value) {
        return quantity(owner, property, m, BigDecimal.valueOf(value));
    }

    private IRI quantity(IRI owner, String property, StepUnitContext.ExplicitMeasure m, BigDecimal value) {
        IRI node = VF.createIRI(owner.stringValue() + "_" + property + "Value");
        add(owner, property, node);
        boolean length = m.kind() == StepUnitContext.MeasureKind.LENGTH;
        typed(node, length ? "LengthMeasureValue" : "AngleMeasureValue");
        add(node, "numericValue", VF.createLiteral(value));
        IRI unit = iri(length ? "Millimetre" : "Radian");
        add(node, "hasUnit", unit);
        typed(unit, "Unit");
        add(unit, "unitScaleToSI", VF.createLiteral(new java.math.BigDecimal(length ? "0.001" : "1.0")));
        add(node, "hasSourceMeasure", ids.apply(m.sourceId()));
        add(node, "sourceNumericValue", VF.createLiteral(m.sourceValue()));
        add(node, "sourceUnit", ids.apply(m.unitId()));
        add(node, "sourceUnitNormalizationFactor", VF.createLiteral(m.factor().value()));
        add(node, "sourceUnitNormalizationDetail", text(m.factor().detail()));
        return node;
    }

    private void source(IRI owner, String kind, String id) {
        add(owner, "sourceKind", text(kind));
        IRI record = ids.apply(id);
        if (!owner.equals(record)) add(owner, "hasSourceRecord", record);
    }

    private void issue(IRI owner, String state, String message) {
        status(owner, state);
        add(owner, "normalizationIssue", text(message));
    }

    private void status(IRI owner, String state) {
        statuses.merge(owner, state, (old, next) -> severity(old) >= severity(next) ? old : next);
    }

    private static int severity(String state) {
        return switch (state) {
            case "conflicting" -> 3;
            case "unsupported" -> 2;
            case "incomplete" -> 1;
            default -> 0;
        };
    }

    private static String role(String name) {
        return switch (name.strip().toLowerCase(Locale.ROOT).replaceAll("\\s+", " ")) {
            case "nominal", "nominal value", "dimension value" -> "nominal";
            case "lower limit" -> "lower";
            case "upper limit" -> "upper";
            default -> "other";
        };
    }

    private static String representationName(List<String> f) {
        int i = f.indexOf("REPRESENTATION_ITEM");
        return i >= 0 ? unquote(at(f, i + 1)) : "";
    }

    private static boolean component(String token) { return token.matches("[A-Z][A-Z0-9_]*"); }
    private static boolean reference(String token) { return token != null && token.matches("[0-9]+"); }
    private static String unquote(String token) {
        return token.length() >= 2 && token.startsWith("'") && token.endsWith("'")
                ? token.substring(1, token.length() - 1).replace("''", "'") : token;
    }
    private static String type(List<String> f) { return at(f, 0); }
    private static String at(List<String> f, int i) { return f == null || i >= f.size() ? "" : f.get(i); }
    private static IRI iri(String local) { return VF.createIRI(NS, local); }
    private static Value text(String value) { return VF.createLiteral(value); }
    private void typed(IRI owner, String local) { model.add(owner, RDF.TYPE, iri(local), graph); }
    private void add(IRI owner, String local, Value value) { model.add(owner, iri(local), value, graph); }
}
