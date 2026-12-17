package com.example.occ;

import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.vocabulary.RDF;

import java.util.*;

/** Detached source facts from one literal graph. No applicability or numerical interpretation. */
public final class PmiFactIndex {
    public static final String P = "http://www.example.org/BrepPMIOnt/pmi#";
    public static final String B = BrepLiteral.B;
    public static final Set<String> TOPOLOGY_PREDICATES = Collections.unmodifiableSet(new LinkedHashSet<>(
            List.of("hasShell", "hasFace", "hasTopologicalMember", "hasOuterBound", "hasBound", "hasLoop",
                    "hasOrientedEdge", "refersToEdge", "startVertex", "endVertex", "hasVertex",
                    "hasVertexPoint", "hasTopologicalTarget").stream().map(n -> B + n).sorted().toList()));

    public enum NodeKind { IRI, BLANK_NODE, LITERAL, UNSUPPORTED_RESOURCE, UNSUPPORTED_VALUE }

    /** Lexical identity is preserved; absent datatype/language are represented by empty strings. */
    public record Term(NodeKind kind, String lexical, String datatype, String language) {
        public Term {
            Objects.requireNonNull(kind); Objects.requireNonNull(lexical);
            Objects.requireNonNull(datatype); Objects.requireNonNull(language);
            if (kind != NodeKind.LITERAL && (!datatype.isEmpty() || !language.isEmpty()))
                throw new IllegalArgumentException("Resource term has literal metadata");
        }
        public static Term of(Value value) {
            Objects.requireNonNull(value);
            if (value instanceof IRI iri) return iri(iri.stringValue());
            if (value instanceof BNode blank) return new Term(NodeKind.BLANK_NODE, blank.getID(), "", "");
            if (value instanceof Literal literal) return new Term(NodeKind.LITERAL, literal.getLabel(),
                    literal.getDatatype().stringValue(), literal.getLanguage().orElse(""));
            // Opaque diagnostic identity only: callers must not interpret this as a supported TA term.
            return new Term(value instanceof Resource ? NodeKind.UNSUPPORTED_RESOURCE : NodeKind.UNSUPPORTED_VALUE,
                    value.getClass().getName() + ":" + value, "", "");
        }
        public static Term iri(String iri) { return new Term(NodeKind.IRI, iri, "", ""); }
        public boolean resource() {
            return kind == NodeKind.IRI || kind == NodeKind.BLANK_NODE || kind == NodeKind.UNSUPPORTED_RESOURCE;
        }
    }

    public record Fact(Term subject, String predicate, Term object) {
        public Fact {
            Objects.requireNonNull(subject); Objects.requireNonNull(predicate); Objects.requireNonNull(object);
            if (!subject.resource()) throw new IllegalArgumentException("Literal subject");
        }
    }

    private static final Comparator<Term> TERM_ORDER = Comparator.comparing(Term::kind)
            .thenComparing(Term::lexical).thenComparing(Term::datatype).thenComparing(Term::language);
    private static final Comparator<Fact> FACT_ORDER = Comparator.comparing(Fact::subject, TERM_ORDER)
            .thenComparing(Fact::predicate).thenComparing(Fact::object, TERM_ORDER);
    // Capture provenance only; never a physical deviation identifier.
    private final String snapshotId=UUID.randomUUID().toString();
    private final Term graph;
    private final Map<Term, List<Fact>> facts;
    private final Set<Term> pmiSubjects;
    private final Set<Term> nodes;
    private final Set<Term> declaredSubjects;
    private final Map<Term, Set<String>> types;
    private final Map<Term, List<Term>> dimensionTolerances;

    private PmiFactIndex(Term graph, Map<Term, List<Fact>> facts, Set<Term> pmiSubjects,
                         Set<Term> nodes, Set<Term> declaredSubjects, Map<Term, Set<String>> types,
                         Map<Term, List<Term>> dimensionTolerances) {
        this.graph = graph; this.facts = facts; this.pmiSubjects = pmiSubjects;
        this.nodes = nodes; this.declaredSubjects = declaredSubjects; this.types = types;
        this.dimensionTolerances = dimensionTolerances;
    }

    public static PmiFactIndex capture(Model model, Resource graph) {
        Objects.requireNonNull(model); Objects.requireNonNull(graph);
        List<Fact> source = new ArrayList<>();
        Set<Term> subjects = new TreeSet<>(TERM_ORDER), seeds = new TreeSet<>(TERM_ORDER);
        Set<Term> nodes = new TreeSet<>(TERM_ORDER);
        Set<Term> declaredSubjects = new TreeSet<>(TERM_ORDER);
        for (Statement statement : model.filter(null, null, null, graph)) {
            Fact fact = new Fact(Term.of(statement.getSubject()), statement.getPredicate().stringValue(),
                    Term.of(statement.getObject()));
            source.add(fact); nodes.add(fact.subject());
            declaredSubjects.add(fact.subject());
            if (fact.object().resource()) nodes.add(fact.object());
            if (fact.predicate().startsWith(P)) {
                subjects.add(fact.subject());
                if (fact.object().resource()) seeds.add(fact.object());
            }
            if (fact.predicate().equals(RDF.TYPE.stringValue()) && fact.object().kind() == NodeKind.IRI
                    && fact.object().lexical().startsWith(P)) subjects.add(fact.subject());
        }
        seeds.addAll(subjects);
        source.sort(FACT_ORDER);
        Map<Term, List<Fact>> facts = new LinkedHashMap<>();
        Map<Term, Set<String>> types = new LinkedHashMap<>();
        Map<Term,List<Term>> controls = new HashMap<>();
        for (Fact fact : source) {
            if (fact.predicate().equals(P + "hasTolerancedDimension"))
                controls.computeIfAbsent(fact.object(), ignored -> new ArrayList<>()).add(fact.subject());
            boolean type = fact.predicate().equals(RDF.TYPE.stringValue());
            if (type && fact.object().kind() == NodeKind.IRI)
                types.computeIfAbsent(fact.subject(), ignored -> new TreeSet<>()).add(fact.object().lexical());
            if (seeds.contains(fact.subject()) || fact.predicate().startsWith(P) || type
                    || fact.predicate().equals(B + "serializationID")
                    || fact.predicate().equals(B + "stepEntityType") || fact.predicate().equals(B + "supportLengthUncertaintyMm")
                    || TOPOLOGY_PREDICATES.contains(fact.predicate())
                    || fact.predicate().equals(B + "hasRelatedAspect"))
                facts.computeIfAbsent(fact.subject(), ignored -> new ArrayList<>()).add(fact);
        }
        facts.replaceAll((key, value) -> List.copyOf(value));
        types.replaceAll((key, value) -> Collections.unmodifiableSet(new LinkedHashSet<>(value)));
        controls.replaceAll((key,value) -> List.copyOf(value));
        return new PmiFactIndex(Term.of(graph), Collections.unmodifiableMap(facts), immutableTerms(subjects),
                immutableTerms(nodes), immutableTerms(declaredSubjects), Collections.unmodifiableMap(types), Map.copyOf(controls));
    }

    private static Set<Term> immutableTerms(Set<Term> terms) {
        return Collections.unmodifiableSet(new LinkedHashSet<>(terms));
    }
    public String snapshotId() { return snapshotId; }
    public Term graph() { return graph; }
    public List<Fact> outgoing(Term subject) { return facts.getOrDefault(subject, List.of()); }
    public Map<Term, List<Fact>> facts() { return facts; }
    public Set<Term> pmiSubjects() { return pmiSubjects; }
    /** Every source control with this target, including competing or unsupported controls. */
    public List<Term> tolerancesFor(Term dimension) { return dimensionTolerances.getOrDefault(dimension,List.of()); }
    public Set<String> types(Term subject) { return types.getOrDefault(subject, Set.of()); }
    public Set<Term> nodes() { return nodes; }
    /** Resources with at least one outgoing statement in the captured graph. */
    public Set<Term> declaredSubjects() { return declaredSubjects; }
}
