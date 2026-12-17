package com.example.pipeline;

// RDF4J
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.LinkedHashModel;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.rio.RDFFormat;
import org.eclipse.rdf4j.rio.Rio;

// OWL API
import org.semanticweb.owlapi.apibinding.OWLManager;
import org.semanticweb.owlapi.io.StreamDocumentSource;
import org.semanticweb.owlapi.model.IRI;
import org.semanticweb.owlapi.model.MissingImportHandlingStrategy;
import org.semanticweb.owlapi.model.OWLAxiom;
import org.semanticweb.owlapi.model.OWLClass;
import org.semanticweb.owlapi.model.OWLDataFactory;
import org.semanticweb.owlapi.model.OWLNamedIndividual;
import org.semanticweb.owlapi.model.OWLOntology;
import org.semanticweb.owlapi.model.OWLOntologyLoaderConfiguration;
import org.semanticweb.owlapi.model.OWLOntologyManager;
import org.semanticweb.owlapi.reasoner.InferenceType;
import org.semanticweb.owlapi.reasoner.OWLReasoner;
import org.semanticweb.owlapi.util.SimpleIRIMapper;

// ELK OWL EL reasoner
import org.semanticweb.elk.owlapi.ElkReasonerFactory;

import java.io.*;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.concurrent.TimeUnit;
import java.util.logging.Logger;
import java.util.stream.Collectors;

/**
 * Reasoning engine for the production pipeline.
 *
 * <p>Two phases:
 * <ol>
 *   <li><b>Phase 1 — ELK classification</b>: loads {@code BrepPMIOnt_axioms.ttl} as TBox,
 *       infers face/edge subtype {@code rdf:type} assertions via the
 *       {@code equivalentClass} axioms declared in the ontology.
 *   <li><b>Phase 2 — property-chain materialisation</b>: reads the
 *       {@code owl:propertyChainAxiom} definitions from the same ontology and
 *       traverses the ABox graph directly:
 *       <ul>
 *         <li><b>Right-linear chains</b> ({@code P ∘ Q ⊑ Q}): BFS fixpoint over the ABox —
 *             seed from sub-property assertions, expand via left-member edges until fixpoint.
 *         <li><b>Path chains</b> ({@code P1 ∘ P2 ∘ … ∘ Pn ⊑ R}, R ≠ Pn): single-pass
 *             path traversal through the ABox from every subject of P1.
 *       </ul>
 *       Both approaches are O(|ABox|) and avoid ELK backward queries, which are
 *       O(|fillers| × per-query-latency) and become impractical at large scales.
 * </ol>
 */
public class BrepPMIOntReasoner {

    private static final Logger LOG = Logger.getLogger(BrepPMIOntReasoner.class.getName());

    public static final String NS_BREP  = "http://www.example.org/BrepPMIOnt/brep#";

    private static final String OBP_AXIOMS_IRI = "http://www.example.org/BrepPMIOnt/axioms";
    private static final String OBP_BREP_IRI   = "http://www.example.org/BrepPMIOnt/brep";

    private static final org.eclipse.rdf4j.model.IRI OWL_PROPERTY_CHAIN_AXIOM =
        SimpleValueFactory.getInstance()
            .createIRI("http://www.w3.org/2002/07/owl#propertyChainAxiom");
    private static final org.eclipse.rdf4j.model.IRI RDFS_SUB_PROPERTY_OF =
        SimpleValueFactory.getInstance()
            .createIRI("http://www.w3.org/2000/01/rdf-schema#subPropertyOf");

    public record ReasoningResult(
            int  axiomCount,
            int  inferredTotal,
            long reasoningTimeMs,
            Map<String, Integer> triplesPerRule,
            Model inferredModel
    ) {
        public int inferredClassifications() {
            return triplesPerRule.getOrDefault("elk-classifications", 0);
        }
        public int inferredChainAssertions() {
            return triplesPerRule.getOrDefault("elk-chain-assertions", 0);
        }
        public int inferredFeatures() { return 0; }
    }

    /**
     * A property chain definition.
     *
     * <p>Right-linear chains ({@code P ∘ Q ⊑ Q}): {@code leftMembers} holds the P properties,
     * {@code baseProperties} holds sub-properties of Q (seed assertions), {@code pathChains} empty.
     *
     * <p>Path chains ({@code P1 ∘ P2 ∘ … ∘ Pn ⊑ R}, R ≠ Pn): {@code leftMembers} and
     * {@code baseProperties} are empty; each path is stored in {@code pathChains}.
     */
    record ChainPropertyDefinition(
        org.eclipse.rdf4j.model.IRI resultProperty,
        Set<org.eclipse.rdf4j.model.IRI> leftMembers,       // P in (P ∘ Q ⊑ Q) chains
        Set<org.eclipse.rdf4j.model.IRI> baseProperties,    // B rdfs:subPropertyOf Q (seed)
        List<List<org.eclipse.rdf4j.model.IRI>> pathChains  // non-right-linear paths
    ) {
        boolean isRightLinear() { return !leftMembers.isEmpty(); }
    }

    // -------------------------------------------------------------------------
    // Internal session (ELK reasoner kept alive across both phases)
    // -------------------------------------------------------------------------

    private record ElkSession(
        Map<String, List<org.eclipse.rdf4j.model.IRI>> perClass,
        List<ChainPropertyDefinition> chainProperties,
        OWLReasoner reasoner,
        OWLDataFactory df,
        Model abox
    ) {}

    // -------------------------------------------------------------------------
    // Public entry point
    // -------------------------------------------------------------------------

    /**
     * Runs Phase 1 (ELK classification) then Phase 2 (property-chain materialisation).
     *
     * @param dataModel ABox model (may contain named graphs; flat copy used for OWL API)
     */
    public static ReasoningResult infer(Model dataModel) throws Exception {
        long startedNanos = System.nanoTime();
        ValueFactory vf = SimpleValueFactory.getInstance();

        // Phase 1: ELK classifies face/edge subtypes
        ElkSession session = buildElkSession(dataModel, vf);
        int classCount = session.perClass().values().stream().mapToInt(List::size).sum();

        // Build inferred model from Phase 1 results
        Model inferredModel = new LinkedHashModel();
        session.perClass().forEach((localName, inds) -> {
            org.eclipse.rdf4j.model.IRI classIri = vf.createIRI(NS_BREP + localName);
            for (org.eclipse.rdf4j.model.IRI ind : inds) inferredModel.add(ind, RDF.TYPE, classIri);
        });

        // Phase 2: property-chain materialisation via direct ABox graph traversal
        int chainCount = extractElkChainAssertions(session, inferredModel);
        session.reasoner().dispose();

        Map<String, Integer> triplesPerRule = new LinkedHashMap<>();
        triplesPerRule.put("elk-classifications",  classCount);
        triplesPerRule.put("elk-chain-assertions", chainCount);
        session.perClass().forEach((cls, inds) -> triplesPerRule.put("elk-" + cls, inds.size()));

        int total = classCount + chainCount;
        LOG.info("BrepPMIOntReasoner: elk=" + classCount + " classifications, "
                 + chainCount + " chain assertions");

        long elapsed = TimeUnit.NANOSECONDS.toMillis(System.nanoTime() - startedNanos);
        return new ReasoningResult(0, total, elapsed, triplesPerRule, inferredModel);
    }

    // -------------------------------------------------------------------------
    // Phase 1 — ELK OWL EL classification (reasoner kept alive for Phase 2)
    // -------------------------------------------------------------------------

    static ElkSession buildElkSession(Model abox, ValueFactory vf) throws Exception {
        StringWriter sw = new StringWriter();
        Rio.write(abox, sw, RDFFormat.TURTLE);
        byte[] aboxBytes = sw.toString().getBytes(StandardCharsets.UTF_8);

        URL axiomsUrl = BrepPMIOntReasoner.class.getResource("/ontologies/BrepPMIOnt_axioms.ttl");
        URL brepUrl   = BrepPMIOntReasoner.class.getResource("/ontologies/BrepPMIOnt_brep.ttl");
        if (axiomsUrl == null || brepUrl == null) {
            throw new IllegalStateException(
                "BrepPMIOnt ontology resources not found on classpath " +
                "(expected under ontologies/BrepPMIOnt_*.ttl). Check Infrastructure/pom.xml resource config.");
        }

        Model axiomsModel = loadRdfModel(axiomsUrl);
        Model ontologyModel = new LinkedHashModel(axiomsModel);
        ontologyModel.addAll(loadRdfModel(brepUrl));
        List<String> classificationClasses = extractClassificationClasses(axiomsModel);
        List<ChainPropertyDefinition> chainProperties = extractChainProperties(ontologyModel);
        if (classificationClasses.isEmpty()) {
            throw new IllegalStateException("No owl:equivalentClass classification targets found in BrepPMIOnt_axioms.ttl");
        }
        if (chainProperties.isEmpty()) {
            throw new IllegalStateException("No owl:propertyChainAxiom definitions found in BrepPMIOnt_axioms.ttl");
        }

        OWLOntologyManager man = OWLManager.createOWLOntologyManager();
        man.getIRIMappers().add(new SimpleIRIMapper(
            IRI.create(OBP_AXIOMS_IRI), IRI.create(axiomsUrl.toURI())));
        man.getIRIMappers().add(new SimpleIRIMapper(
            IRI.create(OBP_BREP_IRI),   IRI.create(brepUrl.toURI())));

        OWLOntologyLoaderConfiguration silentCfg = new OWLOntologyLoaderConfiguration()
            .setMissingImportHandlingStrategy(MissingImportHandlingStrategy.SILENT);

        man.loadOntologyFromOntologyDocument(
            new StreamDocumentSource(new ByteArrayInputStream(readBytes(axiomsUrl))), silentCfg);

        String propDecls =
            "@prefix owl:   <http://www.w3.org/2002/07/owl#> .\n" +
            "@prefix brep:  <" + NS_BREP  + "> .\n" +
            "brep:hasSurface            a owl:ObjectProperty .\n" +
            "brep:hasEdgeCurve          a owl:ObjectProperty .\n" +
            "brep:startVertex           a owl:ObjectProperty .\n" +
            "brep:endVertex             a owl:ObjectProperty .\n" +
            "brep:hasVertexPoint        a owl:ObjectProperty .\n" +
            "brep:hasPlacement          a owl:ObjectProperty .\n" +
            "brep:hasRadius             a owl:ObjectProperty .\n" +
            "brep:hasSemiAngle          a owl:ObjectProperty .\n" +
            "brep:hasMajorRadius        a owl:ObjectProperty .\n" +
            "brep:hasMinorRadius        a owl:ObjectProperty .\n" +
            "brep:hasSemiAxis1          a owl:ObjectProperty .\n" +
            "brep:hasSemiAxis2          a owl:ObjectProperty .\n" +
            "brep:hasTrimParam1         a owl:ObjectProperty .\n" +
            "brep:hasTrimParam2         a owl:ObjectProperty .\n" +
            "brep:hasX                  a owl:ObjectProperty .\n" +
            "brep:hasY                  a owl:ObjectProperty .\n" +
            "brep:hasZ                  a owl:ObjectProperty .\n" +
            "brep:inShell               a owl:ObjectProperty .\n" +
            "brep:inSolid               a owl:ObjectProperty .\n" +
            "brep:inSerialization       a owl:ObjectProperty .\n" +
            "brep:hasSerialization         a owl:ObjectProperty .\n" +
            "brep:inFace                   a owl:ObjectProperty .\n" +
            "brep:inBound                  a owl:ObjectProperty .\n" +
            "brep:inLoop                   a owl:ObjectProperty .\n" +
            "brep:inOrientedEdge           a owl:ObjectProperty .\n" +
            "brep:inEdge                   a owl:ObjectProperty .\n";
        byte[] aboxWithDecls = (propDecls + new String(aboxBytes, StandardCharsets.UTF_8))
                .getBytes(StandardCharsets.UTF_8);
        man.loadOntologyFromOntologyDocument(
            new StreamDocumentSource(new ByteArrayInputStream(aboxWithDecls)), silentCfg);

        Set<OWLAxiom> allAxioms = man.ontologies()
            .flatMap(OWLOntology::axioms)
            .collect(Collectors.toSet());
        OWLOntology merged = man.createOntology(
            allAxioms, IRI.create("http://www.example.org/eval-merged/"));

        OWLDataFactory df = man.getOWLDataFactory();
        OWLReasoner reasoner = new ElkReasonerFactory().createReasoner(merged);
        reasoner.precomputeInferences(
            InferenceType.CLASS_ASSERTIONS,
            InferenceType.OBJECT_PROPERTY_ASSERTIONS);

        Map<String, List<org.eclipse.rdf4j.model.IRI>> result = new LinkedHashMap<>();
        for (String clsIri : classificationClasses) {
            OWLClass cls = df.getOWLClass(IRI.create(clsIri));
            String localName = clsIri.substring(clsIri.lastIndexOf('#') + 1);
            List<org.eclipse.rdf4j.model.IRI> individuals = reasoner.getInstances(cls, false)
                .getFlattened().stream()
                .filter(OWLNamedIndividual::isNamed)
                .map(ind -> vf.createIRI(ind.getIRI().toString()))
                .collect(Collectors.toList());
            if (!individuals.isEmpty()) {
                result.put(localName, individuals);
            }
        }
        return new ElkSession(result, chainProperties, reasoner, df, abox);
    }

    // -------------------------------------------------------------------------
    // Phase 2 — property chain materialisation via direct ABox graph traversal.
    //
    // ELK backward queries (getInstances(ObjectHasValue(Q, filler))) are O(|fillers|)
    // at ~9 ms each — impractical for hundreds of range-class fillers per chain.
    //
    // Instead we traverse the ABox graph directly, which is O(|ABox|) per chain:
    //
    //   Right-linear chains (P ∘ Q ⊑ Q):
    //     BFS fixpoint seeded from base-property and direct Q assertions in the ABox.
    //     For each known (y, Q, z), find all x with (x, P, y) via ABox filter().
    //     Repeat until no new assertions are discovered.
    //
    //   Path chains (P1 ∘ P2 ∘ … ∘ Pn ⊑ R, R ≠ Pn):
    //     Single-pass traversal: follow P1 from every ABox subject, then P2, …, Pn,
    //     and emit (originalSubject, R, finalObject).
    //
    // Both approaches use LinkedHashModel.filter() which indexes by pred+obj → O(1).
    // -------------------------------------------------------------------------

    static int extractElkChainAssertions(ElkSession session, Model inferredModel) {
        Model abox = session.abox();
        ValueFactory vf = SimpleValueFactory.getInstance();
        int total = 0;
        for (ChainPropertyDefinition chain : session.chainProperties()) {
            if (chain.isRightLinear()) {
                total += materializeRightLinearChain(chain, abox, inferredModel, vf);
            } else {
                for (List<org.eclipse.rdf4j.model.IRI> path : chain.pathChains()) {
                    total += traverseChainPath(path, chain.resultProperty(), abox, inferredModel, vf);
                }
            }
        }
        return total;
    }

    /**
     * Materialises a right-linear chain {@code P ∘ Q ⊑ Q} via BFS fixpoint over the ABox.
     *
     * <p>Seed: all {@code (y, Q, z)} known from ABox (direct Q assertions) and
     * base-property assertions ({@code B rdfs:subPropertyOf Q}).
     * Fixpoint: for each frontier pair {@code (y, z)}, find {@code x} such that
     * {@code x P y} for any left-member P, and emit {@code (x, Q, z)}.
     */
    private static int materializeRightLinearChain(
            ChainPropertyDefinition chain,
            Model abox,
            Model inferredModel,
            ValueFactory vf) {

        org.eclipse.rdf4j.model.IRI Q = chain.resultProperty();
        Set<String> emitted = new HashSet<>();
        record Pair(String y, String z) {}
        Set<Pair> frontier = new LinkedHashSet<>();

        // Seed from direct Q assertions in ABox
        for (Statement st : abox.filter(null, Q, null)) {
            if (st.getSubject() instanceof org.eclipse.rdf4j.model.IRI y
                    && st.getObject() instanceof org.eclipse.rdf4j.model.IRI z) {
                frontier.add(new Pair(y.stringValue(), z.stringValue()));
                // Already in ABox — not re-emitted
            }
        }

        // Seed from base sub-property assertions (B rdfs:subPropertyOf Q)
        for (org.eclipse.rdf4j.model.IRI B : chain.baseProperties()) {
            for (Statement st : abox.filter(null, B, null)) {
                if (st.getSubject() instanceof org.eclipse.rdf4j.model.IRI y
                        && st.getObject() instanceof org.eclipse.rdf4j.model.IRI z) {
                    Pair p = new Pair(y.stringValue(), z.stringValue());
                    String key = p.y() + "\0" + p.z();
                    if (emitted.add(key)) {
                        inferredModel.add(y, Q, z);
                        frontier.add(p);
                    }
                }
            }
        }

        // BFS fixpoint: expand via left-members P (P ∘ Q ⊑ Q)
        while (!frontier.isEmpty()) {
            Set<Pair> nextFrontier = new LinkedHashSet<>();
            for (Pair yz : frontier) {
                org.eclipse.rdf4j.model.IRI yIri = vf.createIRI(yz.y());
                org.eclipse.rdf4j.model.IRI zIri = vf.createIRI(yz.z());
                for (org.eclipse.rdf4j.model.IRI P : chain.leftMembers()) {
                    for (Statement st : abox.filter(null, P, yIri)) {
                        if (st.getSubject() instanceof org.eclipse.rdf4j.model.IRI x) {
                            String key = x.stringValue() + "\0" + zIri.stringValue();
                            if (emitted.add(key)) {
                                inferredModel.add(x, Q, zIri);
                                nextFrontier.add(new Pair(x.stringValue(), yz.z()));
                            }
                        }
                    }
                }
            }
            frontier = nextFrontier;
        }
        return emitted.size();
    }

    /**
     * Follows the property path {@code [P1, P2, ..., Pn]} through the ABox and emits
     * {@code (originalSubject, resultProp, finalObject)} for every complete traversal.
     */
    private static int traverseChainPath(
            List<org.eclipse.rdf4j.model.IRI> path,
            org.eclipse.rdf4j.model.IRI resultProp,
            Model abox,
            Model inferredModel,
            ValueFactory vf) {

        record Pair(String origSubj, String curr) {}
        Set<Pair> frontier = new LinkedHashSet<>();

        for (Statement st : abox.filter(null, path.get(0), null)) {
            if (st.getSubject() instanceof org.eclipse.rdf4j.model.IRI subj
                    && st.getObject() instanceof org.eclipse.rdf4j.model.IRI obj) {
                frontier.add(new Pair(subj.stringValue(), obj.stringValue()));
            }
        }

        for (int i = 1; i < path.size(); i++) {
            org.eclipse.rdf4j.model.IRI step = path.get(i);
            Set<Pair> next = new LinkedHashSet<>();
            for (Pair p : frontier) {
                for (Statement st : abox.filter(vf.createIRI(p.curr()), step, null)) {
                    if (st.getObject() instanceof org.eclipse.rdf4j.model.IRI obj) {
                        next.add(new Pair(p.origSubj(), obj.stringValue()));
                    }
                }
            }
            frontier = next;
        }

        int count = 0;
        for (Pair p : frontier) {
            inferredModel.add(vf.createIRI(p.origSubj()), resultProp, vf.createIRI(p.curr()));
            count++;
        }
        return count;
    }

    // -------------------------------------------------------------------------
    // Ontology parsing helpers
    // -------------------------------------------------------------------------

    static List<String> extractClassificationClasses(Model axiomsModel) {
        Set<String> seen = new LinkedHashSet<>();
        for (Statement st : axiomsModel.filter(null, org.eclipse.rdf4j.model.vocabulary.OWL.EQUIVALENTCLASS, null)) {
            if (st.getSubject() instanceof org.eclipse.rdf4j.model.IRI cls
                    && cls.stringValue().startsWith(NS_BREP))
                seen.add(cls.stringValue());
        }
        for (Statement st : axiomsModel.filter(null, RDF.TYPE, org.eclipse.rdf4j.model.vocabulary.OWL.CLASS)) {
            if (st.getSubject() instanceof org.eclipse.rdf4j.model.IRI cls
                    && cls.stringValue().startsWith(NS_BREP))
                seen.add(cls.stringValue());
        }
        return new ArrayList<>(seen);
    }

    /**
     * Extracts chain property definitions from the ontology model.
     * Right-linear chains ({@code P ∘ Q ⊑ Q}) populate {@code leftMembers}.
     * Non-right-linear chains are stored as path lists in {@code pathChains}.
     * Sub-properties ({@code B rdfs:subPropertyOf Q}) populate {@code baseProperties}
     * for right-linear chain seeding.
     */
    static List<ChainPropertyDefinition> extractChainProperties(Model ontologyModel) {
        Map<String, Set<org.eclipse.rdf4j.model.IRI>> leftMembersMap  = new LinkedHashMap<>();
        Map<String, List<List<org.eclipse.rdf4j.model.IRI>>> pathsMap = new LinkedHashMap<>();

        for (Statement st : ontologyModel.filter(null, OWL_PROPERTY_CHAIN_AXIOM, null)) {
            if (!(st.getSubject() instanceof org.eclipse.rdf4j.model.IRI resultProp)) continue;
            List<org.eclipse.rdf4j.model.IRI> members = parseRdfList(ontologyModel, st.getObject());
            if (members.isEmpty()) continue;
            String key = resultProp.stringValue();

            if (members.size() == 2
                    && members.get(1).stringValue().equals(key)) {
                // Right-linear: P ∘ Q ⊑ Q
                leftMembersMap.computeIfAbsent(key, k -> new LinkedHashSet<>()).add(members.get(0));
                pathsMap.computeIfAbsent(key, k -> new ArrayList<>());
            } else {
                // Path chain (non-right-linear or n-hop)
                pathsMap.computeIfAbsent(key, k -> new ArrayList<>()).add(members);
                leftMembersMap.computeIfAbsent(key, k -> new LinkedHashSet<>());
            }
        }

        List<ChainPropertyDefinition> chains = new ArrayList<>();
        Set<String> allProps = new LinkedHashSet<>();
        allProps.addAll(leftMembersMap.keySet());
        allProps.addAll(pathsMap.keySet());

        for (String propIri : allProps) {
            org.eclipse.rdf4j.model.IRI resultProp =
                SimpleValueFactory.getInstance().createIRI(propIri);
            Set<org.eclipse.rdf4j.model.IRI> leftMembers =
                leftMembersMap.getOrDefault(propIri, Set.of());
            List<List<org.eclipse.rdf4j.model.IRI>> pathChains =
                pathsMap.getOrDefault(propIri, List.of());

            // Base properties: B rdfs:subPropertyOf Q (seed for right-linear BFS)
            Set<org.eclipse.rdf4j.model.IRI> baseProperties = new LinkedHashSet<>();
            if (!leftMembers.isEmpty()) {
                for (Statement s : ontologyModel.filter(null, RDFS_SUB_PROPERTY_OF, resultProp)) {
                    if (s.getSubject() instanceof org.eclipse.rdf4j.model.IRI base) {
                        baseProperties.add(base);
                    }
                }
            }

            chains.add(new ChainPropertyDefinition(
                resultProp, leftMembers, baseProperties, pathChains));
        }
        return chains;
    }

    /**
     * Parses an RDF list starting at {@code head} and returns the ordered IRI elements.
     */
    static List<org.eclipse.rdf4j.model.IRI> parseRdfList(Model m, Value head) {
        List<org.eclipse.rdf4j.model.IRI> list = new ArrayList<>();
        Value current = head;
        while (current instanceof Resource node && !current.equals(RDF.NIL)) {
            for (Statement st : m.filter(node, RDF.FIRST, null)) {
                if (st.getObject() instanceof org.eclipse.rdf4j.model.IRI iri) {
                    list.add(iri);
                }
            }
            Value next = null;
            for (Statement st : m.filter(node, RDF.REST, null)) {
                next = st.getObject();
            }
            current = next;
        }
        return list;
    }

    private static Model loadRdfModel(URL url) throws IOException {
        try (InputStream in = url.openStream()) {
            return Rio.parse(in, url.toString(), RDFFormat.TURTLE);
        }
    }

    // -------------------------------------------------------------------------
    // Utility
    // -------------------------------------------------------------------------

    /**
     * Count OWL axioms (equivalentClass + propertyChainAxiom) in a parsed model.
     */
    public static int countAxioms(org.eclipse.rdf4j.model.Model axiomsModel) {
        org.eclipse.rdf4j.model.IRI OWL_EQUIVALENT_CLASS =
            org.eclipse.rdf4j.model.vocabulary.OWL.EQUIVALENTCLASS;
        org.eclipse.rdf4j.model.IRI OWL_PROPERTY_CHAIN   =
            SimpleValueFactory.getInstance()
                .createIRI("http://www.w3.org/2002/07/owl#propertyChainAxiom");
        int count = 0;
        for (Statement st : axiomsModel) {
            if (st.getPredicate().equals(OWL_EQUIVALENT_CLASS) ||
                st.getPredicate().equals(OWL_PROPERTY_CHAIN))
                count++;
        }
        return count;
    }

    private static byte[] readBytes(URL url) throws IOException {
        try (InputStream in = url.openStream()) {
            return in.readAllBytes();
        }
    }
}
