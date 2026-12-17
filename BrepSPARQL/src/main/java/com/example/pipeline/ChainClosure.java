package com.example.pipeline;

import org.eclipse.rdf4j.model.IRI;
import org.eclipse.rdf4j.model.Model;
import org.eclipse.rdf4j.model.Resource;
import org.eclipse.rdf4j.model.Statement;
import org.eclipse.rdf4j.model.Value;
import org.eclipse.rdf4j.model.ValueFactory;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;

import java.util.ArrayDeque;
import java.util.Collections;
import java.util.Deque;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.Set;

/**
 * BFS over the tolerance-relevance edge whitelist, operating on an rdf4j
 * {@link Model} in-memory.
 *
 * <p>Contract: given a seed face URI, return the set of member URIs that
 * the sample subgraph must include. The set contains:
 *
 * <ul>
 *   <li>the seed itself,</li>
 *   <li>its downward topology closure (bounds, loops, oriented edges, edges,
 *       vertices, points, coordinate-value nodes, surface),</li>
 *   <li>every tolerance / zone / datum / datum-reference / dimension /
 *       pattern / DRF reachable via {@link #CHAIN_FORWARD} in either
 *       direction.</li>
 * </ul>
 *
 * <p>Not thread-safe; instantiate one per closure.
 */
public final class ChainClosure {

    public static final String NS_BREP = "http://www.example.org/BrepPMIOnt/brep#";
    public static final String NS_PMI  = "http://www.example.org/BrepPMIOnt/pmi#";

    private static final ValueFactory VF = SimpleValueFactory.getInstance();

    /**
     * For every {@code brep:Face} in {@code model}, compute the tolerance-BFS
     * closure and emit a single
     * {@code brep:hasToleranceSubgraphMembers} literal containing the sorted,
     * {@code ';'}-separated list of member IRIs. This is the build-time index
     * downstream consumers use to materialise the sample subgraph via a
     * VALUES-driven CONSTRUCT.
     */
    static void emitToleranceSubgraphMembers(Model model, IRI graphUri) {
        IRI faceType    = VF.createIRI(NS_BREP + "Face");
        IRI membersPred = VF.createIRI(NS_BREP + "hasToleranceSubgraphMembers");
        IRI rdfType     = org.eclipse.rdf4j.model.vocabulary.RDF.TYPE;

        java.util.List<IRI> faces = new java.util.ArrayList<>();
        for (Statement st : model.filter(null, rdfType, faceType)) {
            if (st.getSubject() instanceof IRI f) faces.add(f);
        }

        ChainClosure closure = new ChainClosure(model);
        for (IRI face : faces) {
            java.util.Set<IRI> members = closure.members(face);
            java.util.List<String> uris = new java.util.ArrayList<>(members.size());
            for (IRI m : members) uris.add(m.stringValue());
            java.util.Collections.sort(uris);
            model.add(face, membersPred, VF.createLiteral(String.join(";", uris)), graphUri);
        }
    }

    /** Downward topology edges (Face → … → Point → coordinate node). Forward only. */
    public static final Set<IRI> TOPOLOGY_DOWN = iriSet(
        NS_BREP + "hasOuterBound",
        NS_BREP + "hasBound",
        NS_BREP + "hasLoop",
        NS_BREP + "hasOrientedEdge",
        NS_BREP + "refersToEdge",
        NS_BREP + "startVertex",
        NS_BREP + "endVertex",
        NS_BREP + "hasEdgeCurve",
        NS_BREP + "hasVertexPoint",
        NS_BREP + "hasSurface",
        NS_BREP + "hasX",
        NS_BREP + "hasY",
        NS_BREP + "hasZ"
    );

    /** Chain edges forming the tolerance-relevance closure. Followed in both directions. */
    public static final Set<IRI> CHAIN_FORWARD = iriSet(
        NS_BREP + "hasTopologicalTarget",
        NS_BREP + "hasRelatedAspect",
        NS_PMI + "hasTarget",
        NS_PMI + "refersTo",
        NS_PMI + "hasTolerancedDimension",
        NS_PMI + "hasDatumReferenceFrame",
        NS_PMI + "hasDatumReference",
        NS_PMI + "referencesDatum",
        NS_PMI + "establishedBy",
        NS_PMI + "usesDatum",
        NS_PMI + "primaryDatum",
        NS_PMI + "secondaryDatum",
        NS_PMI + "tertiaryDatum",
        NS_PMI + "hasToleranceZone",
        NS_PMI + "hasCommonDatumComponent",
        NS_PMI + "hasMember",
        NS_PMI + "hasUpperSegment",
        NS_PMI + "hasLowerSegment"
    );

    private final Model model;

    public ChainClosure(Model model) { this.model = model; }

    /**
     * Runs the BFS from {@code seed} and returns the set of member IRIs in
     * discovery order (LinkedHashSet). Includes the seed.
     */
    public Set<IRI> members(IRI seed) {
        Set<IRI> visited = new LinkedHashSet<>();
        Deque<IRI> queue = new ArrayDeque<>();
        visited.add(seed);
        queue.add(seed);
        while (!queue.isEmpty()) {
            IRI node = queue.poll();

            for (Statement st : model.filter(node, null, null)) {
                IRI p = (IRI) st.getPredicate();
                if (!(TOPOLOGY_DOWN.contains(p) || CHAIN_FORWARD.contains(p))) continue;
                Value v = st.getObject();
                if (!(v instanceof IRI)) continue;
                IRI nxt = (IRI) v;
                if (visited.add(nxt)) queue.add(nxt);
            }

            for (Statement st : model.filter(null, null, node)) {
                IRI p = (IRI) st.getPredicate();
                if (!CHAIN_FORWARD.contains(p)) continue;
                Resource subj = st.getSubject();
                if (!(subj instanceof IRI)) continue;
                IRI nxt = (IRI) subj;
                if (visited.add(nxt)) queue.add(nxt);
            }
        }
        return visited;
    }

    private static Set<IRI> iriSet(String... uris) {
        Set<IRI> s = new HashSet<>();
        for (String u : uris) s.add(VF.createIRI(u));
        return Collections.unmodifiableSet(s);
    }
}
