package com.example.pipeline;

import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.rio.helpers.NTriplesUtil;
import java.util.*;
import java.util.regex.*;

/** Exact bottom-up RDF hierarchy canonicalization. Does not evaluate geometry. */
public final class StructuralDeduplicator {
    public static final String B = "http://www.example.org/BrepPMIOnt/brep#";
    public static final String LEGACY_PROFILE = "exact-brep-hierarchy-1";
    public static final String PROFILE = "exact-brep-hierarchy-2";
    private static final ValueFactory VF = SimpleValueFactory.getInstance();
    private static final Set<String> INVERSE = Set.of("inSolid","inShell","inFace","inBound","inLoop","inOrientedEdge","inEdge","inSerialization");
    private static final Set<String> OMIT = Set.of("serializationID","hasGeometry","hasToleranceSubgraphMembers","hasSerialization","canonicalizationProfile");
    private static final Set<String> LIST_REFS = Set.of("controlPoints","edgeOrder");
    private static final Pattern TOKEN = Pattern.compile("[^\\[\\],\\s'\"]+");

    private StructuralDeduplicator() {}
    private static IRI iri(String local) { return VF.createIRI(B + local); }
    private static boolean local(IRI p, Set<String> names) { return B.equals(p.getNamespace()) && names.contains(p.getLocalName()); }
    private static boolean defining(Statement st) { return !local(st.getPredicate(), INVERSE) && !local(st.getPredicate(), OMIT); }
    private static String term(Value value) { return NTriplesUtil.toNTriplesString(value); }

    public record Result(Map<Resource,Resource> replacements, Map<String,Integer> mergedByType,
                         int candidates, int cyclicOrDependent, int unresolvedListReferences,
                         long elapsedNanos) {
        public int merged() { return replacements.size(); }
    }
    private static final class Node {
        final Resource id;
        final List<Statement> rows = new ArrayList<>();
        final Set<Resource> deps = new LinkedHashSet<>();
        final Set<String> owners = new TreeSet<>();
        boolean protectedRoot;
        boolean complete = true;
        String sourceId = "";
        Node(Resource id) { this.id = id; }
    }
    private record Signature(List<String> owners, List<String> fields) {}

    public static Result apply(Model model, IRI graph) {
        long start = System.nanoTime();
        // Re-encoding an old graph cannot recover merged physical dimensions.
        Set<Value> previous = model.filter(graph,iri("canonicalizationProfile"),null,graph).objects();
        String profile = previous.contains(VF.createLiteral(LEGACY_PROFILE)) ? LEGACY_PROFILE : PROFILE;
        if (!previous.isEmpty() && (previous.size()!=1 || !previous.contains(VF.createLiteral(profile))))
            throw new IllegalArgumentException("Unrecognized or ambiguous geometry canonicalization profile");
        Map<Resource,Node> nodes = new LinkedHashMap<>();
        for (Statement st : model.filter(null,null,null,graph))
            nodes.computeIfAbsent(st.getSubject(),Node::new);
        Map<String,Resource> tokens = new HashMap<>(); Set<String> ambiguous = new HashSet<>();
        for (Node n : nodes.values()) {
            n.protectedRoot = n.id.equals(graph);
            if (n.id instanceof IRI id) {
                for (String name : List.of(id.stringValue(), id.getLocalName())) {
                    Resource old = tokens.putIfAbsent(name,n.id);
                    if (old != null && !old.equals(n.id)) ambiguous.add(name);
                }
            }
        }
        ambiguous.forEach(tokens::remove);
        for (Statement st : model) {
            Node n = nodes.get(st.getSubject()); if (n == null) continue;
            // Distinct cavity uses must survive canonicalization: if their shells become
            // identical, material assembly must still see both uses and reject the duplicate.
            if (st.getPredicate().equals(RDF.TYPE) && (st.getObject().equals(iri("Serialization"))
                    || st.getObject().equals(iri("Solid")) || st.getObject().equals(iri("ShellOccurrence"))))
                n.protectedRoot = true;
            if (st.getPredicate().equals(iri("serializationID"))) n.sourceId = st.getObject().stringValue();
            // Equal lexical bounds do not identify one physical source parameter.
            if (st.getPredicate().getNamespace().equals(ChainClosure.NS_PMI)) {
                if (Set.of("sourceDimensionKind","hasTolerancedDimension","hasTarget","hasRelatingTarget","hasRelatedTarget")
                        .contains(st.getPredicate().getLocalName())) n.protectedRoot = true;
                if (st.getPredicate().getLocalName().equals("hasTolerancedDimension") && st.getObject() instanceof Resource r
                        && nodes.containsKey(r)) nodes.get(r).protectedRoot = true;
            }
            if (defining(st)) n.rows.add(st);
        }
        for(Node n:nodes.values()) n.complete=completeDefinition(n,nodes);
        int unresolved = 0;
        for (Node n : nodes.values()) for (Statement st : n.rows) {
            if (!st.getPredicate().equals(RDF.TYPE) && st.getObject() instanceof Resource r && nodes.containsKey(r)) n.deps.add(r);
            if (local(st.getPredicate(),LIST_REFS) && st.getObject() instanceof Literal literal) {
                Matcher m=TOKEN.matcher(literal.getLabel());
                while(m.find()) { Resource child=tokens.get(m.group()); if(child!=null)n.deps.add(child);else {unresolved++;n.complete=false;} }
            }
        }
        // Declared solid identities bound deduplication. Orphan surface shells get their own scope.
        List<Node> solids = new ArrayList<>(), shells = new ArrayList<>();
        for (Node n : nodes.values()) for (Statement st : n.rows) if(st.getPredicate().equals(RDF.TYPE)) {
            if(st.getObject().equals(iri("Solid")))solids.add(n);
            if(st.getObject().equals(iri("ClosedShell"))||st.getObject().equals(iri("OpenShell")))shells.add(n);
        }
        for(Node solid:solids) assignOwners(nodes,solid,"solid:"+term(solid.id));
        for(Node shell:shells) if(shell.owners.isEmpty()) {shell.protectedRoot=true;assignOwners(nodes,shell,"shell:"+term(shell.id));}
        for(Node n:nodes.values()) if(n.owners.isEmpty()) n.owners.add("orphan:"+term(graph));

        Map<Resource,List<Node>> parents = new HashMap<>(); Map<Resource,Integer> pending = new HashMap<>();
        Comparator<Node> order=Comparator.comparing((Node n)->n.sourceId).thenComparing(n->term(n.id));
        PriorityQueue<Node> ready = new PriorityQueue<>(order);
        for(Node n:nodes.values()) {pending.put(n.id,n.deps.size());if(n.deps.isEmpty())ready.add(n);for(Resource child:n.deps)parents.computeIfAbsent(child,k->new ArrayList<>()).add(n);}
        Map<Resource,Resource> canonical = new HashMap<>();Map<Signature,Resource> unique = new HashMap<>();Map<Resource,Resource> replacements = new LinkedHashMap<>();Map<String,Integer> counts=new TreeMap<>();
        int processed=0;
        while(!ready.isEmpty()) {
            Node n=ready.remove();processed++;
            TreeSet<String> fields=new TreeSet<>();
            for(Statement st:n.protectedRoot?List.<Statement>of():n.rows) {
                String value;
                if(local(st.getPredicate(),LIST_REFS)&&st.getObject() instanceof Literal literal) {
                    List<String> list=new ArrayList<>();Matcher m=TOKEN.matcher(literal.getLabel());while(m.find()) {Resource r=tokens.get(m.group());list.add(r==null?"external:"+m.group():term(canonical.getOrDefault(r,r)));}
                    value="list:"+term(literal.getLanguage().isPresent()?VF.createLiteral("",literal.getLanguage().get()):VF.createLiteral("",literal.getDatatype()))+list.toString();
                } else value=term(st.getObject() instanceof Resource r ? canonical.getOrDefault(r,r) : st.getObject());
                String context=Objects.equals(st.getContext(),graph)?"model":st.getContext()==null?"default":"named:"+term(st.getContext());
                fields.add(context+" "+term(st.getPredicate())+" "+value);
            }
            Signature key=new Signature(List.copyOf(n.owners),List.copyOf(fields));
            // Unknown/cyclic definitions and identity-bearing roots are never guessed equivalent.
            Resource target=n.id;
            if(!n.protectedRoot && n.complete && !fields.isEmpty())target=unique.computeIfAbsent(key,k->n.id);
            canonical.put(n.id,target);
            if(!target.equals(n.id)) {replacements.put(n.id,target);String type=n.rows.stream().filter(s->s.getPredicate().equals(RDF.TYPE)).map(s->s.getObject().stringValue()).sorted().findFirst().orElse("untyped");counts.merge(type,1,Integer::sum);}
            for(Node parent:parents.getOrDefault(n.id,List.of())) {int remaining=pending.merge(parent.id,-1,Integer::sum);if(remaining==0)ready.add(parent);}
        }
        if(!replacements.isEmpty()) rewrite(model,graph,nodes,tokens,replacements);
        model.remove(graph,iri("canonicalizationProfile"),null,graph);
        model.add(graph,iri("canonicalizationProfile"),VF.createLiteral(profile),graph);
        return new Result(Map.copyOf(replacements),Map.copyOf(counts),nodes.size(),nodes.size()-processed,unresolved,System.nanoTime()-start);
    }

    /** A missing required geometry dependency is unknown information, not evidence of equivalence. */
    private static boolean completeDefinition(Node node,Map<Resource,Node> nodes) {
        Set<String> properties=new HashSet<>();Set<String> types=new HashSet<>();
        for(Statement st:node.rows){if(B.equals(st.getPredicate().getNamespace()))properties.add(st.getPredicate().getLocalName());if(st.getPredicate().equals(RDF.TYPE)&&st.getObject() instanceof IRI t&&B.equals(t.getNamespace()))types.add(t.getLocalName());}
        if(node.rows.stream().anyMatch(st->st.getPredicate().equals(iri("isRational"))&&Set.of("true","1").contains(st.getObject().stringValue()))&&!properties.contains("weights"))return false;
        for(String type:types) {
            Set<String> required=switch(type) {
                case "Point" -> Set.of("hasX","hasY","hasZ");
                case "Direction" -> Set.of("dx","dy","dz");
                case "Vertex" -> Set.of("hasVertexPoint");
                case "Edge" -> Set.of("startVertex","endVertex","hasEdgeCurve","orientation");
                case "Face" -> Set.of("hasSurface","hasOuterBound","orientation");
                case "OrientedEdge" -> Set.of("refersToEdge","orientation");
                case "ShellOccurrence" -> Set.of("shellElement","orientation");
                case "EdgeLoop" -> Set.of("hasOrientedEdge","edgeOrder");
                case "FaceBound" -> Set.of("hasLoop","orientation");
                case "Line" -> Set.of("hasOriginPoint","hasLineVector");
                case "Circle" -> Set.of("hasPlacement","hasRadius");
                case "Ellipse" -> Set.of("hasPlacement","hasSemiAxis1","hasSemiAxis2");
                case "Plane" -> Set.of("hasPlacement");
                case "OffsetSurface" -> Set.of("basisSurface","offsetDistance","selfIntersect");
                case "SurfaceOfRevolution" -> Set.of("sweptCurve","revolutionAxis");
                case "Axis1Placement" -> Set.of("hasLocation","hasAxis");
                case "SurfaceOfLinearExtrusion" -> Set.of("sweptCurve","extrusionVector");
                case "CylindricalSurface","SphericalSurface" -> Set.of("hasPlacement","hasRadius");
                case "ConicalSurface" -> Set.of("hasPlacement","hasRadius","hasSemiAngle");
                case "ToroidalSurface" -> Set.of("hasPlacement","hasMajorRadius","hasMinorRadius");
                case "DegenerateToroidalSurface" -> Set.of("hasPlacement","hasMajorRadius","hasMinorRadius","selectOuter");
                case "BSplineCurve" -> Set.of("degree","controlPoints","knotValues","knotMultiplicities");
                case "BSplineSurface" -> Set.of("uDegree","vDegree","nRows","nCols","controlPoints","uKnotValues","uKnotMultiplicities","vKnotValues","vKnotMultiplicities");
                default -> Set.of();
            };
            if(!properties.containsAll(required))return false;
            for(Statement st:node.rows)if(B.equals(st.getPredicate().getNamespace())&&required.contains(st.getPredicate().getLocalName())&&st.getObject() instanceof Resource child&&!nodes.containsKey(child))return false;
        }
        return true;
    }

    /** Temporary source-dictionary view for legacy derived classifications, not an alias payload. */
    public static Map<String,List<String>> canonicalDictionary(Map<String,List<String>> dictionary, String entityNamespace,
            Map<String,String> idsToUuids, Model model, Result result) {
        Map<String,String> ids=new HashMap<>();
        for(var entry:idsToUuids.entrySet()) {
            Resource old=VF.createIRI(entityNamespace+entry.getValue());Resource target=result.replacements().get(old);
            if(target!=null)model.filter(target,iri("serializationID"),null).objects().stream().findFirst().ifPresent(v->ids.put(entry.getKey(),v.stringValue()));
        }
        Map<String,List<String>> out=new LinkedHashMap<>();
        for(var entry:dictionary.entrySet()) {
            if(ids.containsKey(entry.getKey()))continue;
            List<String> fields=new ArrayList<>(entry.getValue());
            if(!fields.isEmpty())for(int i=1;i<fields.size();i++) {
                boolean reference=switch(fields.get(0)) {
                    case "OFFSET_SURFACE" -> i==2;
                    case "EDGE_CURVE" -> i>=2&&i<=4;
                    case "ORIENTED_EDGE" -> i==4;
                    case "EDGE_LOOP" -> i>=2;
                    case "FACE_BOUND","FACE_OUTER_BOUND","VERTEX_POINT","CIRCLE","ELLIPSE","CYLINDRICAL_SURFACE","CONICAL_SURFACE","SPHERICAL_SURFACE","TOROIDAL_SURFACE","DEGENERATE_TOROIDAL_SURFACE","PLANE" -> i==2;
                    case "ADVANCED_FACE","FACE_SURFACE" -> i>=2&&i<fields.size()-1;
                    case "AXIS2_PLACEMENT_3D" -> i>=2&&i<=4;
                    case "LINE","SURFACE_OF_LINEAR_EXTRUSION","SURFACE_OF_REVOLUTION","AXIS1_PLACEMENT" -> i==2||i==3;
                    default -> false;
                };
                if(reference)fields.set(i,ids.getOrDefault(fields.get(i),fields.get(i)));
            }
            out.put(entry.getKey(),fields);
        }
        return out;
    }

    private static void assignOwners(Map<Resource,Node> nodes,Node root,String owner) {
        Deque<Node> todo=new ArrayDeque<>();todo.add(root);
        while(!todo.isEmpty()) {Node n=todo.removeFirst();if(!n.owners.add(owner))continue;for(Resource child:n.deps){Node target=nodes.get(child);if(target!=null)todo.addLast(target);}}
    }
    private static Resource mapped(Resource value,Map<Resource,Resource> replacements) {return replacements.getOrDefault(value,value);}
    private static Literal rewriteList(Literal literal,Map<String,Resource> tokens,Map<Resource,Resource> replacements) {
        Matcher matcher=TOKEN.matcher(literal.getLabel());StringBuffer out=new StringBuffer();
        while(matcher.find()) {
            String token=matcher.group();Resource resource=tokens.get(token),target=resource==null?null:replacements.get(resource);
            String replacement=target==null?token:(token.equals(resource.stringValue())?target.stringValue():target instanceof IRI i?i.getLocalName():target.stringValue());
            matcher.appendReplacement(out,Matcher.quoteReplacement(replacement));
        }
        matcher.appendTail(out);
        return literal.getLanguage().isPresent()?VF.createLiteral(out.toString(),literal.getLanguage().get()):VF.createLiteral(out.toString(),literal.getDatatype());
    }
    private static void rewrite(Model model,IRI graph,Map<Resource,Node> nodes,Map<String,Resource> tokens,Map<Resource,Resource> replacements) {
        List<Statement> add=new ArrayList<>();List<Statement> forward=new ArrayList<>();List<Statement> serialMembership=new ArrayList<>();boolean hadDisplayIndex=!model.filter(null,iri("hasToleranceSubgraphMembers"),null,graph).isEmpty();
        Iterator<Statement> iterator=model.iterator();
        while(iterator.hasNext()) {
            Statement st=iterator.next();Resource s=mapped(st.getSubject(),replacements);
            Value o=st.getObject() instanceof Resource r?mapped(r,replacements):st.getObject();
            if(local(st.getPredicate(),LIST_REFS)&&o instanceof Literal literal)o=rewriteList(literal,tokens,replacements);
            boolean inGraph=Objects.equals(st.getContext(),graph);
            if(!inGraph&&local(st.getPredicate(),INVERSE)){iterator.remove();add.add(VF.createStatement(s,st.getPredicate(),o,st.getContext()));continue;}
            if(inGraph&&local(st.getPredicate(),INVERSE)) {iterator.remove();if(st.getPredicate().equals(iri("inSerialization")))serialMembership.add(VF.createStatement(s,st.getPredicate(),o,graph));continue;}
            if(inGraph&&(st.getPredicate().equals(iri("hasGeometry"))||st.getPredicate().equals(iri("hasToleranceSubgraphMembers")))){iterator.remove();continue;}
            // Only the survivor's defining/source-ID properties remain. Incoming references are all rewritten.
            if(replacements.containsKey(st.getSubject())){iterator.remove();continue;}
            if(!s.equals(st.getSubject())||!o.equals(st.getObject())){iterator.remove();add.add(VF.createStatement(s,st.getPredicate(),o,st.getContext()));}
            if(inGraph&&o instanceof Resource)forward.add(VF.createStatement(s,st.getPredicate(),o,graph));
        }
        model.addAll(add);model.addAll(serialMembership);
        for(Statement st:forward) {
            String inverse=switch(st.getPredicate().getNamespace().equals(B)?st.getPredicate().getLocalName():"") {
                case "hasShell" -> model.contains(st.getSubject(),RDF.TYPE,iri("Solid"),graph)?"inSolid":null;
                case "hasFace" -> "inShell";
                case "hasOuterBound","hasBound" -> "inFace";
                case "hasLoop" -> "inBound";
                case "hasOrientedEdge" -> "inLoop";
                case "refersToEdge" -> "inOrientedEdge";
                case "startVertex","endVertex" -> "inEdge";
                default -> null;
            };
            if(inverse!=null&&st.getObject() instanceof Resource r)model.add(r,iri(inverse),st.getSubject(),graph);
        }
        if(hadDisplayIndex)ChainClosure.emitToleranceSubgraphMembers(model,graph);
    }
}
