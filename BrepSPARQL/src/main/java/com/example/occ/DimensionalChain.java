package com.example.occ;

import java.math.BigDecimal;
import java.util.*;
import static com.example.occ.PmiFactIndex.*;
import static com.example.occ.DimensionalQuantity.quantity;
import static com.example.occ.VtdlmDistance.*;

/** Source-bound, unsigned perpendicular planar-gap chains in the dimensional-only model.
 * Each accepted dimension is one scalar gap parameter; no fixed/moving face is inferred.
 * The unique path gives a signed sum of gaps. This is a local affine estimate, not a
 * guarantee about finite trim deformation, unrecorded tolerances or physical independence.
 * Admission requires an explicit perpendicular measurement designation, or the guide's
 * ordinary parallel-plane interpretation with exact source name "linear distance" and
 * a preserved empty source description. Parallel geometry alone is insufficient.
 */
public final class DimensionalChain {
    private DimensionalChain() {}
    /** Must certify parallel supports and open projected trim overlap (including holes).
     * Return signed perpendicular separation along ONE fixed reference normal for every
     * call, in millimetres. Reject contact, boundary-only overlap and unresolved geometry.
     * This callback must use the actual query-owned native face occurrences.
     */
    @FunctionalInterface public interface PlaneGeometry { double signedGap(String from, String to); }
    private record Edge(Term dimension, Term from, Term to) {
        Term other(Term face) { return face.equals(from) ? to : from; }
    }
    private static final String XSD="http://www.w3.org/2001/XMLSchema#";
    private static final Set<String> DESIGNATIONS=Set.of(P+"refersTo",B+"hasTopologicalTarget",B+"hasTopologicalMember");
    private static final Set<String> DIMENSION_FIELDS=Set.of("sourceDimensionKind","sourceDirectedLocation",
            "normalizationStatus","measurementMethod","sourceDescription","hasRelatingTarget","hasRelatedTarget","hasTarget",
            "hasNominalValue","hasSourceMeasure","hasSourceNominalMeasure","hasSourceDimensionRepresentation",
            "hasSourceRecord","sourceKind");
    private static final Set<String> TOLERANCE_FIELDS=Set.of("normalizationStatus","hasTolerancedDimension",
            "hasLowerDeviation","hasUpperDeviation","hasLowerLimit","hasToleranceValue","hasUpperLimit","hasSourceToleranceValue",
            "hasSourceMeasure","hasSourceRecord","sourceKind");

    public static Estimate resolve(PmiFactIndex index,String left,String right,PlaneGeometry geometry) {
        Objects.requireNonNull(index);Objects.requireNonNull(geometry);
        Term start=Term.iri(left),end=Term.iri(right);
        if(start.equals(end))throw unsupported("contact/self distance has no regular gap derivative");
        for(Term face:List.of(start,end))if(!index.types(face).contains(B+"Face"))throw unsupported("requires Face operands");
        requireText(index,index.graph(),"dimensionNormalizationProfile","pmi-dimensions-1");
        Map<Term,List<Edge>> adjacency=new LinkedHashMap<>();
        for(Term d:index.pmiSubjects()) {
            if(!index.types(d).contains(P+"DimensionalLocation"))continue;
            // Unresolved records remain visible to the relevance gate below.
            try {
                Term from=face(index,one(index,d,"hasRelatingTarget"));
                Term to=face(index,one(index,d,"hasRelatedTarget"));
                Edge edge=new Edge(d,from,to);
                adjacency.computeIfAbsent(from,k->new ArrayList<>()).add(edge);
                adjacency.computeIfAbsent(to,k->new ArrayList<>()).add(edge);
            } catch(IllegalArgumentException ignored) { /* cannot silently accept it as a contribution */ }
        }
        Map<Term,Edge> parent=new LinkedHashMap<>();Set<Term> component=new LinkedHashSet<>();
        Set<Edge> edges=new LinkedHashSet<>();Deque<Term> queue=new ArrayDeque<>();component.add(start);queue.add(start);
        while(!queue.isEmpty()) {
            Term node=queue.remove();
            for(Edge edge:adjacency.getOrDefault(node,List.of())) {
                edges.add(edge);Term next=edge.other(node);
                if(component.add(next)){parent.put(next,edge);queue.add(next);}
            }
        }
        if(!component.contains(end))throw unsupported("no unambiguous source planar dimensional chain between operands");
        if(edges.size()!=component.size()-1)throw unsupported("alternative/cyclic dimensional constraints require a coupled solver");
        Set<Term> accepted=new HashSet<>();Map<Edge,Parameter> parameters=new LinkedHashMap<>();
        for(Edge edge:edges) {
            Term d=edge.dimension();accepted.add(d);
            supportedFields(index,d,DIMENSION_FIELDS);
            supportedTypes(index,d,Set.of("PMIElement","Dimension","DimensionalLocation","LinearDimension"));
            if(!index.types(d).contains(P+"LinearDimension")||index.types(d).contains(P+"AngularDimension"))
                throw unsupported("only ordinary linear planar location dimensions are interpreted");
            requireText(index,d,"sourceDimensionKind","DIMENSIONAL_LOCATION");
            List<Term> methods=values(index,d,"measurementMethod");
            List<Term> descriptions=values(index,d,"sourceDescription");
            if(descriptions.size()>1||descriptions.stream().anyMatch(t->!textEquals(t,"")))
                throw unsupported("uninterpreted source dimension description");
            if(methods.isEmpty()) {
                // Guide pp.4-5: ordinary linear distance between explicitly designated
                // parallel planar features has the common perpendicular direction.
                // The original name AND empty description are required; neither nominal
                // coincidence nor annotation attachment supplies measurement semantics.
                List<Term> names=index.outgoing(d).stream().filter(f->f.predicate().equals(B+"identifier")).map(Fact::object).toList();
                if(names.size()!=1||!textEquals(names.get(0),"linear distance"))throw unsupported("source measurement name is not ordinary linear distance");
                requireText(index,d,"sourceDescription","");
            } else if(methods.size()!=1||!methods.get(0).equals(Term.iri(P+"PerpendicularPlanarSeparation")))
                throw unsupported("unsupported source measurement designation");
            Term directed=one(index,d,"sourceDirectedLocation");
            if(directed.kind()!=NodeKind.LITERAL||!directed.datatype().equals(XSD+"boolean")
                    ||!(directed.lexical().equals("false")||directed.lexical().equals("0")))
                throw unsupported("directed/projected location direction is not established");
            requireText(index,d,"normalizationStatus","numbers-normalized");
            if(!values(index,d,"isBasic").isEmpty())throw unsupported("basic/reference dimensions are not deviation controls");
            // Any auxiliary target must name one of the same two surfaces, not an axis/edge.
            for(Term target:values(index,d,"hasTarget")) {
                Term f=face(index,target);
                if(!f.equals(edge.from())&&!f.equals(edge.to()))throw unsupported("conflicting dimension target");
            }
            List<Term> tolerances=index.tolerancesFor(d);
            if(tolerances.size()!=1)throw unsupported("dimension requires exactly one explicit deviation control");
            Term tolerance=tolerances.get(0);accepted.add(tolerance);
            supportedFields(index,tolerance,TOLERANCE_FIELDS);
            supportedTypes(index,tolerance,Set.of("PMIElement","SizeTolerance","PlusMinusTolerance","BilateralTolerance","UnilateralTolerance","LimitsTolerance"));
            if(!index.types(tolerance).contains(P+"SizeTolerance")
                    ||!one(index,tolerance,"hasTolerancedDimension").equals(d))throw unsupported("unsupported deviation control");
            if(!values(index,tolerance,"hasTarget").isEmpty()||!values(index,tolerance,"hasRelatingTarget").isEmpty()
                    ||!values(index,tolerance,"hasRelatedTarget").isEmpty())throw unsupported("deviation control has additional target semantics");
            requireText(index,tolerance,"normalizationStatus","numbers-normalized");
            BigDecimal nominal=quantity(index,d,"hasNominalValue");
            double gap=checkedGap(geometry,edge.from(),edge.to());
            if(nominal.signum()<=0||!matches(nominal.doubleValue(),Math.abs(gap)))
                throw unsupported("source nominal does not match certified perpendicular planar separation");
            BigDecimal lower=quantity(index,tolerance,"hasLowerDeviation"),upper=quantity(index,tolerance,"hasUpperDeviation");
            if(lower.signum()>0||upper.signum()<0)throw unsupported("source deviation interval must contain zero");
            if (!values(index,tolerance,"hasLowerLimit").isEmpty() || !values(index,tolerance,"hasUpperLimit").isEmpty()) {
                lower=DimensionalQuantity.verifiedDeviation(quantity(index,tolerance,"hasLowerLimit"),nominal,lower);
                upper=DimensionalQuantity.verifiedDeviation(quantity(index,tolerance,"hasUpperLimit"),nominal,upper);
            }
            parameters.put(edge,new Parameter(new ParameterId(index.snapshotId(),d.lexical()),Kind.DIRECTED_LOCATION,
                    lower,upper,
                    Set.of(d.lexical(),tolerance.lexical())));
        }
        for(Term face:component)checkRelevant(index,start,face,accepted);
        for(Term record:index.pmiSubjects()) {
            if(accepted.contains(record))continue;
            boolean control=index.types(record).stream().anyMatch(t->t.startsWith(P)
                    &&(t.endsWith("Tolerance")||t.endsWith("Dimension")||t.equals(P+"DimensionalLocation")||t.equals(P+"DimensionalSize")))
                    ||List.of("hasTolerancedDimension","sourceDimensionKind","hasTarget","hasRelatingTarget","hasRelatedTarget").stream()
                    .anyMatch(p->!values(index,record,p).isEmpty());
            if(control&&!separateTargets(index,record,component,new HashSet<>()))
                throw unsupported("unresolved relevance of source control: "+record.lexical());
        }
        double targetGap=checkedGap(geometry,start,end);
        List<Effect> effects=new ArrayList<>();Term cursor=end;double sum=0;
        while(!cursor.equals(start)) {
            Edge edge=parent.get(cursor);Term previous=edge.other(cursor);
            double step=checkedGap(geometry,previous,cursor);sum+=step;
            effects.add(new Location(parameters.get(edge),Side.RIGHT,new Vec(Math.signum(step)*Math.signum(targetGap),0,0)));
            cursor=previous;
        }
        if(!matches(sum,targetGap))throw unsupported("inconsistent reference normal or chain placements");
        return linearizeAtWitnesses(new Vec(0,0,0),new Vec(Math.abs(targetGap),0,0),effects);
    }

    private static void checkRelevant(PmiFactIndex index,Term left,Term right,Set<Term> accepted) {
        PmiPreflight.Result result=PmiPreflight.assess(index,PmiPreflight.Operation.MIN_DISTANCE,left.lexical(),right.lexical());
        for(PmiPreflight.Association a:result.associations()) {
            if(!accepted.contains(a.record()))throw unsupported("additional relevant/unresolved control: "+a.record().lexical());
            if(a.relation()==PmiPreflight.Relation.RELATED_ASPECT_POSSIBLE||a.relation()==PmiPreflight.Relation.TARGET_WITHIN_OPERAND)
                throw unsupported("edge/vertex/related-aspect attachment is not a planar gap endpoint");
        }
        for(PmiPreflight.Issue issue:result.issues())switch(issue.code()) {
            case SOURCE_NORMALIZATION_ISSUE,SOURCE_NORMALIZATION_FAILURE,UNSUPPORTED_QUALIFIER,
                 UNINTERPRETED_PMI_FIELD,UNSUPPORTED_RDF_TERM,DANGLING_TARGET,MALFORMED_TARGET,CYCLIC_TARGET_GRAPH ->
                    {
                        // This adapter alone interprets the explicit semantic designation;
                        // the generic preflight intentionally grants no interpretation permit.
                        boolean method=issue.code()==PmiPreflight.Code.UNINTERPRETED_PMI_FIELD
                                &&accepted.contains(issue.record())&&!issue.evidence().isEmpty()
                                &&issue.evidence().stream().allMatch(f->(f.predicate().equals(P+"measurementMethod")
                                &&f.object().equals(Term.iri(P+"PerpendicularPlanarSeparation")))||f.predicate().equals(P+"sourceDescription"));
                        if(!method)throw unsupported(issue.code()+": "+issue.detail());
                    }
            default -> { /* coverage remains explicitly dimensional-model-only */ }
        }
    }
    private static Term face(PmiFactIndex index,Term root) {
        Set<Term> seen=new HashSet<>(),faces=new HashSet<>();Deque<Term> queue=new ArrayDeque<>();queue.add(root);
        while(!queue.isEmpty()) {
            Term n=queue.remove();if(!seen.add(n))continue;
            if(!n.resource()||!index.declaredSubjects().contains(n))throw unsupported("unresolved endpoint");
            if(index.types(n).contains(B+"Face")){faces.add(n);continue;}
            boolean traversed=false;
            for(Fact f:index.outgoing(n))if(DESIGNATIONS.contains(f.predicate())){queue.add(f.object());traversed=true;}
            if(!traversed)throw unsupported("endpoint does not designate a face");
        }
        if(faces.size()!=1)throw unsupported("endpoint must identify exactly one planar face");
        return faces.iterator().next();
    }
    private static List<Term> values(PmiFactIndex i,Term node,String predicate) {
        return i.outgoing(node).stream().filter(f->f.predicate().equals(P+predicate)).map(Fact::object).toList();
    }
    private static Term one(PmiFactIndex i,Term node,String predicate) {
        List<Term> v=values(i,node,predicate);if(v.size()!=1)throw unsupported("missing/ambiguous "+predicate);return v.get(0);
    }
    private static void requireText(PmiFactIndex i,Term node,String p,String expected) {
        Term t=one(i,node,p);
        if(!textEquals(t,expected))
            throw unsupported("unsupported "+p);
    }
    private static boolean textEquals(Term t,String text) {
        return t.kind()==NodeKind.LITERAL&&t.datatype().equals(XSD+"string")&&t.language().isEmpty()&&t.lexical().equals(text);
    }
    private static boolean separateTargets(PmiFactIndex index,Term record,Set<Term> component,Set<Term> seen) {
        if(!seen.add(record))return false;
        boolean found=false;
        for(String role:List.of("hasTarget","hasRelatingTarget","hasRelatedTarget"))for(Term target:values(index,record,role)) {
            found=true;
            try {if(component.contains(face(index,target)))return false;}catch(IllegalArgumentException ex){return false;}
        }
        for(Term dimension:values(index,record,"hasTolerancedDimension")) {
            found=true;if(!separateTargets(index,dimension,component,seen))return false;
        }
        return found;
    }
    private static void supportedFields(PmiFactIndex index,Term record,Set<String> fields) {
        for(Fact fact:index.outgoing(record))if(fact.predicate().startsWith(P)
                &&!fields.contains(fact.predicate().substring(P.length())))throw unsupported("uninterpreted control field "+fact.predicate());
    }
    private static void supportedTypes(PmiFactIndex index,Term record,Set<String> types) {
        for(String type:index.types(record))if(type.startsWith(P)&&!types.contains(type.substring(P.length())))
            throw unsupported("uninterpreted control type "+type);
    }
    private static double checkedGap(PlaneGeometry geometry,Term a,Term b) {
        double result=geometry.signedGap(a.lexical(),b.lexical());
        if(!Double.isFinite(result)||result==0)throw unsupported("nonregular/nonfinite planar gap");return result;
    }
    // Representation comparison only; never used to merge dimensions or inflate deviations.
    private static boolean matches(double a,double b) {
        return Double.isFinite(a)&&Double.isFinite(b)&&Math.abs(a-b)<=1e-7+32*Math.max(Math.ulp(a),Math.ulp(b));
    }
    private static IllegalArgumentException unsupported(String detail) {
        return new IllegalArgumentException("IndeterminateGeometry: unsupported dimensional chain: "+detail);
    }
}
