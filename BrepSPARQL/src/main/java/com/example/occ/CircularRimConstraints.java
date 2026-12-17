package com.example.occ;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.math.BigDecimal;
import java.math.MathContext;
import java.math.RoundingMode;
import java.util.*;
import java.util.function.Function;
import static com.example.occ.PmiFactIndex.*;
import static com.example.occ.VtdlmDistance.*;

/** Local fixed-UV circular-rim length constraints on the already selected DLM
 * radius parameters. Does not establish compatibility of the rest of the model.
 * Explicit/ambiguous edge controls are reported and never replaced by a default.
 */
final class CircularRimConstraints {
    private static final ObjectMapper JSON=new ObjectMapper();
    private static final Set<String> TARGETS=Set.of(P+"hasTarget",P+"hasRelatingTarget",P+"hasRelatedTarget",B+"hasTopologicalTarget");
    private static final Set<String> MAPPINGS=Set.of(P+"refersTo",B+"hasTopologicalTarget",B+"hasTopologicalMember",B+"hasRelatedAspect",B+"refersToEdge");
    private static final Set<String> CONTROL_TYPES=Set.of("Dimension","DimensionalCharacteristic","DimensionalSize","DimensionalLocation", "LinearDimension","AngularDimension","DiameterDimension","RadialDimension");
    private final PmiFactIndex index;
    private final Function<String,JsonNode> geometry;
    private final Map<String,JsonNode> descriptors=new HashMap<>();
    private Map<String,List<String>> edgeControls;
    private final List<String> unresolvedControls=new ArrayList<>();
    record Result(List<PartialDimensions.Contribution> contributions,Map<ParameterId,Parameter> original,ObjectNode report) {}
    CircularRimConstraints(GeometryInstance model) {this(model.pmiFacts(),id->ToleranceMetric.geometry(model,"taCircularRims",id));}
    CircularRimConstraints(PmiFactIndex index,Function<String,JsonNode> geometry) {this.index=index;this.geometry=geometry;}

    private static final class Scope {final Set<String> edges=new HashSet<>();boolean unresolved=false,hasTarget=false;}
    private void targets(Term node,Scope scope,Set<Term> active) {
        if(!node.resource()||!index.declaredSubjects().contains(node)||!active.add(node)){scope.unresolved=true;return;}
        var types=index.types(node);
        if(types.contains(B+"Edge")&&!types.contains(B+"OrientedEdge"))scope.edges.add(node.lexical());
        else if(types.stream().anyMatch(t->Set.of(B+"Face",B+"Solid",B+"ClosedShell",B+"OpenShell",B+"Vertex").contains(t))) {
            // A face size is not an explicit length annotation on every boundary
            // edge. Never descend from a separately targeted face into its edges.
        } else {
            boolean mapped=false;
            for(var f:index.outgoing(node))if(MAPPINGS.contains(f.predicate())){mapped=true;targets(f.object(),scope,active);}
            if(!mapped)scope.unresolved=true;
        }
        active.remove(node);
    }
    private void control(Term node,Scope scope,Set<Term> active) {
        if(!node.resource()||!index.declaredSubjects().contains(node)||!active.add(node)){scope.unresolved=true;return;}
        for(var f:index.outgoing(node)) {
            if(TARGETS.contains(f.predicate())){scope.hasTarget=true;targets(f.object(),scope,new HashSet<>());}
            else if(f.predicate().equals(P+"hasTolerancedDimension"))control(f.object(),scope,active);
        }
        active.remove(node);
    }
    private void discoverControls() {
        if(edgeControls!=null)return;
        edgeControls=new HashMap<>();
        for(var record:index.pmiSubjects()) {
            boolean controlType=index.types(record).stream().filter(t->t.startsWith(P)).map(t->t.substring(P.length()))
                    .anyMatch(t->CONTROL_TYPES.contains(t)||t.endsWith("Tolerance"));
            boolean hasRole=index.outgoing(record).stream().anyMatch(f->TARGETS.contains(f.predicate())||f.predicate().equals(P+"hasTolerancedDimension"));
            if(!controlType&&!hasRole)continue;
            Scope scope=new Scope();control(record,scope,new HashSet<>());
            for(String edge:scope.edges)edgeControls.computeIfAbsent(edge,k->new ArrayList<>()).add(record.lexical());
            if((scope.unresolved||!scope.hasTarget)&&couldControlArcLength(record,new HashSet<>()))unresolvedControls.add(record.lexical());
        }
    }
    private boolean couldControlArcLength(Term record,Set<Term> active) {
        if(!active.add(record))return true;
        var types=index.types(record);
        var dimensions=index.outgoing(record).stream().filter(f->f.predicate().equals(P+"hasTolerancedDimension")).map(Fact::object).toList();
        if(!dimensions.isEmpty())return dimensions.stream().anyMatch(d->couldControlArcLength(d,new HashSet<>(active)));
        // Specific physical quantity wins over inferred generic Dimension/PMI
        // superclasses. Angular, radius, diameter and GD&T are not arclength.
        if(types.contains(P+"AngularDimension")||types.contains(P+"DiameterDimension")||types.contains(P+"RadialDimension")
                ||types.contains(P+"DimensionalLocation")||types.contains(P+"GeometricTolerance")||types.contains(P+"CompositeTolerance"))return false;
        Set<String> geometric=Set.of("PositionTolerance","FlatnessTolerance","StraightnessTolerance","CircularityTolerance", "RoundnessTolerance",
                "CylindricityTolerance","LineProfileTolerance","SurfaceProfileTolerance","AngularityTolerance","PerpendicularityTolerance",
                "ParallelismTolerance","ConcentricityTolerance","SymmetryTolerance","CircularRunoutTolerance","TotalRunoutTolerance");
        if(types.stream().anyMatch(t->t.startsWith(P)&&geometric.contains(t.substring(P.length()))))return false;
        for(var f:index.outgoing(record))if(f.predicate().equals(P+"hasQualifier")
                &&Set.of("diameter","radius","angle").contains(f.object().lexical()))return false;
        return types.stream().anyMatch(t->t.startsWith(P)&&(CONTROL_TYPES.contains(t.substring(P.length()))||t.endsWith("Tolerance")));
    }
    List<String> blockingControls(String edge) {
        discoverControls();var blocked=new TreeSet<>(unresolvedControls);blocked.addAll(edgeControls.getOrDefault(edge,List.of()));return List.copyOf(blocked);
    }
    Result apply(String left,String right,List<PartialDimensions.Contribution> source,double halfWidthMm) {
        return apply(left,right,source,halfWidthMm,true);
    }
    Result apply(String left,String right,List<PartialDimensions.Contribution> source,double halfWidthMm,boolean enabled) {
        var defaults=DimensionalDefaults.UNSPECIFIED;
        var policy=new EdgeLengthPolicy(index,new DimensionalDefaults(halfWidthMm,defaults.basis(),defaults.process(),defaults.material(),defaults.source()));
        return apply(left,right,source,policy,enabled);
    }
    Result apply(String left,String right,List<PartialDimensions.Contribution> source,EdgeLengthPolicy policy,boolean enabled) {
        ObjectNode report=JSON.createObjectNode().put("scope","queried cylindrical faces' verified source circular rims only")
            .put("model","fixed UV trims; local radius motion; other edges and whole-shape compatibility unestablished")
            .put("allPhysicalEdgesConstrained",false).put("edgeControlPolicy","supported explicit arclength bounds take precedence; unsupported or unresolved edge controls are omitted, never replaced by defaults");
        var used=report.putArray("constraints");var omitted=report.putArray("omitted");
        Map<ParameterId,Parameter> originals=new HashMap<>();for(var c:source)originals.put(c.parameter().id(),c.parameter());
        if(!enabled) {
            report.put("appliedConstraintCount",0).put("enabled",false);
            return new Result(source,Map.copyOf(originals),report);
        }
        double halfWidthMm=policy.defaults().halfWidthMm();
        if(Double.isFinite(halfWidthMm))report.put("defaultEdgeHalfWidthMm",halfWidthMm);
        String[] faces={left,right};JsonNode[] rims=new JsonNode[2];
        int[] radialCount=new int[2];
        for(var c:source){if(c.leftRadialRate()!=0)radialCount[0]++;if(c.rightRadialRate()!=0)radialCount[1]++;}
        for(int side=0;side<2;side++)if(radialCount[side]>0) {
            rims[side]=descriptors.computeIfAbsent(faces[side],geometry);
            for(var item:rims[side].path("omittedEdges"))omitted.addObject().put("faceId",faces[side]).set("edge",item);
            if(!rims[side].path("applicable").asBoolean())omitted.addObject().put("faceId",faces[side])
                    .put("reason",rims[side].path("reason").asText("no established circular rim"));
        }
        Set<String> shared=new HashSet<>();
        if(rims[0]!=null&&rims[1]!=null) {
            for(var e:rims[0].path("rims"))shared.add(e.path("edgeId").asText());
            Set<String> other=new HashSet<>();for(var e:rims[1].path("rims"))other.add(e.path("edgeId").asText());shared.retainAll(other);
        }
        boolean sharedMotion=source.stream().allMatch(c->c.leftRadialRate()==c.rightRadialRate());
        List<PartialDimensions.Contribution> effective=new ArrayList<>();
        for(var contribution:source) {
            var p=contribution.parameter();BigDecimal lo=p.lowerMm(),hi=p.upperMm();
            double[] rates={contribution.leftRadialRate(),contribution.rightRadialRate()};
            for(int side=0;side<2;side++)if(rates[side]!=0&&rims[side]!=null) {
                if(radialCount[side]!=1){omitted.addObject().put("faceId",faces[side]).put("reason","multiple radius parameters require a coupled feasible set");continue;}
                for(var edge:rims[side].path("rims")) {
                    String id=edge.required("edgeId").asText();
                    var limit=policy.edge(id,edge.path("lengthMm").asDouble(Double.NaN));
                    if(!limit.supported()) {
                        var row=omitted.addObject().put("edgeId",id).put("reason",limit.reason());
                        row.set("controls",JSON.valueToTree(limit.sources()));continue;
                    }
                    if(shared.contains(id)&&!sharedMotion){omitted.addObject().put("edgeId",id).put("reason","shared physical rim has incompatible independent radius motions");continue;}
                    double sweep=edge.required("arcSweepRad").doubleValue();
                    if(!Double.isFinite(sweep)||sweep<=0||!Double.isFinite(rates[side])){
                        omitted.addObject().put("edgeId",id).put("reason","nonfinite circular length sensitivity");continue;
                    }
                    double radius=edge.required("radiusMm").doubleValue(),length=edge.required("lengthMm").doubleValue();
                    if(!Double.isFinite(radius)||radius<=0||!Double.isFinite(length)||length<=0){
                        omitted.addObject().put("edgeId",id).put("reason","invalid source edge length or cylinder radius");continue;
                    }
                    BigDecimal s=new BigDecimal(sweep),r=new BigDecimal(radius);
                    BigDecimal offset=new BigDecimal(length).subtract(r.multiply(s));
                    BigDecimal denominator=s.multiply(new BigDecimal(rates[side]));
                    BigDecimal a=offset.add(BigDecimal.valueOf(limit.lowerDeviationMm())),b=offset.add(BigDecimal.valueOf(limit.upperDeviationMm()));
                    if(denominator.signum()<0){var swap=a;a=b;b=swap;}
                    BigDecimal localLo=a.divide(denominator,new MathContext(34,RoundingMode.CEILING));
                    BigDecimal localHi=b.divide(denominator,new MathContext(34,RoundingMode.FLOOR));
                    lo=lo.max(localLo);hi=hi.min(localHi);
                    used.addObject().put("edgeId",id).put("faceId",faces[side]).put("parameterId",p.id().id())
                        .put("arcSweepRad",sweep).put("radiusRate",rates[side])
                        .put("edgeLowerDeviationMm",limit.lowerDeviationMm()).put("edgeUpperDeviationMm",limit.upperDeviationMm())
                        .put("originalEdgeLengthMm",length).put("nominalChartLengthResidualMm",r.multiply(s).subtract(new BigDecimal(length)))
                        .put("parameterLowerDeviationMm",localLo).put("parameterUpperDeviationMm",localHi)
                        .put("correspondence",edge.path("correspondence").asText()).put("basis",limit.basis())
                        .set("sources",JSON.valueToTree(limit.sources()));
                }
            }
            if(lo.compareTo(hi)>0)throw new IllegalArgumentException("Empty intersection of source radius interval and verified local rim limits");
            var constrained=new Parameter(p.id(),p.kind(),lo,hi,p.sourceRecords());
            effective.add(new PartialDimensions.Contribution(constrained,contribution.leftTranslation(),contribution.rightTranslation(),
                    contribution.leftRadialRate(),contribution.rightRadialRate(),contribution.assumed()));
        }
        report.put("appliedConstraintCount",used.size());
        return new Result(List.copyOf(effective),Map.copyOf(originals),report);
    }
}
