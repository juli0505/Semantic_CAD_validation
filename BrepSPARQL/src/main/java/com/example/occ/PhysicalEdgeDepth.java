package com.example.occ;

import com.example.pmi.ToleranceInterval;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.util.*;
import static com.example.occ.PmiFactIndex.*;

/** Source topology determines depth. OCCT supplies only the length belonging to a selected ID. */
final class PhysicalEdgeDepth {
    private static final ObjectMapper JSON = new ObjectMapper();
    private static final Set<String> BOUNDS = Set.of(B+"hasBound", B+"hasOuterBound");
    private final PmiFactIndex index;
    private EdgeLengthPolicy policy;
    private final Map<String,Set<String>> vertices = new HashMap<>(), incident = new HashMap<>(), seeds = new HashMap<>();
    private final Map<String,JsonNode> measured = new HashMap<>();
    private final Set<String> triangles=new HashSet<>(), completeFaces=new HashSet<>();
    private final Map<String,EdgeLengthPolicy.Limit> limits = new HashMap<>();
    private final EdgeLengthPolicy.Result design;
    EdgeLengthPolicy.Result designLimits() { return design; }
    final String[] faces;
    private String previousLeft, previousRight;
    private int previousDepth;
    private Window previous;

    PhysicalEdgeDepth(GeometryInstance model, EdgeLengthPolicy policy) {
        this.index=model.pmiFacts();
        this.policy=policy;
        this.design=policy.designLimits();
        var faceIds=new TreeSet<String>();
        var available=model.objects().keySet();
        for(var node:index.declaredSubjects()) {
            var types=index.types(node);
            if(types.contains(B+"Face") && available.contains(node.lexical())) faceIds.add(node.lexical());
            if(!types.contains(B+"Edge") || types.contains(B+"OrientedEdge")) continue;
            Set<String> ends=targets(Set.of(node.lexical()),Set.of(B+"startVertex",B+"endVertex"));
            vertices.put(node.lexical(),ends);
            for(String v:ends) incident.computeIfAbsent(v,unused->new HashSet<>()).add(node.lexical());
        }
        faces=faceIds.toArray(String[]::new);
        if(faces.length>0) {
            var descriptor=ToleranceMetric.geometry(model,"taPhysicalEdgeModel",faces);
            for(var edge:descriptor.required("physicalEdges")) measured.put(edge.required("id").asText(),edge);
            for(var face:descriptor.required("faces")){
                String id=face.required("id").asText();
                if(face.path("complete").asBoolean())completeFaces.add(id);
                if(face.path("planarTriangle").asBoolean())triangles.add(id);
            }
        }
    }

    void changePolicy(EdgeLengthPolicy updated) {
        policy=updated;
        limits.clear();
        previous=null;
    }

    private Set<String> targets(Set<String> subjects,Set<String> predicates) {
        Set<String> objects=new HashSet<>();
        for(String id:subjects) for(var fact:index.outgoing(Term.iri(id)))
            if(predicates.contains(fact.predicate()) && fact.object().resource()) objects.add(fact.object().lexical());
        return objects;
    }

    private Set<String> boundary(String face) {
        return seeds.computeIfAbsent(face,id->{
            var bounds=targets(Set.of(id),BOUNDS);
            var loops=targets(bounds,Set.of(B+"hasLoop"));
            var uses=targets(loops,Set.of(B+"hasOrientedEdge"));
            return targets(uses,Set.of(B+"refersToEdge"));
        });
    }

    record Section(String face, List<String> edges, double opposite, double first, double second,double closureResolutionMm) {}

    List<Section> sections(String left,String right,Window window) {
        if(window.selected().isEmpty()||triangles.isEmpty()||!completeFaces.contains(left)
                ||!completeFaces.contains(right)||left.equals(right))return List.of();
        Set<String> first=boundary(left),second=boundary(right),candidates=new TreeSet<>();
        for(String edge:first){
            var row=measured.get(edge);
            if(row!=null)
                for(var face:row.path("faceIds"))if(triangles.contains(face.asText()))candidates.add(face.asText());
        }
        var result=new ArrayList<Section>();
        for(String cap:candidates){
            if(cap.equals(left)||cap.equals(right))continue;
            String[] ids=new String[3];
            for(String edge:boundary(cap)){
                boolean onFirst=first.contains(edge),onSecond=second.contains(edge);
                int slot=onFirst?1:onSecond?2:0;
                var row=measured.get(edge);
                if((onFirst&&onSecond)||ids[slot]!=null||row==null||!row.path("valid").asBoolean())break;
                ids[slot]=edge;
            }
            if(Arrays.stream(ids).anyMatch(Objects::isNull))continue;
            if(Arrays.stream(ids).noneMatch(window.selected()::containsKey))continue;
            // A stable order also fixes floating-point evaluation on operand reversal.
            if(ids[1].compareTo(ids[2])>0){String swap=ids[1];ids[1]=ids[2];ids[2]=swap;}
            double resolution=Arrays.stream(ids).mapToDouble(id->measured.get(id).required("endpointResolutionMm").doubleValue()).sum();
            result.add(new Section(cap,List.of(ids),length(ids[0]),length(ids[1]),length(ids[2]),resolution));
        }
        return result;
    }

    private double length(String id){return measured.get(id).required("lengthMm").doubleValue();}

    private Set<String> faceVertices(String face){
        Set<String> result=new HashSet<>();
        for(String edge:boundary(face))result.addAll(vertices.getOrDefault(edge,Set.of()));
        return result;
    }

    /** A single axial strain changes a straight edge by L (u dot n)^2 per
     * unit strain. Restrict it by every selected arclength on the polyhedron. */
    Optional<ToleranceInterval> axialDistance(String left,String right,JsonNode pair,Window window,
            java.util.function.BooleanSupplier polyhedron,ObjectNode report){
        if(window.selected().isEmpty()||!design.limits().isEmpty()||!design.omissions().isEmpty()
                ||!completeFaces.contains(left)||!completeFaces.contains(right))return Optional.empty();
        var a=pair.required("left");var b=pair.required("right");
        if(!a.has("normal")||!b.has("normal"))return Optional.empty();
        double nominal=pair.required("nominal").doubleValue();
        if(!(nominal>0))return Optional.empty();
        var n=direction(a.required("normal"));
        if(!parallel(n,direction(b.required("normal"))))return Optional.empty();
        var leftEnds=faceVertices(left);var rightEnds=faceVertices(right);
        if(!Collections.disjoint(leftEnds,rightEnds))return Optional.empty();
        double lo=Double.NEGATIVE_INFINITY,hi=Double.POSITIVE_INFINITY;
        var rates=new HashMap<String,Double>();
        String span=null;
        for(var entry:window.selected().entrySet()){
            String id=entry.getKey();
            var limit=entry.getValue();
            var edge=measured.get(id);
            if(!edge.has("lineDirection")||limit.dimension()==null)return Optional.empty();
            var u=direction(edge.required("lineDirection"));
            double length=length(id);
            var ends=vertices.get(id);
            boolean spans=ends!=null&&!Collections.disjoint(ends,leftEnds)&&!Collections.disjoint(ends,rightEnds)
                    &&parallel(n,u)&&Math.abs(length-nominal)<=edge.required("endpointResolutionMm").doubleValue()+32*Math.ulp(nominal);
            if(spans&&(span==null||id.compareTo(span)<0))span=id;
            double dot=n.dot(u).doubleValue();
            double rate=spans?length:boundary(left).contains(id)||boundary(right).contains(id)?0:length*dot*dot;
            Double previous=rates.putIfAbsent(limit.dimension(),rate);
            if(previous!=null && previous.doubleValue()!=rate){lo=0;hi=0;}
            if(rate>0){
                lo=Math.max(lo,limit.lowerDeviationMm()/rate);hi=Math.min(hi,limit.upperDeviationMm()/rate);
            }
        }
        if(span==null||!(lo>-1)||!Double.isFinite(hi)||!polyhedron.getAsBoolean())return Optional.empty();
        // The source spanning edge provides an overlapping trim witness. For
        // this motion their normal separation has derivative equal to the gap.
        var result=new ToleranceInterval(Math.fma(nominal,hi,nominal),Math.fma(nominal,lo,nominal),nominal);
        report.putObject("axialStrain").put("sourceSpanningEdge",span).put("lowerRelativeStrain",lo)
                .put("upperRelativeStrain",hi).put("lower",result.lower()).put("upper",result.upper())
                .put("scope","first-order uniaxial stretch of one planar polyhedron; selected straight-edge length constraints");
        return Optional.of(result);
    }

    private static VtdlmDistance.Vec direction(JsonNode n){
        return new VtdlmDistance.Vec(n.get(0).doubleValue(),n.get(1).doubleValue(),n.get(2).doubleValue());
    }
    private static boolean parallel(VtdlmDistance.Vec a,VtdlmDistance.Vec b){
        return Math.min(a.minus(b).norm(),a.minus(b.times(-1)).norm())<=1e-12;
    }

    record Window(ObjectNode details,Map<String,EdgeLengthPolicy.Limit> selected,
                  double lowerStrain,double upperStrain,double symmetricStrain,boolean usable) {
        ToleranceInterval similarity(double nominal,boolean angle) {
            if(angle||nominal==0) return new ToleranceInterval(nominal,nominal,nominal);
            return new ToleranceInterval(Math.fma(upperStrain,nominal,nominal),
                    Math.fma(lowerStrain,nominal,nominal),nominal);
        }
    }

    Window window(String left,String right,int k) {
        if(k<0) throw new IllegalArgumentException("Negative edge depth");
        if(previous!=null && previousDepth==k && left.equals(previousLeft) && right.equals(previousRight))return previous;
        ObjectNode info=JSON.createObjectNode().put("maxEdgesFromOperand",k);
        var layers=info.putArray("layers");
        var omissions=info.putArray("omitted");
        var seen=new HashSet<String>();
        var front=new TreeSet<>(boundary(left));
        front.addAll(boundary(right));
        Map<String,EdgeLengthPolicy.Limit> selected=new LinkedHashMap<>();
        double lo=Double.NEGATIVE_INFINITY,hi=Double.POSITIVE_INFINITY;
        for(int layer=0;layer<k && !front.isEmpty();layer++){
            layers.add(JSON.valueToTree(front));
            seen.addAll(front);
            Set<String> next=new TreeSet<>();
            for(String id:front) {
                if(layer+1<k) for(String vertex:vertices.getOrDefault(id,Set.of()))
                    next.addAll(incident.getOrDefault(vertex,Set.of()));
                JsonNode edge=measured.get(id);
                if(edge==null || !edge.path("valid").asBoolean()){
                    omissions.addObject().put("edge",id).put("reason",edge==null?"no source arclength":edge.path("reason").asText());
                    continue;
                }
                double length=edge.required("lengthMm").doubleValue();
                if(length==0) continue; // a degenerate edge stays degenerate under a similarity
                var limit=limits.computeIfAbsent(id,key->policy.edge(key,length));
                if(!limit.supported()){
                    var omission=omissions.addObject().put("edge",id).put("reason",limit.reason());
                    omission.set("sources",JSON.valueToTree(limit.sources()));
                    continue;
                }
                selected.put(id,limit);
                lo=Math.max(lo,limit.lowerDeviationMm()/length);
                hi=Math.min(hi,limit.upperDeviationMm()/length);
            }
            next.removeAll(seen);
            front=new TreeSet<>(next);
        }
        double symmetric=Math.min(-lo,hi);
        // A common scale acts on every declared homogeneous scalar design quantity.
        // Edge-specific controls enter exclusively through the selected source edges.
        for(var d:design.limits()) {
            lo=Math.max(lo,d.lowerDeviationMm()/d.nominalMm());
            hi=Math.min(hi,d.upperDeviationMm()/d.nominalMm());
        }
        boolean usable=!selected.isEmpty() && Double.isFinite(lo) && Double.isFinite(hi) && lo<=0 && lo>-1 && hi>=0;
        info.put("selectedCount",seen.size()).put("usedLengthCount",selected.size())
            .put("scalarDesignLimits",design.limits().size()).put("omittedScalarDesignControls",design.omissions().size())
            .put("similarityApplicable",usable);
        if(usable)info.put("lowerRelativeScaleChange",lo).put("upperRelativeScaleChange",hi);
        previous=new Window(info,Map.copyOf(selected),lo,hi,symmetric,usable);
        previousLeft=left;previousRight=right;previousDepth=k;
        return previous;
    }
}
