package com.example.occ;

import com.example.pmi.ToleranceInterval;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.math.BigDecimal;
import java.util.*;
import static com.example.occ.VtdlmDistance.Vec;

/** Estimates from the dimensional tolerances specified in the geometry literal. */
final class ToleranceEstimate implements PartialDimensions.GeometryProvider {
    private static final ObjectMapper JSON=new ObjectMapper();
    private final GeometryInstance model;
    private final CircularRimConstraints circularRims;
    private EdgeLengthPolicy edgePolicy;
    private double edgeHalfWidthMm;
    private final PlanarAngularLocation angularLocations;
    private PhysicalEdgeDepth edgeDepth;
    private CylinderPreservingShear shear;
    private Boolean polyhedron;
    private final Map<String,JsonNode> supports=new HashMap<>();
    // Depth sweeps and the numerical/detail calls reuse the same native solve.
    // Keep only the most recent pair so long queries do not retain all solver witnesses.
    private String lastLeft,lastRight;
    private boolean lastAngle;
    private JsonNode pair;
    private int lastDepth=-1;
    private GeometryQueryScope.ToleranceResult lastResult;
    ToleranceEstimate(GeometryInstance model) {
        this.model=model;
        circularRims=new CircularRimConstraints(model);
        edgePolicy=new EdgeLengthPolicy(model.pmiFacts(),DimensionalDefaults.UNSPECIFIED);
        angularLocations=new PlanarAngularLocation(model.pmiFacts());
    }
    private JsonNode descriptor(String id) {
        return supports.computeIfAbsent(id,key->ToleranceMetric.geometry(model,"taFaceDescriptor",key));
    }
    private boolean singlePlanarPolyhedron(){
        if(polyhedron==null)
            polyhedron=ToleranceMetric.geometry(model,"taAffineEdgeModel",edgeDepth.faces).required("applicable").asBoolean();
        return polyhedron;
    }
    private static Vec vector(JsonNode node,String key) {
        var v=node.required(key);
        if(!v.isArray()||v.size()!=3)throw new IllegalArgumentException("Invalid native vector "+key);
        return new Vec(v.get(0).doubleValue(),v.get(1).doubleValue(),v.get(2).doubleValue());
    }
    @Override public PartialDimensions.Support support(String id) {
        JsonNode node=descriptor(id);
        var type=switch(node.required("kind").asText()){
            case "plane" -> PartialDimensions.Surface.PLANE;
            case "cylinder" -> PartialDimensions.Surface.CYLINDER;
            default -> PartialDimensions.Surface.OTHER;
        };
        return new PartialDimensions.Support(type,node.path("radius").asDouble(Double.NaN));
    }
    private static Vec cross(Vec a, Vec b) {
        return new Vec(a.y()*b.z()-a.z()*b.y(),a.z()*b.x()-a.x()*b.z(),a.x()*b.y()-a.y()*b.x());
    }
    @Override public PartialDimensions.Direction locationDirection(String from,String to) {
        JsonNode a=descriptor(from), b=descriptor(to);
        if(!a.has("origin")||!b.has("origin"))throw new IllegalArgumentException("location support has no established direction");
        Vec delta=vector(b,"origin").minus(vector(a,"origin"));
        boolean pa=a.has("normal"), pb=b.has("normal");
        Vec da=vector(a,pa?"normal":"axis").unit(),db=vector(b,pb?"normal":"axis").unit();
        // A near-singular or nonparallel carrier pair does not establish a source
        // measuring direction from an arbitrary surface chart origin.
        double roundoff=32*Math.ulp(1.0);
        if(!pa&&!pb) {
            if(cross(da,db).norm()>roundoff)throw new IllegalArgumentException("nonparallel axes have no established location direction");
            Vec radial=delta.minus(da.times(delta.dot(da).doubleValue()));
            if(radial.norm()<=1e-7)throw new IllegalArgumentException("coincident axes do not determine a translation direction");
            return new PartialDimensions.Direction(radial.unit(),false,radial.norm());
        }
        boolean measurable=pa&&pb ? cross(da,db).norm()<=roundoff : Math.abs(da.dot(db).doubleValue())<=roundoff;
        if(!measurable) {
            // Guide p.4 permits an assumed translation perpendicular to the dependent
            // plane. It supplies a direction axis only. The caller must handle the
            // unknown sign of an asymmetric source interval.
            if(pb)return new PartialDimensions.Direction(db,true,Double.NaN);
            throw new IllegalArgumentException("no unique perpendicular direction on dependent nonplanar feature");
        }
        Vec normal=pa?da:db;
        double gap=delta.dot(normal).doubleValue();
        if(Math.abs(gap)<=1e-7)throw new IllegalArgumentException("zero signed location gap");
        return new PartialDimensions.Direction(normal.times(Math.signum(gap)),false,Math.abs(gap));
    }
    GeometryQueryScope.ToleranceResult evaluate(GeometryInstance.ObjectRef a,GeometryInstance.ObjectRef b,boolean angle,int depth,double width) {
        if(!"Face".equals(a.kind())||!"Face".equals(b.kind()))throw new IllegalArgumentException("Tolerance-aware metrics require two faces");
        if(!model.preservesDimensionIdentity)throw new IllegalArgumentException("Legacy literal may have merged dimensions; reconvert source");
        if(width!=edgeHalfWidthMm) {
            var defaults=width==0 ? DimensionalDefaults.UNSPECIFIED
                    : new DimensionalDefaults(width,"query-default","","","SPARQL argument (mm)");
            edgePolicy=new EdgeLengthPolicy(model.pmiFacts(),defaults);
            if(edgeDepth!=null)edgeDepth.changePolicy(edgePolicy);
            edgeHalfWidthMm=width;
            lastResult=null;
        }
        if(!a.id().equals(lastLeft)||!b.id().equals(lastRight)||angle!=lastAngle) {
            JsonNode measured=ToleranceMetric.geometry(model,angle?"minAngle":"taApproxDistanceGeometry",a.id(),b.id());
            if(!angle){supports.put(a.id(),measured.required("left"));supports.put(b.id(),measured.required("right"));}
            pair=measured;lastLeft=a.id();lastRight=b.id();lastAngle=angle;lastResult=null;
        } else if(lastDepth==depth&&lastResult!=null)return lastResult;
        double nominal=pair.required(angle?"value":"nominal").doubleValue();
        if(!Double.isFinite(nominal)||nominal<0)throw new IllegalArgumentException("No finite nominal measurement");
        if(edgeDepth==null)edgeDepth=new PhysicalEdgeDepth(model,edgePolicy);
        var window=edgeDepth.window(a.id(),b.id(),depth);
        var dimensions=PartialDimensions.resolve(model.pmiFacts(),a.id(),b.id(),depth,this);
        var rimLimits=circularRims.apply(a.id(),b.id(),dimensions.contributions(),edgePolicy,depth>0);
        dimensions=new PartialDimensions.Result(rimLimits.contributions(),dimensions.omissions());
        ObjectNode report=JSON.createObjectNode();
        report.put("method","partial-first-order-DLM").put("unit",angle?"rad":"mm").put("maxLocationDepth",depth);
        report.putObject("physicalEdgeModel").put("applicable",false).put("reason",width==0
                ?"no blanket edge-length tolerance assumed":"edge constraints evaluated for supported motions within the selected depth");
        report.set("physicalEdgeScope",rimLimits.report());
        report.set("physicalDepth",window.details());
        report.put("allCompatibleShapesCovered",false);
        report.put("defaultBasis",edgePolicy.defaults().basis());
        if(width==0)report.put("missingToleranceContribution",0);
        else report.put("defaultEdgeHalfWidthMm",width);
        var omitted=report.putArray("omitted");
        boolean onlyAssumedEdges=width>0 && window.selected().values().stream().allMatch(e->e.basis().equals("query-default"));
        var angular=angle && (!window.usable() || onlyAssumedEdges) && depth>0
                && support(a.id()).surface()==PartialDimensions.Surface.PLANE
                && support(b.id()).surface()==PartialDimensions.Surface.PLANE
                ? angularLocations.measure(a.id(),b.id(),nominal) : Optional.<PlanarAngularLocation.Measured>empty();
        for(var item:dimensions.omissions()){
            if(angular.isPresent() && item.record().equals(angular.get().dimension().lexical())) continue;
            omitted.addObject().put("source",item.record()).put("reason",item.reason());
        }
        if(angular.isPresent()) {
            var measured=angular.get();
            report.put("angularModel","specified planar angular location").put("coverage","direct dimension")
                    .put("source",measured.dimension().lexical()).put("sensitivity",measured.sensitivity());
            return finish(depth,measured.interval(),report);
        }
        boolean directionFixed=true;
        if(angle) {
            directionFixed=support(a.id()).surface()!=PartialDimensions.Surface.OTHER && support(b.id()).surface()!=PartialDimensions.Surface.OTHER;
            report.put("angularModel","fixed orientations; rotations excluded");
            if(!directionFixed)omitted.addObject().put("reason","angle sensitivity of these supports is unavailable");
        } else {
            report.set("witnessStatus",pair.required("witnessStatus"));
            report.put("witnessCount",pair.required("witnesses").size());
            report.put("witnessCoverage","returned OCCT extrema only");
            if(pair.has("directionCertificate"))report.set("directionCertificate",pair.get("directionCertificate"));
            if(pair.required("witnesses").isEmpty())omitted.addObject().put("reason",pair.required("witnessStatus").asText());
        }
        if(!angle&&((!window.usable()&&window.selected().isEmpty()) || onlyAssumedEdges)
                &&dimensions.omissions().stream().anyMatch(o->CoupledPlanarGap.resolvedOmission(o.reason()))) {
            var coupled=CoupledPlanarGap.evaluate(model.pmiFacts(),a.id(),b.id(),depth,this,
                    (from,to)->ToleranceMetric.geometry(model,"taApproxDistanceGeometry",from,to),pair,dimensions);
            if(coupled.isPresent()) {
                coupled.get().describe(report);
                // These two omissions have been resolved by the simultaneous
                // constraints, while unrelated unsupported controls stay visible.
                for(int i=omitted.size()-1;i>=0;i--) {
                    String reason=omitted.get(i).path("reason").asText();
                    if(CoupledPlanarGap.resolvedOmission(reason))omitted.remove(i);
                }
                return finish(depth,coupled.get().interval(),report);
            }
        }
        BigDecimal lower=new BigDecimal(nominal),upper=lower;
        var used=report.putArray("parameters");
        int influential=0;
        for(var contribution:dimensions.contributions()) {
            var parameter=contribution.parameter();
            Optional<BigDecimal> rate=angle ? (directionFixed ? Optional.of(BigDecimal.ZERO) : Optional.empty())
                    : sensitivity(pair.required("witnesses"),contribution);
            if(rate.isEmpty()) {
                omitted.addObject().put("source",parameter.id().id()).put("reason","missing direction or incompatible sensitivities at returned minima");
                continue;
            }
            BigDecimal s=rate.get(), v=s.multiply(parameter.lowerMm()),w=s.multiply(parameter.upperMm());
            lower=lower.add(v.min(w));upper=upper.add(v.max(w));
            if(v.signum()!=0||w.signum()!=0)influential++;
            var item=used.addObject().put("id",parameter.id().id()).put("kind",parameter.kind().name())
                    .put("lowerDeviationMm",parameter.lowerMm()).put("upperDeviationMm",parameter.upperMm())
                    .put("sensitivity",s).put("assumed",contribution.assumed());
            var original=rimLimits.original().get(parameter.id());
            item.put("originalLowerDeviationMm",original.lowerMm()).put("originalUpperDeviationMm",original.upperMm())
                    .put("effectiveLowerDeviationMm",parameter.lowerMm()).put("effectiveUpperDeviationMm",parameter.upperMm());
            item.set("sources",JSON.valueToTree(new TreeSet<>(parameter.sourceRecords())));
        }
        var interval=new ToleranceInterval(ToleranceMetric.endpoint(upper,true),ToleranceMetric.endpoint(lower,false),nominal);
        if(angle && depth>0 && directionFixed){
            var sections=edgeDepth.sections(a.id(),b.id(),window);
            if(!sections.isEmpty()){
                var sectionAngle=TriangleSectionAngle.evaluate(sections,window,descriptor(a.id()),descriptor(b.id()),
                        this::descriptor,nominal,report);
                if(sectionAngle.isPresent())return finish(depth,sectionAngle.get(),report);
            }
        }
        if(!angle && used.size()==dimensions.contributions().size()) {
            var finite=FinitePlaneTranslation.evaluate(pair,dimensions.contributions());
            if(finite.isPresent()) {
                interval=finite.get();
                report.put("method","finite-normal-translation-of-trimmed-planes");
            } else {
                var radialUpper=FiniteRadialUpper.evaluate(pair,dimensions.contributions());
                if(radialUpper.isPresent()) {
                    interval=new ToleranceInterval(radialUpper.getAsDouble(),interval.lower(),nominal);
                    report.put("upperMethod","finite fixed-UV cylinder witness bound")
                            .put("lowerMethod","first-order DLM");
                }
            }
        }
        boolean hasScale=window.usable() && depth>0;
        if(hasScale){
            var scale=window.similarity(nominal,angle);
            report.put("dimensionalLower",interval.lower()).put("dimensionalUpper",interval.upper())
                .put("similarityLower",scale.lower()).put("similarityUpper",scale.upper())
                .put("combination","extrema over alternative dimensional motion and common positive scale; simultaneous independent motions unestablished");
            interval=new ToleranceInterval(Math.max(interval.upper(),scale.upper()),Math.min(interval.lower(),scale.lower()),nominal);
        }
        boolean hasShear=false;
        boolean hasAxial=false;
        if(!angle && depth>0){
            var axial=edgeDepth.axialDistance(a.id(),b.id(),pair,window,this::singlePlanarPolyhedron,report);
            if(axial.isPresent()){
                hasAxial=true;
                var span=axial.get();
                if(span.lower()<interval.lower())report.put("lowerMethod","first-order axial strain");
                if(span.upper()>interval.upper())report.put("upperMethod","first-order axial strain");
                interval=new ToleranceInterval(Math.max(interval.upper(),span.upper()),Math.min(interval.lower(),span.lower()),nominal);
                report.put("combination","extrema over alternative dimensional, scale and axial motions");
            }
        }
        if(depth>0&&!window.selected().isEmpty()) {
            if(shear==null)shear=new CylinderPreservingShear(model.pmiFacts(),edgeDepth.designLimits(),id->{
                if(model.find(id).isEmpty())throw new IllegalArgumentException("source size target is unavailable: "+id);
                return descriptor(id);
            });
            var before=interval;
            interval=shear.include(before,window,angle,pair,descriptor(a.id()),descriptor(b.id()),report);
            hasShear=report.path("shear").path("evaluated").asBoolean();
            if(hasShear) {
                report.put("beforeShearLower",before.lower()).put("beforeShearUpper",before.upper())
                    .put("combination","extrema over alternative supported motions, including cylinder-preserving shear");
                if(angle)report.put("angularModel","fixed orientations for dimensional translations; transformed carriers for shear");
                if(interval.upper()>before.upper())report.put("upperMethod",report.path("shear").path("method").asText());
                if(interval.lower()<before.lower())report.put("lowerMethod",report.path("shear").path("method").asText());
            }
        }
        report.put("coverage",used.isEmpty()?(hasAxial?"source-edge-axial-strain":hasShear?"source-edge-shear":hasScale?"source-edge-similarity":"nominal-only"):"selected-dimensional-parameters")
                .put("influentialParameters",influential);
        return finish(depth,interval,report);
    }

    private GeometryQueryScope.ToleranceResult finish(int depth,ToleranceInterval interval,ObjectNode report){
        report.put("upper",interval.upper()).put("lower",interval.lower()).put("nominal",interval.nominal());
        lastDepth=depth;lastResult=new GeometryQueryScope.ToleranceResult(interval.lexical(),report.toString());
        return lastResult;
    }
    // A single linear coefficient exists only when the returned minimizers agree.
    // Combine the two endpoint effects BEFORE deciding whether a shared parameter is ambiguous.
    private static Optional<BigDecimal> sensitivity(JsonNode witnesses,PartialDimensions.Contribution c) {
        Vec translation=c.rightTranslation().minus(c.leftTranslation());
        BigDecimal min=null,max=null;
        for(var witness:witnesses) {
            if(!witness.has("direction"))return Optional.empty();
            BigDecimal s=vector(witness,"direction").dot(translation);
            if(c.leftRadialRate()!=0) {
                if(!witness.has("radiusDerivativeLeft"))return Optional.empty();
                s=s.add(BigDecimal.valueOf(witness.get("radiusDerivativeLeft").doubleValue()).multiply(BigDecimal.valueOf(c.leftRadialRate())));
            }
            if(c.rightRadialRate()!=0) {
                if(!witness.has("radiusDerivativeRight"))return Optional.empty();
                s=s.add(BigDecimal.valueOf(witness.get("radiusDerivativeRight").doubleValue()).multiply(BigDecimal.valueOf(c.rightRadialRate())));
            }
            min=min==null?s:min.min(s);max=max==null?s:max.max(s);
        }
        if(min==null || max.subtract(min).doubleValue()>128*Math.ulp(Math.max(1,Math.max(min.abs().doubleValue(),max.abs().doubleValue()))))
            return Optional.empty();
        return Optional.of(min.add(max).divide(BigDecimal.valueOf(2)));
    }
}
