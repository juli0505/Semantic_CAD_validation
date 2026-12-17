package com.example.occ;

import com.example.pmi.ToleranceInterval;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.math.BigDecimal;
import java.util.*;
import static com.example.occ.PmiFactIndex.*;

/** A deliberately restricted compatible deformation family, not the set of all
 * shapes satisfying dimensional tolerances. One shared x'=Ax+b acts on the whole
 * solid, with ||A-I||_2 <= eta < 1. Hence every trimmed edge length changes by at
 * most eta L. Distances and unoriented planar angles have finite exact formulas
 * in this family. Native lengths and transcendental arithmetic remain numerical.
 */
final class AffineEdgeTolerance {
    private static final ObjectMapper JSON=new ObjectMapper();
    private final GeometryInstance model;
    private ObjectNode status;
    private Boolean sourcePmi;

    AffineEdgeTolerance(GeometryInstance model) {
        this.model=model;
    }
    /** Policy metadata is not semantic source PMI. Any other PMI fact, including
     * unsupported or malformed controls, excludes this fallback globally. */
    static boolean hasSourcePmi(PmiFactIndex index) {
        Set<Term> rules=new HashSet<>();
        for(var f:index.outgoing(index.graph()))if(f.predicate().equals(P+"hasDefaultDimensionRule"))rules.add(f.object());
        Set<String> graphFields=Set.of("dimensionNormalizationProfile","manufacturingProcess","workpieceMaterial","hasDefaultDimensionRule");
        Set<String> ruleFields=Set.of("manufacturingProcess","workpieceMaterial","policySource","defaultHalfWidthMm");
        for(var subject:index.pmiSubjects())for(var f:index.outgoing(subject)) {
            if(f.predicate().startsWith(P)) {
                String local=f.predicate().substring(P.length());
                if(subject.equals(index.graph())&&graphFields.contains(local))continue;
                if(rules.contains(subject)&&ruleFields.contains(local))continue;
                return true;
            }
            if(f.predicate().equals("http://www.w3.org/1999/02/22-rdf-syntax-ns#type")
                    &&f.object().kind()==NodeKind.IRI&&f.object().lexical().startsWith(P))return true;
        }
        return false;
    }
    private ObjectNode reject(String reason) {
        return JSON.createObjectNode().put("applicable",false).put("reason",reason);
    }
    private ObjectNode inspect() {
        if(!model.describe(false).path("sourceCoverage").path("state").asText().equals("complete"))
            return reject("source topology coverage is incomplete or unestablished");
        List<String> faces=new ArrayList<>();Set<String> declaredEdges=new TreeSet<>();
        for(var node:model.pmiFacts().declaredSubjects()) {
            var types=model.pmiFacts().types(node);
            if(types.contains(B+"Face")) {
                if(node.kind()!=NodeKind.IRI||model.find(node.lexical()).isEmpty())return reject("source face is unavailable");
                faces.add(node.lexical());
            }
            if(types.contains(B+"Edge")&&!types.contains(B+"OrientedEdge"))declaredEdges.add(node.lexical());
        }
        if(faces.isEmpty())return reject("no complete source faces");
        Collections.sort(faces);
        ObjectNode result=(ObjectNode)ToleranceMetric.geometry(model,"taAffineEdgeModel",faces.toArray(String[]::new));
        if(!result.path("applicable").asBoolean())return result;
        Set<String> scopedEdges=new TreeSet<>();
        for(var edge:result.required("physicalEdges"))scopedEdges.add(edge.required("id").asText());
        if(!scopedEdges.equals(declaredEdges))return reject("source physical edges extend beyond the one complete solid");
        // Keep the all-edge inventory only for the one-time scope check. A
        // potentially large list must not be repeated in every pair result.
        result.remove("physicalEdges");
        result.put("edgeScope","all physical source edges of the complete solid, plus assembled edge occurrences");
        return result;
    }
    ObjectNode status(DimensionalDefaults defaults) {
        if(sourcePmi==null)sourcePmi=hasSourcePmi(model.pmiFacts());
        if(sourcePmi) {
            if(status==null)status=reject("source PMI present; physical-edge fallback is not combined with partial PMI motions");
            return status;
        }
        if(!Double.isFinite(defaults.halfWidthMm()))return reject("no matching dimensional default policy");
        if(status==null)status=inspect();
        return status;
    }

    static ToleranceInterval interval(double nominal,double eta,boolean angle) {
        if(!Double.isFinite(nominal)||nominal<0||!Double.isFinite(eta)||eta<0||eta>=1
                ||(angle&&nominal>Math.PI/2))throw new IllegalArgumentException("Invalid affine submodel measurement or strain radius");
        if(eta==0||nominal==0)return new ToleranceInterval(nominal,nominal,nominal);
        if(!angle) {
            BigDecimal n=new BigDecimal(nominal),e=new BigDecimal(eta);
            return new ToleranceInterval(ToleranceMetric.endpoint(n.multiply(BigDecimal.ONE.add(e)),true),
                    ToleranceMetric.endpoint(n.multiply(BigDecimal.ONE.subtract(e)),false),nominal);
        }
        double k=(1+eta)/(1-eta),t=Math.tan(nominal/2);
        // Identity is in the family even when eta is below transcendental
        // rounding resolution. Preserve that known inclusion explicitly.
        double lower=Math.min(nominal,2*Math.atan(t/k));
        double upper=Math.max(nominal,Math.min(Math.PI/2,2*Math.atan(k*t)));
        return new ToleranceInterval(upper,lower,nominal);
    }
    GeometryQueryScope.ToleranceResult evaluate(double nominal,boolean angle,int depth,PhysicalEdgeDepth.Window window,
                                               Optional<ToleranceInterval> axial,DimensionalDefaults defaults,boolean freeAngle) {
        if(!status(defaults).path("applicable").asBoolean())return null;
        double eta=depth==0?0:window.symmetricStrain();
        if(!Double.isFinite(eta)||eta<0||eta>=1||!window.details().required("omitted").isEmpty())return null;
        var interval=interval(nominal,eta,angle);
        ObjectNode report=JSON.createObjectNode();
        report.put("method","finite-affine-physical-edge-submodel").put("unit",angle?"rad":"mm")
            .put("coverage","restricted-compatible-deformations").put("maxLocationDepth",depth)
            .put("locationDepthApplies",false).put("defaultBasis",defaults.basis())
            .put("defaultHalfWidthMm",defaults.halfWidthMm()).put("defaultSource",defaults.source())
            .put("process",defaults.process()).put("material",defaults.material())
            .put("deformationModel","one shared x'=Ax+b, spectral norm ||A-I||_2 <= strainRadius < 1")
            .put("allCompatibleShapesCovered",false)
            .put("sourcePmiCheck","no source PMI facts in the captured common graph; source extraction completeness is not certified")
            .put("boundMeaning","exact finite range within the stated affine family; not all shapes satisfying edge tolerances")
            .put("numericalStatus","floating-point evaluation; native geometry uncertainty is not enclosed")
            .put("upper",interval.upper()).put("lower",interval.lower()).put("nominal",nominal);
        var physical=status(defaults).deepCopy().put("strainRadius",eta).put("edgeHalfWidthMm",defaults.halfWidthMm())
                .put("edgeScope","source edges reached within the requested chain depth");
        report.set("physicalEdgeModel",physical);
        report.set("physicalDepth",window.details());
        if(axial.isPresent()){
            var station=axial.get();
            report.put("affineLower",interval.lower()).put("affineUpper",interval.upper())
                .put("axialLower",station.lower()).put("axialUpper",station.upper())
                .put("boundMeaning","range across two alternative motions: affine strain or ordered axial stations");
            interval=new ToleranceInterval(Math.max(interval.upper(),station.upper()),Math.min(interval.lower(),station.lower()),nominal);
            report.put("upper",interval.upper()).put("lower",interval.lower());
        }
        if(freeAngle)report.putObject("lengthPreservingShear")
            .put("scope","source edge lengths alone; no source PMI; outside the bounded strain estimate")
            .put("angularInfimumRad",0.0).put("infimumAttained",false)
            .put("angularMaximumRad",Math.PI/2).put("maximumAttained",true);
        report.putArray("omitted").addObject().put("reason","affine motions outside the strain ball and non-affine compatible deformations are outside this chosen submodel");
        report.putArray("parameters");
        return new GeometryQueryScope.ToleranceResult(interval.lexical(),report.toString());
    }
}
