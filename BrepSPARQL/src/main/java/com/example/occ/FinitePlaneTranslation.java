package com.example.occ;

import com.fasterxml.jackson.databind.JsonNode;
import com.example.pmi.ToleranceInterval;
import java.math.BigDecimal;
import java.util.List;
import java.util.Optional;
import static com.example.occ.VtdlmDistance.Vec;

/** Under normal translation the projections of the two trimmed planar sets stay fixed. */
final class FinitePlaneTranslation {
    private FinitePlaneTranslation() {}

    private static Vec read(JsonNode object, String field) {
        JsonNode v=object.required(field);
        return new Vec(v.required(0).asDouble(),v.required(1).asDouble(),v.required(2).asDouble());
    }

    private static boolean sameProduct(double a,double b,double c,double d) {
        return new BigDecimal(a).multiply(new BigDecimal(b))
                .compareTo(new BigDecimal(c).multiply(new BigDecimal(d)))==0;
    }

    private static boolean collinear(Vec a,Vec b) {
        return sameProduct(a.x(),b.y(),a.y(),b.x()) && sameProduct(a.x(),b.z(),a.z(),b.x())
                && sameProduct(a.y(),b.z(),a.z(),b.y());
    }

    static Optional<ToleranceInterval> evaluate(JsonNode pair,List<PartialDimensions.Contribution> terms) {
        if(terms.isEmpty() || !pair.path("left").has("normal") || !pair.path("right").has("normal")
                || !pair.path("witnessStatus").asText().equals("resolved"))return Optional.empty();
        Vec normal=read(pair.get("left"),"normal");
        if(!collinear(normal,read(pair.get("right"),"normal")))return Optional.empty();
        Vec unit=normal.unit();
        BigDecimal lower=BigDecimal.ZERO,upper=BigDecimal.ZERO;
        double lateralRounding=0;
        for(var term:terms) {
            Vec motion=term.rightTranslation().minus(term.leftTranslation());
            if(term.leftRadialRate()!=0 || term.rightRadialRate()!=0
                    || !(collinear(normal,motion) || collinear(unit,motion)))
                return Optional.empty();
            var rate=unit.dot(motion);
            var a=rate.multiply(term.parameter().lowerMm());
            var b=rate.multiply(term.parameter().upperMm());
            lower=lower.add(a.min(b)); upper=upper.add(a.max(b));
            // The producer normalizes a source direction before multiplying by its
            // sign. Bound the tiny transverse component left by that normalization.
            double transverse=motion.minus(unit.times(rate.doubleValue())).norm();
            lateralRounding+=transverse*Math.max(term.parameter().lowerMm().abs().doubleValue(),
                    term.parameter().upperMm().abs().doubleValue());
        }
        if(lower.signum()==0 && upper.signum()==0)return Optional.empty();
        JsonNode witness=pair.required("witnesses").required(0);
        Vec chord=read(witness,"pointRight").minus(read(witness,"pointLeft"));
        double height=unit.dot(chord).doubleValue();
        double lateral=new Vec(unit.y()*chord.z()-unit.z()*chord.y(),unit.z()*chord.x()-unit.x()*chord.z(),
                unit.x()*chord.y()-unit.y()*chord.x()).norm();
        double a=height+lower.doubleValue(), b=height+upper.doubleValue();
        double nearest=a>0?a:(b<0?-b:0);
        double nominal=pair.required("nominal").doubleValue();
        if(lateral==0 && nearest>0)return Optional.empty(); // Linear on this branch.
        // Keep the public nominal even when the kernel rounds the witness chord differently.
        return Optional.of(new ToleranceInterval(Math.max(nominal,Math.hypot(lateral,Math.max(Math.abs(a),Math.abs(b)))+lateralRounding),
                Math.min(nominal,Math.max(0,Math.hypot(lateral,nearest)-lateralRounding)),nominal));
    }
}
