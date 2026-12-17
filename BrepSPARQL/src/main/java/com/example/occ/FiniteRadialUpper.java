package com.example.occ;

import com.fasterxml.jackson.databind.JsonNode;
import java.util.ArrayList;
import java.util.List;
import java.util.OptionalDouble;
import static com.example.occ.VtdlmDistance.Vec;

/** Upper bound for the minimum distance when only cylinder sizes vary at fixed UV trims. */
final class FiniteRadialUpper {
    private FiniteRadialUpper() {}
    private static Vec read(JsonNode object,String name) {
        var v=object.required(name);
        return new Vec(v.required(0).asDouble(),v.required(1).asDouble(),v.required(2).asDouble());
    }

    private static Vec radial(JsonNode support,Vec point) {
        var axis=read(support,"axis").unit();
        var origin=read(support,"origin");
        var offset=point.minus(origin);
        var radiusVector=offset.minus(axis.times(offset.dot(axis).doubleValue()));
        double radius=support.required("radius").asDouble(),actual=radiusVector.norm();
        // A vertex accepted by OCCT's shape tolerance need not lie on this carrier.
        // Use it as a moving cylinder point only to coordinate roundoff.
        double scale=Math.max(radius,Math.max(point.norm(),origin.norm()));
        if(actual==0 || Math.abs(actual-radius)>64*Math.ulp(scale))return null;
        return radiusVector.unit();
    }

    static OptionalDouble evaluate(JsonNode pair,List<PartialDimensions.Contribution> terms) {
        if(terms.isEmpty() || terms.size()>2 || !pair.path("witnessStatus").asText().equals("resolved"))
            return OptionalDouble.empty();
        var left=pair.required("left");
        var right=pair.required("right");
        if(!"cylinder".equals(left.path("kind").asText()) || !"cylinder".equals(right.path("kind").asText()))
            return OptionalDouble.empty();
        double minLeft=left.required("radius").asDouble(), minRight=right.required("radius").asDouble();
        for(var t:terms) {
            if(t.rightTranslation().minus(t.leftTranslation()).norm()!=0 ||
                    (t.leftRadialRate()==0 && t.rightRadialRate()==0))return OptionalDouble.empty();
            double lo=t.parameter().lowerMm().doubleValue(),hi=t.parameter().upperMm().doubleValue();
            minLeft+=Math.min(t.leftRadialRate()*lo,t.leftRadialRate()*hi);
            minRight+=Math.min(t.rightRadialRate()*lo,t.rightRadialRate()*hi);
        }
        if(!(minLeft>0 && minRight>0))return OptionalDouble.empty();
        double best=Double.POSITIVE_INFINITY;
        for(var witness:pair.required("witnesses")) {
            Vec a=read(witness,"pointLeft"),b=read(witness,"pointRight");
            Vec u=radial(left,a),v=radial(right,b);
            if(u==null || v==null)continue;
            // These same two material points exist at every admitted radius. Their
            // separation vector is affine in the source parameters, so its norm
            // attains its maximum over the parameter box at a corner.
            List<Vec> corners=List.of(b.minus(a));
            for(var t:terms) {
                var rate=v.times(t.rightRadialRate()).minus(u.times(t.leftRadialRate()));
                List<Vec> next=new ArrayList<>(2*corners.size());
                for(var chord:corners) {
                    next.add(chord.minus(rate.times(-t.parameter().lowerMm().doubleValue())));
                    next.add(chord.minus(rate.times(-t.parameter().upperMm().doubleValue())));
                }
                corners=next;
            }
            double maximum=corners.stream().mapToDouble(Vec::norm).max().orElseThrow();
            best=Math.min(best,maximum);
        }
        return Double.isFinite(best)?OptionalDouble.of(Math.max(pair.required("nominal").asDouble(),best))
                :OptionalDouble.empty();
    }
}
