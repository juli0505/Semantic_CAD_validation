package com.example.occ;

import com.example.pmi.ToleranceInterval;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.math.BigDecimal;
import java.util.*;
import java.util.function.Function;

/** At a normal section of two planes, tilt out of the section affects their angle
 * only at second order. The three edge lengths determine the in-plane derivative. */
final class TriangleSectionAngle {
    private static final double ANGULAR = 1e-12; // OCCT Precision::Angular(), radians

    record Effect(String dimension, double lower, double upper, BigDecimal slope) {}
    record Estimate(ToleranceInterval interval, List<Effect> effects) {}

    static Optional<Estimate> estimate(PhysicalEdgeDepth.Section section,
            Map<String,EdgeLengthPolicy.Limit> selected,double nominal) {
        double scale=Math.max(section.opposite(),Math.max(section.first(),section.second()));
        double a=section.opposite()/scale,b=section.first()/scale,c=section.second()/scale;
        double[] sides={a,b,c};
        Arrays.sort(sides);
        double x=sides[2],y=sides[1],z=sides[0];
        if(!(z>x-y))return Optional.empty();
        double fourArea=Math.sqrt((x+(y+z))*(z-(x-y))*(z+(x-y))*(x+(y-z)));
        double sin=fourArea/(2*b*c),cos=((b-a)*(b+a)+c*c)/(2*b*c);
        if(!(sin>ANGULAR))return Optional.empty();
        // Check consistency in the units of the source vertices. An error in
        // a measured side bounds the closing chord error by the same amount.
        double beta=cos<0?Math.PI-nominal:nominal;
        double chord=Math.hypot(b-c,2*Math.sqrt(b*c)*Math.sin(beta/2));
        if(Math.abs(chord-a)>section.closureResolutionMm()/scale+32*Math.ulp(1.0))
            return Optional.empty();
        double denominator=b*c*sin*scale;
        double sign=Math.copySign(1,cos);
        double[] slopes={sign*a/denominator,-sign*Math.fma(-c,cos,b)/denominator,
                         -sign*Math.fma(-b,cos,c)/denominator};
        var terms=new TreeMap<String,Effect>();
        for(int i=0;i<3;i++){
            var limit=selected.get(section.edges().get(i));
            if(limit==null||limit.dimension()==null)continue; // No term at the requested depth.
            if(!Double.isFinite(slopes[i]))return Optional.empty();
            var previous=terms.get(limit.dimension());
            if(previous!=null && (previous.lower()!=limit.lowerDeviationMm()||
                    previous.upper()!=limit.upperDeviationMm()))return Optional.empty();
            var slope=new BigDecimal(slopes[i]);
            if(previous!=null)slope=slope.add(previous.slope());
            terms.put(limit.dimension(),new Effect(limit.dimension(),limit.lowerDeviationMm(),
                    limit.upperDeviationMm(),slope));
        }
        if(terms.isEmpty())return Optional.empty();
        // The triangle inequalities must hold throughout the parameter box.
        // Each inequality is affine, so checking its at most eight corners suffices.
        var ids=List.copyOf(terms.keySet());
        for(int mask=0;mask<(1<<ids.size());mask++){
            double[] lengths={section.opposite(),section.first(),section.second()};
            for(int i=0;i<3;i++){
                var limit=selected.get(section.edges().get(i));
                if(limit==null||limit.dimension()==null)continue;
                lengths[i]+=(mask & (1<<ids.indexOf(limit.dimension())))==0
                        ?limit.lowerDeviationMm():limit.upperDeviationMm();
            }
            Arrays.sort(lengths);
            if(!(lengths[0]>lengths[2]-lengths[1]))
                throw new IllegalArgumentException("The selected tolerances do not give independent regular triangle lengths throughout their box");
        }
        BigDecimal lower=new BigDecimal(nominal),upper=lower;
        for(var term:terms.values()){
            var lo=term.slope().multiply(BigDecimal.valueOf(term.lower()));
            var hi=term.slope().multiply(BigDecimal.valueOf(term.upper()));
            lower=lower.add(lo.min(hi));upper=upper.add(lo.max(hi));
        }
        if(Math.abs(cos)<=ANGULAR && lower.compareTo(upper)!=0)
            throw new IllegalArgumentException("Unoriented plane angle has no resolved derivative at a right angle");
        return Optional.of(new Estimate(new ToleranceInterval(ToleranceMetric.endpoint(upper,true),
                ToleranceMetric.endpoint(lower,false),nominal),List.copyOf(terms.values())));
    }

    private static boolean normalTo(JsonNode cap,JsonNode plane) {
        if(!"plane".equals(plane.path("kind").asText()))return false;
        var n=cap.required("normal");var p=plane.required("normal");
        double dot=0;
        for(int i=0;i<3;i++)dot=Math.fma(n.get(i).doubleValue(),p.get(i).doubleValue(),dot);
        return Math.abs(dot)<=ANGULAR;
    }

    static Optional<ToleranceInterval> evaluate(List<PhysicalEdgeDepth.Section> sections,
            PhysicalEdgeDepth.Window window, JsonNode left,JsonNode right,
            Function<String,JsonNode> descriptor,double nominal,ObjectNode report) {
        double lower=Double.NEGATIVE_INFINITY,upper=Double.POSITIVE_INFINITY;
        var evidence=report.arrayNode();
        var eligible=new ArrayList<PhysicalEdgeDepth.Section>();
        for(var section:sections){
            var cap=descriptor.apply(section.face());
            if(!normalTo(cap,left)||!normalTo(cap,right)){
                report.withArray("omitted").addObject().put("source",section.face())
                        .put("reason","triangle plane is not normal to both operand planes within OCCT angular precision");
                continue;
            }
            eligible.add(section);
        }
        // A section with omitted lengths describes only a conditional motion.
        // It must not narrow a second section by treating those lengths as fixed.
        if(eligible.size()>1){
            eligible.removeIf(s->!window.selected().keySet().containsAll(s.edges()));
            if(eligible.isEmpty()){
                report.withArray("omitted").addObject().put("reason","multiple triangular sections with incomplete length controls");
                return Optional.empty();
            }
        }
        for(var section:eligible){
            var estimate=estimate(section,window.selected(),nominal);
            if(estimate.isEmpty())continue;
            var interval=estimate.get().interval();
            // Each section constrains the same scalar angle. Intersection gives
            // necessary bounds; multiple sections need not attain them jointly.
            lower=Math.max(lower,interval.lower());upper=Math.min(upper,interval.upper());
            var item=evidence.addObject().put("face",section.face()).put("lower",interval.lower())
                    .put("upper",interval.upper());
            var edges=item.putArray("edgesOppositeAndIncident");
            section.edges().forEach(edges::add);
            var omitted=item.putArray("edgesWithoutSelectedTolerance");
            section.edges().stream().filter(e->!window.selected().containsKey(e)).forEach(omitted::add);
            var parameters=item.putArray("parameters");
            for(var p:estimate.get().effects())
                parameters.addObject().put("id",p.dimension()).put("kind","EDGE_ARCLENGTH")
                        .put("sensitivity",p.slope()).put("lowerDeviationMm",p.lower()).put("upperDeviationMm",p.upper());
        }
        if(evidence.isEmpty())return Optional.empty();
        report.set("sections",evidence);
        report.put("method","first-order angle from triangular sections").put("angularModel","nominal normal section of planar carriers")
                .put("coverage","local section constraints").put("jointAttainmentEstablished",false);
        if(evidence.size()==1){
            var parameters=evidence.get(0).required("parameters");
            report.set("parameters",parameters);
            int influential=0;
            for(var p:parameters)if(p.required("sensitivity").decimalValue().signum()!=0
                    && (p.get("lowerDeviationMm").asDouble()!=0||p.get("upperDeviationMm").asDouble()!=0))influential++;
            report.put("influentialParameters",influential);
        }
        return Optional.of(new ToleranceInterval(upper,lower,nominal));
    }
}
