package com.example.occ;

import com.example.pmi.ToleranceInterval;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import static com.example.occ.PmiFactIndex.*;
import static com.example.occ.VtdlmDistance.Vec;

/** For two perpendicular axes u,v, A^-1 A^-T = I+t(uv'+vu').
 * Every unit normal perpendicular to u or v retains unit length under A^-T.
 * Thus cylinders parallel to either axis retain their circular cross-section and radius.
 * A acts on the entire trimmed geometry. This is one family of compatible motions. */
final class CylinderPreservingShear {
    private final List<Vec> required=new ArrayList<>(2);
    private String unavailable;

    CylinderPreservingShear(PmiFactIndex index,EdgeLengthPolicy.Result design,Function<String,JsonNode> descriptor) {
        try {
            // A scalar attached to an edge may have been excluded from the homogeneous
            // design list. It can still control a location or width under a shear.
            var known=new java.util.HashSet<String>();
            for(var d:design.limits())known.add(d.dimension());
            for(var d:design.omissions())known.add(d.record());
            for(var d:index.pmiSubjects())if(!index.tolerancesFor(d).isEmpty()&&!known.contains(d.lexical())
                    && !index.types(d).contains(P+"AngularDimension"))
                throw new IllegalArgumentException("additional dimensional control outside the verified scalar set: "+d.lexical());
            for(var omitted:design.omissions()) {
                var term=Term.iri(omitted.record());
                var types=index.types(term);
                if(types.contains(P+"AngularDimension"))continue;
                if(!types.contains(P+"DiameterDimension")&&!types.contains(P+"RadialDimension"))
                    throw new IllegalArgumentException("unverified dimensional control: "+omitted.record());
                // Its numerical limits could not be decoded. Keep the actual carrier radius fixed.
                for(var f:PartialDimensions.sizeFaces(index,term)) {
                    var face=descriptor.apply(f.lexical());
                    if(!face.path("kind").asText().equals("cylinder"))
                        throw new IllegalArgumentException("unresolved radial control on a noncylindrical target");
                    addRequired(required,direction(face));
                }
            }
            for(var dim:design.limits()) {
                var term=Term.iri(dim.dimension());
                boolean diameter=index.types(term).contains(P+"DiameterDimension");
                if(!diameter&&!index.types(term).contains(P+"RadialDimension"))
                    throw new IllegalArgumentException("requires a different motion for "+dim.dimension());
                for(var f:PartialDimensions.sizeFaces(index,term)) {
                    var face=descriptor.apply(f.lexical());
                    if(!face.path("kind").asText().equals("cylinder"))
                        throw new IllegalArgumentException("controlled size has no verified circular cylinder");
                    double size=face.required("radius").asDouble()*(diameter?2:1);
                    if(!DimensionalQuantity.close(java.math.BigDecimal.valueOf(size),java.math.BigDecimal.valueOf(dim.nominalMm()))
                            && (size<dim.nominalMm()+dim.lowerDeviationMm()||size>dim.nominalMm()+dim.upperDeviationMm()))
                        throw new IllegalArgumentException("source cylinder lies outside the specified size limits");
                    addRequired(required,direction(face));
                }
            }
        } catch(IllegalArgumentException ex) {unavailable=ex.getMessage();}
    }
    private static Vec direction(JsonNode face) {
        var d=face.has("normal")?face.get("normal"):face.get("axis");
        return d==null?null:new Vec(d.get(0).asDouble(),d.get(1).asDouble(),d.get(2).asDouble()).unit();
    }
    private static boolean same(Vec a,Vec b) {return a.minus(b).norm()==0 || a.minus(b.times(-1)).norm()==0;}
    static boolean perpendicular(Vec a, Vec b) {
        // Test the stored binary components without rounding a product to zero.
        return new java.math.BigDecimal(a.x()).multiply(new java.math.BigDecimal(b.x()))
            .add(new java.math.BigDecimal(a.y()).multiply(new java.math.BigDecimal(b.y())))
            .add(new java.math.BigDecimal(a.z()).multiply(new java.math.BigDecimal(b.z()))).signum()==0;
    }
    private static double dot(Vec a,Vec b) {return a.dot(b).doubleValue();}
    private static void addRequired(List<Vec> axes,Vec d) {
        if(axes.stream().anyMatch(a->same(a,d)))return;
        if(axes.size()==2||axes.stream().anyMatch(a->!perpendicular(a,d)))
            throw new IllegalArgumentException("cylinder axes require another deformation family");
        axes.add(d);
    }
    private static Vec moved(Vec x,Vec u,Vec v,double t,boolean normal) {
        double a=dot(x,u),b=dot(x,v),s=Math.sqrt((1-t)*(1+t));
        // B=A^-T sends u to u and v to t*u+s*v. A sends u to u-t/s*v and v to v/s.
        return normal?x.minus(u.times(-t*b)).minus(v.times((1-s)*b))
                :x.minus(v.times((t*a+(s-1)*b)/s));
    }
    ToleranceInterval include(ToleranceInterval previous,PhysicalEdgeDepth.Window window,boolean angle,
                              JsonNode pair,JsonNode left,JsonNode right,ObjectNode report) {
        var info=report.putObject("shear").put("evaluated",false);
        if(unavailable!=null) { info.put("reason",unavailable);return previous; }
        double eta=window.symmetricStrain();
        if(window.selected().isEmpty()||!window.details().required("omitted").isEmpty()||!Double.isFinite(eta)||eta<=0) {
            info.put("reason","selected edges supply no positive verified strain allowance");return previous;
        }
        var axes=new ArrayList<>(required);
        Vec x=direction(left),y=direction(right);
        // Keep queried cylinders circular, including ones with assumed size tolerances.
        try {
            for(var face:List.of(left,right))if(face.has("axis"))addRequired(axes,direction(face));
        } catch(IllegalArgumentException ex) {info.put("reason",ex.getMessage());return previous;}
        // One established basis per unordered pair, independent of operand order.
        var candidates=new ArrayList<Vec>();
        if(x!=null)candidates.add(x);
        if(y!=null)candidates.add(y);
        candidates.sort(java.util.Comparator.comparingDouble(Vec::x).thenComparingDouble(Vec::y).thenComparingDouble(Vec::z));
        for(Vec d:candidates)if(axes.size()<2&&axes.stream().allMatch(a->perpendicular(a,d)))axes.add(d);
        if(axes.size()!=2){info.put("reason","no second perpendicular direction established");return previous;}
        Vec u=axes.get(0),v=axes.get(1);
        // Maximum stretch 1/sqrt(1-|t|) <= 1+eta; minimum stretch >= 1-eta.
        double t=-Math.expm1(-2*Math.log1p(eta));
        if(!(t>0&&t<1)){info.put("reason","finite invertible parameter range unavailable");return previous;}
        double nominal=previous.nominal(),lo=nominal,hi=nominal;
        if(angle){
            if(x==null||y==null){info.put("reason","angular carrier unavailable");return previous;}
            boolean nx=left.has("normal"),ny=right.has("normal");
            for(double s:new double[]{-t,t}){
                Vec a=moved(x,u,v,s,nx).unit(),b=moved(y,u,v,s,ny).unit();
                double cos=Math.min(1,Math.abs(dot(a,b)));
                double sin=new Vec(a.y()*b.z()-a.z()*b.y(),a.z()*b.x()-a.x()*b.z(),a.x()*b.y()-a.y()*b.x()).norm();
                double value=nx==ny?Math.atan2(sin,cos):Math.atan2(cos,sin);
                lo=Math.min(lo,value);hi=Math.max(hi,value);
            }
            info.put("method","finite angles at nominal and both parameter endpoints");
        }else if(nominal>0){
            double min=Double.POSITIVE_INFINITY,max=Double.NEGATIVE_INFINITY;
            for(var witness:pair.required("witnesses")) {
                if(!witness.has("direction")){info.put("reason","missing unit direction");return previous;}
                var n=witness.required("direction");
                Vec q=new Vec(n.get(0).asDouble(),n.get(1).asDouble(),n.get(2).asDouble()).unit();
                double rate=-nominal*dot(q,u)*dot(q,v);
                min=Math.min(min,rate);max=Math.max(max,rate);
            }
            if(!Double.isFinite(min)||max-min>128*Math.ulp(Math.max(1,Math.max(Math.abs(min),Math.abs(max))))) {
                info.put("reason","no common sensitivity at the returned closest points");return previous;
            }
            double rate=min+(max-min)/2;
            lo=Math.max(0,nominal-Math.abs(rate)*t);hi=nominal+Math.abs(rate)*t;
            info.put("method","first-order trimmed distance").put("sensitivityMm",rate)
                .put("directionEvidence",pair.path("directionCertificate").asText("agreement at returned OCCT witnesses only"));
        } else info.put("method","common affine image preserves contact");
        info.put("evaluated",true).put("maxAbsParameter",t).put("lower",lo).put("upper",hi)
            .put("scope","selected source edge lengths and verified scalar design controls; angular PMI and GD&T omitted");
        return new ToleranceInterval(Math.max(previous.upper(),hi),Math.min(previous.lower(),lo),nominal);
    }
}
