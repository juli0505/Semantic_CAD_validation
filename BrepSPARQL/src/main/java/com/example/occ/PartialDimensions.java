package com.example.occ;

import java.math.BigDecimal;
import java.util.*;
import static com.example.occ.PmiFactIndex.*;
import static com.example.occ.VtdlmDistance.*;

/** Partial, source-bound dimensional descriptors for the guide's translation/radius model.
 * Bounds are deviations in mm; translations are velocities per mm of the parameter and
 * radial rates convert its size deviation to radius. Missing information is recorded,
 * never interpreted as an explicit zero control. Native geometry must certify directions.
 */
public final class PartialDimensions {
    private PartialDimensions() {}
    public enum Surface { PLANE, CYLINDER, OTHER }
    public record Support(Surface surface, double radiusMm) {}
    public record Direction(Vec vector, boolean assumed, double nominalGapMm) {
        public Direction(Vec vector,boolean assumed) {this(vector,assumed,Double.NaN);}
    }
    public interface GeometryProvider {
        Support support(String faceId);
        Direction locationDirection(String referenceFaceId, String dependentFaceId);
        /** Return the same key only for an established common physical feature. */
        default String featureKey(String faceId) { return faceId; }
    }
    public record Contribution(Parameter parameter, Vec leftTranslation, Vec rightTranslation,
                               double leftRadialRate, double rightRadialRate, boolean assumed) {}
    public record Omission(String record, String reason) {}
    public record Result(List<Contribution> contributions, List<Omission> omissions) {
        public Result { contributions=List.copyOf(contributions); omissions=List.copyOf(omissions); }
    }
    private static final Vec ZERO=new Vec(0,0,0);
    private static final Set<String> DESIGNATIONS=Set.of(P+"refersTo",B+"hasTopologicalTarget",B+"hasTopologicalMember");
    private static final Set<String> FIELDS=Set.of("normalizationStatus","sourceDimensionKind","sourceDirectedLocation",
            "sourceDescription","measurementMethod","measurementDirection","hasQualifier","isBasic","hasTarget","hasRelatingTarget","hasRelatedTarget",
            "hasNominalValue","hasLowerDeviation","hasUpperDeviation","hasLowerLimit","hasToleranceValue","hasUpperLimit","hasTolerancedDimension",
            "sourceKind","hasSourceRecord","hasSourceMeasure","hasSourceNominalMeasure","hasSourceToleranceValue","hasSourceDimensionRepresentation","hasSourceValueFormat");
    record Edge(Term dimension, Set<Term> from, Set<Term> to) {}
    static final class Resolver {
        final PmiFactIndex index; final Term left,right; final GeometryProvider geometry;
        final List<Omission> omissions=new ArrayList<>(); final List<Contribution> result=new ArrayList<>();
        final Map<Term,List<Edge>> incoming=new LinkedHashMap<>();
        final Map<Term,Set<Term>> sizes=new LinkedHashMap<>();
        final Set<Term> malformedSizeFaces=new HashSet<>();
        final Set<Term> malformedLocationFaces=new HashSet<>();
        final Set<Term> planeSizes=new HashSet<>();
        Resolver(PmiFactIndex i,String l,String r,GeometryProvider g) {
            index=i;left=Term.iri(l);right=Term.iri(r);geometry=g;
        }
        void omit(Term n,String reason) { Omission o=new Omission(n.lexical(),reason);if(!omissions.contains(o))omissions.add(o); }
        void discover() {
            for(Term d:index.pmiSubjects()) {
                Set<String> types=index.types(d);
                // A separately named rotation is not a second candidate for a
                // linear location link or a diameter on the same feature.
                if(types.contains(P+"AngularDimension") && !types.contains(P+"LinearDimension")
                        && !types.contains(P+"DiameterDimension") && !types.contains(P+"RadialDimension")) {
                    if(List.of("hasTarget","hasRelatingTarget","hasRelatedTarget").stream()
                            .map(role->looseTargets(d,role)).anyMatch(fs->fs.contains(left)||fs.contains(right)))
                        omit(d,"angular dimension recorded only; orientation held nominal");
                    continue;
                }
                if(types.contains(P+"DimensionalLocation")) {
                    try {
                        Set<Term> from=targets(one(d,"hasRelatingTarget")),to=targets(one(d,"hasRelatedTarget"));
                        require(Collections.disjoint(from,to),"self/cyclic location feature");
                        Edge e=new Edge(d,from,to);
                        for(Term f:to)incoming.computeIfAbsent(f,k->new ArrayList<>()).add(e);
                    } catch(IllegalArgumentException ex) {
                        Set<Term> affected=looseTargets(d,"hasRelatedTarget");malformedLocationFaces.addAll(affected);
                        if(affected.isEmpty()||affected.contains(left)||affected.contains(right))omit(d,ex.getMessage());
                    }
                } else if(types.contains(P+"DimensionalSize")||types.contains(P+"DiameterDimension")||types.contains(P+"RadialDimension")) {
                    try { sizes.put(d,targets(one(d,"hasTarget"))); }
                    catch(IllegalArgumentException ex) {
                        Set<Term> affected=looseTargets(d,"hasTarget");malformedSizeFaces.addAll(affected);
                        if(affected.isEmpty()||affected.contains(left)||affected.contains(right))omit(d,ex.getMessage());
                    }
                }
            }
        }
        Set<Term> looseTargets(Term n,String role) {
            Set<Term> out=new LinkedHashSet<>(),seen=new HashSet<>();Deque<Term> q=new ArrayDeque<>(values(n,role));
            while(!q.isEmpty()) {Term v=q.remove();if(!seen.add(v))continue;
                if(index.types(v).contains(B+"Face"))out.add(v);
                for(Fact f:index.outgoing(v))if(DESIGNATIONS.contains(f.predicate())||f.predicate().equals(B+"hasRelatedAspect"))q.add(f.object());
            }return out;
        }
        Set<Term> targets(Term root) { return targets(root,new HashSet<>()); }
        Set<Term> targets(Term n,Set<Term> active) {
            require(n.resource()&&index.declaredSubjects().contains(n),"dangling target");
            require(active.add(n),"cyclic designation");Set<Term> out=new LinkedHashSet<>();
            if(index.types(n).contains(B+"Face"))out.add(n);
            else for(Fact f:index.outgoing(n)) {
                if(DESIGNATIONS.contains(f.predicate()))out.addAll(targets(f.object(),active));
                else if(f.predicate().equals(B+"hasRelatedAspect")) {
                    List<Term> kinds=index.outgoing(n).stream().filter(x->x.predicate().equals(B+"stepEntityType")).map(Fact::object).toList();
                    require(kinds.size()==1&&Set.of("COMPOSITE_SHAPE_ASPECT","COMPOSITE_GROUP_SHAPE_ASPECT").contains(kinds.get(0).lexical()),"unestablished composite membership");
                    out.addAll(targets(f.object(),active));
                }
            }
            active.remove(n);require(!out.isEmpty(),"no supported face target");return out;
        }
        List<Edge> ancestry(Term operand) {
            List<Edge> path=new ArrayList<>();Set<Term> seen=new HashSet<>();Set<Term> cursor=Set.of(operand);
            while(true) {
                if(cursor.stream().anyMatch(seen::contains)) {omit(operand,"cyclic location ancestry; translation chain omitted");return List.of();}
                seen.addAll(cursor);
                if(cursor.stream().anyMatch(malformedLocationFaces::contains)) {omit(operand,"ambiguous location ancestry");break;}
                Set<Edge> edges=new LinkedHashSet<>();for(Term f:cursor)edges.addAll(incoming.getOrDefault(f,List.of()));
                if(edges.isEmpty())break;
                if(edges.size()!=1) {omit(operand,"multiple incoming location controls require coupled interpretation");break;}
                Edge e=edges.iterator().next();path.add(e);cursor=e.from();
            }
            return path;
        }
        void locations(int maxDepth) {
            if(maxDepth==0)return;
            List<Edge> l=ancestry(left),r=ancestry(right);Set<Edge> shared=new HashSet<>(l);shared.retainAll(r);
            Set<Edge> selected=new LinkedHashSet<>(l.subList(0,Math.min(maxDepth,l.size())));
            selected.addAll(r.subList(0,Math.min(maxDepth,r.size())));
            for(Edge e:selected) {
                // Structural ancestry is inspected beyond the numerical depth solely to
                // recognize common motion. A common parameter must never become one-sided
                // merely because its distance from the operands differs.
                if(shared.contains(e))continue;
                try {
                    require(index.types(e.dimension()).contains(P+"LinearDimension")&&!index.types(e.dimension()).contains(P+"AngularDimension"),"unsupported non-linear location");
                    String kind=one(e.dimension(),"sourceDimensionKind").lexical();
                    require(Set.of("DIMENSIONAL_LOCATION","DIRECTED_DIMENSIONAL_LOCATION").contains(kind),"unknown location source kind");
                    locationSemantics(e);
                    Parameter parameter=bounds(e.dimension(),Kind.DIRECTED_LOCATION);
                    if(parameter==null)continue;
                    Direction direction=direction(e);
                    require(!direction.assumed()||parameter.lowerMm().negate().compareTo(parameter.upperMm())==0,"assumed direction sign cannot orient asymmetric deviations");
                    if(Double.isFinite(direction.nominalGapMm())) {
                        double nominal=DimensionalQuantity.quantity(index,e.dimension(),"hasNominalValue").doubleValue();
                        double gap=Math.abs(direction.nominalGapMm());
                        require(Double.isFinite(nominal)&&Math.abs(nominal-gap)<=1e-7+32*Math.max(Math.ulp(nominal),Math.ulp(gap)),"location nominal does not match established separation");
                    }
                    result.add(new Contribution(parameter,l.contains(e)?direction.vector():ZERO,r.contains(e)?direction.vector():ZERO,0,0,direction.assumed()));
                }catch(IllegalArgumentException ex) {omit(e.dimension(),ex.getMessage());}
            }
            if(l.size()>maxDepth)omit(left,"location ancestry truncated at "+maxDepth+" links");
            if(r.size()>maxDepth)omit(right,"location ancestry truncated at "+maxDepth+" links");
        }
        void locationSemantics(Edge e) {
            Term d=e.dimension();
            require(index.types(d).stream().filter(t->t.startsWith(P)).allMatch(t->Set.of("PMIElement","Dimension","DimensionalCharacteristic","DimensionalLocation","LinearDimension").contains(t.substring(P.length()))),"unsupported location dimension class");
            require(values(d,"hasQualifier").isEmpty(),"unsupported location qualifier");
            List<Term> description=values(d,"sourceDescription");
            List<Term> method=values(d,"measurementMethod");
            require(description.size()<=1&&description.stream().allMatch(v->v.lexical().isEmpty())&&(!description.isEmpty()||!method.isEmpty()),"unknown source dimension description");
            if(method.isEmpty()) {
                List<Term> names=index.outgoing(d).stream().filter(f->f.predicate().equals(B+"identifier")).map(Fact::object).toList();
                require(names.size()==1&&names.get(0).lexical().equals("linear distance"),"source measurement name is not ordinary linear distance");
            } else require(method.size()==1&&method.get(0).equals(Term.iri(P+"PerpendicularPlanarSeparation")),"unsupported projected measurement designation");
            List<Term> directed=values(d,"sourceDirectedLocation");
            require(directed.size()==1&&directed.get(0).kind()==NodeKind.LITERAL&&directed.get(0).datatype().endsWith("#boolean")&&Set.of("true","false","1","0").contains(directed.get(0).lexical()),"missing/ambiguous source direction semantics");
            boolean flag=Set.of("true","1").contains(directed.get(0).lexical());
            require(flag==one(d,"sourceDimensionKind").lexical().equals("DIRECTED_DIMENSIONAL_LOCATION"),"conflicting directed location semantics");
            Set<Term> endpoints=new HashSet<>(e.from());endpoints.addAll(e.to());
            for(Term target:values(d,"hasTarget"))require(endpoints.containsAll(targets(target)),"conflicting location target");
        }
        Direction direction(Edge e) {
            List<Term> explicit=values(e.dimension(),"measurementDirection");
            if(!explicit.isEmpty()) {
                require(explicit.size()==1,"ambiguous measurement direction");Term node=explicit.get(0);
                require(index.types(node).contains(B+"Direction"),"measurement direction is not a source Direction");
                Vec vector=new Vec(component(node,"dx"),component(node,"dy"),component(node,"dz"));
                double norm=Math.hypot(Math.hypot(vector.x(),vector.y()),vector.z());
                require(Double.isFinite(norm)&&norm>0,"invalid source measurement direction");
                return new Direction(vector.times(1/norm),false);
            }
            Direction chosen=null;
            for(Term a:e.from())for(Term b:e.to()) {
                Direction d=geometry.locationDirection(a.lexical(),b.lexical());
                require(d!=null&&d.vector()!=null,"unestablished location direction");
                double norm=Math.hypot(Math.hypot(d.vector().x(),d.vector().y()),d.vector().z());
                require(Double.isFinite(norm)&&Math.abs(norm-1)<1e-10,"location direction must be a unit vector");
                if(chosen==null)chosen=d;
                else require(chosen.vector().x()==d.vector().x()&&chosen.vector().y()==d.vector().y()&&chosen.vector().z()==d.vector().z()&&chosen.assumed()==d.assumed()
                        &&(Double.isNaN(chosen.nominalGapMm())&&Double.isNaN(d.nominalGapMm())||chosen.nominalGapMm()==d.nominalGapMm()),"split feature directions disagree");
            }return chosen;
        }
        double component(Term direction,String name) {
            List<Term> v=index.outgoing(direction).stream().filter(f->f.predicate().equals(B+name)).map(Fact::object).toList();
            require(v.size()==1&&v.get(0).kind()==NodeKind.LITERAL&&v.get(0).language().isEmpty(),"missing/ambiguous direction component");
            require(Set.of("decimal","double","float","integer","string").stream().anyMatch(t->v.get(0).datatype().equals("http://www.w3.org/2001/XMLSchema#"+t)),"unsupported direction component datatype");
            try {double value=Double.parseDouble(v.get(0).lexical());require(Double.isFinite(value),"nonfinite source direction");return value;}
            catch(NumberFormatException ex){throw new IllegalArgumentException("malformed source direction component");}
        }
        void planar() {
            if(left.equals(right))return;
            for(var entry:sizes.entrySet()) {
                Term d=entry.getKey();Set<Term> faces=entry.getValue();
                if(!faces.equals(Set.of(left,right)))continue;
                try {
                    if(geometry.support(left.lexical()).surface()!=Surface.PLANE||geometry.support(right.lexical()).surface()!=Surface.PLANE)continue;
                    planeSizes.add(d);
                    if(result.stream().anyMatch(c->c.parameter().kind()==Kind.DIRECTED_LOCATION))
                        throw new IllegalArgumentException("separate width constraint on this measured pair omitted to avoid adding it to its location chain");
                    require(sizes.values().stream().filter(f->f.equals(faces)).count()==1,"competing planar size controls");
                    require(index.types(d).contains(P+"DimensionalSize")&&index.types(d).stream().filter(t->t.startsWith(P)).allMatch(t->Set.of("PMIElement","Dimension","DimensionalCharacteristic","DimensionalSize","LinearDimension").contains(t.substring(P.length()))),"unsupported planar size class");
                    require(one(d,"sourceDimensionKind").lexical().equals("DIMENSIONAL_SIZE"),"unsupported planar size source kind");
                    List<Term> qualifier=values(d,"hasQualifier");
                    require(qualifier.size()==1&&Set.of("width","thickness","length","linear distance").contains(qualifier.get(0).lexical()),"unsupported planar size qualifier");
                    require(values(d,"measurementDirection").isEmpty(),"planar width needs certified perpendicular separation");
                    Direction direction=geometry.locationDirection(left.lexical(),right.lexical());
                    require(!direction.assumed()&&Double.isFinite(direction.nominalGapMm())&&direction.nominalGapMm()>0,"opposite parallel planes not established");
                    double norm=Math.hypot(Math.hypot(direction.vector().x(),direction.vector().y()),direction.vector().z());
                    require(Math.abs(norm-1)<1e-10,"planar width direction must be a unit vector");
                    double nominal=DimensionalQuantity.quantity(index,d,"hasNominalValue").doubleValue(),gap=direction.nominalGapMm();
                    require(Double.isFinite(nominal)&&Math.abs(nominal-gap)<=1e-7+32*Math.max(Math.ulp(nominal),Math.ulp(gap)),"planar size nominal does not match width");
                    Parameter parameter=bounds(d,Kind.OPPOSITE_PLANE_SIZE);if(parameter==null)continue;
                    require(nominal+parameter.lowerMm().doubleValue()>0,"planar width interval reaches zero");
                    // This is a relative-width derivative only for this exact operand
                    // pair; it does not allocate absolute motion to either source face.
                    result.add(new Contribution(parameter,ZERO,direction.vector(),0,0,false));
                }catch(IllegalArgumentException ex){omit(d,ex.getMessage());}
            }
        }
        void radial() {
            Map<Term,List<Term>> applicable=new LinkedHashMap<>();
            for(Term f:new LinkedHashSet<>(List.of(left,right))) {
                List<Term> ds=sizes.entrySet().stream().filter(e->containsFeature(e.getValue(),f)).map(Map.Entry::getKey).toList();
                applicable.put(f,ds);
            }
            Set<Term> done=new HashSet<>();
            for(var entry:applicable.entrySet()) {
                Term f=entry.getKey();List<Term> ds=entry.getValue();
                try {
                    Support s=geometry.support(f.lexical());if(s.surface()!=Surface.CYLINDER) {
                        for(Term d:ds)if(!planeSizes.contains(d))omit(d,"size descriptor requires an established radial cylinder or explicit plane allocation");continue;
                    }
                    require(Double.isFinite(s.radiusMm())&&s.radiusMm()>0,"invalid analytic cylinder radius");
                    require(!containsFeature(malformedSizeFaces,f),"unresolved size annotation prevents size fallback");
                    if(ds.isEmpty())continue;
                    require(ds.size()==1,"competing radial dimensions");Term d=ds.get(0);if(!done.add(d))continue;
                    Set<Term> faces=sizes.get(d);
                    require(applicable.entrySet().stream().filter(x->containsFeature(faces,x.getKey())).allMatch(x->x.getValue().size()==1),"competing radial dimensions");
                    Set<String> types=index.types(d);boolean diameter=types.contains(P+"DiameterDimension");
                    require(diameter^types.contains(P+"RadialDimension"),"unsupported size dimension");
                    require(types.stream().filter(t->t.startsWith(P)).allMatch(t->Set.of("PMIElement","Dimension","DimensionalCharacteristic","DimensionalSize","DiameterDimension","RadialDimension").contains(t.substring(P.length()))),"unsupported radial dimension class");
                    require(one(d,"sourceDimensionKind").lexical().equals("DIMENSIONAL_SIZE"),"unknown size source kind");
                    for(Term q:values(d,"hasQualifier"))require(q.lexical().equals(diameter?"diameter":"radius"),"unsupported size qualifier");
                    BigDecimal nominal=DimensionalQuantity.quantity(index,d,"hasNominalValue");
                    Parameter parameter=bounds(d,diameter?Kind.DIAMETER_SIZE:Kind.RADIUS_SIZE);if(parameter==null)continue;
                    require(nominal.add(parameter.lowerMm()).signum()>0,"size interval reaches zero radius");
                    BigDecimal low=null, high=null;
                    Set<Term> checkedFaces=new LinkedHashSet<>(faces);
                    for(Term operand:List.of(left,right))if(containsFeature(faces,operand))checkedFaces.add(operand);
                    for(Term target:checkedFaces) {
                        Support support=geometry.support(target.lexical());
                        require(support.surface()==Surface.CYLINDER,"size target is not cylindrical");
                        var measured=BigDecimal.valueOf(support.radiusMm()).multiply(BigDecimal.valueOf(diameter?2:1));
                        require(DimensionalQuantity.matchesSupport(index,target,nominal,measured),"size nominal does not match cylindrical target");
                        // The kernel starts at the represented size. Preserve the absolute design
                        // limits even when the file permits a small discrepancy from the PMI nominal.
                        BigDecimal shift=DimensionalQuantity.close(nominal,measured)?BigDecimal.ZERO:nominal.subtract(measured);
                        var l=parameter.lowerMm().add(shift);var h=parameter.upperMm().add(shift);
                        low=low==null?l:low.max(l);
                        high=high==null?h:high.min(h);
                    }
                    require(low!=null&&low.signum()<=0&&high.signum()>=0,"represented size lies outside the specified design limits");
                    parameter=new Parameter(parameter.id(),parameter.kind(),low,high,parameter.sourceRecords());
                    double rate=diameter?.5:1;
                    result.add(new Contribution(parameter,ZERO,ZERO,containsFeature(faces,left)?rate:0,containsFeature(faces,right)?rate:0,false));
                }catch(IllegalArgumentException ex) {omit(f,ex.getMessage());}
            }
        }
        boolean containsFeature(Set<Term> faces,Term face) {
            if(faces.contains(face))return true;
            String key=geometry.featureKey(face.lexical());
            return key!=null&&faces.stream().anyMatch(f->key.equals(geometry.featureKey(f.lexical())));
        }
        Parameter bounds(Term d,Kind kind) {
            require(values(index.graph(),"dimensionNormalizationProfile").size()==1&&one(index.graph(),"dimensionNormalizationProfile").lexical().equals("pmi-dimensions-1"),"unsupported dimension normalization profile");
            validate(d);
            List<Term> basic=values(d,"isBasic");require(basic.size()<=1,"ambiguous basic flag");
            boolean exact=false;if(!basic.isEmpty()) {
                Term v=basic.get(0);require(v.kind()==NodeKind.LITERAL&&v.datatype().endsWith("#boolean")&&Set.of("true","false","1","0").contains(v.lexical()),"malformed basic flag");
                exact=Set.of("true","1").contains(v.lexical());
            }
            List<Term> tolerances=index.tolerancesFor(d);
            if(exact) {require(tolerances.isEmpty(),"basic dimension has competing tolerance");return null;}
            require(tolerances.size()<=1,"ambiguous tolerance controls");
            BigDecimal nominal=DimensionalQuantity.quantity(index,d,"hasNominalValue");
            Set<String> provenance=new LinkedHashSet<>();provenance.add(d.lexical());
            if(tolerances.isEmpty())return null;
            BigDecimal lo,hi;
            Term t=tolerances.get(0);validate(t);provenance.add(t.lexical());
            require(one(t,"hasTolerancedDimension").equals(d),"ambiguous controlled dimension");
            Set<String> types=index.types(t);
            require(types.contains(P+"SizeTolerance")||types.contains(P+"LimitsTolerance")||types.contains(P+"PlusMinusTolerance"),"unsupported tolerance type (fit/GD&T is recorded only)");
            require(types.stream().filter(x->x.startsWith(P)).allMatch(x->Set.of("SizeTolerance","LimitsTolerance","PlusMinusTolerance","BilateralTolerance","UnilateralTolerance","Tolerance","PMIElement").contains(x.substring(P.length()))),"unsupported tolerance class");
            require(values(t,"hasTarget").isEmpty()&&values(t,"hasRelatingTarget").isEmpty()&&values(t,"hasRelatedTarget").isEmpty(),"tolerance has separate target semantics");
            lo=DimensionalQuantity.quantity(index,t,"hasLowerDeviation");hi=DimensionalQuantity.quantity(index,t,"hasUpperDeviation");
            require(lo.signum()<=0&&hi.signum()>=0,"deviations must contain nominal zero");
            if(!values(t,"hasLowerLimit").isEmpty()||!values(t,"hasUpperLimit").isEmpty()) {
                lo=DimensionalQuantity.verifiedDeviation(DimensionalQuantity.quantity(index,t,"hasLowerLimit"),nominal,lo);
                hi=DimensionalQuantity.verifiedDeviation(DimensionalQuantity.quantity(index,t,"hasUpperLimit"),nominal,hi);
            }
            for(Term n:List.of(d,tolerances.get(0)))for(Fact fact:index.outgoing(n))
                if(fact.object().resource()&&(fact.predicate().contains("Source")||fact.predicate().endsWith("Deviation")||fact.predicate().equals(P+"hasNominalValue")||fact.predicate().equals(P+"measurementDirection")))provenance.add(fact.object().lexical());
            return new Parameter(new ParameterId(index.graph().lexical(),d.kind()+":"+d.lexical()),kind,lo,hi,provenance);
        }
        void validate(Term n) {
            require(one(n,"normalizationStatus").lexical().equals("numbers-normalized"),"source normalization failure");
            for(Fact f:index.outgoing(n))if(f.predicate().startsWith(P))require(FIELDS.contains(f.predicate().substring(P.length())),"unsupported PMI field "+f.predicate());
        }
        void otherControls() {
            Set<Term> relevant=new HashSet<>(List.of(left,right));
            for(Term n:index.pmiSubjects()) {
                boolean unsupported=index.types(n).stream().anyMatch(t->t.startsWith(P)&&(t.endsWith("Tolerance")||t.contains("Datum")||t.equals(P+"AngularDimension")));
                if(!unsupported||!values(n,"hasTolerancedDimension").isEmpty())continue;
                Set<Term> targets=looseTargets(n,"hasTarget");
                if(targets.isEmpty()||!Collections.disjoint(relevant,targets))omit(n,"GD&T/datum or unlocated control recorded only");
            }
        }
        List<Term> values(Term n,String p) {return index.outgoing(n).stream().filter(f->f.predicate().equals(P+p)).map(Fact::object).toList();}
        Term one(Term n,String p) {List<Term> v=values(n,p);require(v.size()==1,"missing/ambiguous "+p);return v.get(0);}
    }
    static Set<Term> sizeFaces(PmiFactIndex index,Term dimension) {
        var resolver=new Resolver(index,dimension.lexical(),dimension.lexical(),null);
        return resolver.targets(resolver.one(dimension,"hasTarget"));
    }

    public static Result resolve(PmiFactIndex index,String left,String right,int maxDepth,GeometryProvider geometry) {
        Objects.requireNonNull(index);Objects.requireNonNull(geometry);
        require(maxDepth>=0,"negative dependency depth");
        require(index.types(Term.iri(left)).contains(B+"Face")&&index.types(Term.iri(right)).contains(B+"Face"),"expected source Face operands");
        Resolver resolver=new Resolver(index,left,right,geometry);
        resolver.discover();resolver.locations(maxDepth);resolver.planar();resolver.radial();resolver.otherControls();return new Result(resolver.result,resolver.omissions);
    }
    private static void require(boolean valid,String message) {if(!valid)throw new IllegalArgumentException(message);}
}
