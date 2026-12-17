package com.example.occ;

import java.math.BigDecimal;
import java.util.*;
import static com.example.occ.PmiFactIndex.*;
import static com.example.occ.DimensionalQuantity.*;

/** Source adapter for the explicitly limited independent radial-size model with fixed axes.
 * Native callers must separately certify the cylindrical surfaces and regular measurement branch.
 * This does not claim complete manufacturing PMI coverage or infer missing tolerances as zero.
 */
final class RadialDimensions {
    private RadialDimensions() {}
    record Pair(VtdlmDistance.Parameter left, VtdlmDistance.Parameter right) {}
    private static final String X="http://www.w3.org/2001/XMLSchema#";
    private static final Set<String> DESIGNATIONS=Set.of(P+"refersTo",B+"hasTopologicalTarget",B+"hasTopologicalMember");
    private static final Set<String> TARGETS=Set.of(P+"hasTarget",P+"hasRelatingTarget",P+"hasRelatedTarget",B+"hasTopologicalTarget");

    static Pair resolve(PmiFactIndex index,String left,String right,double radiusLeft,double radiusRight) {
        require(Double.isFinite(radiusLeft)&&radiusLeft>0&&Double.isFinite(radiusRight)&&radiusRight>0,"invalid native radii");
        Term l=Term.iri(left),r=Term.iri(right);
        require(index.types(l).contains(B+"Face")&&index.types(r).contains(B+"Face"),"expected RDF faces");
        require(string(one(index,index.graph(),"dimensionNormalizationProfile")).equals("pmi-dimensions-1"),"unsupported normalization profile");
        Map<Term,VtdlmDistance.Parameter> selected=new HashMap<>();
        Set<Term> dimensions=new HashSet<>();
        for(Term node:index.pmiSubjects()) {
            if(node.equals(index.graph())||!control(index,node))continue;
            List<Term> ds=values(index,node,"hasTolerancedDimension");
            require(ds.size()<=1,"ambiguous toleranced dimension");
            Term dimension=ds.isEmpty()?node:ds.get(0);
            Set<Term> faces=targets(index,dimension,new HashSet<>());
            require(!faces.isEmpty(),"unlocated source control "+node.lexical());
            boolean relevant=faces.contains(l)||faces.contains(r);
            if(!relevant)continue;
            require(faces.stream().allMatch(f->f.equals(l)||f.equals(r)),"radial designation includes unevaluated faces");
            if(ds.isEmpty()) {
                // Dimension itself is checked once its controlling tolerance is encountered.
                require(radial(index,dimension),"unsupported relevant control "+node.lexical());
                dimensions.add(dimension);continue;
            }
            require(radial(index,dimension),"unsupported relevant dimension");
            require(index.outgoing(node).stream().noneMatch(f->TARGETS.contains(f.predicate())),"tolerance has a separate ambiguous target");
            boolean diameter=index.types(dimension).contains(P+"DiameterDimension");
            valid(index,dimension);valid(index,node);
            require(string(one(index,dimension,"sourceDimensionKind")).equals("DIMENSIONAL_SIZE"),"unsupported source dimension kind");
            List<Term> qualifier=values(index,dimension,"hasQualifier");
            require(qualifier.isEmpty()||(qualifier.size()==1&&string(qualifier.get(0)).equals(diameter?"diameter":"radius")),"conflicting radial qualifier");
            Set<String> types=index.types(node);
            require(types.contains(P+"SizeTolerance")||types.contains(P+"LimitsTolerance"),"unsupported tolerance class");
            require(types.stream().filter(t->t.startsWith(P)).allMatch(t->Set.of(P+"SizeTolerance",P+"LimitsTolerance",
                    P+"PlusMinusTolerance",P+"BilateralTolerance",P+"UnilateralTolerance",P+"Tolerance",P+"PMIElement").contains(t)),"conflicting tolerance class");
            BigDecimal nominal=quantity(index,dimension,"hasNominalValue"),lo=quantity(index,node,"hasLowerDeviation"),hi=quantity(index,node,"hasUpperDeviation");
            require(lo.signum()<=0&&hi.signum()>=0,"signed limits must contain zero");
            if(!values(index,node,"hasLowerLimit").isEmpty()||!values(index,node,"hasUpperLimit").isEmpty()) {
                require(close(quantity(index,node,"hasLowerLimit").subtract(nominal),lo)&&close(quantity(index,node,"hasUpperLimit").subtract(nominal),hi),"inconsistent absolute and signed limits");
            }
            for(Term face:faces) {
                double radius=face.equals(l)?radiusLeft:radiusRight;
                require(close(nominal,BigDecimal.valueOf(radius).multiply(BigDecimal.valueOf(diameter?2:1))),"source nominal does not match evaluated radius");
                require(nominal.add(lo).signum()>0,"radial interval reaches singular zero radius");
            }
            Set<String> provenance=new LinkedHashSet<>();provenance.add(node.lexical());provenance.add(dimension.lexical());
            for(Term owner:List.of(node,dimension)) for(Fact fact:index.outgoing(owner))
                if(fact.object().resource()&&(fact.predicate().contains("Source")||fact.predicate().equals(P+"hasNominalValue")||fact.predicate().endsWith("Deviation")))provenance.add(fact.object().lexical());
            VtdlmDistance.Parameter parameter=new VtdlmDistance.Parameter(new VtdlmDistance.ParameterId(index.graph().lexical(),dimension.kind()+":"+dimension.lexical()),
                    diameter?VtdlmDistance.Kind.DIAMETER_SIZE:VtdlmDistance.Kind.RADIUS_SIZE,lo,hi,provenance);
            for(Term face:faces) require(selected.putIfAbsent(face,parameter)==null,"multiple controls for radial face");
            dimensions.add(dimension);
        }
        require(selected.containsKey(l)&&selected.containsKey(r),"missing radial tolerance on an operand");
        for(Term dimension:dimensions) {
            Set<Term> faces=targets(index,dimension,new HashSet<>());
            for(Term face:faces) require(selected.get(face).id().id().equals(dimension.kind()+":"+dimension.lexical()),"uncontrolled or competing radial dimension");
        }
        return new Pair(selected.get(l),selected.get(r));
    }
    private static boolean radial(PmiFactIndex i,Term n) {
        Set<String> t=i.types(n);
        return t.contains(P+"DimensionalSize")&&(t.contains(P+"DiameterDimension")^t.contains(P+"RadialDimension"))
                &&t.stream().filter(s->s.startsWith(P)).allMatch(s->Set.of(P+"DimensionalSize",P+"DiameterDimension",P+"RadialDimension",P+"Dimension",P+"DimensionalCharacteristic",P+"PMIElement").contains(s));
    }
    private static boolean control(PmiFactIndex i,Term n) {
        return i.outgoing(n).stream().anyMatch(f->(TARGETS.contains(f.predicate())&&f.predicate().startsWith(P))||f.predicate().equals(P+"hasTolerancedDimension")||f.predicate().equals(P+"sourceDimensionKind"))
                ||i.types(n).stream().anyMatch(t->t.startsWith(P)&&(t.endsWith("Tolerance")||t.endsWith("Dimension")||t.endsWith("DimensionalSize")||t.endsWith("DimensionalLocation")));
    }
    private static Set<Term> targets(PmiFactIndex i,Term n,Set<Term> active) {
        require(n.resource()&&i.declaredSubjects().contains(n),"malformed or dangling designation");
        require(active.add(n),"cyclic designation");
        Set<Term> result=new LinkedHashSet<>();
        if(i.types(n).contains(B+"Face"))result.add(n);
        else {
            for(Fact f:i.outgoing(n))if(TARGETS.contains(f.predicate())||DESIGNATIONS.contains(f.predicate()))result.addAll(targets(i,f.object(),active));
            List<Fact> related=i.outgoing(n).stream().filter(f->f.predicate().equals(B+"hasRelatedAspect")).toList();
            if(!related.isEmpty()) {
                List<Term> kinds=i.outgoing(n).stream().filter(f->f.predicate().equals(B+"stepEntityType")).map(Fact::object).toList();
                require(kinds.size()==1&&Set.of("COMPOSITE_SHAPE_ASPECT","COMPOSITE_GROUP_SHAPE_ASPECT").contains(string(kinds.get(0))),"related aspect does not establish composite membership");
                for(Fact f:related)result.addAll(targets(i,f.object(),active));
            }
            require(!result.isEmpty(),"unresolved designation "+n.lexical());
        }
        active.remove(n);return result;
    }
    private static void valid(PmiFactIndex i,Term n) {
        require(string(one(i,n,"normalizationStatus")).equals("numbers-normalized"),"source normalization failure");
        Set<String> known=Set.of("normalizationStatus","sourceDimensionKind","hasQualifier","hasTarget","hasTolerancedDimension","hasNominalValue","hasLowerDeviation","hasUpperDeviation","hasLowerLimit","hasToleranceValue","hasUpperLimit","sourceKind","hasSourceRecord","hasSourceMeasure","hasSourceToleranceValue","hasSourceDimensionRepresentation");
        for(Fact f:i.outgoing(n))if(f.predicate().startsWith(P))require(known.contains(f.predicate().substring(P.length())),"unsupported relevant PMI field "+f.predicate());
    }
    private static List<Term> values(PmiFactIndex i,Term n,String field){return i.outgoing(n).stream().filter(f->f.predicate().equals(P+field)).map(Fact::object).toList();}
    private static Term one(PmiFactIndex i,Term n,String field){List<Term> values=values(i,n,field);require(values.size()==1,"missing or ambiguous "+field);return values.get(0);}
    private static String string(Term t){require(t.kind()==NodeKind.LITERAL&&t.datatype().equals(X+"string")&&t.language().isEmpty(),"expected string literal");return t.lexical();}
    private static void require(boolean condition,String message){if(!condition)throw unsupported(message);}
    private static IllegalArgumentException unsupported(String message){return new IllegalArgumentException("IndeterminateGeometry: radial dimensions: "+message);}
}
