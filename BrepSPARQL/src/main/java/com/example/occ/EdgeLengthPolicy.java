package com.example.occ;

import java.math.BigDecimal;
import java.util.*;
import static com.example.occ.PmiFactIndex.*;

/** Shared physical arclength policy. Unsupported explicit controls are never
 * replaced by shop/study defaults. Scalar design limits are a separate contract:
 * their use under a common scale requires the caller to establish homogeneity. */
final class EdgeLengthPolicy {
    record Limit(double lowerDeviationMm,double upperDeviationMm,String basis,List<String> sources,String reason,String dimension) {
        boolean supported(){return reason.isEmpty();}
    }
    record DesignLimit(String dimension,double nominalMm,double lowerDeviationMm,double upperDeviationMm) {}
    record Result(List<DesignLimit> limits,List<PartialDimensions.Omission> omissions) {}
    private final PmiFactIndex index;
    private final DimensionalDefaults defaults;
    DimensionalDefaults defaults() { return defaults; }
    private final CircularRimConstraints scopes;
    EdgeLengthPolicy(PmiFactIndex index,DimensionalDefaults defaults) {
        this.index=index;this.defaults=defaults;
        scopes=new CircularRimConstraints(index,id->{throw new UnsupportedOperationException("policy requires no geometry");});
    }
    private List<Term> values(Term n,String p){return index.outgoing(n).stream().filter(f->f.predicate().equals(P+p)).map(Fact::object).toList();}
    private Term one(Term n,String p){var v=values(n,p);require(v.size()==1,"missing/ambiguous "+p);return v.get(0);}
    private static void require(boolean b,String why){if(!b)throw new IllegalArgumentException(why);}
    private void normalized(Term n){
        require(one(n,"normalizationStatus").lexical().equals("numbers-normalized"),"unestablished normalization");
        var fields=Set.of("normalizationStatus","sourceDimensionKind","sourceDirectedLocation","sourceDescription","measurementMethod","measurementDirection","hasQualifier","isBasic","hasTarget","hasRelatingTarget","hasRelatedTarget","hasNominalValue","hasLowerDeviation","hasUpperDeviation","hasLowerLimit","hasUpperLimit","hasToleranceValue","hasTolerancedDimension","sourceKind","hasSourceRecord","hasSourceMeasure","hasSourceNominalMeasure","hasSourceToleranceValue","hasSourceDimensionRepresentation","hasSourceValueFormat");
        for(var f:index.outgoing(n))if(f.predicate().startsWith(P))require(fields.contains(f.predicate().substring(P.length())),"unsupported PMI field "+f.predicate());
    }
    private void unqualified(Term d,boolean arc) {
        require(values(d,"isBasic").isEmpty(),"basic/reference flag is not an established deviation control");
        var q=values(d,"hasQualifier");
        require(q.size()<=1,"ambiguous qualifier");
        if(!q.isEmpty())require(Set.of("length","arc length","curve length","arclength","width","thickness","linear distance","diameter","radius").contains(q.get(0).lexical()),"unsupported/reference qualifier");
        var desc=values(d,"sourceDescription");
        require(desc.size()<=1&&desc.stream().allMatch(v->v.lexical().isEmpty()),"unsupported source description");
        if(arc) {
            var methods=values(d,"measurementMethod");
            boolean sourceArc=arcQuantity(d)&&methods.isEmpty();
            require(sourceArc||methods.equals(List.of(Term.iri(P+"ArcLength"))),"explicit edge dimension lacks established arclength semantics");
        } else require(values(d,"measurementMethod").isEmpty()||values(d,"measurementMethod").equals(List.of(Term.iri(P+"PerpendicularPlanarSeparation")))
                ||values(d,"measurementMethod").equals(List.of(Term.iri(P+"ArcLength"))),"unsupported scalar measurement method");
        var directions=values(d,"measurementDirection");
        if(!directions.isEmpty()) {
            require(!arc&&index.types(d).contains(P+"DimensionalLocation")&&index.types(d).contains(P+"LinearDimension")
                    &&!index.types(d).contains(P+"AngularDimension")&&!values(d,"measurementMethod").equals(List.of(Term.iri(P+"ArcLength"))),"direction is unrelated to the scalar quantity");
            require(directions.size()==1&&index.types(directions.get(0)).contains(B+"Direction"),"unestablished projected measurement direction");
            double norm=0;
            for(String component:List.of("dx","dy","dz")) {
                var numbers=index.outgoing(directions.get(0)).stream().filter(f->f.predicate().equals(B+component)).map(Fact::object).toList();
                require(numbers.size()==1&&numbers.get(0).kind()==NodeKind.LITERAL&&numbers.get(0).language().isEmpty()
                        &&Set.of("decimal","double","float","integer","string").stream().anyMatch(t->numbers.get(0).datatype().equals("http://www.w3.org/2001/XMLSchema#"+t)),"invalid projected direction component");
                double value;try{value=Double.parseDouble(numbers.get(0).lexical());}catch(NumberFormatException ex){throw new IllegalArgumentException("malformed projected direction component");}
                require(Double.isFinite(value),"nonfinite projected direction component");norm=Math.hypot(norm,value);
            }
            require(Double.isFinite(norm)&&norm>0,"degenerate projected direction");
        }
    }
    private boolean arcQuantity(Term d) {
        var q=values(d,"hasQualifier");
        boolean qualifier=q.size()==1&&q.get(0).kind()==NodeKind.LITERAL
                &&Set.of("arc length","curve length","arclength").contains(q.get(0).lexical());
        return index.types(d).contains(P+"DimensionalSize")&&(qualifier||(q.isEmpty()&&index.types(d).contains(P+"ArcLengthDimension")));
    }
    private boolean knownNonArc(Term n,Set<Term> seen) {
        if(!seen.add(n))return false;
        var refs=values(n,"hasTolerancedDimension");
        if(refs.size()==1)return knownNonArc(refs.get(0),seen);
        var types=index.types(n);
        if(types.contains(P+"ArcLengthDimension")||arcQuantity(n))return false;
        return !arcQuantity(n)&&(types.contains(P+"AngularDimension")||types.contains(P+"DiameterDimension")
                ||types.contains(P+"RadialDimension")||types.contains(P+"DimensionalLocation")
                ||values(n,"hasQualifier").stream().anyMatch(q->Set.of("diameter","radius","spherical diameter","spherical radius","angle").contains(q.lexical())));
    }
    private boolean nominalAuxiliary(Term d) {
        if(!index.tolerancesFor(d).isEmpty())return false;
        var q=values(d,"hasRepresentationQualifier");
        if(q.size()!=1||!q.get(0).lexical().equals("dimensional note: auxiliary"))return false;
        var types=index.types(d);
        if(!types.contains(P+"DimensionalSize")&&!types.contains(P+"DimensionalLocation"))return false;
        var fields=Set.of("normalizationStatus","normalizationIssue","sourceDimensionKind","sourceDirectedLocation","sourceDescription","hasQualifier","hasTarget","hasRelatingTarget","hasRelatedTarget","hasNominalValue","sourceKind","hasSourceRecord","hasSourceMeasure","hasSourceNominalMeasure","hasSourceDimensionRepresentation","hasSourceValueFormat","hasRepresentationQualifier","hasSourceQualifier");
        return index.outgoing(d).stream().filter(f->f.predicate().startsWith(P)).allMatch(f->fields.contains(f.predicate().substring(P.length())))
                &&types.stream().filter(t->t.startsWith(P)).noneMatch(t->t.endsWith("Tolerance")||t.contains("Datum"));
    }
    private List<String> provenance(List<String> controls) {
        var result=new TreeSet<>(controls);
        for(var n:index.pmiSubjects())if(controls.contains(n.lexical()))for(var f:index.outgoing(n))
            if(f.predicate().equals(B+"serializationID"))result.add("source:#"+f.object().lexical());
        return List.copyOf(result);
    }
    private boolean nominalOnlyArc(Term d) {
        if(!arcQuantity(d)||!index.tolerancesFor(d).isEmpty())return false;
        try {
            // Validate semantics and reject reference/basic qualifiers, but a
            // nominal annotation is not itself a deviation constraint. Its
            // numerical value need not be substituted for measured arclength.
            unqualified(d,true);
            var types=index.types(d);
            require(types.stream().filter(t->t.startsWith(P)).allMatch(t->Set.of("PMIElement","Dimension","DimensionalCharacteristic","DimensionalSize","LinearDimension","ArcLengthDimension").contains(t.substring(P.length()))),"unsupported nominal dimension class");
            var source=values(d,"sourceDimensionKind");
            require(source.size()<=1&&source.stream().allMatch(v->v.lexical().equals("DIMENSIONAL_SIZE")),"unknown source dimension kind");
            // Includes unnormalized producer limit/deviation fields: do not
            // erase an explicit control just because normalization failed.
            var nominalFields=Set.of("normalizationStatus","sourceDimensionKind","sourceDescription","measurementMethod","hasQualifier","hasTarget","hasNominalValue","sourceKind","hasSourceRecord","hasSourceMeasure","hasSourceNominalMeasure","hasSourceDimensionRepresentation","hasSourceValueFormat");
            require(index.outgoing(d).stream().filter(f->f.predicate().startsWith(P)).allMatch(f->nominalFields.contains(f.predicate().substring(P.length()))),"explicit or unknown source control field");
            return true;
        }catch(IllegalArgumentException ex){return false;}
    }
    private Limit fallback(List<String> annotations) {
        var sources=new ArrayList<>(annotations);sources.add(defaults.source());
        return Double.isFinite(defaults.halfWidthMm())&&defaults.halfWidthMm()>=0
                ?new Limit(-defaults.halfWidthMm(),defaults.halfWidthMm(),defaults.basis(),List.copyOf(sources),"",null)
                :new Limit(Double.NaN,Double.NaN,"unsupported",annotations,"no arclength tolerance specified",null);
    }
    private DesignLimit scalar(Term d,boolean arc) {
        require(one(index.graph(),"dimensionNormalizationProfile").lexical().equals("pmi-dimensions-1"),"unsupported normalization profile");
        normalized(d);unqualified(d,arc);
        var types=index.types(d);
        var dimensionClasses=Set.of("PMIElement","Dimension","DimensionalCharacteristic","DimensionalSize","DimensionalLocation","LinearDimension","DiameterDimension","RadialDimension","ArcLengthDimension");
        require(types.stream().filter(t->t.startsWith(P)).allMatch(t->dimensionClasses.contains(t.substring(P.length()))),"unsupported dimension class");
        require(!types.contains(P+"AngularDimension")&&(types.contains(P+"LinearDimension")||types.contains(P+"DiameterDimension")||types.contains(P+"RadialDimension")||types.contains(P+"ArcLengthDimension")||arcQuantity(d)),"unsupported scalar dimension kind");
        if(arc)require((types.contains(P+"LinearDimension")||types.contains(P+"ArcLengthDimension")||arcQuantity(d))&&!types.contains(P+"DiameterDimension")&&!types.contains(P+"RadialDimension")&&!types.contains(P+"DimensionalLocation"),"edge dimension is not arclength");
        require(Set.of("DIMENSIONAL_SIZE","DIMENSIONAL_LOCATION","DIRECTED_DIMENSIONAL_LOCATION").contains(one(d,"sourceDimensionKind").lexical()),"unknown dimension source kind");
        var nominal=DimensionalQuantity.quantity(index,d,"hasNominalValue");require(nominal.signum()>0,"nonpositive nominal");
        var controls=index.tolerancesFor(d);require(controls.size()==1,"missing/ambiguous explicit tolerance");
        var t=controls.get(0);normalized(t);require(one(t,"hasTolerancedDimension").equals(d),"ambiguous controlled dimension");
        var allowed=Set.of("PMIElement","Tolerance","SizeTolerance","LimitsTolerance","PlusMinusTolerance","BilateralTolerance","UnilateralTolerance");
        require(index.types(t).stream().anyMatch(x->Set.of(P+"SizeTolerance",P+"LimitsTolerance",P+"PlusMinusTolerance").contains(x))
                &&index.types(t).stream().filter(x->x.startsWith(P)).allMatch(x->allowed.contains(x.substring(P.length()))),"unsupported tolerance class");
        require(values(t,"hasQualifier").isEmpty()&&values(t,"hasTarget").isEmpty()&&values(t,"hasRelatingTarget").isEmpty()&&values(t,"hasRelatedTarget").isEmpty(),"separate tolerance target/qualifier");
        var lo=DimensionalQuantity.quantity(index,t,"hasLowerDeviation");var hi=DimensionalQuantity.quantity(index,t,"hasUpperDeviation");
        require(lo.signum()<=0&&hi.signum()>=0,"deviations exclude nominal");
        if(!values(t,"hasLowerLimit").isEmpty()||!values(t,"hasUpperLimit").isEmpty()) {
            lo=DimensionalQuantity.verifiedDeviation(DimensionalQuantity.quantity(index,t,"hasLowerLimit"),nominal,lo);
            hi=DimensionalQuantity.verifiedDeviation(DimensionalQuantity.quantity(index,t,"hasUpperLimit"),nominal,hi);
        }
        for(var n:List.of(nominal,lo,hi))require(Double.isFinite(n.doubleValue())&&(n.signum()==0||n.doubleValue()!=0),"unrepresentable scalar quantity");
        return new DesignLimit(d.lexical(),nominal.doubleValue(),lo.doubleValue(),hi.doubleValue());
    }
    Limit edge(String edgeId,double nominalLengthMm) {
        var candidates=scopes.blockingControls(edgeId);
        var blocked=candidates.stream().filter(id->index.pmiSubjects().stream()
                .filter(n->n.lexical().equals(id)).noneMatch(n->knownNonArc(n,new HashSet<>())||nominalAuxiliary(n))).toList();
        if(blocked.isEmpty())return fallback(provenance(candidates));
        try {
            Set<Term> dimensions=new HashSet<>();
            for(String id:blocked) {
                var n=index.pmiSubjects().stream().filter(x->x.lexical().equals(id)).findFirst().orElseThrow();
                var refs=values(n,"hasTolerancedDimension");
                if(refs.isEmpty())dimensions.add(n);else {require(refs.size()==1,"ambiguous tolerance reference");dimensions.add(refs.get(0));}
            }
            if(dimensions.stream().allMatch(this::nominalOnlyArc))return fallback(provenance(blocked));
            require(dimensions.size()==1,"competing/unresolved edge controls");
            var d=dimensions.iterator().next();var limit=scalar(d,true);
            require(Double.isFinite(nominalLengthMm)&&nominalLengthMm>0&&Math.abs(limit.nominalMm()-nominalLengthMm)<=1e-7+32*Math.max(Math.ulp(nominalLengthMm),Math.ulp(limit.nominalMm())),"edge nominal does not match measured arclength");
            return new Limit(limit.lowerDeviationMm(),limit.upperDeviationMm(),"source-arclength",provenance(blocked),"",d.lexical());
        } catch(IllegalArgumentException|NoSuchElementException ex) {return new Limit(Double.NaN,Double.NaN,"unsupported",provenance(blocked),ex.getMessage(),null);}
    }
    Result designLimits() {
        List<DesignLimit> limits=new ArrayList<>();List<PartialDimensions.Omission> omissions=new ArrayList<>();
        Set<String> edgeControls=new HashSet<>();
        for(var n:index.declaredSubjects())if(index.types(n).contains(B+"Edge"))edgeControls.addAll(scopes.blockingControls(n.lexical()));
        for(var d:index.pmiSubjects())if(!index.tolerancesFor(d).isEmpty()) {
            // Physical-edge annotations constrain only their established edge,
            // not a detached whole-part scalar design quantity.
            if(edgeControls.contains(d.lexical()))continue;
            try {limits.add(scalar(d,false));}catch(IllegalArgumentException ex){omissions.add(new PartialDimensions.Omission(d.lexical(),ex.getMessage()));}
        }
        return new Result(List.copyOf(limits),List.copyOf(omissions));
    }
}
