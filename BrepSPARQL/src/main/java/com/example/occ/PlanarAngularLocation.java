package com.example.occ;

import com.example.pmi.ToleranceInterval;
import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import static com.example.occ.PmiFactIndex.*;

/** Project a directly specified angular location onto the unsigned angle between two planes. */
final class PlanarAngularLocation {
    record Measured(Term dimension, ToleranceInterval interval, int sensitivity) {}
    private final PmiFactIndex index;
    private final List<Term> dimensions;

    PlanarAngularLocation(PmiFactIndex index) {
        this.index=index;
        dimensions=index.pmiSubjects().stream().filter(d->index.types(d).contains(P+"AngularLocation")).toList();
    }

    Optional<Measured> measure(String left,String right,double nominal) {
        if(dimensions.isEmpty() || left.equals(right)) return Optional.empty();
        var r=new PartialDimensions.Resolver(index,left,right,null);
        Set<Term> pair=Set.of(Term.iri(left),Term.iri(right));
        var found=new ArrayList<Term>();
        for(Term d:dimensions) {
            if(!r.looseTargets(d,"hasTarget").containsAll(pair)) continue;
            found.add(d);
        }
        if(found.size()!=1) return Optional.empty();
        Term d=found.get(0);
        try {
            var from=r.targets(r.one(d,"hasRelatingTarget"));
            var to=r.targets(r.one(d,"hasRelatedTarget"));
            if(from.size()!=1 || to.size()!=1 || from.equals(to) || !pair.containsAll(from) || !pair.containsAll(to)
                    || !r.looseTargets(d,"hasTarget").equals(pair)
                    || !r.one(d,"sourceDimensionKind").lexical().equals("ANGULAR_LOCATION")
                    || !r.one(d,"normalizationStatus").lexical().equals("numbers-normalized")
                    || !r.one(d,"sourceDescription").lexical().isEmpty()
                    || !r.values(d,"hasQualifier").isEmpty() || !r.values(d,"hasRepresentationQualifier").isEmpty()
                    || !r.values(d,"measurementMethod").isEmpty() || !r.values(d,"measurementDirection").isEmpty()
                    || !r.values(d,"isBasic").isEmpty()) return Optional.empty();
            var controls=index.tolerancesFor(d);
            if(controls.size()!=1) return Optional.empty();
            Term control=controls.get(0);
            if(!index.types(control).contains(P+"PlusMinusTolerance")
                    || !r.one(control,"hasTolerancedDimension").equals(d)
                    || !r.one(control,"normalizationStatus").lexical().equals("numbers-normalized"))
                return Optional.empty();
            var design=DimensionalQuantity.quantity(index,d,"hasNominalValue",true);
            var lower=DimensionalQuantity.quantity(index,control,"hasLowerDeviation",true);
            var upper=DimensionalQuantity.quantity(index,control,"hasUpperDeviation",true);
            if(lower.signum()>0 || upper.signum()<0) return Optional.empty();
            String selection=r.one(d,"angleRelator").lexical();
            boolean small=selection.equals(".SMALL.");
            // EQUAL does not establish a regular small/large branch. Do not repair an inconsistent export.
            if(!small && !selection.equals(".LARGE.")) return Optional.empty();
            double lo=design.add(lower).doubleValue(),hi=design.add(upper).doubleValue();
            if(!(small ? lo>0 && hi<Math.PI/2 : lo>Math.PI/2 && hi<Math.PI)) return Optional.empty();
            double folded=small ? design.doubleValue() : Math.PI-design.doubleValue();
            if(Math.abs(folded-nominal)>32*Math.ulp(Math.PI)) return Optional.empty();
            BigDecimal anchor=new BigDecimal(nominal);
            var interval=new ToleranceInterval(
                    ToleranceMetric.endpoint(anchor.add(small?upper:lower.negate()),true),
                    ToleranceMetric.endpoint(anchor.add(small?lower:upper.negate()),false),nominal);
            return Optional.of(new Measured(d,interval,small?1:-1));
        } catch(IllegalArgumentException ex) { return Optional.empty(); }
    }
}
