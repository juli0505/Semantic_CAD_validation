package com.example.occ;

import java.math.BigDecimal;
import java.util.Set;
import static com.example.occ.PmiFactIndex.*;

/** Read the explicit length values that the common PMI producer normalizes to millimetres. */
final class DimensionalQuantity {
    private DimensionalQuantity() {}
    private static final String X="http://www.w3.org/2001/XMLSchema#";
    private static Term one(PmiFactIndex index,Term subject,String field) {
        var values=index.outgoing(subject).stream().filter(f->f.predicate().equals(P+field)).map(Fact::object).toList();
        require(values.size()==1,"missing or ambiguous "+field);
        return values.get(0);
    }
    private static void require(boolean valid,String message) {
        if(!valid)throw unsupported(message);
    }
    private static IllegalArgumentException unsupported(String message) {
        return new IllegalArgumentException("IndeterminateGeometry: source quantity: "+message);
    }
    static BigDecimal quantity(PmiFactIndex i,Term owner,String field) {
        return quantity(i,owner,field,false);
    }
    static BigDecimal quantity(PmiFactIndex i,Term owner,String field,boolean angle) {
        Term q=one(i,owner,field);
        require(i.types(q).contains(P+(angle?"AngleMeasureValue":"LengthMeasureValue"))
                &&!i.types(q).contains(P+(angle?"LengthMeasureValue":"AngleMeasureValue")),"unexpected source quantity type");
        Term unit=one(i,q,"hasUnit");
        require(unit.equals(Term.iri(P+(angle?"Radian":"Millimetre"))),"unexpected normalized unit");
        require(i.types(unit).contains(P+"Unit"),"missing unit class");
        require(number(one(i,unit,"unitScaleToSI")).compareTo(angle?BigDecimal.ONE:new BigDecimal("0.001"))==0,"inconsistent unit scale");
        Set<String> fields=Set.of("numericValue","hasUnit","hasSourceMeasure","hasSourceNominalMeasure","sourceNumericValue","sourceUnit","sourceUnitNormalizationFactor","sourceUnitNormalizationDetail","normalizationDerivation");
        for(Fact f:i.outgoing(q))if(f.predicate().startsWith(P))require(fields.contains(f.predicate().substring(P.length())),"unsupported quantity metadata");
        return number(one(i,q,"numericValue"));
    }
    private static BigDecimal number(Term t) {
        require(t.kind()==NodeKind.LITERAL&&t.datatype().equals(X+"decimal")&&t.language().isEmpty(),"expected normalized decimal quantity");
        require(t.lexical().matches("[+-]?(?:[0-9]+(?:\\.[0-9]*)?|\\.[0-9]+)"),"malformed decimal quantity");
        try{return new BigDecimal(t.lexical());}catch(NumberFormatException e){throw unsupported("nonfinite or malformed number");}
    }
    static boolean close(BigDecimal a,BigDecimal b) {
        // Only floating conversion roundoff, never a manufacturing tolerance or nominal mismatch budget.
        double d=b.doubleValue();
        return Double.isFinite(d)&&a.subtract(b).abs().compareTo(BigDecimal.valueOf(Math.ulp(d)*32))<=0;
    }

    /** A legacy importer subtracted the two normalized decimal operands in binary64. */
    static BigDecimal verifiedDeviation(BigDecimal limit, BigDecimal nominal, BigDecimal recorded) {
        BigDecimal exact = limit.subtract(nominal);
        if (exact.compareTo(recorded) == 0) return exact;
        double legacy = limit.doubleValue() - nominal.doubleValue();
        require(Double.isFinite(legacy) && BigDecimal.valueOf(legacy).compareTo(recorded) == 0,
                "inconsistent limit deviations");
        return exact;
    }

    static boolean matchesSupport(PmiFactIndex index, Term face, BigDecimal nominal, BigDecimal measured) {
        if (close(nominal, measured)) return true;
        var terms = index.outgoing(face).stream().filter(f -> f.predicate().equals(B+"supportLengthUncertaintyMm"))
                .map(Fact::object).toList();
        if (terms.size() != 1) return false;
        BigDecimal precision = number(terms.get(0));
        return precision.signum() > 0 && nominal.subtract(measured).abs().compareTo(precision) <= 0;
    }
}
