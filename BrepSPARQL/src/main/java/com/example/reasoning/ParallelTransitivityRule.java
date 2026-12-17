package com.example.reasoning;

/**
 * GR5: {@code parallel(X,Z) :- parallel(X,Y), parallel(Y,Z)} and
 * {@code notParallel(X,Z) :- parallel(X,Y), notParallel(Y,Z)}.
 *
 * <p>No eligibility or domain check. A stored parallel/notParallel fact
 * exists only where the native call accepted both operands (incompatible domains are a native
 * TypeError and never stored), so the premises already imply a common domain; the certified native
 * relation is an exact equivalence within it. The rule never reads JNI or the model graph.
 *
 * <p>A new parallel(A,B) is joined as parallel(X,Y) with every processed parallel(B,Z) and
 * notParallel(B,Z), and as parallel(Y,Z) with every processed parallel(X,A); a new
 * notParallel(A,B) is joined as notParallel(Y,Z) with every processed parallel(X,A).
 */
public final class ParallelTransitivityRule implements Rule {
    @Override public String id() { return "GR5"; }

    @Override public void apply(FactKey key, Fact fact, Context context) {
        if (!key.isUnitBinary() || !key.operation().equals("parallel")) return;
        Premise self = new Premise(key, fact);
        FactKey.Operand a = key.first(), b = key.second();
        if (fact.value()) {
            for (boolean value : new boolean[]{true, false})
                for (Premise next : context.withFirst("parallel", value, b)) // parallel(A,B), [not]parallel(B,Z)
                    context.infer(FactKey.binary("parallel", a, next.key().second()), value, id(), self, next);
            for (Premise previous : context.withSecond("parallel", true, a)) // parallel(X,A), parallel(A,B)
                context.infer(FactKey.binary("parallel", previous.key().first(), b), true, id(), previous, self);
        } else {
            for (Premise previous : context.withSecond("parallel", true, a)) // parallel(X,A), notParallel(A,B)
                context.infer(FactKey.binary("parallel", previous.key().first(), b), false, id(), previous, self);
        }
    }
}
