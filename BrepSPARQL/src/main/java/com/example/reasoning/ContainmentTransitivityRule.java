package com.example.reasoning;

/**
 * GR3 (Table 4): in(X,Z) :- in(X,Y), in(Y,Z).
 *
 * <p>A new fact in(A,B) is joined in both premise positions: as in(X,Y) with every processed
 * in(B,Z), and as in(Y,Z) with every processed in(X,A). Only positive facts are premises.
 */
public final class ContainmentTransitivityRule implements Rule {
    @Override public String id() { return "GR3"; }

    @Override public void apply(FactKey key, Fact fact, Context context) {
        if (!key.isUnitBinary() || !fact.value() || !key.operation().equals("in")) return;
        Premise self = new Premise(key, fact);
        for (Premise next : context.withFirst("in", true, key.second()))      // in(A,B), in(B,Z)
            context.infer(FactKey.binary("in", key.first(), next.key().second()), true, id(), self, next);
        for (Premise previous : context.withSecond("in", true, key.first()))  // in(X,A), in(A,B)
            context.infer(FactKey.binary("in", previous.key().first(), key.second()), true, id(), previous, self);
    }
}
