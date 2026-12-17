package com.example.reasoning;

/**
 * GR4 (Table 4): intersects(Y,Z) :- in(X,Y), intersects(X,Z).
 *
 * <p>A new in(X,Y) is joined with every processed intersects(X,Z); a new intersects(X,Z) with
 * every processed in(X,Y). Only positive facts are premises.
 */
public final class ContainmentIntersectionRule implements Rule {
    @Override public String id() { return "GR4"; }

    @Override public void apply(FactKey key, Fact fact, Context context) {
        if (!key.isUnitBinary() || !fact.value()) return;
        Premise self = new Premise(key, fact);
        switch (key.operation()) {
            case "in" -> {
                for (Premise contact : context.withFirst("intersects", true, key.first()))
                    context.infer(FactKey.binary("intersects", key.second(), contact.key().second()), true, id(), self, contact);
            }
            case "intersects" -> {
                for (Premise containment : context.withFirst("in", true, key.first()))
                    context.infer(FactKey.binary("intersects", containment.key().second(), key.second()), true, id(), containment, self);
            }
            default -> { }
        }
    }
}
