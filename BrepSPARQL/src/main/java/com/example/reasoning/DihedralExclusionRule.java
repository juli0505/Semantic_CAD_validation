package com.example.reasoning;

/**
 * GR2 (Table 4): notConvex(X,Y) :- tangent(X,Y).  notConcave(X,Y) :- tangent(X,Y).
 * notConcave(X,Y) :- convex(X,Y).
 *
 * <p>Binary calls only (the unary convex/concave curvature class is a different relation).
 * A native tangent result must also establish that the signed operation accepts all shared
 * source-edge traversals. A computed convex result has already passed the signed checks.
 */
public final class DihedralExclusionRule implements Rule {
    @Override public String id() { return "GR2"; }

    @Override public void apply(FactKey key, Fact fact, Context context) {
        if (!key.isUnitBinary() || !fact.value() || fact.origin()!=Fact.Origin.COMPUTED) return;
        Premise premise = new Premise(key, fact);
        switch (key.operation()) {
            case "tangent" -> {
                if (!fact.signedTraversalVerified()) return;
                context.infer(FactKey.binary("convex", key.first(), key.second()), false, id(), premise);
                context.infer(FactKey.binary("concave", key.first(), key.second()), false, id(), premise);
            }
            case "convex" -> context.infer(FactKey.binary("concave", key.first(), key.second()), false, id(), premise);
            default -> { }
        }
    }
}
