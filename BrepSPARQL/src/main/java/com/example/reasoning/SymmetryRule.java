package com.example.reasoning;

import java.util.Set;

/**
 * GR1 (Table 4): f(Y,X) :- f(X,Y).  notf(Y,X) :- notf(X,Y).
 *
 * <p>This rule assumes symmetry on its declared binary operators. The native implementations
 * of tangent, convex, concave, connected and intersects can give an error in one argument
 * order and a value in the other, so an inferred value may replace a native error; the
 * evaluation audit counts these cases.
 */
public final class SymmetryRule implements Rule {
    public static final Set<String> OPERATIONS = Set.of(
            "parallel", "intersects", "tangent", "convex", "concave", "connected");
    private final boolean connected;

    public SymmetryRule() { this(true); }
    SymmetryRule(boolean connected) { this.connected = connected; }

    @Override public String id() { return "GR1"; }

    @Override public void apply(FactKey key, Fact fact, Context context) {
        if (key.arity() == 2 && OPERATIONS.contains(key.operation())
                && (connected || !key.operation().equals("connected")))
            context.infer(key.swapped(), fact.value(), id(), new Premise(key, fact));
    }
}
