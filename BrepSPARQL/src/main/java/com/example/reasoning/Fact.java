package com.example.reasoning;

import java.util.List;

/**
 * A known Boolean result: f(x,y) when value is true, notf(x,y) when value is false.
 * Native errors are never facts; an absent key means unknown.
 *
 * @param sequence  global insertion order inside one query
 * @param createdNs System.nanoTime() when the fact was inserted
 * @param rule      producing rule ID, or null for computed facts
 * @param premises  keys the rule used, empty for computed facts
 * @param premiseSequences sequence of the exact premise version used, in the order of {@code premises}
 * @param signedTraversalVerified native evidence for the signed edge checks on this ordered tangent pair
 */
public record Fact(boolean value, Origin origin, String rule, List<FactKey> premises, List<Long> premiseSequences,
                   long sequence, long createdNs, boolean signedTraversalVerified) {
    public enum Origin { COMPUTED, INFERRED }

    public Fact {
        premises = List.copyOf(premises);
        premiseSequences = List.copyOf(premiseSequences);
        if (premises.size() != premiseSequences.size()) throw new IllegalArgumentException("one sequence per premise");
    }
}
