package com.example.reasoning;

import java.util.List;

/**
 * A geometric reasoning rule, evaluated semi-naively: it is called once for every new fact
 * version (computed or inferred) and reports each consequence through {@link Context#infer}.
 *
 * <p>Joins: a rule with two fact premises handles the new fact in every premise position and
 * finds the partner facts with {@link Context#withFirst}/{@link Context#withSecond}. These return
 * only facts that were already given to the rules, with their current value. Every pair of
 * premises is therefore joined exactly when the later of the two is processed.
 */
public interface Rule {
    /** Rule ID as in Table 4 of the paper, e.g. "GR1". */
    String id();

    void apply(FactKey key, Fact fact, Context context);

    /** A premise: the key and the exact fact version the rule used. */
    record Premise(FactKey key, Fact fact) {}

    /**
     * What a rule may read (processed facts only) and where it reports inferences. Every rule has
     * computed or inferred fact premises.
     */
    interface Context {
        /**
         * Receives an inferred fact. Insert-if-absent: an inference never overwrites a known value.
         * An inference whose premise version is no longer current is dropped; the newer version is
         * processed separately.
         */
        void infer(FactKey key, boolean value, String rule, Premise... premises);

        /** Processed unit-factor binary facts {@code operation(first, ?)} whose current value is {@code value}. */
        List<Premise> withFirst(String operation, boolean value, FactKey.Operand first);

        /** Processed unit-factor binary facts {@code operation(?, second)} whose current value is {@code value}. */
        List<Premise> withSecond(String operation, boolean value, FactKey.Operand second);
    }
}
