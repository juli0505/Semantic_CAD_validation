package com.example.reasoning;

import java.util.Objects;
import java.util.function.Consumer;

/**
 * The single code-level switch for geometric reasoning (BrepSPARQL paper, Sec. 7).
 *
 * <p>It applies to every Boolean brepf operator of every query. There is no SPARQL parameter.
 * The mode is read once when a {@code GeometryQueryScope} is created (Sail queries and
 * {@code GeometryQueryScope.open()} alike); changing it affects only scopes created afterwards.
 *
 * <p>Turn it on in code, either by changing {@link #DEFAULT} or by calling
 * {@code ReasoningSwitch.set(ReasoningSwitch.Mode.ON)} before the queries run.
 */
public final class ReasoningSwitch {
    /** Modes. Only OFF and ON are production modes; the others exist to evaluate the reasoning. */
    public enum Mode {
        /** No result table, no rules: exactly the behaviour without reasoning. */
        OFF,
        /** Per-query result table plus geometric reasoning rules in a background thread. */
        ON,
        /** Evaluation controls with the production worker and one rule disabled. */
        ON_WITHOUT_GR2, ON_WITHOUT_CONNECTED_REVERSE,
        /** Evaluation only: per-query result table, no rules (every inference "arrives too late"). */
        TABLE_ONLY,
        /** Evaluation only: rules applied synchronously after each computation (every inference "arrives in time"). */
        INLINE,
        /** Measured direct evaluation; geometry is shared within the query. */
        B0,
        /** Reuse completed calls on the same ordered operands within the query. */
        B1,
        /** B1 plus certified reversal of operands (GR1). */
        B2,
        /** B2 plus verified axes, face classes and angular bounds (GR2–GR4). */
        B3
    }

    /** Change this constant to switch the default for all queries. */
    public static final Mode DEFAULT = Mode.OFF;

    private static volatile Mode mode = DEFAULT;
    private static volatile boolean audit;
    private static volatile Consumer<ReasoningStats> reportSink;

    private ReasoningSwitch() {}

    public static Mode mode() { return mode; }

    public static void set(Mode value) { mode = Objects.requireNonNull(value, "mode"); }

    /**
     * Evaluation only. When true, every hit on an inferred fact is also computed natively and
     * compared; the inferred value is still returned. This costs the native time it is meant to save.
     */
    public static boolean audit() { return audit; }

    public static void setAudit(boolean value) { audit = value; }

    /** Evaluation only: receives the statistics of every query scope when it closes. */
    public static Consumer<ReasoningStats> reportSink() { return reportSink; }

    public static void setReportSink(Consumer<ReasoningStats> sink) { reportSink = sink; }

    /** Restores the default mode, disables audit and removes the report sink. */
    public static void reset() {
        mode = DEFAULT;
        audit = false;
        reportSink = null;
    }
}
