package com.example.reasoning;

import java.util.List;
import java.util.Objects;

/**
 * Identifies one operator call: operation, ordered operands with explicit arity, and the
 * numeric argument bits. Each operand is the resolved canonical object ID inside the model
 * identified by its content key, so aliases and integer IDs map to the same key and unary
 * calls can never match binary entries.
 */
public record FactKey(String operation, List<Operand> operands, long factorBits) {
    /** One argument: model content key (SHA-256 of the literal) and canonical object ID. */
    public record Operand(String model, String id) {
        public Operand {
            Objects.requireNonNull(model, "model");
            Objects.requireNonNull(id, "id");
        }
    }

    public FactKey {
        Objects.requireNonNull(operation, "operation");
        operands = List.copyOf(operands);
        if (operands.isEmpty()) throw new IllegalArgumentException("A fact needs at least one operand");
    }

    public static FactKey of(String operation, String[] models, String[] ids, double factor) {
        if (models.length != ids.length) throw new IllegalArgumentException("models and ids differ in length");
        Operand[] operands = new Operand[ids.length];
        for (int i = 0; i < ids.length; i++) operands[i] = new Operand(models[i], ids[i]);
        return new FactKey(operation, List.of(operands), Double.doubleToLongBits(factor));
    }

    /** Factor bits used when an operation has no numeric argument. */
    public static final long UNIT_FACTOR = Double.doubleToLongBits(1.0);

    /** A binary key with the unit factor, as the query would build it for a non-withinZone operator. */
    public static FactKey binary(String operation, Operand first, Operand second) {
        return new FactKey(operation, List.of(first, second), UNIT_FACTOR);
    }

    /** Binary with the unit factor: the only shape the rules GR2-GR5 read or write. */
    public boolean isUnitBinary() { return operands.size() == 2 && factorBits == UNIT_FACTOR; }

    public Operand first() { return operands.get(0); }

    public Operand second() { return operands.get(1); }

    public int arity() { return operands.size(); }

    /** The key with both operands exchanged; only defined for binary keys. */
    public FactKey swapped() {
        if (arity() != 2) throw new IllegalStateException("swap requires a binary fact: " + this);
        return new FactKey(operation, List.of(operands.get(1), operands.get(0)), factorBits);
    }

    @Override public String toString() {
        StringBuilder text = new StringBuilder(operation).append('(');
        for (int i = 0; i < operands.size(); i++) {
            if (i > 0) text.append(", ");
            text.append(operands.get(i).id());
        }
        return text.append(')').toString();
    }
}
