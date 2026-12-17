package com.example.pmi;

import java.math.BigDecimal;
import org.eclipse.rdf4j.model.Literal;
import org.eclipse.rdf4j.model.Value;
import org.eclipse.rdf4j.model.ValueFactory;
import org.eclipse.rdf4j.model.base.CoreDatatype;
import org.eclipse.rdf4j.query.algebra.MathExpr.MathOp;
import org.eclipse.rdf4j.query.algebra.evaluation.ValueExprEvaluationException;
import org.eclipse.rdf4j.query.algebra.evaluation.function.Function;
import org.eclipse.rdf4j.query.algebra.evaluation.util.MathUtil;
import org.eclipse.rdf4j.query.algebra.evaluation.util.XMLDatatypeMathUtil;

/**
 * Tolerance expressions of the paper: {@code pmif:upper}, {@code pmif:lower} and the
 * arithmetic operators on {@code pmi:tolerance} literals.
 *
 * <p>For an operation o on (u1,l1,n1) and (u2,l2,n2) the result is
 * (max S, min S, n1 o n2) with S = {a o b | a in {l1,u1}, b in {l2,u2}}; a finite number v
 * stands for (v,v,v); division fails if l2 <= 0 <= u2. Floating-point bounds are rounded
 * outward when the exact result is not representable, so the interval contains the exact
 * result for every operand value. The literal carries no unit, so this layer cannot check
 * physical dimensions. Operations on two numbers keep RDF4J's own arithmetic.
 */
public final class ToleranceFunctions {
    public static final String NS = "http://www.example.org/pmif#";
    /** Internal target of the rewritten SPARQL operators + - * /. */
    public static final String ARITHMETIC = "urn:brep:internal:toleranceArithmetic";

    private ToleranceFunctions() {}

    private record Operand(double lower, double upper, double nominal) {}

    static boolean isTolerance(Value value) {
        return value instanceof Literal literal && literal.getDatatype().stringValue().equals(ToleranceInterval.DATATYPE);
    }

    static ToleranceInterval interval(Literal literal) {
        try {
            return ToleranceInterval.parse(literal.getLabel());
        } catch (IllegalArgumentException e) {
            throw new ValueExprEvaluationException(e.getMessage(), e);
        }
    }

    private abstract static class Bound implements Function {
        abstract double select(ToleranceInterval value);
        @Override public Value evaluate(ValueFactory vf, Value... args) {
            if (args.length != 1 || !isTolerance(args[0]))
                throw new ValueExprEvaluationException(getURI() + " requires one pmi:tolerance literal");
            return vf.createLiteral(select(interval((Literal) args[0])));
        }
    }

    /** pmif:upper returns the upper bound u of (u,l,n) as xsd:double. */
    public static final class Upper extends Bound {
        @Override public String getURI() { return NS + "upper"; }
        @Override double select(ToleranceInterval value) { return value.upper(); }
    }

    /** pmif:lower returns the lower bound l of (u,l,n) as xsd:double. */
    public static final class Lower extends Bound {
        @Override public String getURI() { return NS + "lower"; }
        @Override double select(ToleranceInterval value) { return value.lower(); }
    }

    /** Arguments: left, right, operator symbol, strict evaluation mode of the store. */
    public static final class Arithmetic implements Function {
        @Override public String getURI() { return ARITHMETIC; }
        @Override public Value evaluate(ValueFactory vf, Value... args) {
            if (args.length != 4) throw new ValueExprEvaluationException("Internal arithmetic requires four arguments");
            if (!(args[0] instanceof Literal left) || !(args[1] instanceof Literal right))
                throw new ValueExprEvaluationException("Both arguments must be literals");
            MathOp op = operator(args[2].stringValue());
            if (!isTolerance(left) && !isTolerance(right))
                return ((Literal) args[3]).booleanValue() ? MathUtil.compute(left, right, op)
                        : XMLDatatypeMathUtil.compute(left, right, op, vf);
            try {
                return vf.createLiteral(apply(operand(left), operand(right), op).lexical(), vf.createIRI(ToleranceInterval.DATATYPE));
            } catch (IllegalArgumentException | ArithmeticException e) {
                throw new ValueExprEvaluationException(e.getMessage(), e);
            }
        }
    }

    private static MathOp operator(String symbol) {
        for (MathOp op : MathOp.values()) if (op.getSymbol().equals(symbol)) return op;
        throw new ValueExprEvaluationException("Unknown arithmetic operator " + symbol);
    }

    private static Operand operand(Literal literal) {
        if (isTolerance(literal)) {
            ToleranceInterval value = interval(literal);
            return new Operand(value.lower(), value.upper(), value.nominal());
        }
        CoreDatatype.XSD type = literal.getCoreDatatype().asXSDDatatype().orElse(null);
        if (type == null || !type.isNumericDatatype())
            throw new ValueExprEvaluationException("Not a number or pmi:tolerance: " + literal);
        try {
            if (type == CoreDatatype.XSD.DOUBLE || type == CoreDatatype.XSD.FLOAT) {
                double value = type == CoreDatatype.XSD.FLOAT ? literal.floatValue() : literal.doubleValue();
                if (!Double.isFinite(value)) throw new ValueExprEvaluationException("Not a finite number: " + literal);
                return new Operand(value, value, value);
            }
            BigDecimal exact = literal.decimalValue();
            double nearest = exact.doubleValue();
            if (!Double.isFinite(nearest)) throw new ValueExprEvaluationException("Not a finite number: " + literal);
            int side = new BigDecimal(nearest).compareTo(exact);
            return new Operand(side > 0 ? Math.nextDown(nearest) : nearest, side < 0 ? Math.nextUp(nearest) : nearest, nearest);
        } catch (NumberFormatException e) {
            throw new ValueExprEvaluationException("Not a number: " + literal, e);
        }
    }

    static ToleranceInterval apply(Operand x, Operand y, MathOp op) {
        if (op == MathOp.DIVIDE && y.lower() <= 0 && 0 <= y.upper())
            throw new IllegalArgumentException("Division by a tolerance interval that contains zero");
        double lower = Double.POSITIVE_INFINITY, upper = Double.NEGATIVE_INFINITY;
        for (double a : new double[]{x.lower(), x.upper()})
            for (double b : new double[]{y.lower(), y.upper()}) {
                lower = Math.min(lower, rounded(a, b, op, false));
                upper = Math.max(upper, rounded(a, b, op, true));
            }
        return new ToleranceInterval(upper, lower, compute(x.nominal(), y.nominal(), op));
    }

    private static double compute(double a, double b, MathOp op) {
        double result = switch (op) {
            case PLUS -> a + b;
            case MINUS -> a - b;
            case MULTIPLY -> a * b;
            case DIVIDE -> a / b;
        };
        if (!Double.isFinite(result)) throw new IllegalArgumentException("Tolerance arithmetic overflow");
        return result;
    }

    /** The nearest double of a o b, moved one step outward if it lies on the wrong side of the exact value. */
    private static double rounded(double a, double b, MathOp op, boolean up) {
        double result = compute(a, b, op);
        int side = op == MathOp.DIVIDE
                ? Integer.signum(new BigDecimal(result).multiply(new BigDecimal(b)).compareTo(new BigDecimal(a))) * (b > 0 ? 1 : -1)
                : new BigDecimal(result).compareTo(exact(a, b, op));
        if (up && side < 0) result = Math.nextUp(result);
        if (!up && side > 0) result = Math.nextDown(result);
        if (!Double.isFinite(result)) throw new IllegalArgumentException("Tolerance arithmetic overflow");
        return result;
    }

    private static BigDecimal exact(double a, double b, MathOp op) {
        BigDecimal x = new BigDecimal(a), y = new BigDecimal(b);
        return switch (op) {
            case PLUS -> x.add(y);
            case MINUS -> x.subtract(y);
            case MULTIPLY -> x.multiply(y);
            case DIVIDE -> throw new IllegalStateException("Division is compared without an exact quotient");
        };
    }
}
