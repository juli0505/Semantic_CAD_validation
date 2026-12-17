package com.example.occ;

import com.example.functions.BrepFunctions;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.query.algebra.evaluation.TripleSource;
import org.eclipse.rdf4j.query.algebra.evaluation.ValueExprEvaluationException;
import org.eclipse.rdf4j.query.algebra.evaluation.function.Function;
import org.eclipse.rdf4j.query.algebra.evaluation.function.FunctionRegistry;
import java.util.Arrays;

/** Internal scalar expression emitted by GeometryFunctionRewrite. Each argument is evaluated once. */
public final class ForwardGeometryFunction implements Function {
    static final String URI = "urn:brep:internal:forwardGeometry";
    private static final Function POSITIVE_PARALLEL = new BrepFunctions.ParallelCandidate();
    private static final Function POSITIVE_EQUAL_GAP = new BrepFunctions.EqualGapCandidate();
    @Override public String getURI() { return URI; }
    // Even constant entity IRIs depend on the active query dataset.
    @Override public boolean mustReturnDifferentResult() { return true; }
    @Override public Value evaluate(ValueFactory vf, Value... args) {
        throw new ValueExprEvaluationException("Geometry forwarding requires the query triple source");
    }
    @Override public Value evaluate(TripleSource source, Value... args) {
        int count = args.length-1;
        if (count < 1 || !(args[count] instanceof IRI operator))
            throw new ValueExprEvaluationException("Missing geometry operation");
        String uri = operator.stringValue();
        Function target = switch (uri) {
            case BrepFunctions.ParallelCandidate.URI -> POSITIVE_PARALLEL;
            case BrepFunctions.EqualGapCandidate.URI -> POSITIVE_EQUAL_GAP;
            default -> FunctionRegistry.getInstance().get(uri).orElse(null);
        };
        boolean explicit = BrepLiteral.isGeometry(args[0]);
        boolean candidate = target == POSITIVE_PARALLEL || target == POSITIVE_EQUAL_GAP;
        if (!GeometryFunctionRewrite.eligible(target, explicit && candidate ? count-1 : count))
            throw new ValueExprEvaluationException("Unknown geometry operation or arity");
        // Explicit unary convex/concave and explicit withinZone overlap shorthand in arity.
        if (explicit)
            return target.evaluate(source, Arrays.copyOf(args,count));
        GeometryOwners owners = GeometryQueryScope.current().owners();
        int end = target instanceof BrepFunctions.Operation op ? op.entityArgumentCount(count) : count;
        Literal first = owners.of(args[0],source);
        Literal second = end > 1 ? owners.of(args[1],source) : first;
        for (int i=2;i<end;i++) {
            if (!second.equals(owners.of(args[i],source)))
                throw new ValueExprEvaluationException("withinZone reference entities require one geometry");
        }
        boolean two = !first.equals(second);
        Value[] forwarded = new Value[args.length + (two ? 1 : 0)];
        forwarded[0] = first;
        if (two) forwarded[1] = second;
        System.arraycopy(args,0,forwarded,two ? 2 : 1,count);
        return target.evaluate(source,forwarded);
    }
}
