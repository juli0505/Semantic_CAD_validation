package com.example.occ;

import com.example.functions.BrepFunctions;
import com.example.functions.InstanceGeometryFunction;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.query.algebra.*;
import org.eclipse.rdf4j.query.algebra.evaluation.function.Function;
import org.eclipse.rdf4j.query.algebra.evaluation.function.FunctionRegistry;
import org.eclipse.rdf4j.query.algebra.helpers.AbstractQueryModelVisitor;

/** Rewrite local SPARQL expressions before the store optimizes the tuple algebra. */
final class GeometryFunctionRewrite extends AbstractQueryModelVisitor<RuntimeException> {
    private final boolean replace;
    private boolean found;

    private GeometryFunctionRewrite(boolean replace) { this.replace = replace; }

    static TupleExpr apply(TupleExpr input) {
        var scan = new GeometryFunctionRewrite(false);
        input.visit(scan);
        if (!scan.found) return input;
        var copy = input.clone();
        copy.visit(new GeometryFunctionRewrite(true));
        return copy;
    }

    @Override public void meet(Service service) { /* The remote endpoint owns its algebra. */ }

    static boolean eligible(Function target, int count) {
        if (target instanceof BrepFunctions.Operation op) return op.acceptsEntityArguments(count);
        return target instanceof InstanceGeometryFunction && count == 2;
    }

    // A FILTER keeps only true. IF preserves that context in its two result
    // branches, but never in its condition (where false selects the else branch).
    private static boolean requiresTrue(ValueExpr expression) {
        QueryModelNode parent = expression.getParentNode();
        while (parent instanceof If branch && (branch.getResult() == expression || branch.getAlternative() == expression)) {
            expression = branch;
            parent = expression.getParentNode();
        }
        return parent instanceof Filter filter && filter.getCondition() == expression;
    }

    @Override public void meet(FunctionCall call) {
        if (found && !replace) return;
        super.meet(call);
        String uri = call.getURI();
        if (!uri.startsWith(BrepFunctions.NS) || call.getArgs().isEmpty()) return;
        int arity = call.getArgs().size();
        if (uri.equals(BrepFunctions.NS + "parallel") && (arity == 2 || arity == 3)
                && requiresTrue(call)
                && FunctionRegistry.getInstance().get(uri).orElse(null) instanceof BrepFunctions.Parallel) {
            found = true;
            if (replace) {
                call.setURI(ForwardGeometryFunction.URI);
                call.addArg(new ValueConstant(SimpleValueFactory.getInstance().createIRI(BrepFunctions.ParallelCandidate.URI)));
            }
            return;
        }
        if (uri.equals(BrepFunctions.NS + "hasEqualGap") && (arity == 3 || arity == 4)
                && requiresTrue(call)
                && FunctionRegistry.getInstance().get(uri).orElse(null) instanceof BrepFunctions.HasEqualGap) {
            found = true;
            if (replace) {
                call.setURI(ForwardGeometryFunction.URI);
                call.addArg(new ValueConstant(SimpleValueFactory.getInstance().createIRI(BrepFunctions.EqualGapCandidate.URI)));
            }
            return;
        }
        if (call.getArgs().get(0) instanceof ValueConstant c && BrepLiteral.isGeometry(c.getValue())) return;
        var target = FunctionRegistry.getInstance().get(uri).orElse(null);
        if (!eligible(target, call.getArgs().size())) return;
        found = true;
        if (replace) {
            call.setURI(ForwardGeometryFunction.URI);
            call.addArg(new ValueConstant(SimpleValueFactory.getInstance().createIRI(uri)));
        }
    }
}
