package com.example.occ;

import com.example.pmi.ToleranceFunctions;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.query.algebra.*;
import org.eclipse.rdf4j.query.algebra.helpers.AbstractQueryModelVisitor;

/**
 * Route the SPARQL operators + - * / through the tolerance arithmetic. Two numbers keep the
 * evaluation of the store's query evaluation mode; a pmi:tolerance operand uses interval arithmetic.
 */
final class ToleranceArithmeticRewrite extends AbstractQueryModelVisitor<RuntimeException> {
    private final boolean strict;

    private ToleranceArithmeticRewrite(boolean strict) { this.strict = strict; }

    static TupleExpr apply(TupleExpr input, boolean strict) {
        var scan = new AbstractQueryModelVisitor<RuntimeException>() {
            boolean found;
            @Override public void meet(Service service) { /* The remote endpoint owns its algebra. */ }
            @Override public void meet(MathExpr node) { found = true; }
        };
        input.visit(scan);
        if (!scan.found) return input;
        var copy = input.clone();
        copy.visit(new ToleranceArithmeticRewrite(strict));
        return copy;
    }

    @Override public void meet(Service service) { /* The remote endpoint owns its algebra. */ }

    @Override public void meet(MathExpr node) {
        super.meet(node);
        var values = SimpleValueFactory.getInstance();
        node.replaceWith(new FunctionCall(ToleranceFunctions.ARITHMETIC, node.getLeftArg().clone(), node.getRightArg().clone(),
                new ValueConstant(values.createLiteral(node.getOperator().getSymbol())),
                new ValueConstant(values.createLiteral(strict))));
    }
}
