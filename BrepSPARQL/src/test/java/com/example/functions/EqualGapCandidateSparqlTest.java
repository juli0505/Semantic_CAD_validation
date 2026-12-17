package com.example.functions;

import com.example.occ.*;
import com.example.reasoning.ReasoningSwitch;
import org.eclipse.rdf4j.model.Literal;
import org.eclipse.rdf4j.query.algebra.evaluation.ValueExprEvaluationException;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class EqualGapCandidateSparqlTest {
    @Test void rejectionCannotPoisonThePublicResultInTheSameScope() {
        var f = new AnalyticGeometryFixture();
        var v = AnalyticGeometryFixture.V;
        for (var mode : new ReasoningSwitch.Mode[]{ReasoningSwitch.Mode.OFF, ReasoningSwitch.Mode.B0, ReasoningSwitch.Mode.B1,
                ReasoningSwitch.Mode.B2, ReasoningSwitch.Mode.B3, ReasoningSwitch.Mode.ON}) {
            ReasoningSwitch.set(mode);
            try (var scope = GeometryQueryScope.open()) {
                var args = new org.eclipse.rdf4j.model.Value[]{f.geometry, f.roles.get("bottom"),
                        f.roles.get("top"), v.createLiteral(0.002)};
                assertFalse(((Literal)new BrepFunctions.EqualGapCandidate().evaluate(v,args)).booleanValue());
                var error = assertThrows(ValueExprEvaluationException.class,
                        () -> new BrepFunctions.HasEqualGap().evaluate(v,args));
                assertTrue(error.getMessage().contains("IndeterminateGeometry"), error.getMessage());
                assertTrue(error.getMessage().contains("no verified extruded spline wall correspondence"));
            } finally { ReasoningSwitch.reset(); }
            assertEquals(0,GeometryNative.liveModels());
        }
    }
    @Test void auditRetainsThePublicError() {
        var f = new AnalyticGeometryFixture();
        ReasoningSwitch.set(ReasoningSwitch.Mode.B3);
        ReasoningSwitch.setAudit(true);
        try (var scope = GeometryQueryScope.open()) {
            var error = assertThrows(ValueExprEvaluationException.class,
                    () -> new BrepFunctions.EqualGapCandidate().evaluate(AnalyticGeometryFixture.V,
                            f.geometry, f.roles.get("bottom"), f.roles.get("top"), AnalyticGeometryFixture.V.createLiteral(0.002)));
            assertTrue(error.getMessage().contains("IndeterminateGeometry"));
        } finally { ReasoningSwitch.reset(); }
    }

}
