package com.example.occ;

import java.util.List;
import org.eclipse.rdf4j.query.algebra.TupleExpr;
import org.eclipse.rdf4j.query.parser.sparql.SPARQLParser;
import org.junit.jupiter.api.Test;
import org.eclipse.rdf4j.common.iteration.CloseableIteratorIteration;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.*;
import org.eclipse.rdf4j.query.algebra.evaluation.TripleSource;
import static org.junit.jupiter.api.Assertions.*;

class GeometryFunctionRewriteTest {
    @Test void shorthandKeepsTheFilterOptimizationButPreservesObservableValues() {
        for (String call : List.of("f:parallel(?a,?b)", "f:hasEqualGap(?a,?b,?tol)")) {
            String candidate = call.startsWith("f:parallel") ? "parallelCandidate" : "equalGapCandidate";
            var filter = GeometryFunctionRewrite.apply(parse("FILTER(IF(?flag,"+call+",false))"));
            assertTrue(filter.toString().contains("urn:brep:internal:"+candidate));
            for (String context : List.of("BIND("+call+" AS ?v)", "FILTER(!"+call+")",
                    "FILTER(COALESCE("+call+",true))", "FILTER(IF("+call+",false,true))")) {
                var rewritten = GeometryFunctionRewrite.apply(parse(context)).toString();
                assertTrue(rewritten.contains(ForwardGeometryFunction.URI));
                assertFalse(rewritten.contains(candidate));
            }
        }
    }

    @Test void onlyPositiveFilterBranchesAllowPositiveParallelEvaluation(){
        var call = "f:parallel(?g,?a,?b)";
        for (String context : new String[]{"FILTER("+call+")", "FILTER(IF(?flag,true,IF(?b,"+call+",false)))"}) {
            assertTrue(GeometryFunctionRewrite.apply(parse(context)).toString().contains("urn:brep:internal:parallelCandidate"));
        }
        for (String context : new String[]{"BIND("+call+" AS ?p)", "FILTER(!"+call+")",
                "FILTER(IF("+call+",false,true))","FILTER(COALESCE("+call+",true))",
                "SERVICE <urn:remote> { FILTER("+call+") }"}) {
            var input = parse(context);
            assertSame(input,GeometryFunctionRewrite.apply(input));
        }
    }
    @Test void onlyPositiveFilterBranchesAllowLazyEqualGap(){
        var call = "f:hasEqualGap(?g,?a,?b,?precision)";
        for (String context : new String[]{"FILTER("+call+")", "FILTER(IF(?flag,true,IF(?b,"+call+",false)))"}) {
            assertTrue(GeometryFunctionRewrite.apply(parse(context)).toString().contains("urn:brep:internal:equalGapCandidate"));
        }
        for (String context : new String[]{"BIND("+call+" AS ?p)", "FILTER(!"+call+")",
                "FILTER(IF("+call+",false,true))", "FILTER(COALESCE("+call+",true))",
                "SERVICE <urn:remote> { FILTER("+call+") }"}) {
            var input = parse(context);
            assertSame(input,GeometryFunctionRewrite.apply(input));
        }
        assertTrue(org.eclipse.rdf4j.query.algebra.evaluation.function.FunctionRegistry.getInstance()
                .get(com.example.functions.BrepFunctions.EqualGapCandidate.URI).isEmpty());
    }
    private TupleExpr parse(String body){
        return new SPARQLParser().parseQuery("PREFIX f:<http://www.example.org/brepf#> SELECT * WHERE { "+body+" }",null).getTupleExpr();
    }
    @Test void onlyLocalEligibleCallsCauseACopy(){
        for(String body:new String[]{"SERVICE <urn:remote> { BIND(f:parallel(?a,?b) AS ?r) }",
                "BIND(f:parallel(?g,?a,?b) AS ?r)", "BIND(<urn:another:area>(?a) AS ?r)"}){
            var expr=parse(body);
            assertSame(expr,GeometryFunctionRewrite.apply(expr));
        }
        var expr=parse("SERVICE <urn:remote> { BIND(f:area(?a) AS ?r) } FILTER(f:parallel(?a,?b))");
        var rewritten=GeometryFunctionRewrite.apply(expr);
        assertNotSame(expr,rewritten);
        assertTrue(rewritten.toString().contains("brepf#area"));
        assertTrue(rewritten.toString().contains(ForwardGeometryFunction.URI));
        assertFalse(expr.toString().contains(ForwardGeometryFunction.URI));
    }

    @Test void repeatedOperandsReadNoTriplesAndNewOperandsReuseTheModelPayload(){
        var vf=SimpleValueFactory.getInstance();
        IRI a=vf.createIRI("urn:a"), b=vf.createIRI("urn:b"),g=vf.createIRI("urn:model"),h=vf.createIRI("urn:holder");
        Model data=new LinkedHashModel();
        for(IRI entity:new IRI[]{a,b})data.add(entity,BrepLiteral.iri("serializationID"),vf.createLiteral(entity.stringValue()),g);
        var literal=vf.createLiteral("test",BrepLiteral.DATATYPE);
        data.add(g,BrepLiteral.iri("hasSerialization"),h,g);
        data.add(h,BrepLiteral.HAS_GEOMETRY,literal,g);
        var source=new TripleSource(){
            int reads,payloadReads;
            public ValueFactory getValueFactory(){return vf;}
            public CloseableIteratorIteration<Statement> getStatements(Resource s, IRI p, Value o,Resource... contexts){
                reads++;
                if(p.equals(BrepLiteral.HAS_GEOMETRY))payloadReads++;
                return new CloseableIteratorIteration<>(data.filter(s,p,o,contexts).iterator());
            }
        };
        var owners=new GeometryOwners(null);
        assertEquals(literal,owners.of(a,source));
        int first=source.reads;
        for(int i=0;i<1000;i++)assertSame(literal,owners.of(a,source));
        assertEquals(first,source.reads);
        assertEquals(literal,owners.of(b,source));
        assertEquals(1,source.payloadReads);
    }
}
