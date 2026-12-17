package com.example.functions;

import com.example.occ.*;
import com.example.reasoning.ReasoningSwitch;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.LinkedHashModel;
import org.eclipse.rdf4j.query.*;
import org.eclipse.rdf4j.repository.RepositoryConnection;
import org.eclipse.rdf4j.repository.sail.SailRepository;
import org.eclipse.rdf4j.sail.memory.MemoryStore;
import org.junit.jupiter.api.*;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class GeometryForwardingTest {
    private static final String NS = AnalyticGeometryFixture.N;
    private static final String PREFIX = "PREFIX f:<"+BrepFunctions.NS+"> PREFIX b:<"+BrepLiteral.B+"> ";
    private final AnalyticGeometryFixture box = new AnalyticGeometryFixture();
    private final SailRepository repo = new SailRepository(new QueryGeometrySail(new MemoryStore()));
    private RepositoryConnection c;

    @BeforeEach void open() {
        ReasoningSwitch.set(ReasoningSwitch.Mode.ON);
        repo.init();
        c=repo.getConnection();
        c.add(box.model);
        holder(box.graph,box.geometry);
    }
    @AfterEach void close() {
        c.close();
        repo.shutDown();
        ReasoningSwitch.reset();
        assertEquals(0,GeometryNative.liveModels());
    }
    private void holder(IRI graph,Literal geom) {
        IRI holder=iri(graph+"/holder");
        c.add(graph,BrepLiteral.iri("hasSerialization"),holder,graph);
        c.add(holder,BrepLiteral.HAS_GEOMETRY,geom,graph);
    }
    private static IRI iri(String s) {return AnalyticGeometryFixture.V.createIRI(s);}
    private static String ref(Object value) {return "<"+value+">";}
    private String id(String role) {return ref(box.roles.get(role));}
    private List<BindingSet> rows(String sparql) {
        try(var results=c.prepareTupleQuery(PREFIX+sparql).evaluate()) {return results.stream().toList();}
    }
    private Value bind(String expression) {
        return rows("SELECT ?r WHERE { BIND("+expression+" AS ?r) }").get(0).getValue("r");
    }
    private static double number(Value v) { return ((Literal)v).doubleValue(); }
    private static boolean bool(Value v) { return ((Literal)v).booleanValue(); }
    private IRI renamed(IRI id,String prefix) { return iri(id.stringValue().replace(NS,prefix)); }
    private Literal another(String prefix) {
        Model model=new LinkedHashModel();
        IRI graph=renamed(box.graph,prefix);
        for(Statement st:box.model) {
            Value obj=st.getObject();
            model.add(renamed((IRI)st.getSubject(),prefix),st.getPredicate(),
                    obj instanceof IRI i ? renamed(i,prefix) : obj,graph);
        }
        Literal geometry=BrepLiteral.encode(model,graph);
        c.add(model);holder(graph,geometry);
        return geometry;
    }

    @Test void forwardToOrdinaryOperatorsAndPreserveRows() {
        String pattern="VALUES (?a ?b) { ("+id("bottom")+" "+id("top")+") ("+id("bottom")+" "+id("top")+") } ";
        String start="SELECT ?d ?p ?c ?u WHERE { "+pattern;
        String calls="BIND(f:minDistance(?a,?b) AS ?d) BIND(f:parallel(?a,?b) AS ?p) "+
                "BIND(f:convex(?a,?b) AS ?c) BIND(f:convex(?a) AS ?u) }";
        var shortRows=rows(start+calls);
        var explicitRows=rows(start+ref(box.graph+"/holder")+" b:hasGeometry ?g . "+
                calls.replace("(?a","(?g,?a"));
        assertEquals(explicitRows,shortRows);
        assertEquals(2,shortRows.size());
        assertEquals(6,number(shortRows.get(0).getValue("d")),1e-10);
        assertTrue(bool(shortRows.get(0).getValue("p")));
        assertEquals(80,number(bind("f:area("+id("top")+")")),1e-10);
        assertTrue(bool(bind("f:instanceGeometry("+id("left")+","+id("right")+")")));
    }

    @Test void positiveFiltersForwardOnlyEntitiesAndKeepDuplicateRows() {
        String values = "SELECT ?a ?b WHERE { VALUES (?a ?b) { ("+id("bottom")+" "+id("top")+") "
                + "("+id("bottom")+" "+id("top")+") ("+id("bottom")+" "+id("left")+") } ";
        for (String call : List.of("f:parallel(?a,?b)", "f:hasEqualGap(?a,?b,0.001)")) {
            var shorthand = rows(values+"FILTER("+call+") }");
            var explicit = rows(values+ref(box.graph+"/holder")+" b:hasGeometry ?g . FILTER("
                    +call.replace("(?a","(?g,?a")+") }");
            assertEquals(explicit,shorthand);
            // These are analytic planes. Only parallel accepts that support type here.
            assertEquals(call.startsWith("f:parallel") ? 2 : 0,shorthand.size(),call);
        }
        assertNull(bind("f:hasEqualGap("+id("bottom")+","+id("top")+",0.001)"));
    }

    @Test void missingAmbiguousAndInvisibleOwnersPreserveErrorSemantics() {
        String expr="f:area("+id("top")+")", missing="f:area(<urn:absent>)";
        assertNull(bind(missing));
        assertNull(bind("f:area(123)"));
        assertEquals(7,number(bind("COALESCE("+missing+",7)")));
        assertEquals(1,rows("SELECT * WHERE { VALUES ?x {1} OPTIONAL { FILTER("+missing+">0) } }").size());
        assertTrue(rows("SELECT * WHERE { VALUES ?x {1} FILTER("+missing+">0) }").isEmpty());
        long models=GeometryNative.createdModels();
        // A singleton VALUES can itself be folded into a constant by RDF4J.
        var skipped=rows("SELECT ?r WHERE { GRAPH "+ref(box.graph)+" { ?a a b:Face } "+
                "BIND(IF(?a=<urn:absent>,f:area(?a),7) AS ?r) }");
        assertFalse(skipped.isEmpty());
        for(var r:skipped)assertEquals(7,number(r.getValue("r")));
        assertEquals(models,GeometryNative.createdModels());
        IRI graph=iri("urn:conflict");
        c.add(box.roles.get("top"),BrepLiteral.iri("serializationID"),iri("urn:id"),graph);
        holder(graph,box.geometry);
        assertNull(bind(expr));
        String select="SELECT ?r FROM NAMED "+ref(box.graph)+" WHERE { BIND("+expr+" AS ?r) }";
        assertEquals(80,number(rows(select).get(0).getValue("r")),1e-10);
        assertNull(rows(select.replace("NAMED ","")).get(0).getValue("r"));
        assertNull(rows(select.replace(ref(box.graph),"<urn:invisible>")).get(0).getValue("r"));
    }

    @Test void crossModelAndVariadicCalls() {
        String other="urn:second:";
        another(other);
        String origin=id("origin"),end=ref(renamed(box.roles.get("p345"),other));
        assertEquals(5,number(bind("f:minDistance("+origin+","+end+")")),1e-10);
        String refs=end+","+ref(renamed(box.roles.get("origin"),other));
        String zone="f:withinZone("+origin+","+refs+",1)";
        var prepared=c.prepareTupleQuery(PREFIX+"SELECT ?r WHERE { BIND(f:withinZone(?g1,?g2,"+
                origin+","+refs+",1) AS ?r) }");
        prepared.setBinding("g1",box.geometry);
        prepared.setBinding("g2",rows("SELECT ?g WHERE { "+ref(renamed(box.graph,other)+"/holder")+" b:hasGeometry ?g }").get(0).getValue("g"));
        try(var results=prepared.evaluate()) {
            Value explicit=results.next().getValue("r");
            assertNotNull(explicit);assertEquals(explicit,bind(zone));
        }
        assertNull(bind("f:withinZone("+origin+","+end+","+id("p345")+",1)"));
    }

    @Test void reusePreparedQueryAcrossChangesInDatasetAndBindings() {
        var query=c.prepareTupleQuery(PREFIX+"SELECT ?r WHERE { BIND(f:area(?a) AS ?r) }");
        query.setBinding("a",box.roles.get("top"));
        query.setDataset(new org.eclipse.rdf4j.query.impl.SimpleDataset());
        try(var result=query.evaluate()){assertEquals(80,number(result.next().getValue("r")),1e-10);}
        var hidden=new org.eclipse.rdf4j.query.impl.SimpleDataset();
        hidden.addNamedGraph(iri("urn:other"));
        query.setDataset(hidden);
        try(var result=query.evaluate()){assertNull(result.next().getValue("r"));}
        query.setDataset(null);
        query.setBinding("a",box.roles.get("left"));
        try(var result=query.evaluate()){assertEquals(48,number(result.next().getValue("r")),1e-10);}
    }

    @Test void toleranceWidthIsForwardedAsAnOptionAndIsolatedBetweenCalls() {
        var args=id("bottom")+","+id("top");
        var result=rows("SELECT * WHERE { "+ref(box.graph+"/holder")+" b:hasGeometry ?g . "
                +"BIND(f:ta-minDistance("+args+",2,0.1) AS ?wide) "
                +"BIND(f:ta-minDistance(?g,"+args+",2,0.1) AS ?explicit) "
                +"BIND(f:ta-minDistance("+args+",2) AS ?source) "
                +"BIND(f:ta-minDistance("+args+",2,0) AS ?zero) }").get(0);
        assertNotNull(result.getValue("wide"));
        assertNotNull(result.getValue("source"));
        assertEquals(result.getValue("explicit"),result.getValue("wide"));
        assertEquals(result.getValue("source"),result.getValue("zero"));
        assertNotEquals(result.getValue("wide"),result.getValue("zero"));
    }

    @Test void allOwnershipStatementsMustBeInTheModelGraph() {
        String expr="f:area("+id("top")+")";
        IRI graph=box.graph, holder=iri(graph+"/holder"),extra=iri(graph+"/copy");
        c.add(graph,BrepLiteral.iri("hasSerialization"),extra,graph);
        c.add(extra,BrepLiteral.HAS_GEOMETRY,box.geometry,graph);
        assertEquals(80,number(bind(expr)),1e-10);
        c.add(extra,BrepLiteral.HAS_GEOMETRY,AnalyticGeometryFixture.V.createLiteral("different",BrepLiteral.DATATYPE),graph);
        assertNull(bind(expr));
        c.remove(extra,BrepLiteral.HAS_GEOMETRY,null,graph);
        c.remove(holder,BrepLiteral.HAS_GEOMETRY,null,graph);
        c.add(holder,BrepLiteral.HAS_GEOMETRY,box.geometry,iri("urn:elsewhere"));
        assertNull(bind(expr));
    }

    @Test void everyNominalSignatureAgreesWithExplicitForwarding() {
        String[] calls={"instanceGeometry bottom top","area top","volume solid","parallel top bottom",
                "minDistance origin p345","minAngle top front","orthogonal top front","concentric circle0 circle1",
                "coplanar top front","intersects top front","skew edge01 edge03","in inside solid",
                "tangent top front","convex top","concave top","convex top front","concave top front",
                "connected top bottom","projOverlap top bottom","asymptotic edge01 bottom",
                "withinZone origin p345 inside 1","rotationalSupport top circle0"};
        StringBuilder explicit=new StringBuilder(),shortForm=new StringBuilder();
        for(int i=0;i<calls.length;i++){
            var parts=calls[i].split(" ");
            var operands=new StringJoiner(",");
            for(int j=1;j<parts.length;j++)operands.add(parts[j].equals("1")?"1":id(parts[j]));
            String prefix=" BIND(f:"+parts[0]+"(", suffix=operands+") AS ?r"+i+")";
            shortForm.append(prefix).append(suffix);
            explicit.append(prefix).append("?g,").append(suffix);
        }
        var actual=rows("SELECT * WHERE { "+shortForm+" }").get(0);
        var reference=rows("SELECT * WHERE { "+ref(box.graph+"/holder")+" b:hasGeometry ?g . "+explicit+" }").get(0);
        for(int i=0;i<calls.length;i++)assertEquals(reference.getValue("r"+i),actual.getValue("r"+i),calls[i]);
        assertTrue(actual.size()>=18,"Expected bound ordinary operators on the analytic fixture");
    }
}
