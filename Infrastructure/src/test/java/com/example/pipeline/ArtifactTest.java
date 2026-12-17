package com.example.pipeline;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import org.eclipse.rdf4j.model.Model;
import org.eclipse.rdf4j.model.Resource;
import org.eclipse.rdf4j.model.util.Models;
import org.eclipse.rdf4j.model.vocabulary.SHACL;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.query.algebra.FunctionCall;
import org.eclipse.rdf4j.query.algebra.evaluation.function.FunctionRegistry;
import org.eclipse.rdf4j.query.algebra.helpers.AbstractQueryModelVisitor;
import org.eclipse.rdf4j.query.parser.sparql.SPARQLParser;
import org.eclipse.rdf4j.rio.RDFFormat;
import org.eclipse.rdf4j.rio.Rio;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class ArtifactTest {
    private static final Path ROOT = Path.of("..");
    private static final String BREPF = "http://www.example.org/brepf#";
    private static final String PMIF = "http://www.example.org/pmif#";

    private Model ontology(String name) throws Exception {
        try (var in = getClass().getResourceAsStream("/ontologies/" + name)) {
            assertNotNull(in, name);
            Model bundled = Rio.parse(in, "urn:test:", RDFFormat.TURTLE);
            assertFalse(bundled.isEmpty(), name);
            return bundled;
        }
    }

    @Test void packagedVocabulariesParse() throws Exception {
        try (var files = Files.list(ROOT.resolve("Ontologies"))) {
            for (var file : files.filter(p -> p.toString().endsWith(".ttl")).toList())
                ontology(file.getFileName().toString());
        }
    }

    @Test void registeredFunctionsMatchPublishedTerms() throws Exception {
        var vf = SimpleValueFactory.getInstance();
        Set<String> declared = new TreeSet<>();
        ontology("brepf.ttl").filter(null, RDF.TYPE, vf.createIRI(BREPF, "GeometryFunction"))
                .subjects().forEach(term -> declared.add(term.stringValue()));
        ontology("pmif.ttl").filter(null, RDF.TYPE, vf.createIRI(PMIF, "ToleranceFunction"))
                .subjects().forEach(term -> declared.add(term.stringValue()));
        Set<String> registered = new TreeSet<>();
        for (String id : FunctionRegistry.getInstance().getKeys())
            if (id.startsWith(BREPF) || id.startsWith(PMIF)) registered.add(id);
        assertFalse(declared.isEmpty());
        assertEquals(declared, registered);
    }

    private void check(String sparql) {
        var query = new SPARQLParser().parseQuery(sparql, "urn:test:");
        query.getTupleExpr().visit(new AbstractQueryModelVisitor<RuntimeException>() {
            @Override public void meet(FunctionCall call) {
                String iri = call.getURI();
                if (iri.startsWith(BREPF) || iri.startsWith(PMIF) || iri.startsWith("urn:brep:"))
                    assertTrue(FunctionRegistry.getInstance().has(iri), iri);
                super.meet(call);
            }
        });
    }

    @Test void viewerAcceptsLocalSelectAndRejectsNestedService() {
        ModelServer.requireLocalSelect("SELECT * WHERE { ?s ?p ?o FILTER(str(?o) = 'SERVICE') }");
        assertThrows(IllegalArgumentException.class, () -> ModelServer.requireLocalSelect(
                "SELECT * WHERE { { SELECT * WHERE { SERVICE SILENT <urn:test:other> { ?s ?p ?o } } } }"));
        assertThrows(IllegalArgumentException.class, () -> ModelServer.requireLocalSelect("ASK { ?s ?p ?o }"));
    }

    private String prefixes(Model shapes, Resource rule) {
        var result = new StringBuilder();
        for (var group : shapes.filter(rule, SHACL.PREFIXES, null).objects()) {
            for (var item : shapes.filter((Resource) group, SHACL.DECLARE, null).objects()) {
                var declaration = (Resource) item;
                var name = Models.getPropertyString(shapes, declaration, SHACL.PREFIX_PROP).orElseThrow();
                var iri = Models.getPropertyString(shapes, declaration, SHACL.NAMESPACE_PROP).orElseThrow();
                result.append("PREFIX ").append(name).append(": <").append(iri).append(">\n");
            }
        }
        return result.toString();
    }

    @Test void allRuleBodiesConstraintsAndViewerPresetsParse() throws Exception {
        for (String useCase : List.of("UC1", "UC2", "UC3")) {
            var dir = ROOT.resolve("UseCases").resolve(useCase);
            String select = Files.readString(dir.resolve("query.rq")).strip();
            check(select);
            for (String kind : List.of("feature", "validation")) {
                var shapes = ModelGraph.parse(dir.resolve(kind + ".ttl"), RDFFormat.TURTLE);
                var predicate = kind.equals("feature") ? SHACL.CONSTRUCT : SHACL.SELECT;
                var queries = shapes.filter(null, predicate, null);
                assertFalse(queries.isEmpty(), dir + "/" + kind);
                for (var query : queries)
                    check(prefixes(shapes, query.getSubject()) + query.getObject().stringValue());
                if (predicate.equals(SHACL.SELECT))
                    assertTrue(queries.objects().stream().anyMatch(q -> q.stringValue().strip().equals(select)),
                            dir + "/query.rq differs from the SHACL violation query");
            }
        }
        try (var files = Files.list(ROOT.resolve("Viewer/resources"))) {
            for (var file : files.filter(p -> p.toString().endsWith(".rq")).toList()) {
                var query = Files.readString(file).replace("{{GRAPH}}", "urn:test:model");
                ModelServer.requireLocalSelect(query);
                check(query);
            }
        }
    }
}
