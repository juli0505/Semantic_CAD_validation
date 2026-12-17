package com.example.pipeline;

import com.example.occ.BrepLiteral;
import com.example.occ.QueryGeometrySail;
import org.eclipse.rdf4j.model.vocabulary.SHACL;
import org.eclipse.rdf4j.repository.sail.SailRepository;
import org.eclipse.rdf4j.sail.memory.MemoryStore;
import org.eclipse.rdf4j.sail.shacl.ShaclValidator;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.rio.*;
import java.nio.file.*;
import java.util.*;

final class ModelGraph {
    static Model parse(Path path, RDFFormat format) throws Exception {
        try (var in = Files.newInputStream(path)) {
            return Rio.parse(in, path.toUri().toString(), format);
        }
    }

    /** Prepare one converter export for feature detection. Copy default-graph face classes
     * only for faces of the named model that owns the geometry literal. */
    public static Resource prepareGeometry(Model data) {
        var graphs = new HashSet<Resource>();
        var literals = new HashSet<Value>();
        for (var st : data.filter(null, BrepLiteral.HAS_GEOMETRY, null)) {
            var graph = st.getContext();
            if (graph != null && BrepLiteral.isGeometry(st.getObject())
                    && data.contains(graph, BrepLiteral.iri("hasSerialization"), st.getSubject(), graph)) {
                graphs.add(graph);
                literals.add(st.getObject());
            }
        }
        if (graphs.size() != 1) throw new IllegalArgumentException("Expected one named model with its typed geometry literal; found " + graphs.size());
        if (literals.size() != 1) throw new IllegalArgumentException("The rules require one geometry scope per model graph; found " + literals.size());
        var graph = graphs.iterator().next();
        for (var name : List.of("PlanarFace","ConicalFace","CylindricalFace","ToroidalFace","BSplineFace")) {
            var type = BrepLiteral.iri(name);
            for (var face : Set.copyOf(data.filter(null, RDF.TYPE, type, (Resource)null).subjects())) {
                if (data.contains(face, RDF.TYPE, BrepLiteral.iri("Face"), graph))
                    data.add(face, RDF.TYPE, type, graph);
            }
        }
        return graph;
    }


    record Metrics(int rules, int violations, int warnings, long detectionNs, long validationNs) {}

    @FunctionalInterface
    interface Output {
        void write(SailRepository repository, Model results, Metrics metrics) throws Exception;
    }

    /** Share geometry across detection and validation of one model. Export after both timers stop. */
    static void evaluate(Model data, Model rules, String constraints, Output output) throws Exception {
        var working = new SailRepository(QueryGeometrySail.forUseCase(new MemoryStore()));
        working.init();
        try {
            try (var connection = working.getConnection()) {
                connection.add(data);
                data.getNamespaces().forEach(n -> connection.setNamespace(n.getPrefix(), n.getName()));
            }
            long start = System.nanoTime();
            var execution = new ShaclSparqlRuleEngine(List.of()).executeWithReport(working, rules);
            long detected = System.nanoTime();
            var validator = ShaclValidator.builder().withShapes(constraints, RDFFormat.TURTLE).build();
            var report = validator.validate(working.getSail());
            if (report.isTruncated()) throw new IllegalStateException("RDF4J truncated the validation report");
            Model results = report.asModel();
            long validated = System.nanoTime();
            output.write(working, results, new Metrics(execution.ruleMetrics().size(),
                    results.filter(null, SHACL.RESULT_SEVERITY, SHACL.VIOLATION).size(),
                    results.filter(null, SHACL.RESULT_SEVERITY, SHACL.WARNING).size(),
                    detected - start, validated - detected));
        } finally {
            working.shutDown();
        }
    }
}
