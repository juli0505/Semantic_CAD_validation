package com.example.pipeline;

import com.example.reasoning.ReasoningSwitch;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.nio.file.Files;
import java.nio.file.Path;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.rio.RDFFormat;
import org.eclipse.rdf4j.rio.Rio;
import org.eclipse.rdf4j.rio.helpers.TurtleWriterSettings;

/** Run one use case on an existing classified graph. */
public final class Validate {
    public static void main(String[] args) throws Exception {
        Path shapes = Path.of(args[0]);
        Path out = Path.of(args[2]);
        ReasoningSwitch.set(ReasoningSwitch.Mode.valueOf(args[3]));
        var data = ModelGraph.parse(Path.of(args[1]), RDFFormat.TRIG);
        var graph = ModelGraph.prepareGeometry(data);
        if (args.length == 5) {
            var vf = SimpleValueFactory.getInstance();
            String ns = "http://www.example.org/BrepPMIOnt/uc1#";
            var material = vf.createIRI(ns, "materialClass");
            if (data.contains(graph, material, null))
                throw new IllegalArgumentException("The graph already declares materialClass");
            data.add(graph, material, vf.createIRI(ns, "Plastic"));
        }
        var rules = ModelGraph.parse(shapes.resolve("feature.ttl"), RDFFormat.TURTLE);
        String constraints = Files.readString(shapes.resolve("validation.ttl"));
        Files.createDirectories(out);
        ModelGraph.evaluate(data, rules, constraints, (repository, results, metrics) -> {
            try (var report = Files.newOutputStream(out.resolve("report.ttl"))) {
                // Turtle shorthand can change the lexical form of a numeric RDF term.
                var writer = Rio.createWriter(RDFFormat.TURTLE, report);
                writer.set(TurtleWriterSettings.ABBREVIATE_NUMBERS, false);
                Rio.write(results, writer);
            }
            try (var connection = repository.getConnection();
                 var inferred = Files.newOutputStream(out.resolve("features.trig"))) {
                var writer = Rio.createWriter(RDFFormat.TRIG, inferred);
                writer.set(TurtleWriterSettings.ABBREVIATE_NUMBERS, false);
                connection.export(writer);
            }
            var json = new ObjectMapper();
            var summary = json.createObjectNode().put("mode", args[3])
                    .put("useCase", shapes.getFileName().toString()).put("plasticAssumed", args.length == 5);
            summary.set("metrics", json.valueToTree(metrics));
            json.writerWithDefaultPrettyPrinter().writeValue(out.resolve("summary.json").toFile(), summary);
            System.out.println(summary);
        });
    }
}
