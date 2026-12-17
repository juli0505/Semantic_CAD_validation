import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.LinkedHashModel;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.query.resultio.helpers.QueryResultCollector;
import org.eclipse.rdf4j.model.util.Models;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.model.vocabulary.SHACL;
import org.eclipse.rdf4j.query.BindingSet;
import org.eclipse.rdf4j.query.resultio.QueryResultIO;
import org.eclipse.rdf4j.query.resultio.TupleQueryResultFormat;
import org.eclipse.rdf4j.rio.*;
import org.eclipse.rdf4j.rio.helpers.AbstractRDFHandler;

/** Compare the public UC facts, validation reports and SELECT multisets for one common input. */
public class Agreement {
    private static final String UC = "http://www.example.org/BrepPMIOnt/uc";
    private static final Set<String> VOCABULARIES = Set.of(UC + "1#", UC + "2#", UC + "3#");

    record Finding(Value focus, Value value) {}
    record Answers(Model features, Model report, List<String> columns, Map<BindingSet, Integer> rows) {}

    private static void require(boolean condition, String detail) {
        if (!condition) throw new IllegalStateException(detail);
    }

    // Only keep UC vocabulary statements. The geometry literal can be hundreds of MB.
    private static Model features(Path path) throws Exception {
        Model features = new LinkedHashModel();
        var parser = Rio.createParser(RDFFormat.TRIG);
        parser.setRDFHandler(new AbstractRDFHandler() {
            @Override public void handleStatement(Statement st) {
                IRI p = st.getPredicate();
                if (VOCABULARIES.contains(p.getNamespace()) ||
                        (p.equals(RDF.TYPE) && st.getObject() instanceof IRI type
                        && VOCABULARIES.contains(type.getNamespace()))) {
                    features.add(st);
                }
            }
        });
        try (var in = Files.newInputStream(path)) {
            parser.parse(in, path.toUri().toString());
        }
        return features;
    }

    private static Value one(Model model, Resource subject, IRI property) {
        var values = model.filter(subject, property, null).objects();
        require(values.size() == 1, "Expected exactly one " + property + " on " + subject);
        return values.iterator().next();
    }

    static Answers read(Path directory) throws Exception {
        var facts = features(directory.resolve("features.trig"));
        Model report;
        try (var in = Files.newInputStream(directory.resolve("report.ttl"))) {
            report = Rio.parse(in, RDFFormat.TURTLE);
        }
        require(report.filter(null, RDF.TYPE, SHACL.VALIDATION_REPORT).size() == 1,
                "Missing or ambiguous SHACL report in " + directory);
        var violations = new HashMap<Finding, Integer>();
        for (Resource result : report.filter(null, SHACL.RESULT_SEVERITY, SHACL.VIOLATION).subjects()) {
            var key = new Finding(one(report, result, SHACL.FOCUS_NODE), one(report, result, SHACL.VALUE));
            violations.merge(key, 1, Integer::sum);
        }
        var rows = new HashMap<BindingSet, Integer>();
        var findings = new HashMap<Finding, Integer>();
        var results = new QueryResultCollector();
        try (var in = Files.newInputStream(directory.resolve("select/1.srx"))) {
            QueryResultIO.parseTuple(in, TupleQueryResultFormat.SPARQL, results, SimpleValueFactory.getInstance());
        }
        var columns = List.copyOf(results.getBindingNames());
        require(columns.containsAll(List.of("this", "value")), "Missing SELECT columns in " + directory);
        for (var row : results.getBindingSets()) {
            rows.merge(row, 1, Integer::sum);
            findings.merge(new Finding(row.getValue("this"), row.getValue("value")), 1, Integer::sum);
        }
        require(findings.equals(violations), "SHACL and SELECT disagree on focus or value in " + directory);
        System.out.printf("%s | %d UC statements | %d violations | %d warnings%n",
                directory.getFileName(), facts.size(), violations.values().stream().mapToInt(i -> i).sum(),
                report.filter(null, SHACL.RESULT_SEVERITY, SHACL.WARNING).size());
        return new Answers(facts, report, columns, rows);
    }

    public static void main(String[] args) throws Exception {
        var root = Path.of(args[0]);
        var base = read(root.resolve("B0"));
        for (String mode : List.of("B1", "B2", "B3")) {
            var candidate = read(root.resolve(mode));
            require(Models.isomorphic(base.features(), candidate.features()), mode + " changed UC statements");
            require(Models.isomorphic(base.report(), candidate.report()), mode + " changed the SHACL report");
            require(base.columns().equals(candidate.columns()) && base.rows().equals(candidate.rows()),
                    mode + " changed projected variables, RDF terms or multiplicities");
        }
        System.out.println("B0 through B3 agree for this input.");
    }
}
