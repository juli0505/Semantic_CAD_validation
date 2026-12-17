import java.nio.file.Path;
import org.eclipse.rdf4j.model.IRI;
import org.eclipse.rdf4j.model.Literal;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.model.vocabulary.SHACL;

/** Expected dimensions come from examples.cpp. No model identifiers enter the query implementation. */
public class ExampleChecks {
    private static IRI term(String local) {
        return SimpleValueFactory.getInstance().createIRI("http://www.example.org/BrepPMIOnt/" + local);
    }

    private static void check(Path suite, String part, String type, int count,
                              Double expected, String constraint) throws Exception {
        var answers = Agreement.read(suite.resolve(part).resolve("B3"));
        var features = answers.features().filter(null, RDF.TYPE, term(type)).subjects();
        if (features.size() != count)
            throw new AssertionError(part + " returned " + features.size() + " instances of " + type);
        if (answers.report().contains(null, SHACL.RESULT_SEVERITY, SHACL.WARNING))
            throw new AssertionError(part + " produced a warning");
        int rows = answers.rows().values().stream().mapToInt(Integer::intValue).sum();
        if (rows != (expected == null ? 0 : 1))
            throw new AssertionError(part + " returned " + rows + " violations");
        if (expected == null) return;
        var row = answers.rows().keySet().iterator().next();
        // These analytic examples have no PMI. Allow only floating point noise.
        if (!(row.getValue("value") instanceof Literal number) ||
                !(Math.abs(number.doubleValue() - expected) <= 1e-9))
            throw new AssertionError(part + " expected " + expected + " but got " + row);
        if (constraint != null && !term(constraint).equals(row.getValue("constraint")))
            throw new AssertionError(part + " reported a different constraint");
    }

    public static void main(String[] args) throws Exception {
        Path suite = Path.of(args[0]);
        check(suite, "short",   "uc3#Tube", 1, null, null);
        check(suite, "limit",   "uc3#Tube", 1, 0.0, null);
        check(suite, "tall",    "uc3#Tube", 1, -2.0, null);
        check(suite, "plain",   "uc1#Marking", 0, 8.25, null);
        check(suite, "marked",  "uc1#Marking", 1, null, null);
        check(suite, "marked",  "uc1#EngravedCharacter", 8, null, null);
        check(suite, "thin",    "uc2#ThicknessTransition", 1, 0.6, "uc2#MinimumThickness");
        check(suite, "change",  "uc2#ThicknessTransition", 1, 0.1, "uc2#MinimumChange");
        check(suite, "regular", "uc2#ThicknessTransition", 1, null, null);
        System.out.println("All eight STEP examples matched their expected features and values.");
    }
}
