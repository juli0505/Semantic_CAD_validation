# Import and validation

The [runner](run.sh) uses the classpath built by Maven. Run it from the repository root. Set `MODE=B0`, `B1`, `B2` or `B3` for a query or validation. The default here and the viewer setting are B3.

1. [StepToRdfConverter](src/main/java/com/example/pipeline/StepToRdfConverter.java) reads a STEP file, resolves units and writes TriG. [BrepPMIOntReasoner](src/main/java/com/example/pipeline/BrepPMIOntReasoner.java) uses ELK and the ontology property chains. The converter attaches the geometry literal.
2. [ModelGraph](src/main/java/com/example/pipeline/ModelGraph.java) requires one named model with one geometry scope. It copies relevant classifications into the named graph and loads an in-memory repository.
3. [ShaclSparqlRuleEngine](src/main/java/com/example/pipeline/ShaclSparqlRuleEngine.java) executes the supported SHACL rules. Rules with equal order read the same input. Later orders see the earlier results. RDF4J validates the enriched graph. Detection and validation share geometry within this invocation.
4. [RunQueries](src/main/java/com/example/pipeline/RunQueries.java) executes one or more read-only queries in file order. It writes SPARQL XML results for SELECT and ASK, Turtle for graph queries and hashes in `execution.json`. This is a new process with a fresh cache.

The local server and the command-line validator call the same rule and validation code. The engine implements the subset of SHACL rules used here. It does not claim full SHACL-AF support.

The shell scripts use a shared lock while a model is open and an exclusive lock during the Maven build. Multiple readers can run at once. Finish active runs before rebuilding in the same checkout. Use separate directories for outputs. Running Maven directly bypasses the lock.

For an upgrade, run `Infrastructure/build.sh clean` so removed classes cannot remain in the local build. If the JVM cannot load the native library, activate the original conda environment and check `ldd BrepSPARQL/target/native/libocc_wrapper.so` for unresolved libraries.
