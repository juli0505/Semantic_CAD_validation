package com.example.pipeline;

import com.example.occ.QueryGeometrySail;
import com.example.reasoning.ReasoningSwitch;
import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.net.InetSocketAddress;
import java.net.URLDecoder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.HashSet;
import java.util.UUID;
import org.eclipse.rdf4j.model.Model;
import org.eclipse.rdf4j.model.Resource;
import org.eclipse.rdf4j.query.algebra.Service;
import org.eclipse.rdf4j.query.algebra.helpers.AbstractQueryModelVisitor;
import org.eclipse.rdf4j.query.parser.ParsedTupleQuery;
import org.eclipse.rdf4j.query.parser.sparql.SPARQLParser;
import org.eclipse.rdf4j.query.resultio.QueryResultIO;
import org.eclipse.rdf4j.query.resultio.TupleQueryResultFormat;
import org.eclipse.rdf4j.repository.sail.SailRepository;
import org.eclipse.rdf4j.rio.RDFFormat;
import org.eclipse.rdf4j.sail.memory.MemoryStore;
import static java.nio.charset.StandardCharsets.UTF_8;

/** Local RDF4J repository with one isolated rule and validation run per input. */
public final class ModelServer {
    private final SailRepository repository = new SailRepository(new QueryGeometrySail(new MemoryStore()));
    private final HashSet<Resource> graphs = new HashSet<>();

    private void load(Path input, Model rules, String constraints) throws Exception {
        Path trig = Files.createTempFile("brepsparql-", ".trig");
        Model data;
        try {
            StepToRdfConverter.convert(input.toFile(), trig.toFile());
            data = ModelGraph.parse(trig, RDFFormat.TRIG);
        } finally {
            Files.deleteIfExists(trig);
        }
        Resource graph = ModelGraph.prepareGeometry(data);
        if (!graphs.add(graph)) throw new IllegalArgumentException("Duplicate model graph " + graph);
        ModelGraph.evaluate(data, rules, constraints, (working, results, metrics) -> {
            try (var source = working.getConnection();
                 var statements = source.getStatements(null, null, null, false);
                 var target = repository.getConnection()) {
                target.begin();
                target.add(statements);
                target.add(results, target.getValueFactory().createIRI("urn:brepsparql:validation"));
                target.commit();
            }
            System.out.println(graph + " | B3 | " + metrics);
        });
    }

    /** The embedded viewer reads one local repository. Reject federation even inside subqueries. */
    static void requireLocalSelect(String query) {
        var parsed = new SPARQLParser().parseQuery(query, null);
        if (!(parsed instanceof ParsedTupleQuery))
            throw new IllegalArgumentException("The viewer expects a SELECT query");
        parsed.getTupleExpr().visit(new AbstractQueryModelVisitor<RuntimeException>() {
            @Override public void meet(Service node) {
                throw new IllegalArgumentException("The viewer does not send queries to remote services");
            }
        });
    }

    private void select(HttpExchange exchange) throws IOException {
        try (exchange) {
            if (!exchange.getRequestMethod().equals("POST")
                    || exchange.getRequestHeaders().containsKey("Origin")
                    || !exchange.getHttpContext().getPath().equals(exchange.getRequestURI().getPath())) {
                exchange.sendResponseHeaders(403, -1);
                return;
            }
            byte[] response;
            int status;
            try (var connection = repository.getConnection()) {
                String body = new String(exchange.getRequestBody().readAllBytes(), UTF_8);
                String query = body.startsWith("query=") ? URLDecoder.decode(body.substring(6), UTF_8) : body;
                requireLocalSelect(query);
                var bytes = new ByteArrayOutputStream();
                connection.prepareTupleQuery(query).evaluate(
                        QueryResultIO.createTupleWriter(TupleQueryResultFormat.JSON, bytes));
                response = bytes.toByteArray();
                exchange.getResponseHeaders().set("Content-Type", "application/sparql-results+json");
                status = 200;
            } catch (RuntimeException error) {
                response = error.toString().getBytes(UTF_8);
                status = 400;
            }
            exchange.sendResponseHeaders(status, response.length);
            exchange.getResponseBody().write(response);
        }
    }

    public static void main(String[] args) throws Exception {
        if (args.length < 3) throw new IllegalArgumentException("Expected SHAPES_DIRECTORY ENDPOINT_FILE STEP...");
        ReasoningSwitch.set(ReasoningSwitch.Mode.B3);
        var app = new ModelServer();
        var shapes = Path.of(args[0]);
        var rules = ModelGraph.parse(shapes.resolve("feature.ttl"), RDFFormat.TURTLE);
        var constraints = Files.readString(shapes.resolve("validation.ttl"));
        app.repository.init();
        for (int i = 2; i < args.length; i++) app.load(Path.of(args[i]), rules, constraints);
        var server = HttpServer.create(new InetSocketAddress("127.0.0.1", 0), 0);
        String path = "/rdf4j-server/repositories/demo-" + UUID.randomUUID();
        server.createContext(path, app::select);
        Runtime.getRuntime().addShutdownHook(new Thread(() -> {
            server.stop(0);
            app.repository.shutDown();
        }));
        String url = "http://127.0.0.1:" + server.getAddress().getPort() + path;
        server.start();
        try {
            // The launcher polls the endpoint file. Publish only a complete URL.
            Path endpoint = Path.of(args[1]);
            Path pending = endpoint.resolveSibling(endpoint.getFileName() + ".pending");
            Files.writeString(pending, url + "\n");
            Files.move(pending, endpoint, StandardCopyOption.ATOMIC_MOVE);
        } catch (IOException failure) {
            server.stop(0);
            throw failure;
        }
        System.out.println("Local RDF4J SELECT endpoint ready");
    }
}
