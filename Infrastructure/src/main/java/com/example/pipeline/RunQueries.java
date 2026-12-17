package com.example.pipeline;

import com.example.occ.QueryGeometrySail;
import com.example.reasoning.ReasoningSwitch;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.eclipse.rdf4j.query.*;
import org.eclipse.rdf4j.query.resultio.*;
import org.eclipse.rdf4j.repository.sail.SailRepository;
import org.eclipse.rdf4j.rio.*;
import org.eclipse.rdf4j.sail.memory.MemoryStore;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.security.*;
import java.util.HexFormat;

/** Run read-only queries through the production geometry rewrite and query-owned object cache. */
public class RunQueries {
    public static void main(String[] args) throws Exception {
        var input=Path.of(args[0]);
        var directory=Path.of(args[1]);
        Files.createDirectories(directory);
        var json=new ObjectMapper();
        var receipt=json.createObjectNode().put("mode",args[2]);
        var queries=receipt.putArray("queries");
        var hash=MessageDigest.getInstance("SHA-256");
        ReasoningSwitch.set(ReasoningSwitch.Mode.valueOf(args[2]));
        var repo=new SailRepository(new QueryGeometrySail(new MemoryStore()));
        try (var conn=repo.getConnection()) {
            try(var data=new DigestInputStream(Files.newInputStream(input),hash)) {
                var format=Rio.getParserFormatForFileName(input.toString()).orElseThrow();
                conn.add(data,"urn:brepsparql:input:",format);
            }
            receipt.put("graphSha256",HexFormat.of().formatHex(hash.digest()));
            for(int i=3;i<args.length;i++) {
                var file=Path.of(args[i]);
                byte[] bytes=Files.readAllBytes(file);
                var query=conn.prepareQuery(QueryLanguage.SPARQL,new String(bytes,StandardCharsets.UTF_8),"urn:brepsparql:query:");
                var name=(i-2)+(query instanceof GraphQuery?".ttl":".srx");
                try(var output=Files.newOutputStream(directory.resolve(name))) {
                    if(query instanceof TupleQuery select)
                        select.evaluate(QueryResultIO.createTupleWriter(TupleQueryResultFormat.SPARQL,output));
                    else if(query instanceof BooleanQuery ask)
                        QueryResultIO.writeBoolean(ask.evaluate(),BooleanQueryResultFormat.SPARQL,output);
                    else if(query instanceof GraphQuery graph)
                        graph.evaluate(Rio.createWriter(RDFFormat.TURTLE,output));
                    else throw new IllegalArgumentException("Expected SELECT, ASK, CONSTRUCT or DESCRIBE");
                }
                queries.addObject().put("file",file.getFileName().toString())
                        .put("querySha256",HexFormat.of().formatHex(hash.digest(bytes))).put("result",name);
            }
        } finally {repo.shutDown();}
        json.writerWithDefaultPrettyPrinter().writeValue(directory.resolve("execution.json").toFile(),receipt);
    }
}
