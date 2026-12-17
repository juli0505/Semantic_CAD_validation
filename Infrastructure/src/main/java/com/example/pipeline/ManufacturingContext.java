package com.example.pipeline;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.DeserializationFeature;
import com.example.occ.PmiFactIndex;
import org.eclipse.rdf4j.model.IRI;
import org.eclipse.rdf4j.model.Model;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.DigestInputStream;
import java.security.MessageDigest;
import java.util.HexFormat;

/** Attach externally supplied manufacturing facts for this exact input to its model graph. */
final class ManufacturingContext {
    private static final ObjectMapper JSON=new ObjectMapper().enable(DeserializationFeature.USE_BIG_DECIMAL_FOR_FLOATS)
            .enable(com.fasterxml.jackson.core.JsonParser.Feature.STRICT_DUPLICATE_DETECTION);
    private static final SimpleValueFactory VF=SimpleValueFactory.getInstance();
    private static IRI p(String name){return VF.createIRI(PmiFactIndex.P,name);}
    private static String text(JsonNode node,String key) {
        JsonNode v=node.required(key);
        if(!v.isTextual()||v.textValue().isBlank())throw new IllegalArgumentException("Expected non-empty "+key);
        return v.textValue();
    }
    static void attach(Model model,IRI graph,Path source,Path context) throws Exception {
        var root=JSON.readTree(context.toFile());
        var digest=MessageDigest.getInstance("SHA-256");
        try(var in=new DigestInputStream(Files.newInputStream(source),digest)){in.transferTo(OutputStream.nullOutputStream());}
        if(!HexFormat.of().formatHex(digest.digest()).equalsIgnoreCase(text(root,"sourceSha256")))
            throw new IllegalArgumentException("Manufacturing context refers to a different source file");
        for(String key:new String[]{"manufacturingProcess","workpieceMaterial"})
            if(root.has(key))model.add(graph,p(key),VF.createLiteral(text(root,key)),graph);
        if(!root.has("rules"))return;
        if(!root.get("rules").isArray())throw new IllegalArgumentException("Expected an array of dimensional default rules");
        int i=0;
        for(var rule:root.get("rules")){
            IRI id=VF.createIRI(graph.stringValue()+"/dimensional-default/"+i++);
            model.add(graph,p("hasDefaultDimensionRule"),id,graph);
            for(String key:new String[]{"manufacturingProcess","workpieceMaterial","policySource"})
                model.add(id,p(key),VF.createLiteral(text(rule,key)),graph);
            var width=rule.required("defaultHalfWidthMm");
            if(!width.isNumber()||width.decimalValue().signum()<0||!Double.isFinite(width.doubleValue()))
                throw new IllegalArgumentException("Expected a finite nonnegative defaultHalfWidthMm");
            model.add(id,p("defaultHalfWidthMm"),VF.createLiteral(width.decimalValue()),graph);
        }
    }
}
