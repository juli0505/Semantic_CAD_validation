package com.example.occ;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.repository.sail.SailRepository;
import org.eclipse.rdf4j.sail.memory.MemoryStore;
import java.util.*;

/** JNI query transport over a literal, using the exact SPARQL of the visualization builder. */
public final class GeometryDataset implements AutoCloseable {
    private final SailRepository repository;
    public final BrepLiteral.Decoded decoded;
    private final ObjectMapper json=new ObjectMapper();
    public long queryNanos,queryCount;
    public GeometryDataset(Literal literal){
        this(BrepLiteral.decode(literal));
    }
    GeometryDataset(BrepLiteral.ValidatedLiteral literal){this(BrepLiteral.decode(literal));}
    private GeometryDataset(BrepLiteral.Decoded decoded){
        this.decoded=decoded;repository=new SailRepository(new MemoryStore());repository.init();
        try(var c=repository.getConnection()){c.add(decoded.model());}catch(RuntimeException|Error e){repository.shutDown();throw e;}
    }
    public String graph(){return decoded.graph().stringValue();}
    /** Called synchronously from JNI only during first construction. */
    public String select(String sparql){long start=System.nanoTime();queryCount++;
        try(var c=repository.getConnection();var rows=c.prepareTupleQuery(sparql).evaluate()){
            List<Map<String,String>> values=new ArrayList<>();List<String> names=rows.getBindingNames();
            while(rows.hasNext()){var r=rows.next();Map<String,String> row=new LinkedHashMap<>();for(String name:names)row.put(name,r.hasBinding(name)?r.getValue(name).stringValue():"");values.add(row);}
            return json.writeValueAsString(values);
        }catch(Exception e){throw new IllegalStateException("Geometry dataset query failed",e);}finally{queryNanos+=System.nanoTime()-start;}
    }
    public Map<String,List<String>> aliases(){
        Map<String,List<String>> out=new LinkedHashMap<>();
        for(Statement st:decoded.model().filter(null,BrepLiteral.iri("serializationID"),null,decoded.graph()))out.computeIfAbsent(st.getObject().stringValue(),k->new ArrayList<>()).add(st.getSubject().stringValue());
        decoded.aliases().forEach((key,values)->out.computeIfAbsent(key,k->new ArrayList<>()).addAll(values));
        out.replaceAll((k,v)->v.stream().distinct().toList());return out;
    }
    public Map<String,List<String>> children(){
        Map<String,List<String>> out=new LinkedHashMap<>();
        for(Statement st:decoded.model().filter(null,null,null,decoded.graph()))if(st.getObject() instanceof IRI uri&&!st.getPredicate().equals(RDF.TYPE))out.computeIfAbsent(st.getSubject().stringValue(),k->new ArrayList<>()).add(uri.stringValue());
        return out;
    }
    @Override public void close(){repository.shutDown();}
}
