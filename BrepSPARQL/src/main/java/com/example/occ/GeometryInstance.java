package com.example.occ;
import com.fasterxml.jackson.databind.*;
import org.eclipse.rdf4j.model.Literal;
import java.nio.file.Path;
import java.util.*;

/** A single model hierarchy, constructed once and retained by one query. */
public final class GeometryInstance implements AutoCloseable {
    private static final ObjectMapper JSON=new ObjectMapper();
    public record ObjectRef(String id,String kind,long objectHandle,long shapeHandle,JsonNode metadata,List<String> children){}
    private long owner;
    private PmiFactIndex pmiIndex;
    private ToleranceEstimate toleranceEstimate;
    synchronized ToleranceEstimate toleranceEstimate() {
        requireOpen();
        if(toleranceEstimate==null)toleranceEstimate=new ToleranceEstimate(this);
        return toleranceEstimate;
    }
    private final Map<PmiRequest,PmiPreflight.Result> pmiPreflights=new HashMap<>();
    private record PmiRequest(PmiPreflight.Operation operation,String left,String right) {}
    private final Map<String,ObjectRef> objects=new HashMap<>();
    private final Map<String,String> unavailableReasons=new HashMap<>();
    private final Map<String,List<String>> aliases;
    private final String literalLabel;
    public final long decodeNs,constructNs,mapNs,totalNs,queryNs,pmiSnapshotNs;
    public final int queryCount;
    public final String contentKey;
    final boolean preservesDimensionIdentity;
    GeometryInstance(Literal literal){this(literal,null);}
    GeometryInstance(BrepLiteral.ValidatedLiteral literal){this(literal.literal,literal);}
    private GeometryInstance(Literal literal,BrepLiteral.ValidatedLiteral validated){
        long start=System.nanoTime();contentKey=validated==null?BrepLiteral.key(literal):validated.key;literalLabel=literal.getLabel();
        try(GeometryDataset dataset=validated==null?new GeometryDataset(literal):new GeometryDataset(validated)){
            preservesDimensionIdentity=dataset.decoded.model().contains(dataset.decoded.graph(),
                    BrepLiteral.iri("canonicalizationProfile"),org.eclipse.rdf4j.model.impl.SimpleValueFactory.getInstance()
                            .createLiteral(com.example.pipeline.StructuralDeduplicator.PROFILE),dataset.decoded.graph());
            long ready=System.nanoTime();decodeNs=ready-start;aliases=dataset.aliases();Map<String,List<String>> children=dataset.children();
            long pmiStart=System.nanoTime();
            pmiIndex=PmiFactIndex.capture(dataset.decoded.model(),dataset.decoded.graph());
            pmiSnapshotNs=System.nanoTime()-pmiStart;
            owner=GeometryNative.create(dataset,dataset.graph());if(owner==0)throw new IllegalStateException("Native model construction failed");
            long built=System.nanoTime();constructNs=built-ready-pmiSnapshotNs;JsonNode description=JSON.readTree(GeometryNative.describe(owner,false));
            for(JsonNode row:description.path("objects")){
                String id=row.path("id").asText();objects.put(id,new ObjectRef(id,row.path("kind").asText(),Long.parseLong(row.path("objectHandle").asText()),row.has("shapeHandle")?Long.parseLong(row.get("shapeHandle").asText()):0,row,List.copyOf(children.getOrDefault(id,List.of()))));
            }
            for(JsonNode row:description.path("unavailable"))
                unavailableReasons.put(row.path("id").asText(),row.path("reason").asText());
            mapNs=System.nanoTime()-built;queryNs=dataset.queryNanos;queryCount=(int)dataset.queryCount;
        }catch(Throwable e){close();if(e instanceof Error fatal)throw fatal;throw e instanceof RuntimeException r?r:new IllegalStateException("Geometry instance failed",e);}
        totalNs=System.nanoTime()-start;
        GeometryMetrics.record(totalNs,decodeNs,constructNs,mapNs,pmiSnapshotNs,queryNs);
    }
    boolean matches(Literal literal){return literalLabel.equals(literal.getLabel());}
    synchronized long nativeOwner(){requireOpen();return owner;}
    public synchronized ObjectRef resolve(String id){
        requireOpen();ObjectRef exact=objects.get(id);if(exact!=null)return exact;List<String> candidates=aliases.get(id);
        if(candidates==null)throw new IllegalArgumentException("No native object for identifier "+id+unavailableReason(id));
        if(candidates.size()!=1)throw new IllegalArgumentException("Source identifier has multiple RDF targets; use a qualified IRI: "+id);
        List<ObjectRef> available=candidates.stream().map(objects::get).filter(Objects::nonNull).distinct().toList();
        if(available.size()!=1)throw new IllegalArgumentException("Identifier has "+available.size()+" available native objects; use its qualified occurrence IRI: "+id
                +(candidates.size()==1?unavailableReason(candidates.get(0)):""));
        return available.get(0);
    }
    private String unavailableReason(String id){String reason=unavailableReasons.get(id);return reason==null?"":": "+reason;}
    public synchronized Optional<ObjectRef> find(String id){requireOpen();return objects.containsKey(id)||aliases.containsKey(id)?Optional.of(resolve(id)):Optional.empty();}
    public synchronized Map<String,ObjectRef> objects(){requireOpen();return Collections.unmodifiableMap(objects);}
    /** Detached source facts survive dataset closure; access still requires this query owner to be open. */
    public synchronized PmiFactIndex pmiFacts(){requireOpen();return pmiIndex;}
    /** Lazy diagnostics only: no numerical TA result or evaluation permit is produced. */
    public synchronized PmiPreflight.Result preflightPmi(PmiPreflight.Operation operation,String leftId,String rightId){
        requireOpen();Objects.requireNonNull(operation);
        ObjectRef left=resolve(leftId),right=resolve(rightId);
        if(!left.kind().equals("Face")||!right.kind().equals("Face"))
            throw new IllegalArgumentException("TypeError: initial PMI preflight requires two native Faces");
        PmiRequest key=new PmiRequest(operation,left.id(),right.id());
        return pmiPreflights.computeIfAbsent(key,k->PmiPreflight.assess(pmiIndex,k.operation(),k.left(),k.right()));
    }
    public synchronized JsonNode describe(boolean fingerprints){requireOpen();try{return JSON.readTree(GeometryNative.describe(owner,fingerprints));}catch(Exception e){throw new IllegalStateException(e);}}
    public synchronized JsonNode report(){requireOpen();try{return JSON.readTree(GeometryNative.report(owner));}catch(Exception e){throw new IllegalStateException(e);}}
    public synchronized void writeModel(Path file){requireOpen();GeometryNative.writeModel(owner,file.toString());}
    public Map<String,Object> timings(){return Map.of("decodeMs",decodeNs/1e6,"constructMs",constructNs/1e6,"hashmapMs",mapNs/1e6,"totalMs",totalNs/1e6,"datasetQueryMs",queryNs/1e6,"datasetQueries",queryCount,"objects",objects.size(),"pmiSnapshotMs",pmiSnapshotNs/1e6);}
    private void requireOpen(){if(owner==0)throw new IllegalStateException("Geometry object belongs to a finished query");}
    @Override public synchronized void close(){if(owner!=0){GeometryNative.destroy(owner);owner=0;}objects.clear();unavailableReasons.clear();pmiPreflights.clear();toleranceEstimate=null;pmiIndex=null;}
}
