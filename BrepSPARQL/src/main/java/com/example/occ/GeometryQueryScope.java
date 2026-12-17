package com.example.occ;
import org.eclipse.rdf4j.model.Literal;
import java.util.*;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.Function;

/** Owns native objects and answers until a query or an explicitly grouped use case ends. */
public final class GeometryQueryScope implements AutoCloseable {
    private static final com.fasterxml.jackson.databind.ObjectMapper JSON=new com.fasterxml.jackson.databind.ObjectMapper();
    private static final ThreadLocal<Activation> CURRENT=new ThreadLocal<>();
    private static final AtomicLong IDS=new AtomicLong();
    public final long queryId=IDS.incrementAndGet();
    private final Map<String,GeometryInstance> models=new HashMap<>();
    private final Map<Literal,GeometryInstance> literalIdentities=new IdentityHashMap<>();
    private final Function<String,Literal> resolver;
    private GeometryOwners owners;
    // Resolution and dataset visibility belong to the individual SPARQL evaluation.
    record QueryBindings(Function<String,Literal> resolver, GeometryOwners owners, Set<GeometryInstance> seen) {
        QueryBindings(Function<String,Literal> resolver, GeometryOwners owners) {
            this(resolver, owners, new LinkedHashSet<>());
        }
    }
    private QueryBindings bindings(){
        var activation=CURRENT.get();
        return activation!=null && activation.owner==this ? activation.bindings : null;
    }
    GeometryOwners owners(){
        var query=bindings();
        var visible=query==null?owners:query.owners();
        if(visible==null)throw new org.eclipse.rdf4j.query.algebra.evaluation.ValueExprEvaluationException("Geometry forwarding requires a rewritten Sail query");
        return visible;
    }
    private Activation root;
    private volatile boolean closed;
    private boolean closing;
    private int activeCalls;
    private long hits,misses;
    /** Geometric reasoning (com.example.reasoning); null when ReasoningSwitch is OFF. */
    private final com.example.reasoning.Reasoner reasoner;
    public GeometryQueryScope(Function<String,Literal> resolver){this(resolver,null);}
    GeometryQueryScope(Function<String,Literal> resolver,GeometryOwners owners){
        this.resolver=resolver;this.owners=owners;this.reasoner=com.example.reasoning.Reasoner.forNewQuery(queryId);
    }
    public static GeometryQueryScope current(){var a=CURRENT.get();if(a==null||a.owner.closed)throw new IllegalStateException("Geometry functions require a query-scoped Sail or explicit GeometryQueryScope.open()");return a.owner;}
    public static Optional<GeometryQueryScope> active(){var a=CURRENT.get();return a==null||a.owner.closed?Optional.empty():Optional.of(a.owner);}
    public static GeometryQueryScope open(){var c=new GeometryQueryScope(null);c.root=c.activate();return c;}
    public Activation activate(){return activate(null);}
    synchronized Activation activate(QueryBindings bindings){if(closed||closing)throw new IllegalStateException("Query is closed");activeCalls++;return new Activation(this,bindings);}
    public static final class Activation implements AutoCloseable {
        private final Activation previous;
        private final GeometryQueryScope owner;
        private final QueryBindings bindings;
        private boolean done;
        private Activation(GeometryQueryScope c,QueryBindings bindings){owner=c;this.bindings=bindings;previous=CURRENT.get();CURRENT.set(this);}
        public void close(){if(!done){done=true;if(previous==null)CURRENT.remove();else CURRENT.set(previous);owner.leave();}}
    }
    public synchronized GeometryInstance instance(Literal geometry){
        var model=obtain(geometry);
        var query=bindings();
        if(query!=null)query.seen().add(model);
        return model;
    }
    private GeometryInstance obtain(Literal geometry){
        if(closed||closing)throw new IllegalStateException("Query is closing");GeometryInstance known=literalIdentities.get(geometry);if(known!=null){hits++;return known;}
        // Keep the existing construction path in every reasoning-enabled mode:
        // even a speed-only change can affect asynchronous inference arrival.
        BrepLiteral.ValidatedLiteral validated=reasoner==null?BrepLiteral.validateForConstruction(geometry):null;
        String key=validated==null?BrepLiteral.key(geometry):validated.key;GeometryInstance model=models.get(key);
        if(model!=null){if(!model.matches(geometry))throw new IllegalStateException("Geometry digest collision");literalIdentities.put(geometry,model);hits++;return model;}
        misses++;model=validated==null?new GeometryInstance(geometry):new GeometryInstance(validated);models.put(key,model);literalIdentities.put(geometry,model);return model;
    }
    public synchronized GeometryInstance.ObjectRef resolve(String id){
        if(closed)throw new IllegalStateException("Query is closed");List<GeometryInstance.ObjectRef> matches=new ArrayList<>();
        for(var model:visibleModels())model.find(id).ifPresent(matches::add);
        if(matches.size()==1)return matches.get(0);if(matches.size()>1)throw new IllegalArgumentException("Identifier is ambiguous across geometry contexts: "+id);
        var query=bindings();
        var lookup=query==null?resolver:query.resolver();
        if(lookup==null)throw new IllegalArgumentException("Pass a geometry literal for unresolved identifier "+id);
        return instance(lookup.apply(id)).resolve(id);
    }
    private Collection<GeometryInstance> visibleModels(){var query=bindings();return query==null?models.values():query.seen();}
    public synchronized Collection<GeometryInstance> instances(){return List.copyOf(visibleModels());}
    /** Keep native owners alive for every source lookup and trim check of the same call. */
    public synchronized String toleranceMetric(Literal first, Literal second, List<String> ids, boolean angle) {
        if (first != second && !first.equals(second))
            throw new IllegalArgumentException("TypeError: both faces must belong to the same dimensional model");
        return ToleranceMetric.evaluate(instance(first), ids.get(0), ids.get(1), angle).lexical();
    }
    public record ToleranceResult(String interval, String details) {}
    public synchronized ToleranceResult estimatedTolerance(Literal first,Literal second,List<String> ids,boolean angle,int depth) {
        return estimatedTolerance(first,second,ids,angle,depth,0);
    }
    public synchronized ToleranceResult estimatedTolerance(Literal first,Literal second,List<String> ids,boolean angle,int depth,double edgeHalfWidthMm) {
        if (!Double.isFinite(edgeHalfWidthMm) || edgeHalfWidthMm < 0)
            throw new IllegalArgumentException("Invalid edge tolerance in mm");
        boolean separateModels=first!=second&&!first.equals(second);
        var model=instance(first);
        // Resolve operands before the fallback boundary: malformed literals and unknown
        // identifiers remain errors. Only the optional distance estimate may fail over.
        var a=model.resolve(ids.get(0));
        var b=(separateModels?instance(second):model).resolve(ids.get(1));
        try {
            if(separateModels)throw new IllegalArgumentException("No common dimensional model for tolerance estimation");
            return model.toleranceEstimate().evaluate(a,b,angle,depth,edgeHalfWidthMm);
        } catch (RuntimeException unavailable) {
            if(angle)throw unavailable;
            // Use the ordinary dispatch, including its reasoning/caching and errors.
            var measured=evaluate("minDistance",first,second,ids,1);
            double nominal=measured.path("value").asDouble(Double.NaN);
            if(!measured.path("type").asText().equals("double") || !Double.isFinite(nominal) || nominal<0)
                throw new IllegalStateException("NumericError: nominal fallback returned an invalid distance",unavailable);
            var interval=new com.example.pmi.ToleranceInterval(nominal,nominal,nominal);
            var report=JSON.createObjectNode();
            GeometryMetrics.nominalFallback();
            report.put("method","nominal-fallback").put("coverage","nominal-fallback")
                    .put("unit","mm").put("maxLocationDepth",depth)
                    .put("allCompatibleShapesCovered",false)
                    .put("reason",String.valueOf(unavailable.getMessage()))
                    .put("upper",nominal).put("lower",nominal).put("nominal",nominal);
            if(edgeHalfWidthMm>0)report.put("requestedEdgeHalfWidthMm",edgeHalfWidthMm);
            return new ToleranceResult(interval.lexical(),report.toString());
        }
    }
    /** Hold this query's ownership lock across the native call; no stale pointers enter RDF. */
    public synchronized com.fasterxml.jackson.databind.JsonNode evaluate(String operation,Literal first,
            Literal second,List<String> ids,double factor){
        if(closed||closing)throw new IllegalStateException("Query is closing");
        GeometryInstance a=instance(first),b=ids.size()>1?instance(second):a;
        long[] owners=new long[ids.size()];String[] identifiers=new String[ids.size()];
        String[] modelKeys=reasoner==null?null:new String[ids.size()];
        for(int i=0;i<ids.size();i++){
            GeometryInstance model=i==0?a:b;
            var object=model.resolve(ids.get(i));
            owners[i]=model.nativeOwner();identifiers[i]=object.id();
            if(modelKeys!=null){
                modelKeys[i]=model.contentKey;
                reasoner.registerPaperOperand(model.contentKey,object);
            }
        }
        if(reasoner==null){
            GeometryMetrics.operation();
            try{return JSON.readTree(
                    GeometryNative.evaluate(operation,owners,identifiers,factor));}
            catch(java.io.IOException e){throw new IllegalStateException("Invalid native operation response",e);}
        }
        // Reasoner.close() runs under this monitor (releaseIfIdle); its thread never takes the monitor or calls JNI.
        boolean parallelCandidate = operation.equals("parallelCandidate");
        boolean equalGapCandidate = operation.equals("equalGapCandidate");
        boolean candidate = parallelCandidate || equalGapCandidate;
        String factOperation = parallelCandidate ? "parallel" : equalGapCandidate ? "hasEqualGap" : operation;
        // Audits compare both the Boolean and the domain error of the public operator.
        String nativeOperation = candidate && reasoner.auditsInferences() ? factOperation : operation;
        java.util.function.Supplier<com.fasterxml.jackson.databind.JsonNode> nativeCall=()->{
            GeometryMetrics.operation();
            try{return JSON.readTree(
                    reasoner.reusesIntermediates() ? GeometryNative.evaluateWithOptions(nativeOperation,owners,identifiers,factor,
                                    reasoner.collectsGeometryFacts(),true)
                            : reasoner.collectsGeometryFacts() ? GeometryNative.evaluateWithFacts(nativeOperation,owners,identifiers,factor)
                            : GeometryNative.evaluate(nativeOperation,owners,identifiers,factor));}
            catch(java.io.IOException e){throw new IllegalStateException("Invalid native operation response",e);}
        };
        return reasoner.evaluate(com.example.reasoning.FactKey.of(factOperation,modelKeys,identifiers,factor),nativeCall);
    }
    /** Statistics of this query's reasoner; empty when ReasoningSwitch was OFF at scope creation. */
    public Optional<com.example.reasoning.ReasoningStats> reasoningStats(){return reasoner==null?Optional.empty():Optional.of(reasoner.stats());}
    /** Evaluation/tests only: this query's reasoner, if any. */
    public Optional<com.example.reasoning.Reasoner> reasoner(){return Optional.ofNullable(reasoner);}
    public synchronized Map<String,Object> stats(){return Map.of("queryId",queryId,"models",models.size(),"cacheHits",hits,"cacheMisses",misses,"objects",models.values().stream().mapToInt(m->m.objects().size()).sum(),"closed",closed);}
    private synchronized void releaseModels(){for(var model:models.values())model.close();models.clear();literalIdentities.clear();owners=null;}
    private synchronized void leave(){activeCalls--;if(activeCalls<0)throw new IllegalStateException("Unbalanced query activation");releaseIfIdle();}
    private void releaseIfIdle(){if(closing&&activeCalls==0&&!closed){try{if(reasoner!=null)reasoner.close();}finally{releaseModels();closed=true;}}}
    public synchronized void close(){if(closed)return;closing=true;if(root!=null){var activation=root;root=null;activation.close();}releaseIfIdle();}
}
