package com.example.occ;
import org.eclipse.rdf4j.common.iteration.*;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.query.*;
import org.eclipse.rdf4j.query.algebra.TupleExpr;
import org.eclipse.rdf4j.sail.*;
import org.eclipse.rdf4j.sail.helpers.*;
import java.util.*;

/** Evaluation lifecycle, including lazy iteration, early close, failure and connection shutdown. */
public final class QueryGeometrySail extends NotifyingSailWrapper {
    private final GeometryQueryScope useCase;
    private final boolean ownsUseCase;
    public QueryGeometrySail(){super();useCase=null;ownsUseCase=false;}
    public QueryGeometrySail(NotifyingSail base){this(base,null,false);}
    private QueryGeometrySail(NotifyingSail base,GeometryQueryScope useCase,boolean ownsUseCase){
        super(base);this.useCase=useCase;this.ownsUseCase=ownsUseCase;
    }
    /** A dedicated repository for one rule-and-validation run. Shutdown releases its geometry and answers. */
    public static QueryGeometrySail forUseCase(NotifyingSail base){
        return new QueryGeometrySail(base,new GeometryQueryScope(null),true);
    }
    /** A SHACL working graph has separate RDF statements and borrows the caller's geometry lifetime. */
    public QueryGeometrySail forRuleSnapshot(NotifyingSail base){return new QueryGeometrySail(base,useCase,false);}
    public GeometryQueryScope useCaseScope(){return Objects.requireNonNull(useCase,"This Sail owns one scope per query");}
    @Override public void shutDown(){try{super.shutDown();}finally{if(ownsUseCase)useCase.close();}}
    @Override public NotifyingSailConnection getConnection(){return new Connection(super.getConnection());}
    /** RDF4J's mode for arithmetic on two numbers; transactions here do not override the store default. */
    private boolean strict(){
        for(Sail sail=getBaseSail();sail!=null;sail=sail instanceof StackableSail stack?stack.getBaseSail():null)
            if(sail instanceof AbstractSail store)return store.getDefaultQueryEvaluationMode()==org.eclipse.rdf4j.common.transaction.QueryEvaluationMode.STRICT;
        return true;
    }
    private final class Connection extends NotifyingSailConnectionWrapper {
        final Set<CloseableIteration<?>> running=Collections.synchronizedSet(new HashSet<>());
        Connection(NotifyingSailConnection base){super(base);}
        private Literal findGeometry(String id){
            IRI start;try{start=getValueFactory().createIRI(id);}catch(IllegalArgumentException e){throw new IllegalArgumentException("A source serialization ID needs an explicit geometry literal: "+id,e);}
            Set<Resource> visited=new HashSet<>();Deque<Resource> todo=new ArrayDeque<>();todo.add(start);Set<Literal> found=new LinkedHashSet<>();
            Set<String> up=Set.of("inSerialization","hasSerialization","inShell","inFace","inBound","inLoop","inOrientedEdge","inEdge");
            Set<String> down=Set.of("hasSurface","hasEdgeCurve","hasOuterBound","hasBound","hasLoop","hasOrientedEdge","refersToEdge","startVertex","endVertex","hasVertexPoint","hasLocation","hasAxis","hasRefDirection","hasLineVector","hasDirection","basisSurface","sweptCurve","extrusionVector","revolutionAxis","hasFace","hasShell","hasOuterShell","hasVoidShellOccurrence","shellElement","hasSolid");
            while(!todo.isEmpty()){
                Resource node=todo.removeFirst();if(!visited.add(node))continue;if(visited.size()>10000)throw new IllegalStateException("Geometry ownership traversal exceeded bound");
                boolean holder=false;try(var statements=getWrappedConnection().getStatements(node,BrepLiteral.HAS_GEOMETRY,null,true)){
                    while(statements.hasNext()){Value v=statements.next().getObject();if(BrepLiteral.isGeometry(v)){found.add((Literal)v);holder=true;}}
                }
                if(holder)continue;
                try(var statements=getWrappedConnection().getStatements(node,null,null,true)){while(statements.hasNext()){var s=statements.next();if(s.getContext()!=null)todo.add(s.getContext());if(up.contains(s.getPredicate().getLocalName())&&s.getPredicate().getNamespace().equals(BrepLiteral.B)&&s.getObject() instanceof Resource r)todo.add(r);}}
                try(var statements=getWrappedConnection().getStatements(null,null,node,true)){while(statements.hasNext()){var s=statements.next();if(down.contains(s.getPredicate().getLocalName())&&s.getPredicate().getNamespace().equals(BrepLiteral.B))todo.add(s.getSubject());}}
            }
            if(found.size()!=1)throw new IllegalArgumentException("Expected one typed geometry context for "+id+", found "+found.size()+"; pass geometry literals explicitly/regenerate legacy payloads");return found.iterator().next();
        }
        @Override public CloseableIteration<? extends BindingSet> evaluate(TupleExpr expression,Dataset dataset,BindingSet bindings,boolean inferred){
            TupleExpr geometry=GeometryFunctionRewrite.apply(expression);
            GeometryOwners owners=geometry==expression?null:new GeometryOwners(dataset);
            TupleExpr rewritten=ToleranceArithmeticRewrite.apply(geometry,strict());
            GeometryQueryScope scope=useCase==null?new GeometryQueryScope(this::findGeometry,owners):useCase;
            var lookup=useCase==null?null:new GeometryQueryScope.QueryBindings(this::findGeometry,owners);
            CloseableIteration<? extends BindingSet> inner;
            try(var active=scope.activate(lookup)){inner=super.evaluate(rewritten,dataset,bindings,inferred);}catch(Throwable e){if(useCase==null)scope.close();throw e;}
            var wrapped=new AbstractCloseableIteration<BindingSet>(){
                private void failed(){close();}
                @Override public boolean hasNext(){if(isClosed())return false;try(var a=scope.activate(lookup)){boolean more=inner.hasNext();if(!more)close();return more;}catch(Throwable e){failed();throw e;}}
                @Override public BindingSet next(){if(isClosed())throw new NoSuchElementException();try(var a=scope.activate(lookup)){return inner.next();}catch(Throwable e){failed();throw e;}}
                @Override public void remove(){throw new UnsupportedOperationException();}
                @Override protected void handleClose(){try{try(var a=scope.activate(lookup)){inner.close();}}finally{if(useCase==null)scope.close();running.remove(this);}}
            };
            running.add(wrapped);return wrapped;
        }
        @Override public void close(){try{List<CloseableIteration<?>> pending;synchronized(running){pending=List.copyOf(running);}for(var it:pending)it.close();}finally{super.close();}}
    }
}
