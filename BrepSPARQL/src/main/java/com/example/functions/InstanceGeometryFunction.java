package com.example.functions;
import com.example.occ.*;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.query.algebra.evaluation.ValueExprEvaluationException;
import org.eclipse.rdf4j.query.algebra.evaluation.function.Function;

/** Empty geometric operation: only instantiate/reuse and resolve two object IDs. */
public final class InstanceGeometryFunction implements Function {
    public static final String URI="http://www.example.org/brepf#instanceGeometry";
    @Override public String getURI(){return URI;}
    @Override public Value evaluate(ValueFactory vf,Value... args){
        if(args.length!=3&&args.length!=4)throw new ValueExprEvaluationException("instanceGeometry requires (geometry,id,id) or (geometry,geometry,id,id)");
        try{
            if(!BrepLiteral.isGeometry(args[0])||(args.length==4&&!BrepLiteral.isGeometry(args[1])))throw new IllegalArgumentException("Expected brep:BrepLiteral");
            var scope=GeometryQueryScope.current();var first=scope.instance((Literal)args[0]);var second=args.length==4?scope.instance((Literal)args[1]):first;
            var a=first.resolve(args[args.length-2].stringValue());var b=second.resolve(args[args.length-1].stringValue());
            if(a.objectHandle()==0||b.objectHandle()==0)throw new IllegalStateException("Native object unavailable");return vf.createLiteral(true);
        }catch(RuntimeException e){throw new ValueExprEvaluationException("instanceGeometry: "+e.getMessage(),e);}
    }
}
