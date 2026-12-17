package com.example.functions;

import com.example.occ.BrepLiteral;
import com.example.occ.GeometryQueryScope;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.vocabulary.XSD;
import org.eclipse.rdf4j.model.datatypes.XMLDatatypeUtil;
import org.eclipse.rdf4j.query.algebra.evaluation.ValueExprEvaluationException;
import org.eclipse.rdf4j.query.algebra.evaluation.function.Function;
import java.util.*;

/** SPARQL geometry operations. All native ownership remains in the active query. */
public final class BrepFunctions {
    public static final String NS = "http://www.example.org/brepf#";
    private BrepFunctions() {}

    public abstract static class Operation implements Function {
        private final String name;
        private final int minIds, maxIds;
        protected Operation(String name, int minIds, int maxIds) {
            this.name = name; this.minIds = minIds; this.maxIds = maxIds;
        }
        @Override public String getURI() { return NS + name; }
        /** Number of arguments before the rewriter inserts geometry literals. */
        public final boolean acceptsEntityArguments(int arguments) {
            int ids = entityArgumentCount(arguments);
            return ids >= minIds && ids <= maxIds;
        }
        public final int entityArgumentCount(int arguments) {
            if(name.equals("withinZone") || name.equals("hasEqualGap") || name.equals("equalGapCandidate"))return arguments-1;
            return name.startsWith("ta-") && (arguments==3 || arguments==4) ? 2 : arguments;
        }
        @Override public final Value evaluate(ValueFactory vf, Value... args) {
            try {
                if (args.length == 0 || !BrepLiteral.isGeometry(args[0]))
                    throw new IllegalArgumentException("TypeError: first argument must be brep:BrepLiteral");
                int offset = 1;
                Literal first = (Literal) args[0], second = first;
                if (args.length > 1 && BrepLiteral.isGeometry(args[1])) {
                    second = (Literal) args[1]; offset++;
                }
                int end = args.length;
                boolean tolerance = name.startsWith("ta-");
                boolean details = name.endsWith("Details");
                boolean strict = false;
                int depth = 10;
                double edgeHalfWidthMm = 0;
                boolean hasWidth = tolerance && end-offset==4;
                if (hasWidth) {
                    if (!(args[--end] instanceof Literal width) || !XMLDatatypeUtil.isNumericDatatype(width.getDatatype()))
                        throw new IllegalArgumentException("Expected a numeric edge tolerance in mm");
                    edgeHalfWidthMm = width.doubleValue();
                    if (!Double.isFinite(edgeHalfWidthMm) || edgeHalfWidthMm < 0)
                        throw new IllegalArgumentException("Expected a finite nonnegative edge tolerance in mm");
                }
                if (tolerance && end-offset==3) {
                    if (!(args[--end] instanceof Literal option))
                        throw new IllegalArgumentException("Expected a nonnegative integer chain depth");
                    if (!hasWidth && !details && XSD.STRING.equals(option.getDatatype()) && option.getLabel().equals("strict"))
                        strict = true;
                    else {
                        if(!XMLDatatypeUtil.isIntegerDatatype(option.getDatatype()))
                            throw new IllegalArgumentException("Expected a nonnegative integer chain depth");
                        depth=option.integerValue().intValueExact();
                        if(depth<0)throw new IllegalArgumentException("Negative chain depth");
                    }
                }
                double factor = 1;
                if (name.equals("withinZone") || name.equals("hasEqualGap") || name.equals("equalGapCandidate")) {
                    if (end <= offset || !(args[end-1] instanceof Literal number)
                            || !XMLDatatypeUtil.isNumericDatatype(number.getDatatype()))
                        throw new IllegalArgumentException("TypeError: " + name + " requires a final numeric argument");
                    factor = number.doubleValue(); end--;
                    if (!Double.isFinite(factor) || factor <= 0)
                        throw new IllegalArgumentException("TypeError: " + name + " requires a finite positive value");
                }
                int count = end - offset;
                if (count < minIds || count > maxIds || (offset == 2 && count < 2))
                    throw new IllegalArgumentException("TypeError: wrong number of geometry identifiers for " + name);
                List<String> ids = new ArrayList<>();
                for (int i = offset; i < end; i++) {
                    Value id = args[i];
                    if (!(id instanceof IRI) && !(id instanceof Literal literal
                            && literal.getLanguage().isEmpty()
                            && (XSD.STRING.equals(literal.getDatatype())
                                || XMLDatatypeUtil.isIntegerDatatype(literal.getDatatype()))))
                        throw new IllegalArgumentException("TypeError: IDs must be IRIs, strings or integer literals");
                    if (id.stringValue().isEmpty()) throw new IllegalArgumentException("TypeError: empty identifier");
                    ids.add(id instanceof Literal literal && XMLDatatypeUtil.isIntegerDatatype(literal.getDatatype())
                        ? literal.integerValue().toString() : id.stringValue());
                }
                var scope = GeometryQueryScope.current();
                if (tolerance) {
                    boolean angle = name.startsWith("ta-minAngle");
                    if(strict)return vf.createLiteral(scope.toleranceMetric(first,second,ids,angle),
                            vf.createIRI(com.example.occ.PmiFactIndex.P,"tolerance"));
                    var result = scope.estimatedTolerance(first,second,ids,angle,depth,edgeHalfWidthMm);
                    return details ? vf.createLiteral(result.details(), vf.createIRI("http://www.w3.org/1999/02/22-rdf-syntax-ns#JSON"))
                            : vf.createLiteral(result.interval(),vf.createIRI(com.example.occ.PmiFactIndex.P,"tolerance"));
                }
                var result = scope.evaluate(name, first, second, ids, factor);
                if ((name.equals("parallelCandidate") && result.path("type").asText().equals("parallelCandidateRejected"))
                        || (name.equals("equalGapCandidate") && result.path("type").asText().equals("equalGapCandidateRejected")))
                    return vf.createLiteral(false);
                if (result.path("type").asText().equals("boolean")) return vf.createLiteral(result.path("value").booleanValue());
                double value = result.path("value").doubleValue();
                if (!result.path("type").asText().equals("double") || !Double.isFinite(value))
                    throw new IllegalStateException("NumericError: native operation returned an invalid result");
                return vf.createLiteral(value);
            } catch (RuntimeException e) {
                throw new ValueExprEvaluationException(name + ": " + e.getMessage(), e);
            }
        }
    }

    public static final class MinDistance extends Operation { public MinDistance(){super("minDistance",2,2);} }
    public static final class MinAngle extends Operation { public MinAngle(){super("minAngle",2,2);} }
    public static final class TaMinDistance extends Operation { public TaMinDistance(){super("ta-minDistance",2,2);} }
    public static final class TaMinAngle extends Operation { public TaMinAngle(){super("ta-minAngle",2,2);} }
    public static final class TaMinDistanceDetails extends Operation { public TaMinDistanceDetails(){super("ta-minDistanceDetails",2,2);} }
    public static final class TaMinAngleDetails extends Operation { public TaMinAngleDetails(){super("ta-minAngleDetails",2,2);} }
    public static final class PlanarReliefOffset extends Operation { public PlanarReliefOffset(){super("offset",2,2);} }
    public static final class PlanarLoopArea extends Operation { public PlanarLoopArea(){super("planarLoopArea",1,1);} }
    public static final class Area extends Operation { public Area(){super("area",1,1);} }
    public static final class Volume extends Operation { public Volume(){super("volume",1,1);} }
    public static final class Parallel extends Operation { public Parallel(){super("parallel",2,2);} }
    /** Internal evaluation where a FILTER keeps only a positive parallel result. */
    public static final class ParallelCandidate extends Operation {
        public static final String URI = "urn:brep:internal:parallelCandidate";
        public ParallelCandidate() { super("parallelCandidate", 2, 2); }
        @Override public String getURI() { return URI; }
    }
    public static final class HasEqualGap extends Operation { public HasEqualGap(){super("hasEqualGap",2,2);} }
    /** Internal positive-filter evaluation; deliberately absent from the public registry. */
    public static final class EqualGapCandidate extends Operation {
        public static final String URI = "urn:brep:internal:equalGapCandidate";
        public EqualGapCandidate() { super("equalGapCandidate", 2, 2); }
        @Override public String getURI() { return URI; }
    }

    public static final class Orthogonal extends Operation { public Orthogonal(){super("orthogonal",2,2);} }
    public static final class Concentric extends Operation { public Concentric(){super("concentric",2,2);} }
    public static final class RotationalSupport extends Operation { public RotationalSupport(){super("rotationalSupport",2,2);} }
    public static final class Coplanar extends Operation { public Coplanar(){super("coplanar",2,2);} }
    public static final class Intersects extends Operation { public Intersects(){super("intersects",2,2);} }
    public static final class Skew extends Operation { public Skew(){super("skew",2,2);} }
    public static final class In extends Operation { public In(){super("in",2,2);} }
    public static final class Tangent extends Operation { public Tangent(){super("tangent",2,2);} }
    public static final class Convex extends Operation { public Convex(){super("convex",1,2);} }
    public static final class Concave extends Operation { public Concave(){super("concave",1,2);} }
    public static final class Connected extends Operation { public Connected(){super("connected",2,2);} }
    public static final class ProjOverlap extends Operation { public ProjOverlap(){super("projOverlap",2,2);} }
    public static final class WithinZone extends Operation { public WithinZone(){super("withinZone",2,Integer.MAX_VALUE);} }
    public static final class Asymptotic extends Operation { public Asymptotic(){super("asymptotic",2,2);} }
}
