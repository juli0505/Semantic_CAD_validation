package com.example.occ;

import com.example.pmi.ToleranceInterval;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.math.BigDecimal;
import java.util.*;
import java.util.function.BiFunction;
import static com.example.occ.PmiFactIndex.*;
import static com.example.occ.VtdlmDistance.*;

/** Simultaneous one-dimensional constraints, only on certified fixed parallel-plane translations.
 * A bound l <= x(to)-x(from) <= u is represented by two difference-constraint arcs.
 * Shortest path distances give tight relative-coordinate extrema, including shared links;
 * summing independently optimized path intervals would lose those shared constraints.
 */
final class CoupledPlanarGap {
    private CoupledPlanarGap() {}
    record Constraint(String from, String to, Parameter parameter) {}
    record Result(ToleranceInterval interval, List<Constraint> constraints) {
        void describe(ObjectNode report) {
            report.put("method","coupled-certified-planar-location-constraints")
                    .put("coverage","selected-simultaneous-dimensional-constraints")
                    .put("movementFamily","fixed parallel planes translated along their common normal")
                    .put("allCompatibleShapesCovered",false);
            var detail=report.putObject("coupledPlanarGap");
            detail.put("solver","exact-decimal difference constraints")
                    .put("geometryEvidence","attained-analytic-carrier-bound for each selected gap")
                    .put("constraintCount",constraints.size());
            var rows=detail.putArray("constraints");
            for(var c:constraints) {
                var row=rows.addObject().put("from",c.from()).put("to",c.to())
                        .put("id",c.parameter().id().id())
                        .put("kind",c.parameter().kind().name()).put("assumed",false)
                        .put("lowerDeviationMm",c.parameter().lowerMm())
                        .put("upperDeviationMm",c.parameter().upperMm());
                var sources=row.putArray("sources");
                new TreeSet<>(c.parameter().sourceRecords()).forEach(sources::add);
            }
            report.set("parameters",rows.deepCopy());
            report.put("influentialParameters",constraints.stream().filter(c->c.parameter().lowerMm().signum()!=0
                    ||c.parameter().upperMm().signum()!=0).count());
        }
    }
    static Optional<Result> evaluate(PmiFactIndex index,String left,String right,int depth,
                                    PartialDimensions.GeometryProvider geometry,
                                    BiFunction<String,String,JsonNode> measured,
                                    JsonNode pair,PartialDimensions.Result prior) {
        try {
            if(left.equals(right))return Optional.empty();
            if(prior.omissions().stream().anyMatch(o->!resolvedOmission(o.reason())))return Optional.empty();
            var resolver=new PartialDimensions.Resolver(index,left,right,geometry);
            resolver.discover();
            // Detect cycles even beyond the numerical depth. No omitted back-edge
            // may turn a cyclic source dependency into an apparently valid DAG.
            var seen=new HashSet<Term>();var active=new HashSet<Term>();
            if(depth>0)for(String operand:List.of(left,right))
                acyclic(Term.iri(operand),resolver,seen,active);
            Set<PartialDimensions.Edge> selected=new LinkedHashSet<>();
            Map<Term,Integer> levels=new HashMap<>();
            Deque<Term> queue=new ArrayDeque<>();
            for(String operand:List.of(left,right)){Term node=Term.iri(operand);levels.put(node,0);queue.add(node);}
            while(!queue.isEmpty()) {
                Term node=queue.remove();int level=levels.get(node);
                if(level>=depth)continue;
                for(var edge:resolver.incoming.getOrDefault(node,List.of())) {
                    selected.add(edge);
                    for(Term from:edge.from())if(levels.getOrDefault(from,Integer.MAX_VALUE)>level+1) {
                        levels.put(from,level+1);queue.add(from);
                    }
                }
            }
            List<Constraint> constraints=new ArrayList<>();
            for(var edge:selected) {
                require(edge.from().size()==1&&edge.to().size()==1,"split location features are not supported");
                Term dimension=edge.dimension();
                require(index.types(dimension).contains(P+"LinearDimension"),"nonlinear location");
                resolver.locationSemantics(edge);
                require(resolver.one(dimension,"sourceDimensionKind").lexical().equals("DIRECTED_DIMENSIONAL_LOCATION"),"not a directed source location");
                require(resolver.values(dimension,"measurementDirection").isEmpty(),"explicit direction requires a separate orientation proof");
                Parameter parameter=resolver.bounds(dimension,Kind.DIRECTED_LOCATION);
                if(parameter==null)continue; // An unspecified tolerance supplies no constraint.
                String from=edge.from().iterator().next().lexical(),to=edge.to().iterator().next().lexical();
                var direction=geometry.locationDirection(from,to);
                double nominal=DimensionalQuantity.quantity(index,dimension,"hasNominalValue").doubleValue();
                require(!direction.assumed()&&close(nominal,direction.nominalGapMm()),"source nominal differs from certified gap");
                require(nominal+parameter.lowerMm().doubleValue()>0,"location interval can reverse its planes");
                constraints.add(new Constraint(from,to,parameter));
            }
            // Reuse the established single-width validator before it is combined
            // with locations. Multiple competing widths remain unsupported here.
            resolver.planar();
            if(!resolver.omissions.isEmpty())return Optional.empty();
            for(var c:resolver.result)if(c.parameter().kind()==Kind.OPPOSITE_PLANE_SIZE)
                constraints.add(new Constraint(left,right,c.parameter()));
            Set<String> component=new HashSet<>(List.of(left));
            boolean changed;
            do { changed=false;for(var c:constraints)if(component.contains(c.from())||component.contains(c.to())) {
                changed|=component.add(c.from());changed|=component.add(c.to());
            }} while(changed);
            if(!component.contains(right))return Optional.empty();
            constraints.removeIf(c->!component.contains(c.from()));
            // This extension handles redundant paths/controls only. Keep the
            // existing single-chain behavior outside that deliberately narrow case.
            if(constraints.size()<component.size())return Optional.empty();
            require(noOtherControls(index,resolver,component,constraints),"additional control touches the coupled plane component");
            Set<ParameterId> ids=new HashSet<>();for(var c:constraints)ids.add(c.parameter().id());
            if(prior.contributions().stream().anyMatch(c->!ids.contains(c.parameter().id())||c.leftRadialRate()!=0||c.rightRadialRate()!=0))
                return Optional.empty();
            var queryDirection=geometry.locationDirection(left,right);
            require(!queryDirection.assumed(),"unproved query direction");
            Vec axis=queryDirection.vector();
            certify(pair,axis,queryDirection.nominalGapMm());
            List<Arc> arcs=new ArrayList<>();
            for(var c:constraints) {
                JsonNode gap=c.from().equals(left)&&c.to().equals(right)?pair:measured.apply(c.from(),c.to());
                var direction=geometry.locationDirection(c.from(),c.to());
                certify(gap,axis,direction.nominalGapMm());
                require(collinear(axis,direction.vector()),"location translations are not collinear");
                boolean forward=axis.dot(direction.vector()).signum()>0;
                BigDecimal lo=forward?c.parameter().lowerMm():c.parameter().upperMm().negate();
                BigDecimal hi=forward?c.parameter().upperMm():c.parameter().lowerMm().negate();
                arcs.add(new Arc(c.from(),c.to(),lo,hi));
            }
            Bounds bounds=solve(arcs,left,right);
            double nominal=pair.required("nominal").doubleValue();
            BigDecimal anchor=new BigDecimal(nominal);
            require(anchor.add(bounds.lower()).signum()>0,"query interval can cross contact");
            return Optional.of(new Result(new ToleranceInterval(
                    ToleranceMetric.endpoint(anchor.add(bounds.upper()),true),
                    ToleranceMetric.endpoint(anchor.add(bounds.lower()),false),nominal),List.copyOf(constraints)));
        } catch(IllegalArgumentException ex) { return Optional.empty(); }
    }
    static boolean resolvedOmission(String reason) {
        return reason.equals("multiple incoming location controls require coupled interpretation")
                ||reason.startsWith("separate width constraint on this measured pair omitted");
    }
    private static boolean noOtherControls(PmiFactIndex index,PartialDimensions.Resolver resolver,
                                           Set<String> component,List<Constraint> constraints) {
        Set<String> represented=new HashSet<>();
        for(var c:constraints)represented.addAll(c.parameter().sourceRecords());
        for(Term record:index.pmiSubjects()) {
            if(represented.contains(record.lexical()))continue;
            boolean control=!index.tolerancesFor(record).isEmpty()||index.types(record).stream()
                    .anyMatch(type->type.startsWith(P)&&(type.endsWith("Tolerance")||type.contains("Datum")
                            ||type.equals(P+"AngularDimension")));
            if(!control)continue;
            Set<Term> owners=new HashSet<>(List.of(record));
            owners.addAll(resolver.values(record,"hasTolerancedDimension"));
            for(Term owner:owners)for(String role:List.of("hasTarget","hasRelatingTarget","hasRelatedTarget"))
                if(resolver.looseTargets(owner,role).stream().anyMatch(face->component.contains(face.lexical())))return false;
        }
        return true;
    }
    private static void acyclic(Term node,PartialDimensions.Resolver resolver,Set<Term> seen,Set<Term> active) {
        require(!active.contains(node),"cyclic location ancestry");
        if(!seen.add(node))return;
        require(!resolver.malformedLocationFaces.contains(node),"malformed location ancestry");
        active.add(node);
        for(var edge:resolver.incoming.getOrDefault(node,List.of()))
            for(Term from:edge.from())acyclic(from,resolver,seen,active);
        active.remove(node);
    }
    private static void certify(JsonNode gap,Vec axis,double expected) {
        require(gap.path("directionCertificate").asText().equals("attained-analytic-carrier-bound")
                &&gap.path("witnessStatus").asText().equals("resolved"),"trimmed minimum does not attain the carrier bound");
        for(String side:List.of("left","right")) {
            var support=gap.required(side);
            require(support.path("kind").asText().equals("plane")&&support.has("normal"),"nonplanar support");
            var n=support.get("normal");
            Vec normal=new Vec(n.required(0).doubleValue(),n.required(1).doubleValue(),n.required(2).doubleValue());
            require(normal.norm()>0&&collinear(axis,normal),"noncollinear plane normals");
        }
        require(close(gap.required("nominal").doubleValue(),expected),"native distance differs from normal gap");
    }
    private static boolean close(double a,double b) {
        return Double.isFinite(a)&&Double.isFinite(b)&&a>0&&b>0
                &&Math.abs(a-b)<=1e-7+32*Math.max(Math.ulp(a),Math.ulp(b));
    }
    private static boolean product(double a,double b,double c,double d) {
        return new BigDecimal(a).multiply(new BigDecimal(b)).compareTo(new BigDecimal(c).multiply(new BigDecimal(d)))==0;
    }
    private static boolean collinear(Vec a,Vec b) {
        return product(a.x(),b.y(),a.y(),b.x())&&product(a.x(),b.z(),a.z(),b.x())&&product(a.y(),b.z(),a.z(),b.y());
    }
    record Arc(String from,String to,BigDecimal lower,BigDecimal upper) {}
    record Bounds(BigDecimal lower,BigDecimal upper) {}
    static Bounds solve(List<Arc> arcs,String left,String right) {
        Map<String,List<Step>> graph=new HashMap<>();
        for(var a:arcs) {
            // Every production deviation interval contains the nominal state.
            // Both arc costs are nonnegative, so two Dijkstra solves suffice.
            require(a.lower().signum()<=0&&a.upper().signum()>=0,"constraint must contain nominal zero");
            graph.computeIfAbsent(a.from(),key->new ArrayList<>()).add(new Step(a.to(),a.upper()));
            graph.computeIfAbsent(a.to(),key->new ArrayList<>()).add(new Step(a.from(),a.lower().negate()));
        }
        return new Bounds(shortest(graph,right,left).negate(),shortest(graph,left,right));
    }
    private record Step(String target,BigDecimal cost) {}
    private static BigDecimal shortest(Map<String,List<Step>> graph,String from,String to) {
        Map<String,BigDecimal> distances=new HashMap<>();distances.put(from,BigDecimal.ZERO);
        var queue=new PriorityQueue<Step>(Comparator.comparing(Step::cost));queue.add(new Step(from,BigDecimal.ZERO));
        while(!queue.isEmpty()) {
            Step current=queue.remove();
            if(current.cost().compareTo(distances.get(current.target()))!=0)continue;
            if(current.target().equals(to))return current.cost();
            for(Step edge:graph.getOrDefault(current.target(),List.of())) {
                BigDecimal candidate=current.cost().add(edge.cost()),previous=distances.get(edge.target());
                if(previous==null||candidate.compareTo(previous)<0) {
                    distances.put(edge.target(),candidate);queue.add(new Step(edge.target(),candidate));
                }
            }
        }
        throw new IllegalArgumentException("unbounded gap");
    }
    private static void require(boolean valid,String message){if(!valid)throw new IllegalArgumentException(message);}
}
