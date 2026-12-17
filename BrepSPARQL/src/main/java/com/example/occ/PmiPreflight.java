package com.example.occ;

import java.util.*;
import static com.example.occ.PmiFactIndex.*;

/** Source association diagnostics, not a physical dependency model or an evaluation permit. */
public final class PmiPreflight {
    public enum Operation { MIN_DISTANCE, MIN_ANGLE }
    public enum Operand { LEFT, RIGHT }
    public enum Relation { TARGETS_OPERAND, TARGET_CONTAINS_OPERAND, TARGET_WITHIN_OPERAND, RELATED_ASPECT_POSSIBLE }
    public enum Coverage { UNESTABLISHED }
    public enum Scope { MODEL, ASSOCIATED_RECORD, UNRESOLVED_RECORD }
    public enum Code {
        UNESTABLISHED_COVERAGE, MISSING_VARIATION_MODEL, UNRESOLVED_PARAMETER_IDENTITY,
        MISSING_NORMALIZATION_PROFILE, UNSUPPORTED_NORMALIZATION_PROFILE, NO_ASSOCIATED_SOURCE_FACTS,
        DANGLING_TARGET, MALFORMED_TARGET, CYCLIC_TARGET_GRAPH, UNRESOLVED_TARGET_SCOPE,
        SOURCE_NORMALIZATION_ISSUE, SOURCE_NORMALIZATION_FAILURE, UNSUPPORTED_QUALIFIER,
        UNINTERPRETED_PMI_FIELD, UNINTERPRETED_CONTROL, UNSUPPORTED_RDF_TERM
    }
    public record Association(Term record, Operand operand, String targetRole, Term target, Relation relation,
                              List<Fact> recordPath, List<Fact> topologyPath) {
        public Association { recordPath=List.copyOf(recordPath); topologyPath=List.copyOf(topologyPath); }
    }
    public record Issue(Code code, Scope scope, Term record, String detail, List<Fact> evidence) {
        public Issue { evidence=List.copyOf(evidence); }
    }
    public record Result(String snapshotId, Operation operation, String leftCanonicalId, String rightCanonicalId,
                         List<Association> associations, Set<Term> recordsWithoutOperandAssociation,
                         Coverage coverage, List<Issue> issues) {
        public Result {
            associations=List.copyOf(associations);
            recordsWithoutOperandAssociation=Collections.unmodifiableSet(new LinkedHashSet<>(recordsWithoutOperandAssociation));
            issues=List.copyOf(issues);
        }
    }
    private static final String STRING="http://www.w3.org/2001/XMLSchema#string";
    // Feature/group designations only: never descend a different Face to its shared edges.
    private static final Set<String> DESIGNATIONS=Set.of(P+"refersTo",B+"hasTopologicalTarget",B+"hasTopologicalMember");
    private static final Set<String> TARGETS;
    private static final Set<String> TARGET_MAPPING;
    static {
        Set<String> targets=new HashSet<>(predicates("hasTarget","hasRelatingTarget","hasRelatedTarget"));
        targets.add(B+"hasTopologicalTarget");TARGETS=Set.copyOf(targets);
        Set<String> mapping=new HashSet<>(TOPOLOGY_PREDICATES);
        // Existing ontology: shape-aspect naming, not a datum/kinematic dependency.
        mapping.add(P+"refersTo");TARGET_MAPPING=Set.copyOf(mapping);
    }
    private static final Set<String> DIMENSION=predicates("hasTolerancedDimension");
    private static final Set<String> DETAILS=predicates("hasTolerancedDimension","hasNominalValue","hasLowerDeviation",
            "hasUpperDeviation","hasLowerLimit","hasUpperLimit","hasUnit","hasSourceMeasure","hasSourceNominalMeasure",
            "sourceUnit","hasSourceRecord","hasSourceToleranceValue","hasSourceDimensionRepresentation","hasSourceQualifier",
            "hasDatumReferenceFrame","hasDatumReference","referencesDatum","establishedBy","usesDatum","primaryDatum",
            "secondaryDatum","tertiaryDatum","hasToleranceZone","refersTo","hasCommonDatumComponent","hasMember",
            "hasUpperSegment","hasLowerSegment","hasMagnitude","hasValue");
    private static final Set<String> KNOWN_FIELDS;
    static {
        Set<String> fields=new HashSet<>(DETAILS);fields.addAll(TARGETS);
        fields.addAll(predicates("sourceKind","sourceDimensionKind","sourceDirectedLocation","angleRelator",
                "dimensionNormalizationProfile","normalizationStatus","normalizationIssue","hasRepresentationQualifier",
                "sourceNumericValue","sourceUnitNormalizationFactor","sourceUnitNormalizationDetail","normalizationDerivation",
                "hasToleranceValue","numericValue","unitName","unitSymbol","unitScaleToSI","isBasic"));
        KNOWN_FIELDS=Set.copyOf(fields);
    }
    private PmiPreflight() {}

    /** Package boundary used after GeometryInstance has resolved both native Face identifiers. */
    static Result assess(PmiFactIndex index,Operation operation,String leftId,String rightId) {
        Objects.requireNonNull(index);Objects.requireNonNull(operation);
        Term left=Term.iri(Objects.requireNonNull(leftId)),right=Term.iri(Objects.requireNonNull(rightId));
        for(Term face:List.of(left,right)) if(!index.types(face).contains(B+"Face"))
            throw new IllegalArgumentException("TypeError: initial PMI preflight requires two RDF/native Faces");
        List<Association> associations=new ArrayList<>();List<Issue> issues=new ArrayList<>();
        Set<Term> unmatched=new LinkedHashSet<>(index.pmiSubjects());unmatched.remove(index.graph());
        issues.add(issue(Code.UNESTABLISHED_COVERAGE,Scope.MODEL,index.graph(),"Extraction and applicable physical PMI coverage are not established",List.of()));
        issues.add(issue(Code.MISSING_VARIATION_MODEL,Scope.MODEL,index.graph(),"Directions, frames, trim deformation and admissible constraints require a reviewed physical model",List.of()));
        issues.add(issue(Code.UNRESOLVED_PARAMETER_IDENTITY,Scope.MODEL,index.graph(),"Source facts and equal quantities do not establish physical deviation identity or correlation",List.of()));
        List<Fact> profiles=index.outgoing(index.graph()).stream().filter(f->f.predicate().equals(P+"dimensionNormalizationProfile")).toList();
        if(profiles.isEmpty()) issues.add(issue(Code.MISSING_NORMALIZATION_PROFILE,Scope.MODEL,index.graph(),"No dimensional numeric normalization profile",List.of()));
        else if(profiles.size()!=1 || !plainString(profiles.get(0).object()) || !profiles.get(0).object().lexical().equals("pmi-dimensions-1"))
            issues.add(issue(Code.UNSUPPORTED_NORMALIZATION_PROFILE,Scope.MODEL,index.graph(),"Unrecognized or conflicting dimensional normalization profiles",profiles));
        Map<Term,Map<Term,List<Fact>>> operandTopology=new LinkedHashMap<>();
        operandTopology.put(left,walk(index,left,TOPOLOGY_PREDICATES,issues));
        operandTopology.computeIfAbsent(right,k->walk(index,k,TOPOLOGY_PREDICATES,issues));
        for(Term record:index.pmiSubjects()) {
            if(record.equals(index.graph()))continue;
            int before=associations.size();
            Map<Term,List<Fact>> dimensions=walk(index,record,DIMENSION,issues);
            for(var part:dimensions.entrySet()) for(Fact target:index.outgoing(part.getKey())) {
                if(!TARGETS.contains(target.predicate()))continue;
                List<Fact> sourcePath=append(part.getValue(),target);
                if(!target.object().resource()) {
                    issues.add(issue(Code.MALFORMED_TARGET,Scope.UNRESOLVED_RECORD,record,"Target is a literal",sourcePath));continue;
                }
                Map<Term,List<Fact>> topology=walk(index,target.object(),TARGET_MAPPING,issues);
                Set<String> related=new HashSet<>(TARGET_MAPPING);related.add(B+"hasRelatedAspect");
                Map<Term,List<Fact>> named=walk(index,target.object(),DESIGNATIONS,issues);
                Map<Term,List<Fact>> possible=null;
                for(Operand operand:Operand.values()) {
                    Term face=operand==Operand.LEFT?left:right;
                    if(topology.containsKey(face)) associations.add(new Association(record,operand,target.predicate(),target.object(),
                            target.object().equals(face)?Relation.TARGETS_OPERAND:Relation.TARGET_CONTAINS_OPERAND,sourcePath,topology.get(face)));
                    else {
                        boolean within=false;
                        for(var designation:named.entrySet()) if(operandTopology.get(face).containsKey(designation.getKey())) {
                            List<Fact> namedPath=new ArrayList<>(sourcePath);namedPath.addAll(designation.getValue());
                            associations.add(new Association(record,operand,target.predicate(),designation.getKey(),Relation.TARGET_WITHIN_OPERAND,
                                    namedPath,operandTopology.get(face).get(designation.getKey())));within=true;
                        }
                        if(!within) {
                            if(possible==null)possible=walk(index,target.object(),related,issues);
                            if(possible.containsKey(face)) associations.add(new Association(record,operand,target.predicate(),target.object(),
                                    Relation.RELATED_ASPECT_POSSIBLE,sourcePath,possible.get(face)));
                        }
                    }
                }
            }
            if(associations.size()>before) {
                unmatched.remove(record);
                issues.add(issue(Code.UNINTERPRETED_CONTROL,Scope.ASSOCIATED_RECORD,record,"Target association does not establish an interpretable physical control",List.of()));
                inspectDetails(index,record,issues);
            } else if(index.outgoing(record).stream().anyMatch(f->TARGETS.contains(f.predicate())||DIMENSION.contains(f.predicate())||f.predicate().equals(P+"sourceDimensionKind"))) {
                issues.add(issue(Code.UNRESOLVED_TARGET_SCOPE,Scope.UNRESOLVED_RECORD,record,
                        "No operand target association established; this does not prove physical irrelevance",List.of()));
            }
        }
        if(associations.isEmpty())issues.add(issue(Code.NO_ASSOCIATED_SOURCE_FACTS,Scope.MODEL,index.graph(),"No target association was established; absence is not zero uncertainty",List.of()));
        for(List<Fact> facts:index.facts().values()) for(Fact fact:facts) for(Term term:List.of(fact.subject(),fact.object()))
            if(term.kind()==NodeKind.UNSUPPORTED_RESOURCE || term.kind()==NodeKind.UNSUPPORTED_VALUE)
                issues.add(issue(Code.UNSUPPORTED_RDF_TERM,Scope.MODEL,term,"Opaque unsupported RDF term retained in source snapshot",List.of()));
        return new Result(index.snapshotId(),operation,leftId,rightId,associations,unmatched,Coverage.UNESTABLISHED,new ArrayList<>(new LinkedHashSet<>(issues)));
    }

    /** Forward structural evidence only; never reverse-traverses a datum, unit or shared quantity. */
    private static Map<Term,List<Fact>> walk(PmiFactIndex index,Term root,Set<String> predicates,List<Issue> issues) {
        Map<Term,List<Fact>> paths=new LinkedHashMap<>();Deque<Term> queue=new ArrayDeque<>();
        paths.put(root,List.of());queue.add(root);
        while(!queue.isEmpty()) {
            Term node=queue.remove();
            if(!index.declaredSubjects().contains(node)) issues.add(issue(Code.DANGLING_TARGET,Scope.UNRESOLVED_RECORD,root,"No source definition for "+node.lexical(),paths.get(node)));
            for(Fact fact:index.outgoing(node)) if(predicates.contains(fact.predicate())) {
                List<Fact> path=append(paths.get(node),fact);
                if(!fact.object().resource())issues.add(issue(Code.MALFORMED_TARGET,Scope.UNRESOLVED_RECORD,root,"Non-resource structural target",path));
                else if(!paths.containsKey(fact.object())){paths.put(fact.object(),path);queue.add(fact.object());}
            }
        }
        // Kahn's test distinguishes real cycles from shared DAG descendants.
        Map<Term,Integer> degree=new LinkedHashMap<>();paths.keySet().forEach(n->degree.put(n,0));
        for(Term node:paths.keySet())for(Fact edge:index.outgoing(node))if(predicates.contains(edge.predicate())&&degree.containsKey(edge.object()))degree.merge(edge.object(),1,Integer::sum);
        Deque<Term> zero=new ArrayDeque<>();degree.forEach((n,d)->{if(d==0)zero.add(n);});int removed=0;
        while(!zero.isEmpty()){
            Term node=zero.remove();removed++;
            for(Fact edge:index.outgoing(node))if(predicates.contains(edge.predicate())&&degree.containsKey(edge.object()))
                if(degree.merge(edge.object(),-1,Integer::sum)==0)zero.add(edge.object());
        }
        if(removed<paths.size())issues.add(issue(Code.CYCLIC_TARGET_GRAPH,Scope.UNRESOLVED_RECORD,root,"Cycle in declared target/membership evidence",List.of()));
        return paths;
    }
    private static void inspectDetails(PmiFactIndex index,Term record,List<Issue> issues) {
        Set<Term> seen=new HashSet<>();Deque<Term> queue=new ArrayDeque<>();queue.add(record);
        while(!queue.isEmpty()) {
            Term node=queue.remove();if(!seen.add(node))continue;
            for(Fact fact:index.outgoing(node)) {
                String p=fact.predicate();
                if(p.equals(P+"normalizationIssue"))issues.add(issue(Code.SOURCE_NORMALIZATION_ISSUE,Scope.ASSOCIATED_RECORD,record,fact.object().lexical(),List.of(fact)));
                if(p.equals(P+"normalizationStatus")&&(!plainString(fact.object())||!fact.object().lexical().equals("numbers-normalized")))
                    issues.add(issue(Code.SOURCE_NORMALIZATION_FAILURE,Scope.ASSOCIATED_RECORD,record,fact.object().lexical(),List.of(fact)));
                if(p.equals(P+"hasRepresentationQualifier")||p.equals(P+"hasSourceQualifier"))
                    issues.add(issue(Code.UNSUPPORTED_QUALIFIER,Scope.ASSOCIATED_RECORD,record,"Qualifier interpretation is not established",List.of(fact)));
                if(p.startsWith(P)&&!KNOWN_FIELDS.contains(p))
                    issues.add(issue(Code.UNINTERPRETED_PMI_FIELD,Scope.ASSOCIATED_RECORD,record,"Uninterpreted field "+p,List.of(fact)));
                if(DETAILS.contains(p)&&fact.object().resource())queue.add(fact.object());
            }
        }
    }
    private static boolean plainString(Term term){return term.kind()==NodeKind.LITERAL&&term.datatype().equals(STRING)&&term.language().isEmpty();}
    private static Issue issue(Code code,Scope scope,Term record,String detail,List<Fact> evidence){return new Issue(code,scope,record,detail,evidence);}
    private static List<Fact> append(List<Fact> path,Fact next){List<Fact> copy=new ArrayList<>(path);copy.add(next);return List.copyOf(copy);}
    private static Set<String> predicates(String... names){Set<String> out=new HashSet<>();for(String name:names)out.add(P+name);return Set.copyOf(out);}
}
