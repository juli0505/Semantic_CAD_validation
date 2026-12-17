package com.example.pipeline;

import org.eclipse.rdf4j.model.IRI;
import org.eclipse.rdf4j.model.Model;
import org.eclipse.rdf4j.model.Namespace;
import org.eclipse.rdf4j.model.Resource;
import org.eclipse.rdf4j.model.Statement;
import org.eclipse.rdf4j.model.Value;
import org.eclipse.rdf4j.model.ValueFactory;
import org.eclipse.rdf4j.model.impl.LinkedHashModel;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.query.BindingSet;
import org.eclipse.rdf4j.query.GraphQuery;
import org.eclipse.rdf4j.query.GraphQueryResult;
import org.eclipse.rdf4j.query.QueryLanguage;
import org.eclipse.rdf4j.query.TupleQueryResult;
import org.eclipse.rdf4j.repository.Repository;
import org.eclipse.rdf4j.repository.RepositoryConnection;
import org.eclipse.rdf4j.repository.sail.SailRepository;
import org.eclipse.rdf4j.sail.memory.MemoryStore;
import org.eclipse.rdf4j.sail.shacl.ShaclValidator;

import java.io.File;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Explicit, single-pass SHACL-SPARQL rule execution over owned data snapshots.
 * Definitions are immutable; equal-order executions cannot see peer conclusions.
 * This engine implements a subset of SHACL-AF,
 * not automatic ShaclSail rule execution or complete SHACL-AF conformance.
 */
public final class ShaclSparqlRuleEngine {
    private static final String SH = "http://www.w3.org/ns/shacl#";
    private static final ValueFactory VF = SimpleValueFactory.getInstance();

    private static final IRI SH_NODE_SHAPE = iri("NodeShape");
    private static final IRI SH_PROPERTY_SHAPE = iri("PropertyShape");
    private static final IRI SH_RULE = iri("rule");
    private static final IRI SH_SPARQL_RULE = iri("SPARQLRule");
    private static final IRI SH_CONSTRUCT = iri("construct");
    private static final IRI SH_CONDITION = iri("condition");
    private static final IRI SH_ORDER = iri("order");
    private static final IRI SH_DEACTIVATED = iri("deactivated");
    private static final IRI SH_PREFIXES = iri("prefixes");
    private static final IRI SH_DECLARE = iri("declare");
    private static final IRI SH_PREFIX = iri("prefix");
    private static final IRI SH_NAMESPACE = iri("namespace");
    private static final IRI SH_TARGET_NODE = iri("targetNode");
    private static final IRI SH_TARGET_CLASS = iri("targetClass");
    private static final IRI SH_TARGET_SUBJECTS_OF = iri("targetSubjectsOf");
    private static final IRI SH_TARGET_OBJECTS_OF = iri("targetObjectsOf");
    private static final IRI SH_TARGET = iri("target");


    private static final Set<IRI> TARGET_PREDICATES = Set.of(
        SH_TARGET_NODE,
        SH_TARGET_CLASS,
        SH_TARGET_SUBJECTS_OF,
        SH_TARGET_OBJECTS_OF,
        SH_TARGET
    );

    public record RuleMetric(String shapeId,String ruleId,String order,int focusNodes,
            int producedTriples,int uniqueTriples,int newTriples,long executionMillis) {}
    public record ExecutionReport(long executionMillis,List<RuleMetric> ruleMetrics,
            int repositoryCopies,int conditionChecks,int queryPreparations) {}
    private static final class Counters {
        int copies,conditions,preparations;
        final List<RuleMetric> metrics=new ArrayList<>();
    }
    /** Retains the old signature; definitions must already be loaded by the caller. */
    public ShaclSparqlRuleEngine(List<File> constraintFiles) {
        // Compatibility: callers load their shapes; never reparse anonymous nodes
        // into an unrelated identity space for condition validation.
        List.copyOf(constraintFiles);
    }
    public void execute(Repository repository) throws Exception { executeWithReport(repository); }
    public ExecutionReport executeWithReport(Repository repository) throws Exception {
        Model definitions=new LinkedHashModel();
        try(var connection=repository.getConnection();var statements=connection.getStatements(null,null,null,true)){
            statements.forEach(definitions::add);
            connection.getNamespaces().forEach(definitions::setNamespace);
        }
        return executeWithReport(repository,legacyDefinitions(definitions));
    }
    // Legacy callers store definitions beside data. Select their definition
    // structures from the SAME parse, not from reparsed files with different
    // anonymous-node identities. The explicit two-input API is preferred.
    private Model legacyDefinitions(Model combined) {
        Set<Resource> resources=new LinkedHashSet<>();
        Set<IRI> shapeReferences=Set.of(SH_CONDITION,SH_PREFIXES,iri("node"),iri("property"),iri("not"),iri("qualifiedValueShape"));
        for(Statement st:combined) {
            if(SH.equals(st.getPredicate().getNamespace()) || (st.getPredicate().equals(RDF.TYPE)
                    && st.getObject() instanceof IRI type && SH.equals(type.getNamespace())))resources.add(st.getSubject());
            if(shapeReferences.contains(st.getPredicate())&&st.getObject() instanceof Resource r)resources.add(r);
        }
        var queue=new java.util.ArrayDeque<>(resources);
        while(!queue.isEmpty())for(Statement st:combined.filter(queue.remove(),null,null))
            if(!TARGET_PREDICATES.contains(st.getPredicate())&&!st.getPredicate().equals(iri("hasValue"))
                    &&st.getObject() instanceof Resource child
                    &&(child instanceof org.eclipse.rdf4j.model.BNode ||st.getPredicate().equals(org.eclipse.rdf4j.model.vocabulary.OWL.IMPORTS))
                    &&resources.add(child))queue.add(child);
        Model result=new LinkedHashModel();combined.getNamespaces().forEach(result::setNamespace);
        for(Statement st:combined)if(resources.contains(st.getSubject()))result.add(st);
        return result;
    }
    /**
     * Executes one ordered pass with separate immutable definitions.
     * Publishes all new conclusions atomically after successful completion.
     * The caller must own the input snapshot; concurrent external writes are not isolated.
     */
    public ExecutionReport executeWithReport(Repository repository,Model shapes) throws Exception {
        long started=System.nanoTime();Counters counters=new Counters();
        Model frozen=new LinkedHashModel(shapes);shapes.getNamespaces().forEach(frozen::setNamespace);
        Model stripped=new LinkedHashModel();
        for(Statement st:frozen)if(!TARGET_PREDICATES.contains(st.getPredicate())
                && !(st.getPredicate().equals(RDF.TYPE)&&st.getObject().equals(org.eclipse.rdf4j.model.vocabulary.RDFS.CLASS)))stripped.add(st);
        frozen.getNamespaces().forEach(stripped::setNamespace);
        Repository definitions=new SailRepository(new MemoryStore());definitions.init();
        Repository working=null;
        try {
            try(var c=definitions.getConnection()){
                c.add(frozen);frozen.getNamespaces().forEach(n->c.setNamespace(n.getPrefix(),n.getName()));
            }
            List<ShapeRules> compiled;
            try(var c=definitions.getConnection()){compiled=loadShapeRules(c);}
            for(var shape:compiled)for(var rule:shape.rules)for(var condition:rule.conditions)
                validateConditionProfile(stripped,condition,new LinkedHashSet<>());
            if(compiled.isEmpty())return new ExecutionReport((System.nanoTime()-started)/1_000_000,List.of(),0,0,0);
            working=cloneRepository(repository);counters.copies++;
            Set<Statement> all=new LinkedHashSet<>();
            var groups=groupByOrder(compiled,shape->shape.order);
            var orders=new ArrayList<>(groups.keySet());orders.sort(java.math.BigDecimal::compareTo);
            for(var order:orders){
                Set<Statement> batch=new LinkedHashSet<>();
                for(var shape:groups.get(order))batch.addAll(executeShape(shape,working,definitions,stripped,counters));
                try(var c=working.getConnection()){c.add(batch);}
                all.addAll(batch);
            }
            // No caller-visible partial conclusions if any rule/condition failed.
            try(var c=repository.getConnection()){
                c.begin();try{c.add(all);c.commit();}catch(Exception e){if(c.isActive())c.rollback();throw e;}
            }
            return new ExecutionReport((System.nanoTime()-started)/1_000_000,List.copyOf(counters.metrics),counters.copies,counters.conditions,counters.preparations);
        } finally {if(working!=null)working.shutDown();definitions.shutDown();}
    }
    private Set<Statement> executeShape(ShapeRules shape,Repository input,Repository definitions,
            Model stripped,Counters counters) throws Exception {
        Repository shapeRepo=cloneRepository(input);counters.copies++;
        Set<Statement> result=new LinkedHashSet<>();
        try {
            var groups=groupByOrder(shape.rules,rule->rule.order);
            var orders=new ArrayList<>(groups.keySet());orders.sort(java.math.BigDecimal::compareTo);
            for(var order:orders){
                Set<Statement> batch=new LinkedHashSet<>();
                // No writes until all equal-order rules/foci finish reading.
                for(var rule:groups.get(order))batch.addAll(executeRule(shape,rule,shapeRepo,definitions,stripped,counters));
                try(var c=shapeRepo.getConnection()){c.add(batch);}
                result.addAll(batch);
            }
        } finally {shapeRepo.shutDown();}
        return result;
    }
    private Set<Statement> executeRule(ShapeRules shape,RuleDef rule,Repository input,Repository definitions,
            Model stripped,Counters counters) throws Exception {
        long started=System.nanoTime();Set<Value> focus;
        try(var data=input.getConnection();var metadata=definitions.getConnection()){
            focus=determineFocusNodes(data,metadata,shape.shape);
        }
        Set<Statement> unique=new LinkedHashSet<>(),inferred=new LinkedHashSet<>();int produced=0;
        String query=buildConstructQuery(input,definitions,rule);
        try(var c=input.getConnection()){
            GraphQuery prepared=c.prepareGraphQuery(QueryLanguage.SPARQL,query);counters.preparations++;
            preserveFocusProjection(prepared);
            for(Value node:focus){
                boolean pass=true;
                for(Resource condition:rule.conditions){
                    boolean accepted=conditionPasses(input,stripped,condition,node);counters.conditions++;
                    if(!accepted){pass=false;break;}
                }
                if(!pass)continue;
                prepared.setBinding("this",node);
                try(GraphQueryResult rows=prepared.evaluate()){
                    while(rows.hasNext()){
                        Statement st=rows.next();produced++;unique.add(st);
                        if(!c.hasStatement(st,true))inferred.add(st);
                    }
                }
            }
        }
        counters.metrics.add(new RuleMetric(shape.shape.stringValue(),rule.rule.stringValue(),rule.order.toPlainString(),
            focus.size(),produced,unique.size(),inferred.size(),(System.nanoTime()-started)/1_000_000));
        return inferred;
    }
    private void preserveFocusProjection(GraphQuery query) {
        if(!(query instanceof org.eclipse.rdf4j.repository.sail.SailGraphQuery sail))
            throw new IllegalArgumentException("Unsupported graph-query implementation for SHACL focus binding");
        org.eclipse.rdf4j.query.algebra.TupleExpr node=sail.getParsedQuery().getTupleExpr();
        node.visit(new org.eclipse.rdf4j.query.algebra.helpers.AbstractQueryModelVisitor<RuntimeException>() {
            @Override public void meet(org.eclipse.rdf4j.query.algebra.BindingSetAssignment values) {
                throw new IllegalArgumentException("VALUES is outside the supported SHACL pre-binding profile");
            }
            @Override public void meet(org.eclipse.rdf4j.query.algebra.Difference minus) {
                throw new IllegalArgumentException("MINUS is outside the supported SHACL pre-binding profile");
            }
            @Override public void meet(org.eclipse.rdf4j.query.algebra.Service service) {
                throw new IllegalArgumentException("SERVICE is outside the supported SHACL pre-binding profile");
            }
        });
        while(node instanceof org.eclipse.rdf4j.query.algebra.UnaryTupleOperator unary) {
            if(node instanceof org.eclipse.rdf4j.query.algebra.Projection || node instanceof org.eclipse.rdf4j.query.algebra.MultiProjection) {
                // RDF4J5.3.2 can use an initial binding in FILTER but omit it
                // from CONSTRUCT output. Materialize the same binding at the
                // outer template boundary. Query text and nested scopes stay intact.
                unary.setArg(new org.eclipse.rdf4j.query.algebra.Extension(unary.getArg(),
                    new org.eclipse.rdf4j.query.algebra.ExtensionElem(org.eclipse.rdf4j.query.algebra.Var.of("this"),"this")));
                return;
            }
            node=unary.getArg();
        }
        throw new IllegalArgumentException("Unsupported CONSTRUCT algebra for SHACL focus binding");
    }
    private boolean conditionPasses(Repository data,Model stripped,Resource condition,Value node) throws Exception {
        SailRepository shapes=new SailRepository(new com.example.occ.QueryGeometrySail(new MemoryStore()));shapes.init();
        try {
            try(var c=shapes.getConnection()){c.add(stripped);c.add(condition,SH_TARGET_NODE,node);}
            // ShaclValidator reads this stable snapshot; do not clone the entire
            // geometry dataset once per focus node.
            return ShaclValidator.builder().withShapes(shapes.getSail()).build()
                .validate(((SailRepository)data).getSail()).conforms();
        } finally {shapes.shutDown();}
    }

    private void validateConditionProfile(Model shapes,Resource condition,Set<Resource> seen) {
        if(!seen.add(condition))throw new IllegalArgumentException("Recursive rule condition is not supported: "+condition);
        if(!shapes.contains(condition,null,null))throw new IllegalArgumentException("Undefined condition shape: "+condition);
        if(!shapes.filter(null,RDF.TYPE,iri("ConstraintComponent")).isEmpty())
            throw new IllegalArgumentException("Custom constraint components are not supported in rule conditions");
        Set<IRI> supported=new LinkedHashSet<>(org.eclipse.rdf4j.sail.shacl.ShaclSail.getSupportedShaclPredicates());
        Set<IRI> executable=Set.of(iri("sparql"),iri("js"),iri("expression"));
        Set<IRI> references=Set.of(iri("node"),iri("property"),iri("not"),iri("qualifiedValueShape"));
        Set<IRI> logical=Set.of(iri("and"),iri("or"),iri("xone"));
        for(Statement st:shapes.filter(condition,null,null)) {
            IRI predicate=st.getPredicate();
            if(predicate.equals(iri("hasValue")) && st.getObject() instanceof org.eclipse.rdf4j.model.BNode)
                throw new IllegalArgumentException("Blank-node sh:hasValue is outside the pinned validator's rule-condition profile");
            if(predicate.equals(iri("in"))) {
                Value item=st.getObject();Set<Value> listSeen=new LinkedHashSet<>();
                while(!RDF.NIL.equals(item)) {
                    if(!(item instanceof Resource list)||!listSeen.add(item))throw new IllegalArgumentException("Malformed condition value list");
                    var first=shapes.filter(list,RDF.FIRST,null).objects();var rest=shapes.filter(list,RDF.REST,null).objects();
                    if(first.size()!=1||rest.size()!=1)throw new IllegalArgumentException("Malformed condition value list");
                    if(first.iterator().next() instanceof org.eclipse.rdf4j.model.BNode)
                        throw new IllegalArgumentException("Blank-node sh:in values are outside the pinned validator's rule-condition profile");
                    item=rest.iterator().next();
                }
            }
            if(predicate.equals(iri("qualifiedValueShapesDisjoint")))
                throw new IllegalArgumentException("Disjoint qualified sibling conditions are outside the supported profile");
            if(SH.equals(predicate.getNamespace())&&(executable.contains(predicate)||!supported.contains(predicate)))
                throw new IllegalArgumentException("Unsupported rule condition predicate "+predicate);
            if(references.contains(predicate)) {
                if(!(st.getObject() instanceof Resource r))throw new IllegalArgumentException("Condition reference must be a shape");
                validateConditionProfile(shapes,r,seen);
            }
            if(logical.contains(predicate)) {
                Value item=st.getObject();Set<Value> listSeen=new LinkedHashSet<>();
                while(!RDF.NIL.equals(item)) {
                    if(!(item instanceof Resource list)||!listSeen.add(item))throw new IllegalArgumentException("Malformed condition RDF list");
                    var first=shapes.filter(list,RDF.FIRST,null).objects();var rest=shapes.filter(list,RDF.REST,null).objects();
                    if(first.size()!=1||rest.size()!=1||!(first.iterator().next() instanceof Resource child))
                        throw new IllegalArgumentException("Malformed condition RDF list");
                    validateConditionProfile(shapes,child,seen);item=rest.iterator().next();
                }
            }
        }
        seen.remove(condition);
    }

    private Set<Value> determineFocusNodes(RepositoryConnection connection, RepositoryConnection metadata, Resource shape) {
        Set<Value> focusNodes = new LinkedHashSet<>();
        getObjects(metadata, shape, SH_TARGET_NODE).forEach(focusNodes::add);

        List<Value> targetClasses=new ArrayList<>(getObjects(metadata,shape,SH_TARGET_CLASS));
        if(shape instanceof IRI && metadata.hasStatement(shape,RDF.TYPE,org.eclipse.rdf4j.model.vocabulary.RDFS.CLASS,true))targetClasses.add(shape);
        if(!getObjects(metadata,shape,SH_TARGET).isEmpty())throw new IllegalArgumentException("Unsupported sh:target on "+shape);
        for (Value value : targetClasses) {
            if (value instanceof IRI iri) {
                String query = """
                    PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
                    PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>
                    SELECT DISTINCT ?this WHERE {
                      ?this rdf:type/rdfs:subClassOf* ?targetClass .
                    }
                    """;
                focusNodes.addAll(selectValues(connection, query, "this", "targetClass",iri));
            } else throw new IllegalArgumentException("sh:targetClass must be an IRI");
        }

        for (Value value : getObjects(metadata, shape, SH_TARGET_SUBJECTS_OF)) {
            if (value instanceof IRI iri) {
                String query = "SELECT DISTINCT ?this WHERE { ?this ?property ?o . }";
                focusNodes.addAll(selectValues(connection, query, "this", "property",iri));
            } else throw new IllegalArgumentException("Target predicate must be an IRI");
        }

        for (Value value : getObjects(metadata, shape, SH_TARGET_OBJECTS_OF)) {
            if (value instanceof IRI iri) {
                String query = "SELECT DISTINCT ?this WHERE { ?s ?property ?this . }";
                focusNodes.addAll(selectValues(connection, query, "this", "property",iri));
            } else throw new IllegalArgumentException("Target predicate must be an IRI");
        }

        return focusNodes;
    }

    private List<ShapeRules> loadShapeRules(RepositoryConnection connection) {
        List<ShapeRules> shapes = new ArrayList<>();
        Set<Resource> shapeResources = new LinkedHashSet<>();
        shapeResources.addAll(getSubjects(connection, RDF.TYPE, SH_NODE_SHAPE));
        shapeResources.addAll(getSubjects(connection, RDF.TYPE, SH_PROPERTY_SHAPE));
        shapeResources.addAll(getSubjects(connection, SH_RULE, null));

        for (Resource shape : shapeResources) {
            if (isDeactivated(connection, shape)) {
                continue;
            }
            List<RuleDef> rules = new ArrayList<>();
            for (Value value : getObjects(connection, shape, SH_RULE)) {
                if (!(value instanceof Resource rule)) {
                    throw new IllegalArgumentException("Rule must be a resource on "+shape);
                }
                if (isDeactivated(connection, rule)) continue;
                if(!hasType(connection,rule,SH_SPARQL_RULE))throw new IllegalArgumentException("Unsupported rule type "+getObjects(connection,rule,RDF.TYPE)+" on "+rule);
                String construct = literalString(connection, rule, SH_CONSTRUCT);
                if (construct == null || construct.isBlank()) throw new IllegalArgumentException("Missing sh:construct on "+rule);
                rules.add(new RuleDef(
                    rule,
                    construct,
                    numericOrder(connection, rule),
                    loadConditions(connection, rule),
                    loadPrefixes(connection, rule)
                ));
            }
            if (!rules.isEmpty()) {
                rules.sort(Comparator.comparing(rule -> rule.order));
                shapes.add(new ShapeRules(shape, numericOrder(connection, shape), rules));
            }
        }

        shapes.sort(Comparator.comparing(shape -> shape.order));
        return shapes;
    }

    private List<Resource> loadConditions(RepositoryConnection connection, Resource rule) {
        List<Resource> conditions = new ArrayList<>();
        for (Value value : getObjects(connection, rule, SH_CONDITION)) {
            if (value instanceof Resource resource) {
                conditions.add(resource);
            } else throw new IllegalArgumentException("Condition must be a shape resource on "+rule);
        }
        return conditions;
    }

    private String buildConstructQuery(Repository repository, Repository definitions, RuleDef rule) {
        Map<String, String> prefixes = new LinkedHashMap<>();
        for (Namespace prefix : loadNamespaces(repository)) {
            prefixes.put(prefix.getPrefix(), prefix.getName());
        }
        for (Namespace prefix : loadNamespaces(definitions)) {
            prefixes.put(prefix.getPrefix(), prefix.getName());
        }
        prefixes.putAll(rule.prefixes);

        // Let the SPARQL syntax tree distinguish declarations from literal/IRI
        // contents. Ambient fallbacks must not duplicate explicit declarations.
        try {
            var parsed=org.eclipse.rdf4j.query.parser.sparql.ast.SyntaxTreeBuilder.parseQuery(rule.construct);
            validateFocusAssignments(parsed);
            if(!(parsed.getOperation() instanceof org.eclipse.rdf4j.query.parser.sparql.ast.ASTConstructQuery))
                throw new IllegalArgumentException("sh:construct requires a CONSTRUCT query on "+rule.rule);
            for(var declaration:parsed.getPrefixDeclList())prefixes.remove(declaration.getPrefix());
        } catch(org.eclipse.rdf4j.query.parser.sparql.ast.ParseException
                | org.eclipse.rdf4j.query.parser.sparql.ast.TokenMgrError e) {
            throw new IllegalArgumentException("Invalid sh:construct on "+rule.rule,e);
        }

        StringBuilder builder = new StringBuilder();
        for (Map.Entry<String, String> prefix : prefixes.entrySet()) {
            builder.append("PREFIX ")
                .append(prefix.getKey())
                .append(": <")
                .append(prefix.getValue())
                .append(">\n");
        }
        builder.append(rule.construct);
        return builder.toString();
    }

    private void validateFocusAssignments(org.eclipse.rdf4j.query.parser.sparql.ast.Node node) {
        if(node instanceof org.eclipse.rdf4j.query.parser.sparql.ast.ASTBind &&node.jjtGetNumChildren()>0) {
            var last=node.jjtGetChild(node.jjtGetNumChildren()-1);
            if(last instanceof org.eclipse.rdf4j.query.parser.sparql.ast.ASTVar variable&&"this".equals(variable.getName()))
                throw new IllegalArgumentException("Unsupported SHACL pre-binding reassignment AS this");
        }
        if(node instanceof org.eclipse.rdf4j.query.parser.sparql.ast.ASTProjectionElem projection
                &&projection.hasAlias()&&"this".equals(projection.getAlias()))
            throw new IllegalArgumentException("Unsupported SHACL pre-binding projection AS this");
        for(int i=0;i<node.jjtGetNumChildren();i++)validateFocusAssignments(node.jjtGetChild(i));
    }

    private Map<String,String> loadPrefixes(RepositoryConnection connection,Resource rule) {
        Map<String,String> prefixes=new LinkedHashMap<>();
        java.util.ArrayDeque<Resource> pending=new java.util.ArrayDeque<>();
        for(Value node:getObjects(connection,rule,SH_PREFIXES)) {
            if(!(node instanceof Resource r))throw new IllegalArgumentException("sh:prefixes must reference a resource");
            pending.add(r);
        }
        Set<Resource> seen=new LinkedHashSet<>();
        while(!pending.isEmpty()) {
            Resource node=pending.remove();if(!seen.add(node))continue;
            for(Value item:getObjects(connection,node,SH_DECLARE)) {
                if(!(item instanceof Resource declaration))throw new IllegalArgumentException("Invalid sh:declare");
                String prefix=literalString(connection,declaration,SH_PREFIX),namespace=literalString(connection,declaration,SH_NAMESPACE);
                if(prefix==null||namespace==null)throw new IllegalArgumentException("Incomplete sh:declare "+declaration);
                String prior=prefixes.putIfAbsent(prefix,namespace);
                if(prior!=null&&!prior.equals(namespace))throw new IllegalArgumentException("Conflicting sh:declare prefix "+prefix);
            }
            for(Value imported:getObjects(connection,node,org.eclipse.rdf4j.model.vocabulary.OWL.IMPORTS)) {
                if(!(imported instanceof Resource r)||!connection.hasStatement(r,null,null,true))
                    throw new IllegalArgumentException("Unresolved prefix import "+imported);
                pending.add(r);
            }
        }
        return prefixes;
    }

    private List<Namespace> loadNamespaces(Repository repository) {
        try (RepositoryConnection connection = repository.getConnection()) {
            return connection.getNamespaces().stream().toList();
        }
    }

    private Repository cloneRepository(Repository source) {
        var store = new MemoryStore();
        var sail = source instanceof SailRepository repository && repository.getSail() instanceof com.example.occ.QueryGeometrySail geometry
                ? geometry.forRuleSnapshot(store) : new com.example.occ.QueryGeometrySail(store);
        Repository copy = new SailRepository(sail);
        try {
            copy.init();
            try (RepositoryConnection sourceConnection = source.getConnection();
                 RepositoryConnection copyConnection = copy.getConnection()) {
                try (var statements = sourceConnection.getStatements(null, null, null, true)) {
                    copyConnection.add(statements);
                }
                sourceConnection.getNamespaces()
                    .forEach(namespace -> copyConnection.setNamespace(namespace.getPrefix(), namespace.getName()));
            }
            return copy;
        } catch (RuntimeException | Error failure) {
            try { copy.shutDown(); }
            catch (RuntimeException cleanup) { failure.addSuppressed(cleanup); }
            throw failure;
        }
    }

    private Set<Value> selectValues(RepositoryConnection connection, String query, String bindingName,String variable,Value target) {
        Set<Value> values = new LinkedHashSet<>();
        var prepared=connection.prepareTupleQuery(QueryLanguage.SPARQL,query);prepared.setBinding(variable,target);
        try (TupleQueryResult result = prepared.evaluate()) {
            while (result.hasNext()) {
                BindingSet bindings = result.next();
                Value value = bindings.getValue(bindingName);
                if (value != null) {
                    values.add(value);
                }
            }
        }
        return values;
    }

    private boolean hasType(RepositoryConnection connection, Resource subject, IRI type) {
        return connection.hasStatement(subject, RDF.TYPE, type, true);
    }

    private boolean isDeactivated(RepositoryConnection c,Resource subject) {
        Value v=singleObject(c,subject,SH_DEACTIVATED);
        if(v==null)return false;
        if(!(v instanceof org.eclipse.rdf4j.model.Literal l) || !l.getDatatype().equals(org.eclipse.rdf4j.model.vocabulary.XSD.BOOLEAN)
                || !Set.of("true","false","1","0").contains(l.getLabel()))throw new IllegalArgumentException("Invalid sh:deactivated on "+subject);
        return l.booleanValue();
    }
    private java.math.BigDecimal numericOrder(RepositoryConnection c,Resource subject) {
        Value v=singleObject(c,subject,SH_ORDER);if(v==null)return java.math.BigDecimal.ZERO;
        if(!(v instanceof org.eclipse.rdf4j.model.Literal l)||!org.eclipse.rdf4j.model.datatypes.XMLDatatypeUtil.isNumericDatatype(l.getDatatype())
                ||!org.eclipse.rdf4j.model.datatypes.XMLDatatypeUtil.isValidValue(l.getLabel(),l.getDatatype()))
            throw new IllegalArgumentException("Invalid numeric sh:order on "+subject);
        try {
            java.math.BigDecimal result;
            if(l.getDatatype().equals(org.eclipse.rdf4j.model.vocabulary.XSD.DOUBLE))result=new java.math.BigDecimal(l.doubleValue());
            else if(l.getDatatype().equals(org.eclipse.rdf4j.model.vocabulary.XSD.FLOAT))result=new java.math.BigDecimal((double)l.floatValue());
            else result=l.decimalValue();
            return result.stripTrailingZeros();
        }catch(RuntimeException e){throw new IllegalArgumentException("Invalid finite sh:order on "+subject,e);}
    }

    private String literalString(RepositoryConnection connection, Resource subject, IRI predicate) {
        Value value = singleObject(connection, subject, predicate);
        if(value==null)return null;
        if(!(value instanceof org.eclipse.rdf4j.model.Literal literal))throw new IllegalArgumentException("Expected literal "+predicate+" on "+subject);
        var datatype=literal.getDatatype();
        if(!datatype.equals(org.eclipse.rdf4j.model.vocabulary.XSD.STRING)
                && !(predicate.equals(SH_NAMESPACE)&&datatype.equals(org.eclipse.rdf4j.model.vocabulary.XSD.ANYURI)))
            throw new IllegalArgumentException("Invalid string datatype for "+predicate+" on "+subject);
        return literal.getLabel();
    }

    private Value singleObject(RepositoryConnection connection, Resource subject, IRI predicate) {
        try (var statements = connection.getStatements(subject, predicate, null, true)) {
            if(!statements.hasNext())return null;
            Value value=statements.next().getObject();
            if(statements.hasNext())throw new IllegalArgumentException("Multiple "+predicate+" values on "+subject);
            return value;
        }
    }

    private List<Value> getObjects(RepositoryConnection connection, Resource subject, IRI predicate) {
        List<Value> values = new ArrayList<>();
        try (var statements = connection.getStatements(subject, predicate, null, true)) {
            while (statements.hasNext()) {
                values.add(statements.next().getObject());
            }
        }
        return values;
    }

    private List<Resource> getSubjects(RepositoryConnection connection, IRI predicate, Value object) {
        List<Resource> values = new ArrayList<>();
        try (var statements = connection.getStatements(null, predicate, object, true)) {
            while (statements.hasNext()) {
                values.add(statements.next().getSubject());
            }
        }
        return values;
    }

    private static <T> Map<java.math.BigDecimal, List<T>> groupByOrder(Collection<T> items, OrderAccessor<T> accessor) {
        Map<java.math.BigDecimal, List<T>> grouped = new LinkedHashMap<>();
        for (T item : items) {
            grouped.computeIfAbsent(accessor.orderOf(item), key -> new ArrayList<>()).add(item);
        }
        return grouped;
    }

    private static IRI iri(String localName) {
        return VF.createIRI(SH, localName);
    }

    private interface OrderAccessor<T> {
        java.math.BigDecimal orderOf(T value);
    }

    private record ShapeRules(Resource shape, java.math.BigDecimal order, List<RuleDef> rules) {
    }

    private record RuleDef(
        Resource rule,
        String construct,
        java.math.BigDecimal order,
        List<Resource> conditions,
        Map<String, String> prefixes
    ) {
    }
}
