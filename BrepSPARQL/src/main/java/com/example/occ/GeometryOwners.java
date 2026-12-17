package com.example.occ;

import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.query.Dataset;
import org.eclipse.rdf4j.query.algebra.evaluation.TripleSource;
import org.eclipse.rdf4j.query.algebra.evaluation.ValueExprEvaluationException;
import java.util.*;

/** Query-local indexed evaluation of the model ownership graph pattern. */
final class GeometryOwners {
    private static final IRI ID = BrepLiteral.iri("serializationID");
    private static final IRI SERIALIZATION = BrepLiteral.iri("hasSerialization");
    private final Set<IRI> named;
    private final Resource[] contexts;
    private final Map<IRI,Optional<Literal>> graphs = new HashMap<>(), entities = new HashMap<>();

    GeometryOwners(Dataset dataset) {
        boolean unrestricted = dataset == null || (dataset.getNamedGraphs().isEmpty() && dataset.getDefaultGraphs().isEmpty());
        named = unrestricted ? null : Set.copyOf(dataset.getNamedGraphs());
        contexts = named == null ? new Resource[0] : named.toArray(Resource[]::new);
    }

    synchronized Literal of(Value operand, TripleSource source) {
        if (!(operand instanceof IRI entity))
            throw new ValueExprEvaluationException("Geometry shorthand requires entity IRIs; pass a geometry for local IDs");
        return entities.computeIfAbsent(entity, id -> lookup(id,source))
                .orElseThrow(() -> new ValueExprEvaluationException("No unique model geometry for "+entity));
    }

    private Optional<Literal> lookup(IRI entity, TripleSource source) {
        if (named != null && named.isEmpty()) return Optional.empty();
        Set<IRI> candidates = new HashSet<>();
        try (var rows = source.getStatements(entity,ID,null,contexts)) {
            while (rows.hasNext()) {
                if (rows.next().getContext() instanceof IRI graph) candidates.add(graph);
            }
        }
        // A model root can itself be an operand and need not have a serializationID.
        if (named == null || named.contains(entity)) {
            try (var rows = source.getStatements(entity,SERIALIZATION,null,entity)) {
                if (rows.hasNext()) candidates.add(entity);
            }
        }
        Literal result = null;
        for (IRI graph : candidates) {
            // Multiple distinct owners, or conflicting payloads, must never select an arbitrary model.
            var geometry = graphs.computeIfAbsent(graph, g -> payload(g,source));
            if (geometry.isEmpty()) continue;
            if (result != null) return Optional.empty();
            result = geometry.get();
        }
        return Optional.ofNullable(result);
    }

    private Optional<Literal> payload(IRI graph, TripleSource source) {
        Literal result = null;
        boolean declaresSerialization = false;
        try (var holders = source.getStatements(graph,SERIALIZATION,null,graph)) {
            while (holders.hasNext()) {
                declaresSerialization = true;
                if (!(holders.next().getObject() instanceof Resource holder)) continue;
                try (var values = source.getStatements(holder,BrepLiteral.HAS_GEOMETRY,null,graph)) {
                    while (values.hasNext()) {
                        Value value = values.next().getObject();
                        if (!BrepLiteral.isGeometry(value)) continue;
                        if (result != null && !result.equals(value))
                            throw new ValueExprEvaluationException("Conflicting geometry literals in "+graph);
                        result = (Literal)value;
                    }
                }
            }
        }
        if (declaresSerialization && result == null)
            throw new ValueExprEvaluationException("Missing typed geometry literal in "+graph);
        return Optional.ofNullable(result);
    }
}
