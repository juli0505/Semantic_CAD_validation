# BrepSPARQL

[QueryGeometrySail](src/main/java/com/example/occ/QueryGeometrySail.java) connects RDF4J queries to the geometry functions. [GeometryFunctionRewrite](src/main/java/com/example/occ/GeometryFunctionRewrite.java) resolves implicit geometry arguments. The use cases pass the entity IRIs directly, for example `brepf:minDistance(?face1, ?face2)`.

The first request for a geometry literal constructs OCCT objects and indexes them by identifier. The scope owns the native objects. Standalone queries have separate scopes. A rule run and its validation share a scope. The [JNI bridge](src/main/cpp/query_geometry.cpp) and viewer both link [the kernel](kernel).

The Java entry points are registered through [service providers](src/main/resources/META-INF/services). [Reasoner](src/main/java/com/example/reasoning/Reasoner.java) controls reuse. [PaperCertificates](src/main/java/com/example/reasoning/PaperCertificates.java) checks which conclusions the available geometric facts support.

Unsupported inputs can raise SPARQL expression errors. In a BIND the variable then stays unbound. The bounded search for a segment inside a solid can miss a connection. Tolerance-aware distances depend on the supported dimensions and motion assumptions. The returned tuple gives the upper bound, lower bound and nominal value in that order.


The tolerance-aware functions accept a nonnegative integer for the maximum chain depth, then an optional edge half-width in mm. Their defaults are 10 and 0. For example, `brepf:ta-minDistance(?a, ?b, 5, 0.1)` uses depth five and an edge half-width of 0.1 mm. These inputs leave OCCT precision unchanged.

When the distance estimate is unavailable but the nominal distance succeeds, all three returned numbers equal the nominal distance. Inspect `brepf:ta-minDistanceDetails` for `nominal-fallback` and omitted contributions. Identical numbers alone do not prove zero uncertainty. Angles use radians and do not have this fallback.
