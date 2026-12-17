package com.example.pipeline;

import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.LinkedHashModel;
import org.eclipse.rdf4j.model.impl.SimpleValueFactory;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.model.vocabulary.XSD;
import org.eclipse.rdf4j.rio.RDFFormat;
import org.eclipse.rdf4j.rio.Rio;
import org.eclipse.rdf4j.rio.WriterConfig;
import org.eclipse.rdf4j.rio.helpers.BasicWriterSettings;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.*;
import java.util.logging.Logger;
import java.util.regex.Pattern;

/** Builds normalized RDF, applies shared structural deduplication and writes TriG. */
public class StepToRdfConverter {

    private static final Logger LOG = Logger.getLogger(StepToRdfConverter.class.getName());

    static final String NS_BREP       = "http://www.example.org/BrepPMIOnt/brep#";
    static final String NS_PMI        = "http://www.example.org/BrepPMIOnt/pmi#";
    static final String NS_EX         = "http://www.example.org/ex#";
    static final String NS_GRAPH_BASE = "http://www.example.org/testdata/part21#";

    private static final ValueFactory VF = SimpleValueFactory.getInstance();

    // -----------------------------------------------------------------------
    // Public API
    // -----------------------------------------------------------------------

    /**
     * Convert a STEP file to TriG RDF.
     *
     * @param stepFile       input .stp / .step file
     * @param outputTrigFile output .trig file (created or overwritten)
     */
    public static void convert(File stepFile, File outputTrigFile) throws Exception {
        convert(stepFile, outputTrigFile, null);
    }

    /**
     * Convert a STEP file to TriG RDF, optionally overriding the graph name used
     * in the output graph URI.
     *
     * @param stepFile           input .stp / .step file
     * @param outputTrigFile     output .trig file (created or overwritten)
     * @param graphNameOverride  optional raw graph base name, not an encoded IRI;
     *                           when {@code null} the STEP file base name is used
     */
    public static void convert(File stepFile, File outputTrigFile, String graphNameOverride) throws Exception {
        convert(stepFile, outputTrigFile, graphNameOverride, null);
    }
    public static void convert(File stepFile, File outputTrigFile, String graphNameOverride, java.nio.file.Path toleranceContext) throws Exception {
        LOG.info("StepToRdfConverter: converting " + stepFile.getName());

        // Detect AP version before reading the full file content
        StepApVersion apVersion = StepVersionDetector.detect(stepFile);
        LOG.info("StepToRdfConverter: detected " + apVersion.label() + " for " + stepFile.getName());

        LOG.info("StepToRdfConverter: reading file (" + (stepFile.length() / 1024) + " KB)...");
        String content = readStepFile(stepFile);
        LOG.info("StepToRdfConverter: read complete (" + content.length() + " chars), resolving unit contexts...");
        // Length/angle units are resolved per instance through the representation
        // context that owns it; values are normalized to mm and radians at emission.
        StepUnitContext units = StepUnitContext.resolve(content);
        units.contexts().values().forEach(c -> LOG.info("StepToRdfConverter: context #" + c.contextId()
                + " length " + c.length() + ", plane angle " + c.angle()));
        LOG.info("StepToRdfConverter: generating dictionary...");
        Map<String, List<String>> stepDict = generateStepDictionary(content);
        LOG.info("StepToRdfConverter: dictionary has " + stepDict.size() + " entities, normalizing...");
        normalizeStepDictZeroes(stepDict);
        int surfaceCurveEdges = normalizeSurfaceCurves(stepDict);
        if (surfaceCurveEdges > 0)
            LOG.info("StepToRdfConverter: " + surfaceCurveEdges + " EDGE_CURVEs use the curve_3d of their SURFACE_CURVE/SEAM_CURVE; the pcurves are not emitted");
        LOG.info("StepToRdfConverter: preserving source records until shared RDF canonicalization...");
        Map<String, String> replacements = Collections.emptyMap(); // One shared normalized-RDF pass below.
        LOG.info("StepToRdfConverter: exact hierarchy deduplication runs on normalized ontology data");

        String version  = (graphNameOverride == null || graphNameOverride.isBlank())
                ? baseName(stepFile)
                : graphNameOverride;
        IRI    graphUri = modelGraph(version);

        // Per-model entity namespace: avoids URI collisions when multiple models
        // share the same STEP entity numbers (e.g. every SolidWorks export starts at #96).
        String encodedVersion = java.net.URLEncoder.encode(version, java.nio.charset.StandardCharsets.UTF_8)
                .replace("+", "%20");
        String entityNs = "http://www.example.org/ex/" + encodedVersion + "#";

        Map<String, String> rawEntities = extractRawEntities(content);
        LOG.info("StepToRdfConverter: building RDF model...");
        Model model = buildModel(stepDict, graphUri, units, rawEntities, apVersion, entityNs, replacements, false);
        LOG.info("StepToRdfConverter: model built (" + model.size() + " triples)");
        if (!units.unavailableUses().isEmpty()) {
            LOG.warning("StepToRdfConverter: " + units.unavailableUses().size()
                    + " length/angle values omitted because their unit is unresolved, e.g. "
                    + units.unavailableUses().get(0));
        }
        // Fail before reasoning or opening the output: a normal conversion may
        // not publish geometry with missing required normalized values. Internal
        // buildModel remains available for explicitly diagnostic partial inspection.
        units.requireCompleteNormalization();

        // Emit the AP version as a graph-level metadata triple
        triple(model, graphUri, graphUri, iri(NS_BREP + "stepApVersion"), lit(apVersion.label()));

        // Emit the raw STEP text as a graph-level literal so downstream loaders can
        // hand it to OpenCascade's STEPControl_Reader without needing the source
        // file on disk. Datatype xsd:string; embedded newlines are escaped by Rio.
        triple(model, graphUri, graphUri, iri(NS_BREP + "hasSourceStep"), lit(content));

        // OWL 2 EL inference via ELK — enriches the model with inferred types and property chains.
        BrepPMIOntReasoner.ReasoningResult owlResult = BrepPMIOntReasoner.infer(model);
        model.addAll(owlResult.inferredModel());
        LOG.info("StepToRdfConverter: OWL inference produced " + owlResult.inferredTotal()
                 + " triples (" + owlResult.inferredClassifications() + " classifications) in "
                 + owlResult.reasoningTimeMs() + "ms");

        Files.createDirectories(outputTrigFile.toPath().toAbsolutePath().getParent());
        if(toleranceContext!=null)ManufacturingContext.attach(model,graphUri,stepFile.toPath(),toleranceContext);
        com.example.occ.BrepLiteral.attach(model,graphUri);

        WriterConfig cfg = new WriterConfig();
        cfg.set(BasicWriterSettings.PRETTY_PRINT, true);
        cfg.set(BasicWriterSettings.BASE_DIRECTIVE, false);
        try (OutputStream out = Files.newOutputStream(outputTrigFile.toPath())) {
            org.eclipse.rdf4j.rio.RDFWriter writer = Rio.createWriter(RDFFormat.TRIG, out);
            writer.setWriterConfig(cfg);
            writer.startRDF();
            writer.handleNamespace("ex",    entityNs);
            writer.handleNamespace("brep", NS_BREP);
            writer.handleNamespace("pmi",  NS_PMI);
            writer.handleNamespace("part",  NS_GRAPH_BASE);
            writer.handleNamespace("xsd",  "http://www.w3.org/2001/XMLSchema#");
            writer.handleNamespace("rdf",  "http://www.w3.org/1999/02/22-rdf-syntax-ns#");
            for (org.eclipse.rdf4j.model.Statement st : model) {
                writer.handleStatement(st);
            }
            writer.endRDF();
        }

        LOG.info("StepToRdfConverter: wrote " + outputTrigFile.getAbsolutePath()
                 + " (" + model.size() + " triples)");
    }

    // -----------------------------------------------------------------------
    // Step 1: Read STEP file
    // -----------------------------------------------------------------------

    private static String readStepFile(File f) throws IOException {
        // STEP files are ASCII; replace unmappable chars to avoid parse errors
        byte[] bytes = Files.readAllBytes(f.toPath());
        return new String(bytes, StandardCharsets.US_ASCII);
    }

    // -----------------------------------------------------------------------
    // Step 2: Parse into entity dictionary
    // -----------------------------------------------------------------------

    /**
     * Mirrors Python {@code generate_step_dictionary}: join all lines, split on {@code ;},
     * then split each entity on {@code [(),=#]} to extract tokens.
     *
     * <p>Result: {@code { "1234" → ["CARTESIAN_POINT", "0.", "0.", "5."] }}
     */
    public static Map<String, List<String>> generateStepDictionary(String content) {
        Map<String, List<String>> dict = new LinkedHashMap<>();
        for (String entity : StepPart21.instances(content)) {
            entity = entity.trim();
            if (entity.isEmpty()) continue;

            // String-aware split on '(', ')', ',', '=', '#'
            List<String> cleaned = tokenizeEntity(entity);
            // cleaned[0] = entity ID (numeric), cleaned[1] = entity type, cleaned[2..] = fields
            if (cleaned.size() > 1) {
                List<String> fields = cleaned.subList(1, cleaned.size());
                if (MATERIAL_TYPES.contains(fields.get(0)) || (COMPLEX_INSTANCE.matcher(entity).find()
                        && fields.stream().anyMatch(MATERIAL_TYPES::contains))) {
                    fields = materialFields(entity, cleaned.get(0), fields);
                }
                if (dict.putIfAbsent(cleaned.get(0), fields) != null)
                    throw new IllegalArgumentException("Duplicate STEP instance #" + cleaned.get(0));
            }
        }
        return dict;
    }

    private static final Set<String> MATERIAL_TYPES = Set.of("MANIFOLD_SOLID_BREP", "FACETED_BREP",
            "BREP_WITH_VOIDS", "ORIENTED_CLOSED_SHELL");
    private static final Pattern COMPLEX_INSTANCE = Pattern.compile("^#\\d+\\s*=\\s*\\(");
    private static final Set<String> SOLID_TYPES = Set.of("MANIFOLD_SOLID_BREP", "FACETED_BREP",
            "BREP_WITH_VOIDS", "SOLID_WITH_UNCLASSIFIED_SHELLS");

    /** Preserve the difference between a reference, a number and an aggregate.
     * Complex STEP instances distribute inherited attributes across several components. */
    private static List<String> materialFields(String statement, String id, List<String> original) {
        var parts = StepUnitContext.Part21.parse(statement + ";").get(id);
        Map<String,List<StepUnitContext.Value>> args = new HashMap<>();
        for (var part : parts) args.put(part.name(), part.args());
        boolean simple = parts.size() == 1;
        String type = args.containsKey("BREP_WITH_VOIDS") ? "BREP_WITH_VOIDS"
                : args.containsKey("ORIENTED_CLOSED_SHELL") ? "ORIENTED_CLOSED_SHELL"
                : args.containsKey("FACETED_BREP") ? "FACETED_BREP" : "MANIFOLD_SOLID_BREP";
        if (!args.containsKey(type)) return original;
        var fields = new ArrayList<String>();
        fields.add(type);
        var own = args.get(type);
        var names = simple ? own : args.getOrDefault("REPRESENTATION_ITEM", List.of());
        fields.add(!names.isEmpty() && names.get(0) instanceof StepUnitContext.Str name
                ? "'" + name.text().replace("'", "''") + "'" : "''");
        if (type.equals("ORIENTED_CLOSED_SHELL")) {
            int index = simple ? 2 : 0;
            fields.add("*");
            fields.add(materialRef(own, index));
            fields.add(own.size() == index + 2 && own.get(index + 1) instanceof StepUnitContext.Enm e
                    ? "." + e.name() + "." : "$");
        } else {
            var outer = simple ? own : args.getOrDefault("MANIFOLD_SOLID_BREP", List.of());
            fields.add(materialRef(outer, simple ? 1 : 0));
            if (type.equals("BREP_WITH_VOIDS")) {
                int index = simple ? 2 : 0;
                if (own.size() == index + 1 && own.get(index) instanceof StepUnitContext.Lst list)
                    for (var value : list.items()) fields.add(value instanceof StepUnitContext.Ref r ? r.id() : "$");
            }
        }
        return fields;
    }

    private static String materialRef(List<StepUnitContext.Value> fields, int index) {
        return index < fields.size() && fields.get(index) instanceof StepUnitContext.Ref r ? r.id() : "$";
    }

    /**
     * Split {@code text} on {@code sep} only when the separator is outside a STEP
     * single-quoted string literal. STEP-style escaped apostrophes ({@code ''}) are
     * respected — a doubled quote inside a string represents a literal apostrophe
     * and does not close the literal.
     */
    private static List<String> splitOutsideStrings(String text, char sep) {
        List<String> out = new ArrayList<>();
        StringBuilder cur = new StringBuilder();
        boolean inStr = false;
        int n = text.length();
        for (int i = 0; i < n; i++) {
            char c = text.charAt(i);
            if (c == '\'') {
                if (inStr && i + 1 < n && text.charAt(i + 1) == '\'') {
                    cur.append('\'').append('\'');
                    i++;
                    continue;
                }
                inStr = !inStr;
                cur.append(c);
                continue;
            }
            if (!inStr && c == sep) {
                out.add(cur.toString());
                cur.setLength(0);
                continue;
            }
            cur.append(c);
        }
        if (cur.length() > 0) out.add(cur.toString());
        return out;
    }

    /**
     * Tokenize a single STEP entity string. Splits on the ISO 10303-21 grammar
     * separators {@code [(),=#]} only when outside a single-quoted string literal,
     * so names like {@code 'ABC(33)'} survive as one token instead of being
     * shattered into false entity references.
     */
    private static List<String> tokenizeEntity(String entity) {
        List<String> out = new ArrayList<>();
        StringBuilder cur = new StringBuilder();
        boolean inStr = false;
        int n = entity.length();
        for (int i = 0; i < n; i++) {
            char c = entity.charAt(i);
            if (c == '\'') {
                if (inStr && i + 1 < n && entity.charAt(i + 1) == '\'') {
                    cur.append('\'').append('\'');
                    i++;
                    continue;
                }
                inStr = !inStr;
                cur.append(c);
                continue;
            }
            if (!inStr && (c == '(' || c == ')' || c == ',' || c == '=' || c == '#')) {
                String t = cur.toString().trim();
                if (!t.isEmpty()) out.add(t);
                cur.setLength(0);
                continue;
            }
            cur.append(c);
        }
        String t = cur.toString().trim();
        if (!t.isEmpty()) out.add(t);
        return out;
    }

    // -----------------------------------------------------------------------
    // Step 3: Normalize negative-zero literals
    // -----------------------------------------------------------------------

    /**
     * Resolves a simple SURFACE_CURVE or SEAM_CURVE used by EDGE_CURVE to its referenced
     * 3D curve. The STEP adapter omits the associated parameter-space curves. Returns the
     * number of rewritten edges. Missing 3D references leave the edge record untouched.
     */
    public static int normalizeSurfaceCurves(Map<String, List<String>> dict) {
        int rewrittenEdges = 0;
        for (Map.Entry<String, List<String>> entry : dict.entrySet()) {
            List<String> edge = entry.getValue();
            if (edge.size() < 5 || !"EDGE_CURVE".equals(edge.get(0))) continue;
            List<String> curve = dict.get(edge.get(4));
            if (curve == null || curve.size() < 3 || !("SURFACE_CURVE".equals(curve.get(0)) || "SEAM_CURVE".equals(curve.get(0))))
                continue;
            String curve3d = curve.get(2);
            if (curve3d == null || "$".equals(curve3d) || !dict.containsKey(curve3d)) continue;
            List<String> rewritten = new ArrayList<>(edge);
            rewritten.set(4, curve3d);
            entry.setValue(rewritten);
            rewrittenEdges++;
        }
        return rewrittenEdges;
    }

    /** Normalizes signed zero in numeric values while preserving entity references. */
    public static void normalizeStepDictZeroes(Map<String, List<String>> dict) {
        Set<String> keys = new HashSet<>(dict.keySet());
        for (Map.Entry<String, List<String>> entry : dict.entrySet()) {
            List<String> data = entry.getValue();
            if (data.isEmpty()) continue;
            List<String> newData = new ArrayList<>(data.size());
            newData.add(data.get(0)); // entity type — never normalize
            for (int i = 1; i < data.size(); i++) {
                newData.add(normZero(data.get(i), keys));
            }
            entry.setValue(newData);
        }
    }

    private static String normZero(String tok, Set<String> keys) {
        if (tok == null) return tok;
        // Don't touch pure-digit tokens that are entity ID references
        if (isEntityRef(tok, keys)) return tok;
        if (tok.equals("-0."))              return "0.";
        if (tok.equals("-0") || tok.equals("-0.0")) return tok.replace("-0", "0");
        if (tok.startsWith("-")) {
            try {
                if (Double.parseDouble(tok) == 0.0) {
                    int dot = tok.indexOf('.');
                    return dot >= 0 ? "0" + tok.substring(dot) : "0";
                }
            } catch (NumberFormatException ignored) {}
        }
        return tok;
    }

    // -----------------------------------------------------------------------
    // Raw entity extraction for B-spline entities
    // -----------------------------------------------------------------------

    /**
     * For each B_SPLINE_CURVE_WITH_KNOTS and B_SPLINE_SURFACE_WITH_KNOTS entity,
     * extracts the raw argument string (content between outermost parentheses).
     * Also handles complex entities containing these types.
     */
    public static Map<String, String> extractRawEntities(String content) {
        Map<String, String> result = new LinkedHashMap<>();
        var simple = Pattern.compile("^#(\\d+)\\s*=\\s*(B_SPLINE_(?:CURVE|SURFACE)_WITH_KNOTS)\\s*\\(");
        var complex = Pattern.compile("^#(\\d+)\\s*=\\s*\\(");
        for (String statement : StepPart21.instances(content)) {
            var match = simple.matcher(statement);
            if (match.find()) {
                String raw = extractParenContent(statement, match.end() - 1);
                if (raw != null) result.put(match.group(1), match.group(2) + raw);
                continue;
            }
            match = complex.matcher(statement);
            if (!match.find()) continue;
            String raw = extractParenContent(statement, match.end() - 1);
            if (raw == null || !raw.contains("B_SPLINE_")) continue;
            // Component names, rather than free text inside a quoted label,
            // determine the inherited complex geometry type.
            var parts = StepUnitContext.Part21.parse(statement + ";").get(match.group(1));
            if (parts.stream().anyMatch(part -> part.name().equals("B_SPLINE_CURVE") || part.name().equals("B_SPLINE_CURVE_WITH_KNOTS")))
                result.put(match.group(1), "COMPLEX" + raw);
            else if (parts.stream().anyMatch(part -> part.name().equals("B_SPLINE_SURFACE") || part.name().equals("B_SPLINE_SURFACE_WITH_KNOTS")))
                result.put(match.group(1), "COMPLEX_SURFACE" + raw);
        }
        return result;
    }

    /** Extracts the content including outer parens starting at position start (which must be '('). */
    static String extractParenContent(String s, int start) {
        if (start >= s.length() || s.charAt(start) != '(') return null;
        int depth = 0;
        boolean quoted = false;
        StringBuilder sb = new StringBuilder();
        for (int i = start; i < s.length(); i++) {
            char c = s.charAt(i);
            sb.append(c);
            if (c == '\'') {
                if (quoted && i + 1 < s.length() && s.charAt(i+1) == '\'') {
                    sb.append(s.charAt(++i));
                } else quoted = !quoted;
                continue;
            }
            if (quoted) continue;
            if (c == '(') depth++;
            else if (c == ')') { depth--; if (depth == 0) return sb.toString(); }
            else if (c == ';' && depth == 0) break;
        }
        return null;
    }

    // -----------------------------------------------------------------------
    // Argument parsing helpers
    // -----------------------------------------------------------------------

    /**
     * Splits a string by commas at depth 0 (not inside parens).
     * Input: the content INSIDE the outermost parens, e.g. "'',3,(#1,#2),.F."
     */
    static List<String> extractTopLevelArgs(String content) {
        List<String> args = new ArrayList<>();
        int depth = 0;
        boolean quoted = false;
        StringBuilder cur = new StringBuilder();
        for (int i=0; i<content.length(); i++) {
            char c = content.charAt(i);
            if (c == '\'') {
                cur.append(c);
                if (quoted && i+1<content.length() && content.charAt(i+1)=='\'') cur.append(content.charAt(++i));
                else quoted = !quoted;
                continue;
            }
            if (quoted) { cur.append(c); continue; }
            if (c == ',' && depth == 0) {
                args.add(cur.toString().trim());
                cur = new StringBuilder();
            } else {
                if (c == '(') depth++;
                else if (c == ')') depth--;
                cur.append(c);
            }
        }
        if (cur.length() > 0) args.add(cur.toString().trim());
        return args;
    }

    // -----------------------------------------------------------------------
    // B-spline RDF builder helpers
    // -----------------------------------------------------------------------

    /** Parse "(#1234,#5678,...)" → ["1234","5678",...] */
    static List<String> parseRefList(String s) {
        List<String> refs = new ArrayList<>();
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("#([\\w]+)").matcher(s);
        while (m.find()) refs.add(m.group(1));
        return refs;
    }

    /** Parse "(4,1,1,4)" or "4,1,1,4" → [4,1,1,4] */
    static int[] parseIntArray(String s) {
        String clean = s.trim().replaceAll("^\\(|\\)$", "");
        String[] parts = clean.split(",");
        int[] result = new int[parts.length];
        for (int i = 0; i < parts.length; i++) result[i] = Integer.parseInt(parts[i].trim());
        return result;
    }

    /** Parse "(0.,0.5,1.)" or "0.,0.5,1." → [0.0,0.5,1.0] */
    static double[] parseDoubleArray(String s) {
        String clean = s.trim().replaceAll("^\\(|\\)$", "");
        String[] parts = clean.split(",");
        double[] result = new double[parts.length];
        for (int i = 0; i < parts.length; i++) {
            String t = parts[i].trim();
            if (t.endsWith(".")) t += "0";
            result[i] = Double.parseDouble(t);
        }
        return result;
    }

    /** Parse "((#1,#2),(#3,#4),...)" → flat ref list in row-major order, and also return row/col count */
    static List<String> parse2DRefList(String s, int[] outDims) {
        // outDims[0]=nRows, outDims[1]=nCols
        List<String> flat = new ArrayList<>();
        // Find top-level groups
        List<String> rows = extractTopLevelArgs(s.trim().replaceAll("^\\(|\\)$",""));
        outDims[0] = rows.size();
        outDims[1] = 0;
        for (String row : rows) {
            List<String> cols = parseRefList(row);
            if (cols.isEmpty()) throw new IllegalArgumentException("Empty surface control-point row");
            if (outDims[1] == 0) outDims[1] = cols.size();
            else if (cols.size() != outDims[1])
                throw new IllegalArgumentException("Surface control-point rows have different lengths");
            flat.addAll(cols);
        }
        return flat;
    }

    /** A rational surface has exactly one rectangular weight grid, in pole row-major order. */
    private static double[] parseSurfaceWeights(String grid, int nRows, int nCols) {
        String list = grid.trim();
        if (!list.startsWith("(") || !list.endsWith(")"))
            throw new IllegalArgumentException("Surface weights are not a two-dimensional list");
        List<String> rows = extractTopLevelArgs(list.substring(1, list.length() - 1));
        if (rows.size() != nRows)
            throw new IllegalArgumentException("Surface weight rows do not match control points");
        double[] weights = new double[Math.multiplyExact(nRows, nCols)];
        int index = 0;
        for (String row : rows) {
            double[] values = parseDoubleArray(row);
            if (values.length != nCols)
                throw new IllegalArgumentException("Surface weight columns do not match control points");
            for (double value : values) {
                if (!Double.isFinite(value) || value <= 0)
                    throw new IllegalArgumentException("Surface weights must be finite and positive");
                weights[index++] = value;
            }
        }
        return weights;
    }

    // -----------------------------------------------------------------------
    // B-spline RDF emitters
    // -----------------------------------------------------------------------

    /** Returns the RDF URI for a STEP entity ID, or {@code null} if the token
     *  is not a resolved reference (STEP null-token {@code $}, malformed value,
     *  or an entity ID that never appeared in the parsed dictionary). Callers
     *  that pass the result to {@link #triple} may leave the null check to that
     *  method, which drops triples with a null subject or object. */
    static IRI entityIri(String stepId, String entityNs, Map<String, String> stepIdToUuid) {
        return entityIri(stepId, entityNs, stepIdToUuid, null);
    }

    public static IRI entityIri(String stepId, String entityNs, Map<String, String> stepIdToUuid,
                          Map<String, String> replacements) {
        if (stepId == null || stepId.equals("$")) return null;
        // Follow deduplication chain: deduplicated entity → canonical entity
        String resolved = stepId;
        if (replacements != null) {
            for (int i = 0; i < 10 && replacements.containsKey(resolved); i++)
                resolved = replacements.get(resolved);
        }
        String local = stepIdToUuid.get(resolved);
        if (local == null) return null;
        return iri(entityNs + local);
    }

    private static int splineInteger(StepUnitContext.Value field) {
        double value = ((StepUnitContext.Num)field).value();
        if (!Double.isFinite(value) || value < 1 || value != (int)value)
            throw new IllegalArgumentException("Expected a positive integer in spline definition");
        return (int)value;
    }

    private static double[] splineNumbers(StepUnitContext.Value field) {
        var values = ((StepUnitContext.Lst)field).items();
        double[] result = new double[values.size()];
        for (int i = 0; i < result.length; i++) {
            result[i] = ((StepUnitContext.Num)values.get(i)).value();
            if (!Double.isFinite(result[i])) throw new IllegalArgumentException("Nonfinite spline value");
        }
        return result;
    }

    public static void emitBSplineCurve(Model model, IRI graphUri, IRI subject,
            String rawWithType, String entityNs, Map<String, String> replacements,
            Map<String, String> stepIdToUuid) {
        // rawWithType is like "B_SPLINE_CURVE_WITH_KNOTS('',3,(#...),flags,(mults),(knots),flag)"
        // or "COMPLEX(... B_SPLINE_CURVE(deg,(refs),...) B_SPLINE_CURVE_WITH_KNOTS((mults),(knots),...) RATIONAL_B_SPLINE_CURVE((weights)) ...)"
        try {
            boolean complex = rawWithType.startsWith("COMPLEX(");
            String instance = complex ? rawWithType.substring("COMPLEX".length()) : rawWithType;
            var components = StepUnitContext.Part21.parse("#1=" + instance + ";").get("1");
            Map<String,List<StepUnitContext.Value>> fields = new HashMap<>();
            for (var component : components)
                if (fields.putIfAbsent(component.name(), component.args()) != null)
                    throw new IllegalArgumentException("Duplicate curve component " + component.name());
            var knotFields = fields.get("B_SPLINE_CURVE_WITH_KNOTS");
            var basis = complex ? fields.get("B_SPLINE_CURVE") : knotFields;
            int degree = splineInteger(basis.get(complex ? 0 : 1));
            List<String> controlPoints = new ArrayList<>();
            for (var value : ((StepUnitContext.Lst)basis.get(complex ? 1 : 2)).items()) {
                if (!(value instanceof StepUnitContext.Ref point))
                    throw new IllegalArgumentException("Expected a spline pole reference");
                controlPoints.add(point.id());
            }
            int index = complex ? 0 : 6;
            int[] mults = ((StepUnitContext.Lst)knotFields.get(index)).items().stream()
                    .mapToInt(StepToRdfConverter::splineInteger).toArray();
            double[] knots = splineNumbers(knotFields.get(index + 1));
            double[] weights = null;
            if (fields.containsKey("RATIONAL_B_SPLINE_CURVE")) {
                var rational = fields.get("RATIONAL_B_SPLINE_CURVE");
                if (rational.size() != 1) throw new IllegalArgumentException("Malformed rational curve component");
                weights = splineNumbers(rational.get(0));
                if (weights.length != controlPoints.size() || Arrays.stream(weights).anyMatch(w -> w <= 0))
                    throw new IllegalArgumentException("Invalid rational curve weights");
            }

            List<String> canonicalPoles = new ArrayList<>(controlPoints.size());
            for (String ref : controlPoints)
                canonicalPoles.add(replacements.getOrDefault(ref, ref));

            // Convert canonical STEP IDs to UUID local names
            List<String> canonicalUuids = new ArrayList<>(canonicalPoles.size());
            for (String stepId : canonicalPoles) {
                String local = stepIdToUuid.get(stepId);
                if (local == null) throw new IllegalArgumentException("Unresolved spline pole #" + stepId);
                canonicalUuids.add(local);
            }

            triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "BSplineCurve"));
            triple(model, graphUri, subject, iri(NS_BREP + "degree"),
                   VF.createLiteral(degree));
            triple(model, graphUri, subject, iri(NS_BREP + "controlPoints"),
                   lit(canonicalUuids.toString()));
            triple(model, graphUri, subject, iri(NS_BREP + "knotMultiplicities"),
                   lit(java.util.Arrays.toString(mults)));
            triple(model, graphUri, subject, iri(NS_BREP + "knotValues"),
                   lit(java.util.Arrays.toString(knots)));
            triple(model, graphUri, subject, iri(NS_BREP + "isRational"),
                   VF.createLiteral(weights != null));
            if (weights != null)
                triple(model, graphUri, subject, iri(NS_BREP + "weights"),
                       lit(java.util.Arrays.toString(weights)));
            for (String ref : canonicalUuids)
                triple(model, graphUri, subject, iri(NS_BREP + "hasPole"), iri(entityNs + ref));
        } catch (Exception e) {
            LOG.warning("emitBSplineCurve failed: " + e.getMessage());
        }
    }

    public static void emitBSplineSurface(Model model, IRI graphUri, IRI subject,
            String rawWithType, String entityNs, Map<String, String> replacements,
            Map<String, String> stepIdToUuid) {
        // rawWithType is either:
        //   "B_SPLINE_SURFACE_WITH_KNOTS('',uDeg,vDeg,((refs)),flags,(uMults),(vMults),(uKnots),(vKnots),flag)"
        // or a complex entity:
        //   "COMPLEX_SURFACE(BOUNDED_SURFACE()B_SPLINE_SURFACE(uDeg,vDeg,((refs)),...)
        //    B_SPLINE_SURFACE_WITH_KNOTS((uMults),(vMults),(uKnots),(vKnots),...)
        //    RATIONAL_B_SPLINE_SURFACE(((weights...)))...)"
        try {
            int uDegree, vDegree, nRows, nCols;
            List<String> flatRefs;
            int[] uMults, vMults;
            double[] uKnots, vKnots;
            double[] weights = null;

            if (rawWithType.startsWith("COMPLEX_SURFACE")) {
                // inner = "(BOUNDED_SURFACE()B_SPLINE_SURFACE(...)...)"
                String inner = rawWithType.substring("COMPLEX_SURFACE".length());

                // Extract degrees + control points from B_SPLINE_SURFACE(uDeg,vDeg,((refs)),...)
                java.util.regex.Matcher ms = java.util.regex.Pattern.compile(
                    "B_SPLINE_SURFACE(?!_WITH_KNOTS)\\(").matcher(inner);
                if (!ms.find()) return;
                String bsRaw = extractParenContent(inner, ms.end() - 1);
                if (bsRaw == null) return;
                List<String> bsArgs = extractTopLevelArgs(bsRaw.substring(1, bsRaw.length() - 1));
                uDegree = Integer.parseInt(bsArgs.get(0).trim());
                vDegree = Integer.parseInt(bsArgs.get(1).trim());
                int[] dims = new int[2];
                flatRefs = parse2DRefList(bsArgs.get(2), dims);
                nRows = dims[0]; nCols = dims[1];

                // Extract knots from B_SPLINE_SURFACE_WITH_KNOTS((uMults),(vMults),(uKnots),(vKnots),...)
                java.util.regex.Matcher mk = java.util.regex.Pattern.compile(
                    "B_SPLINE_SURFACE_WITH_KNOTS\\(").matcher(inner);
                if (!mk.find()) return;
                String kwRaw = extractParenContent(inner, mk.end() - 1);
                if (kwRaw == null) return;
                List<String> knotArgs = extractTopLevelArgs(kwRaw.substring(1, kwRaw.length() - 1));
                // Attribute positions carry the types. Integer/exponent spellings are valid real knots.
                uMults = parseIntArray(knotArgs.get(0)); vMults = parseIntArray(knotArgs.get(1));
                uKnots = parseDoubleArray(knotArgs.get(2)); vKnots = parseDoubleArray(knotArgs.get(3));

                // Extract rational weights from RATIONAL_B_SPLINE_SURFACE(((rows...)))
                java.util.regex.Matcher mw = java.util.regex.Pattern.compile(
                    "RATIONAL_B_SPLINE_SURFACE\\(").matcher(inner);
                if (mw.find()) {
                    String wOuter = extractParenContent(inner, mw.end() - 1);
                    if (wOuter == null) throw new IllegalArgumentException("Unclosed surface weights");
                    List<String> weightArgs = extractTopLevelArgs(wOuter.substring(1, wOuter.length() - 1));
                    if (weightArgs.size() != 1)
                        throw new IllegalArgumentException("Rational surface requires one weight-grid argument");
                    weights = parseSurfaceWeights(weightArgs.get(0), nRows, nCols);
                }
            } else {
                // Simple entity: B_SPLINE_SURFACE_WITH_KNOTS('',uDeg,vDeg,((pts)),flags,(uM),(vM),(uK),(vK),flag)
                String inner = rawWithType.substring(rawWithType.indexOf('(') + 1, rawWithType.lastIndexOf(')'));
                List<String> args = extractTopLevelArgs(inner);
                uDegree = Integer.parseInt(args.get(1).trim());
                vDegree = Integer.parseInt(args.get(2).trim());
                int[] dims = new int[2];
                flatRefs = parse2DRefList(args.get(3), dims);
                nRows = dims[0]; nCols = dims[1];
                uMults = parseIntArray(args.get(8)); vMults = parseIntArray(args.get(9));
                uKnots = parseDoubleArray(args.get(10)); vKnots = parseDoubleArray(args.get(11));
            }

            if (nRows <= 0 || nCols <= 0 || flatRefs.size() != (long)nRows * nCols)
                throw new IllegalArgumentException("Surface control-point grid is incomplete");
            if (uMults.length != uKnots.length || vMults.length != vKnots.length)
                throw new IllegalArgumentException("Surface knot values and multiplicities have different lengths");

            List<String> canonicalPoles = new ArrayList<>(flatRefs.size());
            for (String ref : flatRefs)
                canonicalPoles.add(replacements.getOrDefault(ref, ref));

            // Convert canonical STEP IDs to UUID local names
            List<String> canonicalUuids = new ArrayList<>(canonicalPoles.size());
            for (String stepId : canonicalPoles)
                canonicalUuids.add(stepIdToUuid.getOrDefault(stepId, stepId));

            triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "BSplineSurface"));
            triple(model, graphUri, subject, iri(NS_BREP + "uDegree"), VF.createLiteral(uDegree));
            triple(model, graphUri, subject, iri(NS_BREP + "vDegree"), VF.createLiteral(vDegree));
            triple(model, graphUri, subject, iri(NS_BREP + "nRows"), VF.createLiteral(nRows));
            triple(model, graphUri, subject, iri(NS_BREP + "nCols"), VF.createLiteral(nCols));
            triple(model, graphUri, subject, iri(NS_BREP + "controlPoints"), lit(canonicalUuids.toString()));
            triple(model, graphUri, subject, iri(NS_BREP + "uKnotMultiplicities"), lit(java.util.Arrays.toString(uMults)));
            triple(model, graphUri, subject, iri(NS_BREP + "vKnotMultiplicities"), lit(java.util.Arrays.toString(vMults)));
            triple(model, graphUri, subject, iri(NS_BREP + "uKnotValues"), lit(java.util.Arrays.toString(uKnots)));
            triple(model, graphUri, subject, iri(NS_BREP + "vKnotValues"), lit(java.util.Arrays.toString(vKnots)));
            triple(model, graphUri, subject, iri(NS_BREP + "isRational"), VF.createLiteral(weights != null));
            if (weights != null)
                triple(model, graphUri, subject, iri(NS_BREP + "weights"), lit(java.util.Arrays.toString(weights)));
            for (String ref : canonicalUuids)
                triple(model, graphUri, subject, iri(NS_BREP + "hasPole"), iri(entityNs + ref));
        } catch (Exception e) {
            LOG.warning("emitBSplineSurface failed for " + subject + ": " + e.getMessage());
        }
    }

    // -----------------------------------------------------------------------
    // Step 5: Build RDF Model
    // -----------------------------------------------------------------------

    /**
     * Builds the model with one caller-supplied factor pair for every instance.
     * Only for sources without STEP representation contexts (JT JSON) whose
     * unit meaning is fixed by the adapter.
     */
    static Model buildModel(Map<String, List<String>> stepDict, IRI graphUri,
            boolean angleInDegrees, Map<String, String> rawEntities, StepApVersion apVersion,
            String entityNs, Map<String, String> replacements, double lengthFactorMm) {
        StepUnitContext units = StepUnitContext.uniform(lengthFactorMm,
                angleInDegrees ? Math.PI / 180.0 : 1.0, "caller-supplied uniform factors");
        return buildModel(stepDict, graphUri, units, rawEntities, apVersion, entityNs, replacements);
    }

    /**
     * Builds the model; every length is emitted in mm and every plane angle in
     * radians using the unit context of the instance that carries the value.
     * Values whose unit cannot be resolved are omitted and recorded in
     * {@link StepUnitContext#unavailableUses()}, never emitted unconverted.
     */
    static Model buildModel(Map<String, List<String>> stepDict, IRI graphUri,
            StepUnitContext units, Map<String, String> rawEntities, StepApVersion apVersion,
            String entityNs, Map<String, String> replacements) {
        return buildModel(stepDict,graphUri,units,rawEntities,apVersion,entityNs,replacements,true);
    }

    /** Production defers literal materialization until graph metadata and inference are final. */
    static Model buildModel(Map<String, List<String>> stepDict, IRI graphUri,
            StepUnitContext units, Map<String, String> rawEntities, StepApVersion apVersion,
            String entityNs, Map<String, String> replacements, boolean materializeLiteral) {
        Model model = new LinkedHashModel();

        // Geometry attributes (hasGeometry literal) for each CLOSED_SHELL
        // Geometry literals are emitted once from normalized ontology data below.

        // Build STEP ID → UUID map for all surviving entities
        Map<String, String> stepIdToUuid = new HashMap<>();
        for (String stepId : stepDict.keySet()) {
            stepIdToUuid.put(stepId, java.util.UUID.randomUUID().toString().replace("-", ""));
        }

        int parameterSpaceItems = 0;
        for (Map.Entry<String, List<String>> entry : stepDict.entrySet()) {
            String       key     = entry.getKey();
            List<String> feature = entry.getValue(); // [type, field1, field2, ...]
            if (feature.size() < 1) continue;
            // 2D parameter-space items (e.g. PCURVE geometry) are not ontology geometry: not emitted, counted
            // (StepUnitContext.parameterSpaceOnly). Files without such contexts are unchanged.
            if (units.parameterSpaceOnly(key)) { parameterSpaceItems++; continue; }

            IRI    subject = entityIri(key, entityNs, stepIdToUuid, replacements);
            String type    = feature.get(0);

            // Every STEP entity gets its original numeric ID as a serialization reference
            triple(model, graphUri, subject, iri(NS_BREP + "serializationID"),
                   VF.createLiteral(key, org.eclipse.rdf4j.model.vocabulary.XSD.INTEGER));

            // Handle complex entities that were stored as BOUNDED_CURVE but contain B-spline data
            if (type.equals("BOUNDED_CURVE") && rawEntities.containsKey(key)) {
                String raw = rawEntities.get(key);
                if (raw.startsWith("COMPLEX(")) {
                    emitBSplineCurve(model, graphUri, subject, raw, entityNs, replacements, stepIdToUuid);
                    continue;
                }
            }

            // Handle complex entities that were stored as BOUNDED_SURFACE (rational B-spline surfaces)
            if (type.equals("BOUNDED_SURFACE") && rawEntities.containsKey(key)) {
                String raw = rawEntities.get(key);
                if (raw.startsWith("COMPLEX_SURFACE")) {
                    emitBSplineSurface(model, graphUri, subject, raw, entityNs, replacements, stepIdToUuid);
                    continue;
                }
            }

            switch (type) {

                case "NEXT_ASSEMBLY_USAGE_OCCURRENCE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "NextAssemblyUsageOccurrence"));
                    triple(model, graphUri, subject, iri(NS_BREP + "name"), lit(safeGet(feature, 1)));
                }

                case "PRODUCT_DEFINITION_SHAPE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "ProductDefinitionShape"));
                    triple(model, graphUri, subject, iri(NS_BREP + "name"), lit(stripQuotes(safeGet(feature, 1))));
                }

                case "GEOMETRIC_CURVE_SET" -> {
                    // Cosmetic curve bundle (e.g. thread graphics). Not a
                    // topology carrier, but the BFS lands here via
                    // pmi:refersTo, so it must have a type.
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "GeometricCurveSet"));
                    triple(model, graphUri, subject, iri(NS_BREP + "name"), lit(stripQuotes(safeGet(feature, 1))));
                }

                case "DATUM_TARGET",
                     "PLACED_DATUM_TARGET_FEATURE" -> {
                    // PMI datum target: point / line / area / rectangular / circular
                    // placed patch on a feature that stands in for the ideal datum.
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DatumTarget"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "name"), lit(stripQuotes(safeGet(feature, 2))));
                }

                case "DATUM_REFERENCE_ELEMENT" -> {
                    // Element inside a datum reference compartment (with
                    // material-boundary modifier). Points to a shape aspect
                    // via feature.get(4) in ISO 10303-47 mapping.
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DatumReferenceElement"));
                    for (int i = 4; i < feature.size(); i++) {
                        String tok = feature.get(i);
                        if (isEntityRefByValue(tok, stepDict)) {
                            triple(model, graphUri, subject, iri(NS_PMI + "referencesDatum"),
                                   entityIri(tok, entityNs, stepIdToUuid, replacements));
                            break;
                        }
                    }
                }

                case "LENGTH_MEASURE_WITH_UNIT",
                     "PLANE_ANGLE_MEASURE_WITH_UNIT",
                     "SOLID_ANGLE_MEASURE_WITH_UNIT" -> {
                    // Simple (non-complex) measure entity: e.g.
                    //   LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0), #unit).
                    // The value carrier is targeted by pmi:hasTarget /
                    // pmi:hasDatumReference on outer dimension/tolerance
                    // entities, so it must land in the sample subgraph
                    // with an rdf:type and its numeric value.
                    String measureClass = switch (type) {
                        case "LENGTH_MEASURE_WITH_UNIT"      -> "LengthMeasureWithUnit";
                        case "PLANE_ANGLE_MEASURE_WITH_UNIT" -> "PlaneAngleMeasureWithUnit";
                        case "SOLID_ANGLE_MEASURE_WITH_UNIT" -> "SolidAngleMeasureWithUnit";
                        default -> "MeasureWithUnit";
                    };
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + measureClass));
                    double v = lookupMeasureValue(key, stepDict);
                    if (!Double.isNaN(v)) {
                        triple(model, graphUri, subject, iri(NS_BREP + "value"),
                               VF.createLiteral(v));
                    }
                }

                case "ADVANCED_BREP_SHAPE_REPRESENTATION" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "SolidRepresentation"));
                    triple(model, graphUri, subject, iri(NS_BREP + "name"), lit(safeGet(feature, 1)));
                    for (int i = 2; i < feature.size() - 1; i++) {
                        var item = stepDict.get(feature.get(i));
                        if (item != null && !item.isEmpty() && SOLID_TYPES.contains(item.get(0)))
                            triple(model, graphUri, subject, iri(NS_BREP + "hasSolid"), entityIri(feature.get(i), entityNs, stepIdToUuid, replacements));
                    }
                }

                case "MANIFOLD_SOLID_BREP", "FACETED_BREP", "BREP_WITH_VOIDS", "SOLID_WITH_UNCLASSIFIED_SHELLS" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Solid"));
                    triple(model, graphUri, subject, iri(NS_BREP + "type"), lit(safeGet(feature, 1)));
                    boolean rolesKnown = !type.equals("SOLID_WITH_UNCLASSIFIED_SHELLS");
                    boolean complete = rolesKnown && feature.size() >= (type.equals("BREP_WITH_VOIDS") ? 4 : 3);
                    Set<String> members = new HashSet<>();
                    for (int i = 2; i < feature.size(); i++) {
                        String ref = feature.get(i);
                        var target = stepDict.getOrDefault(ref, List.of());
                        boolean cavity = rolesKnown && i > 2;
                        if (cavity) {
                            if (!"ORIENTED_CLOSED_SHELL".equals(safeGet(target, 0))) { complete = false; continue; }
                            triple(model, graphUri, subject, iri(NS_BREP + "hasVoidShellOccurrence"), entityIri(ref, entityNs, stepIdToUuid, replacements));
                            // The voids attribute declares the role. Preserve either supplied sense.
                            // Material assembly independently checks closedness, separation and containment.
                            complete &= Set.of(".F.", ".T.").contains(safeGet(target, 4));
                            ref = safeGet(target, 3);
                            target = stepDict.getOrDefault(ref, List.of());
                        }
                        if (!Set.of("CLOSED_SHELL", "OPEN_SHELL").contains(safeGet(target, 0))) { complete = false; continue; }
                        complete &= members.add(ref) && "CLOSED_SHELL".equals(target.get(0))
                                && target.size() > 2 && target.subList(2, target.size()).stream().allMatch(stepDict::containsKey);
                        IRI shell = entityIri(ref, entityNs, stepIdToUuid, replacements);
                        triple(model, graphUri, subject, iri(NS_BREP + "hasShell"), shell);
                        triple(model, graphUri, shell, iri(NS_BREP + "inSolid"), subject);
                        if (rolesKnown && !cavity && "CLOSED_SHELL".equals(target.get(0)))
                            triple(model, graphUri, subject, iri(NS_BREP + "hasOuterShell"), shell);
                    }
                    if (!complete) triple(model, graphUri, subject, iri(NS_BREP + "materialDefinitionComplete"), VF.createLiteral(false));
                }

                case "ORIENTED_CLOSED_SHELL" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "ShellOccurrence"));
                    String ref = safeGet(feature, 3);
                    if ("CLOSED_SHELL".equals(safeGet(stepDict.getOrDefault(ref, List.of()), 0)))
                        triple(model, graphUri, subject, iri(NS_BREP + "shellElement"), entityIri(ref, entityNs, stepIdToUuid, replacements));
                    String sense = safeGet(feature, 4);
                    if (sense.equals(".T.") || sense.equals(".F."))
                        triple(model, graphUri, subject, iri(NS_BREP + "orientation"), VF.createLiteral(sense.equals(".T.")));
                }

                case "CLOSED_SHELL" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "ClosedShell"));
                    for (int i = 2; i < feature.size(); i++) {
                        String faceRef = feature.get(i);
                        if (faceRef == null || faceRef.isEmpty() || faceRef.equals("$")) continue;
                        triple(model, graphUri, subject, iri(NS_BREP + "hasFace"), entityIri(faceRef, entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, entityIri(faceRef, entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inShell"), subject);
                    }
                    IRI serIri = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_ser");
                    triple(model, graphUri, subject, iri(NS_BREP + "hasSerialization"), serIri);
                    triple(model, graphUri, serIri, RDF.TYPE, iri(NS_BREP + "Serialization"));
                }

                case "OPEN_SHELL" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "OpenShell"));
                    for (int i = 2; i < feature.size(); i++) {
                        String faceRef = feature.get(i);
                        if (faceRef == null || faceRef.isEmpty() || faceRef.equals("$")) continue;
                        triple(model, graphUri, subject, iri(NS_BREP + "hasFace"), entityIri(faceRef, entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, entityIri(faceRef, entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inShell"), subject);
                    }
                    IRI serIri = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_ser");
                    triple(model, graphUri, subject, iri(NS_BREP + "hasSerialization"), serIri);
                    triple(model, graphUri, serIri, RDF.TYPE, iri(NS_BREP + "Serialization"));
                }

                case "SHELL_BASED_SURFACE_MODEL" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "SurfaceModel"));
                    triple(model, graphUri, subject, iri(NS_BREP + "name"), lit(safeGet(feature, 1)));
                    for (int i = 2; i < feature.size(); i++) {
                        String tok = feature.get(i);
                        if (!tok.startsWith("'") && !tok.equals("$"))
                            triple(model, graphUri, subject, iri(NS_BREP + "hasShell"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                    }
                }

                case "MANIFOLD_SURFACE_SHAPE_REPRESENTATION" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "SurfaceRepresentation"));
                    triple(model, graphUri, subject, iri(NS_BREP + "name"), lit(safeGet(feature, 1)));
                    // item refs at [2..n-2]; last element is context/placement ref (skipped)
                    for (int i = 2; i < feature.size() - 1; i++) {
                        String tok = feature.get(i);
                        if (!tok.startsWith("'") && !tok.equals("$"))
                            triple(model, graphUri, subject, iri(NS_BREP + "hasSurfaceModel"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                    }
                }

                case "COMPOSITE_CURVE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "CompositeCurve"));
                    // segment refs at [2..n-2]; last element is self_intersect flag
                    for (int i = 2; i < feature.size() - 1; i++) {
                        String tok = feature.get(i);
                        if (!tok.startsWith("'") && !tok.equals("$") && !tok.startsWith("."))
                            triple(model, graphUri, subject, iri(NS_BREP + "hasSegment"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                    }
                }

                case "COMPOSITE_CURVE_SEGMENT" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "CompositeCurveSegment"));
                    // [1]=transition_code, [2]=same_sense, [3]=curve_ref
                    String curveRef = safeGet(feature, 3);
                    if (curveRef != null && !curveRef.isEmpty() && !curveRef.equals("$"))
                        triple(model, graphUri, subject, iri(NS_BREP + "segmentCurve"), entityIri(curveRef, entityNs, stepIdToUuid, replacements));
                }

                case "ADVANCED_FACE", "FACE_SURFACE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Face"));
                    if (feature.size() >= 4) units.lengthUncertaintyMm(feature.get(feature.size()-2)).ifPresent(mm ->
                        triple(model, graphUri, subject, iri(NS_BREP + "supportLengthUncertaintyMm"),
                               VF.createLiteral(java.math.BigDecimal.valueOf(mm))));
                    if ("FACE_SURFACE".equals(type))
                        triple(model, graphUri, subject, iri(NS_BREP + "sourceType"), lit(type));
                    // 0=type, 1=name, 2..(n-3)=face bound IDs (any order), n-2=surface, n-1=orient
                    //
                    // An explicit FACE_OUTER_BOUND identifies the outer loop. Some
                    // exports, including NX AP242, supply only FACE_BOUND entries.
                    // Their first loop is a positional fallback and need not trace
                    // the larger circle on a planar annulus.
                    List<String> boundIds = new ArrayList<>();
                    for (int i = 2; i < feature.size() - 2; i++) boundIds.add(feature.get(i));

                    String outerBoundId = null;
                    for (String bid : boundIds) {
                        List<String> be = stepDict.get(bid);
                        if (be != null && !be.isEmpty() && "FACE_OUTER_BOUND".equals(be.get(0))) {
                            outerBoundId = bid;
                            break;
                        }
                    }

                    // Fallback: if no FACE_OUTER_BOUND entity exists, treat the first bound as outer.
                    // This handles exporters (including SolidWorks AP242) that use only FACE_BOUND.
                    if (outerBoundId == null && !boundIds.isEmpty()) {
                        outerBoundId = boundIds.get(0);
                    }

                    for (String bid : boundIds) {
                        if (bid.equals(outerBoundId)) {
                            triple(model, graphUri, subject, iri(NS_BREP + "hasOuterBound"),
                                   entityIri(bid, entityNs, stepIdToUuid, replacements));
                        } else {
                            triple(model, graphUri, subject, iri(NS_BREP + "hasBound"),
                                   entityIri(bid, entityNs, stepIdToUuid, replacements));
                        }
                        triple(model, graphUri, entityIri(bid, entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inFace"), subject);
                    }
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasSurface"),
                               entityIri(feature.get(feature.size() - 2), entityNs, stepIdToUuid, replacements));
                    triple(model, graphUri, subject, iri(NS_BREP + "orientation"),
                           lit(orientBool(feature.get(feature.size() - 1))));
                }

                case "SURFACE_OF_LINEAR_EXTRUSION", "SURFACE_OF_REVOLUTION" -> {
                    boolean revolves = type.equals("SURFACE_OF_REVOLUTION");
                    triple(model, graphUri, subject, RDF.TYPE,
                           iri(NS_BREP + (revolves ? "SurfaceOfRevolution" : "SurfaceOfLinearExtrusion")));
                    if (feature.size() == 4) {
                        if (stepIdToUuid.containsKey(feature.get(2)))
                            triple(model, graphUri, subject, iri(NS_BREP + "sweptCurve"),
                                   entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                        if (stepIdToUuid.containsKey(feature.get(3)))
                            triple(model, graphUri, subject, iri(NS_BREP + (revolves ? "revolutionAxis" : "extrusionVector")),
                                   entityIri(feature.get(3), entityNs, stepIdToUuid, replacements));
                    }
                }

                case "OFFSET_SURFACE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "OffsetSurface"));
                    if (feature.size() == 5) {
                        if (stepIdToUuid.containsKey(feature.get(2)))
                            triple(model, graphUri, subject, iri(NS_BREP + "basisSurface"),
                                   entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, subject, iri(NS_BREP + "offsetDistance"),
                               doubleLiteral(scaledLength(units, key, feature.get(3))));
                        String logical = switch(feature.get(4).toUpperCase(java.util.Locale.ROOT)) {
                            case ".T." -> "true";
                            case ".F." -> "false";
                            case ".U." -> "unknown";
                            default -> "invalid";
                        };
                        triple(model, graphUri, subject, iri(NS_BREP + "selfIntersect"), lit(logical));
                    }
                }

                case "PLANE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Plane"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasPlacement"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                }

                case "CYLINDRICAL_SURFACE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "CylindricalSurface"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasPlacement"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3) {
                        IRI rv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_r");
                        triple(model, graphUri, rv, RDF.TYPE, iri(NS_BREP + "RadiusValue"));
                        triple(model, graphUri, rv, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(3))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasRadius"), rv);
                    }
                }

                case "CONICAL_SURFACE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "ConicalSurface"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasPlacement"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3) {
                        IRI rv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_r");
                        triple(model, graphUri, rv, RDF.TYPE, iri(NS_BREP + "RadiusValue"));
                        triple(model, graphUri, rv, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(3))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasRadius"), rv);
                    }
                    if (feature.size() > 4) {
                        IRI sv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_sa");
                        triple(model, graphUri, sv, RDF.TYPE, iri(NS_BREP + "AngleValue"));
                        triple(model, graphUri, sv, iri(NS_BREP + "value"),
                               doubleLiteral(scaledAngle(units, key, feature.get(4))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasSemiAngle"), sv);
                    }
                }

                case "SPHERICAL_SURFACE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "SphericalSurface"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasPlacement"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3) {
                        IRI rv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_r");
                        triple(model, graphUri, rv, RDF.TYPE, iri(NS_BREP + "RadiusValue"));
                        triple(model, graphUri, rv, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(3))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasRadius"), rv);
                    }
                }

                case "TOROIDAL_SURFACE", "DEGENERATE_TOROIDAL_SURFACE" -> {
                    if (type.equals("DEGENERATE_TOROIDAL_SURFACE")) {
                        validateDegenerateToroidalSurface(key, feature, stepDict);
                        triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "DegenerateToroidalSurface"));
                        triple(model, graphUri, subject, iri(NS_BREP + "selectOuter"),
                               VF.createLiteral(feature.get(5).equals(".T.")));
                    }
                    // Explicit base type is required when OWL inference is unavailable.
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "ToroidalSurface"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasPlacement"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3) {
                        IRI rv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_mr");
                        triple(model, graphUri, rv, RDF.TYPE, iri(NS_BREP + "RadiusValue"));
                        triple(model, graphUri, rv, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(3))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasMajorRadius"), rv);
                    }
                    if (feature.size() > 4) {
                        IRI rv2 = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_mr2");
                        triple(model, graphUri, rv2, RDF.TYPE, iri(NS_BREP + "RadiusValue"));
                        triple(model, graphUri, rv2, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(4))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasMinorRadius"), rv2);
                    }
                }

                case "FACE_OUTER_BOUND", "FACE_BOUND" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "FaceBound"));
                    if (feature.size() > 2) {
                        triple(model, graphUri, subject, iri(NS_BREP + "hasLoop"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, entityIri(feature.get(2), entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inBound"), subject);
                    }
                    triple(model, graphUri, subject, iri(NS_BREP + "orientation"),
                           lit(orientBool(feature.get(feature.size() - 1))));
                }

                case "EDGE_LOOP" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "EdgeLoop"));
                    List<String> orderIds = new ArrayList<>();
                    for (int i = 2; i < feature.size(); i++) {
                        triple(model, graphUri, subject, iri(NS_BREP + "hasOrientedEdge"), entityIri(feature.get(i), entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, entityIri(feature.get(i), entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inLoop"), subject);
                        orderIds.add(stepIdToUuid.getOrDefault(feature.get(i), feature.get(i)));
                    }
                    triple(model, graphUri, subject, iri(NS_BREP + "edgeOrder"), lit(orderIds.toString()));
                }

                case "ORIENTED_EDGE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "OrientedEdge"));
                    // 0=type, 1=name, 2=*, 3=*, 4=edgeCurve, 5=orient
                    if (feature.size() > 4) {
                        triple(model, graphUri, subject, iri(NS_BREP + "refersToEdge"), entityIri(feature.get(4), entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, entityIri(feature.get(4), entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inOrientedEdge"), subject);
                    }
                    triple(model, graphUri, subject, iri(NS_BREP + "orientation"),
                           lit(orientBool(feature.get(feature.size() - 1))));
                }

                case "EDGE_CURVE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Edge"));
                    // 0=type, 1=name, 2=startVertex, 3=endVertex, 4=curve, 5=orient
                    String sv = feature.size() > 2 ? feature.get(2) : null;
                    String ev = feature.size() > 3 ? feature.get(3) : null;
                    if (sv != null) {
                        triple(model, graphUri, subject, iri(NS_BREP + "startVertex"), entityIri(sv, entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, entityIri(sv, entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inEdge"), subject);
                    }
                    if (ev != null) {
                        triple(model, graphUri, subject, iri(NS_BREP + "endVertex"), entityIri(ev, entityNs, stepIdToUuid, replacements));
                        if (!ev.equals(sv))
                            triple(model, graphUri, entityIri(ev, entityNs, stepIdToUuid, replacements), iri(NS_BREP + "inEdge"), subject);
                    }
                    if (feature.size() > 4)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasEdgeCurve"), entityIri(feature.get(4), entityNs, stepIdToUuid, replacements));
                    triple(model, graphUri, subject, iri(NS_BREP + "orientation"),
                           lit(orientBool(feature.get(feature.size() - 1))));
                    if (sv != null && sv.equals(ev) && feature.size() > 4) {
                        List<String> curveFeature = stepDict.get(feature.get(4));
                        if (curveFeature != null && !curveFeature.isEmpty() && "CIRCLE".equals(curveFeature.get(0)))
                            triple(model, graphUri, subject, iri(NS_BREP + "vertexClosure"), iri(NS_BREP + "ClosedVertex"));
                    }
                }

                case "CIRCLE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Circle"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasPlacement"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3) {
                        IRI rv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_r");
                        triple(model, graphUri, rv, RDF.TYPE, iri(NS_BREP + "RadiusValue"));
                        triple(model, graphUri, rv, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(3))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasRadius"), rv);
                    }
                }

                case "ELLIPSE" -> {
                    // ELLIPSE('name', axis2placement, semi_axis_1, semi_axis_2)
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Ellipse"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasPlacement"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3) {
                        IRI rv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_sa1");
                        triple(model, graphUri, rv, RDF.TYPE, iri(NS_BREP + "SemiAxisValue"));
                        triple(model, graphUri, rv, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(3))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasSemiAxis1"), rv);
                    }
                    if (feature.size() > 4) {
                        IRI rv2 = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_sa2");
                        triple(model, graphUri, rv2, RDF.TYPE, iri(NS_BREP + "SemiAxisValue"));
                        triple(model, graphUri, rv2, iri(NS_BREP + "value"),
                               doubleLiteral(scaledLength(units, key, feature.get(4))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasSemiAxis2"), rv2);
                    }
                }

                case "TRIMMED_CURVE" -> {
                    // TRIMMED_CURVE('name', basisCurveRef, (trim1), (trim2), .T./.F., .PARAMETER./.CARTESIAN.)
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "TrimmedCurve"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasBasisCurve"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    List<Double> params = extractTrimParams(feature, stepDict);
                    if (params.size() >= 1) {
                        IRI pv1 = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_tp1");
                        triple(model, graphUri, pv1, RDF.TYPE, iri(NS_BREP + "TrimParamValue"));
                        triple(model, graphUri, pv1, iri(NS_BREP + "value"),
                               VF.createLiteral(String.valueOf(params.get(0)), XSD.DOUBLE));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasTrimParam1"), pv1);
                    }
                    if (params.size() >= 2) {
                        IRI pv2 = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_tp2");
                        triple(model, graphUri, pv2, RDF.TYPE, iri(NS_BREP + "TrimParamValue"));
                        triple(model, graphUri, pv2, iri(NS_BREP + "value"),
                               VF.createLiteral(String.valueOf(params.get(1)), XSD.DOUBLE));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasTrimParam2"), pv2);
                    }
                }

                case "VERTEX_LOOP" -> {
                    // VERTEX_LOOP('name', #vertex) — degenerate loop at a single point (apex/pole)
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "VertexLoop"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasVertex"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                }

                case "LINE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Line"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasOriginPoint"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasLineVector"), entityIri(feature.get(3), entityNs, stepIdToUuid, replacements));
                }

                case "VECTOR" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Vector"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasDirection"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3)
                        triple(model, graphUri, subject, iri(NS_BREP + "magnitude"), stringLiteral(scaledLength(units, key, feature.get(3))));
                }

                case "DIRECTION" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Direction"));
                    if (feature.size() > 4) {
                        triple(model, graphUri, subject, iri(NS_BREP + "dx"),
                               VF.createLiteral(normalizeCoord(feature.get(2)), XSD.DOUBLE));
                        triple(model, graphUri, subject, iri(NS_BREP + "dy"),
                               VF.createLiteral(normalizeCoord(feature.get(3)), XSD.DOUBLE));
                        triple(model, graphUri, subject, iri(NS_BREP + "dz"),
                               VF.createLiteral(normalizeCoord(feature.get(4)), XSD.DOUBLE));
                    } else if (feature.size() > 3) {
                        triple(model, graphUri, subject, iri(NS_BREP + "dx"),
                               VF.createLiteral(normalizeCoord(feature.get(2)), XSD.DOUBLE));
                        triple(model, graphUri, subject, iri(NS_BREP + "dy"),
                               VF.createLiteral(normalizeCoord(feature.get(3)), XSD.DOUBLE));
                        triple(model, graphUri, subject, iri(NS_BREP + "dz"),
                               VF.createLiteral("0.0", XSD.DOUBLE));
                    }
                }

                case "CARTESIAN_POINT" -> {
                    if (feature.size() > 4) {
                        triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Point"));
                        IRI xv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_x");
                        triple(model, graphUri, xv, RDF.TYPE, iri(NS_BREP + "XCoordinateValue"));
                        triple(model, graphUri, xv, iri(NS_BREP + "value"), doubleLiteral(scaledLength(units, key, feature.get(2))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasX"), xv);
                        IRI yv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_y");
                        triple(model, graphUri, yv, RDF.TYPE, iri(NS_BREP + "YCoordinateValue"));
                        triple(model, graphUri, yv, iri(NS_BREP + "value"), doubleLiteral(scaledLength(units, key, feature.get(3))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasY"), yv);
                        IRI zv = iri(entityNs + stepIdToUuid.getOrDefault(key, key) + "_z");
                        triple(model, graphUri, zv, RDF.TYPE, iri(NS_BREP + "ZCoordinateValue"));
                        triple(model, graphUri, zv, iri(NS_BREP + "value"), doubleLiteral(scaledLength(units, key, feature.get(4))));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasZ"), zv);
                    }
                }

                case "AXIS1_PLACEMENT" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Axis1Placement"));
                    if (feature.size() != 4) break;
                    String location = feature.get(2), axis = feature.get(3);
                    List<String> pointFields = stepDict.get(location);
                    if (pointFields != null && pointFields.size() == 5 && pointFields.get(0).equals("CARTESIAN_POINT"))
                        triple(model, graphUri, subject, iri(NS_BREP + "hasLocation"),
                               entityIri(location, entityNs, stepIdToUuid, replacements));
                    if ("$".equals(axis)) {
                        // STEP axis1_placement.z derives +Z only for an omitted direction.
                        IRI z = iri(subject.stringValue() + "/defaultZ");
                        triple(model, graphUri, z, RDF.TYPE, iri(NS_BREP + "Direction"));
                        triple(model, graphUri, z, iri(NS_BREP + "dx"), VF.createLiteral(0.0));
                        triple(model, graphUri, z, iri(NS_BREP + "dy"), VF.createLiteral(0.0));
                        triple(model, graphUri, z, iri(NS_BREP + "dz"), VF.createLiteral(1.0));
                        triple(model, graphUri, subject, iri(NS_BREP + "hasAxis"), z);
                    } else {
                        List<String> direction = stepDict.get(axis);
                        if (direction != null && direction.size() == 5 && direction.get(0).equals("DIRECTION"))
                            triple(model, graphUri, subject, iri(NS_BREP + "hasAxis"),
                                   entityIri(axis, entityNs, stepIdToUuid, replacements));
                    }
                }
                case "AXIS2_PLACEMENT_3D" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Placement"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasLocation"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 3)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasAxis"), entityIri(feature.get(3), entityNs, stepIdToUuid, replacements));
                    if (feature.size() > 4)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasRefDirection"), entityIri(feature.get(4), entityNs, stepIdToUuid, replacements));
                }

                case "VERTEX_POINT" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Vertex"));
                    if (feature.size() > 2)
                        triple(model, graphUri, subject, iri(NS_BREP + "hasVertexPoint"), entityIri(feature.get(2), entityNs, stepIdToUuid, replacements));
                }

                case "B_SPLINE_CURVE_WITH_KNOTS" -> {
                    String raw = rawEntities.get(key);
                    if (raw != null) emitBSplineCurve(model, graphUri, subject, raw, entityNs, replacements, stepIdToUuid);
                }

                case "B_SPLINE_SURFACE_WITH_KNOTS" -> {
                    String raw = rawEntities.get(key);
                    if (raw != null) emitBSplineSurface(model, graphUri, subject, raw, entityNs, replacements, stepIdToUuid);
                }

                // ---------------------------------------------------------------
                // PMI — Geometric Tolerances (AP242)
                //
                // Simple entity:  FLATNESS_TOLERANCE('name','',#magnitude,#shapeAspect)
                // Simple w/datum: PERPENDICULARITY_TOLERANCE('name','',#mag,#sa,(#datumSys))
                // Complex entity: stored as feature[0]="GEOMETRIC_TOLERANCE" with the
                //                 specific subtype (POSITION_TOLERANCE etc.) appearing as
                //                 a later token after GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE.
                //
                // Field layout (both simple and complex, post-tokenisation):
                //   [0]=type, [1]=name, [2]=desc, [3]=magnitude_ref, [4]=shape_aspect_ref,
                //   optionally further tokens for datum system / subtype flags
                // ---------------------------------------------------------------
                case "FLATNESS_TOLERANCE",
                     "STRAIGHTNESS_TOLERANCE",
                     "CIRCULARITY_TOLERANCE",
                     "CYLINDRICITY_TOLERANCE",
                     "ROUNDNESS_TOLERANCE",
                     "PERPENDICULARITY_TOLERANCE",
                     "PARALLELISM_TOLERANCE",
                     "ANGULARITY_TOLERANCE",
                     "POSITION_TOLERANCE",
                     "CONCENTRICITY_TOLERANCE",
                     "SYMMETRY_TOLERANCE",
                     "LINE_PROFILE_TOLERANCE",
                     "SURFACE_PROFILE_TOLERANCE",
                     "CIRCULAR_RUNOUT_TOLERANCE",
                     "TOTAL_RUNOUT_TOLERANCE" -> {
                    emitGeometricTolerance(model, graphUri, subject, feature, stepDict, entityNs, type, stepIdToUuid, replacements);
                }

                // Complex tolerance entity: GEOMETRIC_TOLERANCE(...) POSITION_TOLERANCE() etc.
                // feature[0]="GEOMETRIC_TOLERANCE"; the subtype is the last all-caps token.
                case "GEOMETRIC_TOLERANCE" -> {
                    String subtype = lastTypeToken(feature);
                    emitGeometricTolerance(model, graphUri, subject, feature, stepDict, entityNs,
                            subtype != null ? subtype : "GEOMETRIC_TOLERANCE", stepIdToUuid, replacements);
                }

                // GEOMETRIC_TOLERANCE_RELATIONSHIP('composite','',#tolUpper,#tolLower)
                // The discriminator string selects the semantics:
                //   'composite' — two-segment position/profile (PLTZF/FRTZF), ASME Y14.5 §10.5
                //   Any other value is stored but not modelled as a composite for now.
                case "GEOMETRIC_TOLERANCE_RELATIONSHIP" -> {
                    String kind = stripQuotes(safeGet(feature, 1)).toLowerCase().trim();
                    String upperRef = safeGet(feature, 3);
                    String lowerRef = safeGet(feature, 4);
                    if ("composite".equals(kind)
                            && isEntityRefByValue(upperRef, stepDict)
                            && isEntityRefByValue(lowerRef, stepDict)) {
                        triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "CompositeTolerance"));
                        triple(model, graphUri, subject, iri(NS_PMI + "hasUpperSegment"),
                               entityIri(upperRef, entityNs, stepIdToUuid, replacements));
                        triple(model, graphUri, subject, iri(NS_PMI + "hasLowerSegment"),
                               entityIri(lowerRef, entityNs, stepIdToUuid, replacements));
                    }
                }

                // ---------------------------------------------------------------
                // PMI — Tolerance zones
                //
                // TOLERANCE_ZONE('name','',#owner,.bool.,(#definingTols),#formRef)
                // TOLERANCE_ZONE_FORM('cylindrical or circular')
                // PROJECTED_ZONE_DEFINITION(#tol,(),#zone,#length)
                // ---------------------------------------------------------------
                case "TOLERANCE_ZONE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "ToleranceZone"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                    // Emit reverse edge pmi:hasToleranceZone from each defining tolerance to this zone,
                    // and pmi:hasToleranceZoneForm from this zone to the form entity.
                    for (int i = 5; i < feature.size(); i++) {
                        String tok = feature.get(i);
                        if (isEntityRefByValue(tok, stepDict)) {
                            List<String> refFeat = stepDict.get(tok);
                            if (refFeat != null && !refFeat.isEmpty()
                                    && "TOLERANCE_ZONE_FORM".equals(refFeat.get(0))) {
                                triple(model, graphUri, subject, iri(NS_PMI + "hasToleranceZoneForm"),
                                       entityIri(tok, entityNs, stepIdToUuid, replacements));
                            } else {
                                triple(model, graphUri, entityIri(tok, entityNs, stepIdToUuid, replacements),
                                       iri(NS_PMI + "hasToleranceZone"), subject);
                            }
                        }
                    }
                }

                case "TOLERANCE_ZONE_FORM" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "ToleranceZoneForm"));
                    String formLabel = stripQuotes(safeGet(feature, 1)).toLowerCase().trim();
                    String formClass = mapToleranceZoneForm(formLabel);
                    if (formClass != null)
                        triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + formClass));
                }

                case "PROJECTED_ZONE_DEFINITION" -> {
                    // PROJECTED_ZONE_DEFINITION(#tolerance,(),#zone,#length)
                    // Feature layout after tokenisation: [type, tolRef, zoneRef, lenRef]
                    // The referenced TOLERANCE_ZONE must be retyped to pmi:ProjectedToleranceZone.
                    for (int i = 1; i < feature.size(); i++) {
                        String tok = feature.get(i);
                        if (!isEntityRefByValue(tok, stepDict)) continue;
                        List<String> refFeat = stepDict.get(tok);
                        if (refFeat == null || refFeat.isEmpty()) continue;
                        String refType = refFeat.get(0);
                        IRI refIri = entityIri(tok, entityNs, stepIdToUuid, replacements);
                        if ("TOLERANCE_ZONE".equals(refType)) {
                            triple(model, graphUri, refIri, RDF.TYPE, iri(NS_PMI + "ProjectedToleranceZone"));
                        } else {
                            double len = lookupMeasureValue(tok, stepDict);
                            if (!Double.isNaN(len))
                                emitNumericMeasure(model, graphUri, subject, "hasProjectionLength",
                                                   "LengthMeasureValue", len);
                        }
                    }
                }

                // ---------------------------------------------------------------
                // PMI — Shape Aspects (toleranced features / composite groups)
                //
                // COMPOSITE_GROUP_SHAPE_ASPECT('name','pattern of features',#owner,.T.)
                //   description discriminator:
                //     'pattern of features' -> pmi:Pattern
                //     'multiple elements'   -> pmi:MultiElementGroup
                //     other                 -> brep:Feature (default)
                // ---------------------------------------------------------------
                case "SHAPE_ASPECT",
                     "COMPOSITE_SHAPE_ASPECT",
                     "COMPOSITE_GROUP_SHAPE_ASPECT",
                     "ALL_AROUND_SHAPE_ASPECT",
                     "BETWEEN_SHAPE_ASPECT" -> {
                    String desc = stripQuotes(safeGet(feature, 2)).toLowerCase().trim();
                    if ("COMPOSITE_GROUP_SHAPE_ASPECT".equals(type)) {
                        String groupClass = switch (desc) {
                            case "pattern of features" -> "Pattern";
                            case "multiple elements"   -> "MultiElementGroup";
                            default                    -> null;
                        };
                        if (groupClass != null)
                            triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + groupClass));
                    }
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Feature"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                    triple(model, graphUri, subject, iri(NS_BREP + "description"), lit(stripQuotes(safeGet(feature, 2))));
                    triple(model, graphUri, subject, iri(NS_BREP + "stepEntityType"), lit(type));
                }

                // SHAPE_ASPECT_RELATIONSHIP('name', desc, #relating, #related)
                // feature: [type, name, desc, relating_id, related_id]
                case "SHAPE_ASPECT_RELATIONSHIP",
                     "DIMENSIONAL_LOCATION_WITH_PATH",
                     "APEX" -> {
                    String relating = safeGet(feature, 3);
                    String related  = safeGet(feature, 4);
                    if (relating != null && !relating.isEmpty() && !relating.startsWith("'") && !relating.equals("$")
                            && related != null && !related.isEmpty() && !related.startsWith("'") && !related.equals("$"))
                        triple(model, graphUri, entityIri(relating, entityNs, stepIdToUuid, replacements),
                               iri(NS_BREP + "hasRelatedAspect"), entityIri(related, entityNs, stepIdToUuid, replacements));
                }

                // GEOMETRIC_ITEM_SPECIFIC_USAGE('name', 'desc', #aspect, #representation, #item)
                // feature: [type, name, desc, aspect_id, repr_id, item_id]
                case "GEOMETRIC_ITEM_SPECIFIC_USAGE" -> {
                    String aspect = safeGet(feature, 3);
                    String item   = safeGet(feature, 5);
                    if (aspect != null && !aspect.isEmpty() && !aspect.startsWith("'") && !aspect.equals("$")
                            && item != null && !item.isEmpty() && !item.startsWith("'") && !item.equals("$"))
                        triple(model, graphUri, entityIri(aspect, entityNs, stepIdToUuid, replacements),
                               iri(NS_PMI + "refersTo"), entityIri(item, entityNs, stepIdToUuid, replacements));
                }

                // ---------------------------------------------------------------
                // PMI — Datums
                // ---------------------------------------------------------------
                case "DATUM_FEATURE" -> {
                    // DATUM_FEATURE('name',$,#shape,.bool.) is represented as a DatumTarget in this PMI profile.
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DatumTarget"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                }

                case "DATUM" -> {
                    // DATUM('',$,#shape,.bool.,'label')
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "Datum"));
                    String label = lastQuotedToken(feature);
                    if (label != null)
                        triple(model, graphUri, subject, iri(NS_PMI + "datumLabel"), lit(label));
                }

                case "DATUM_REFERENCE_COMPARTMENT" -> {
                    // DATUM_REFERENCE_COMPARTMENT('',$,#shape,.bool.,#datum-or-COMMON_DATUM_LIST,
                    //                             (SIMPLE_DATUM_REFERENCE_MODIFIER(.enum.), ...))
                    // Two orthogonal extensions over the base case:
                    //   (a) COMMON_DATUM_LIST((#d1,#d2,#d3)) instead of a single #datum → build a pmi:CommonDatum.
                    //   (b) SIMPLE_DATUM_REFERENCE_MODIFIER(.MMR./.LMR./.FREE_STATE.) → hasMaterialBoundary /
                    //       freeStateModifier on this DatumReference.
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DatumReference"));

                    boolean inCommonList = false;
                    boolean inModifier   = false;
                    List<String> commonDatumRefs = new ArrayList<>();
                    boolean pastBool = false;
                    String firstDatumRef = null;
                    boolean mbEmitted = false;
                    for (int i = 1; i < feature.size(); i++) {
                        String tok = feature.get(i);
                        if (tok.equals(".T.") || tok.equals(".F.")) { pastBool = true; continue; }
                        if (!pastBool) continue;
                        if ("COMMON_DATUM_LIST".equals(tok))                { inCommonList = true; continue; }
                        if ("SIMPLE_DATUM_REFERENCE_MODIFIER".equals(tok))  { inModifier   = true; continue; }
                        if (inModifier && tok.startsWith(".") && tok.endsWith(".") && tok.length() > 2) {
                            String mb = mapMaterialBoundaryModifier(tok);
                            if (mb != null) {
                                triple(model, graphUri, subject, iri(NS_PMI + "hasMaterialBoundary"), iri(NS_PMI + mb));
                                mbEmitted = true;
                            } else if (".FREE_STATE.".equals(tok)) {
                                triple(model, graphUri, subject, iri(NS_PMI + "freeStateModifier"), VF.createLiteral(true));
                            }
                            inModifier = false;
                            continue;
                        }
                        if (isEntityRefByValue(tok, stepDict)) {
                            if (inCommonList) commonDatumRefs.add(tok);
                            else if (firstDatumRef == null) firstDatumRef = tok;
                        }
                    }

                    if (!commonDatumRefs.isEmpty()) {
                        IRI commonIri = iri(entityNs + "commonDatum_" + safeGet(feature, 0) + "_" + subject.getLocalName());
                        triple(model, graphUri, commonIri, RDF.TYPE, iri(NS_PMI + "CommonDatum"));
                        triple(model, graphUri, subject, iri(NS_PMI + "referencesDatum"), commonIri);
                        for (String cd : commonDatumRefs)
                            triple(model, graphUri, commonIri, iri(NS_PMI + "hasCommonDatumComponent"),
                                   entityIri(cd, entityNs, stepIdToUuid, replacements));
                    } else if (firstDatumRef != null) {
                        triple(model, graphUri, subject, iri(NS_PMI + "referencesDatum"),
                               entityIri(firstDatumRef, entityNs, stepIdToUuid, replacements));
                    }
                    if (!mbEmitted) {
                        triple(model, graphUri, subject, iri(NS_PMI + "hasMaterialBoundary"),
                               iri(NS_PMI + "RegardlessMaterialBoundary"));
                    }
                }

                case "DATUM_SYSTEM" -> {
                    // DATUM_SYSTEM('name',$,#shape,.bool.,(#ref1,#ref2,...))
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DatumReferenceFrame"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                    // refs to DATUM_REFERENCE_COMPARTMENT start after the bool flag
                    for (int i = 5; i < feature.size(); i++) {
                        String tok = feature.get(i);
                        if (isEntityRefByValue(tok, stepDict)) {
                            triple(model, graphUri, subject, iri(NS_PMI + "hasDatumReference"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                        }
                    }
                }

                // ---------------------------------------------------------------
                // PMI — Dimensions
                // ---------------------------------------------------------------
                case "DIMENSIONAL_LOCATION",
                     "ANGULAR_LOCATION",
                     "DIRECTED_DIMENSIONAL_LOCATION" -> {
                    // Preserve source measurement endpoint roles. They do not
                    // themselves establish a kinematic dependency or motion direction.
                    DimensionSource roles=dimensionSource(units,key,feature);
                    boolean angular = roles.angular();
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DimensionalLocation"));
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + (angular ? "AngularDimension" : "LinearDimension")));
                    if (angular) triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "AngularLocation"));
                    triple(model, graphUri, subject, iri(NS_PMI + "sourceDimensionKind"), lit(roles.kind()));
                    triple(model, graphUri, subject, iri(NS_PMI + "sourceDirectedLocation"), VF.createLiteral(roles.directed()));
                    triple(model, graphUri, subject, iri(NS_PMI + "sourceDescription"), lit(roles.description()));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(roles.name()));
                    if (isEntityRefByValue(roles.relating(), stepDict)) {
                        IRI target=entityIri(roles.relating(), entityNs, stepIdToUuid, replacements);
                        triple(model, graphUri, subject, iri(NS_PMI + "hasTarget"), target);
                        triple(model, graphUri, subject, iri(NS_PMI + "hasRelatingTarget"), target);
                    }
                    if (isEntityRefByValue(roles.related(), stepDict)) {
                        IRI target=entityIri(roles.related(), entityNs, stepIdToUuid, replacements);
                        triple(model, graphUri, subject, iri(NS_PMI + "hasTarget"), target);
                        triple(model, graphUri, subject, iri(NS_PMI + "hasRelatedTarget"), target);
                    }
                    if (angular && !roles.angle().isEmpty())
                        triple(model, graphUri, subject, iri(NS_PMI + "angleRelator"), lit(roles.angle()));
                    // Missing PLUS_MINUS_TOLERANCE is not an explicit basic declaration.
                }

                case "DIMENSIONAL_SIZE" -> {
                    triple(model, graphUri, subject, iri(NS_PMI + "sourceDimensionKind"), lit(type));
                    // DIMENSIONAL_SIZE(applied_to, name)
                    //   applied_to (#ref) = the SHAPE_ASPECT that carries the dimension
                    //   name ('diameter'/'radius'/'arc length'/…) = the qualifier
                    String dsTarget = safeGet(feature, 1);
                    String dsQual   = stripQuotes(safeGet(feature, 2)).toLowerCase();
                    // Emit the most specific subtype first, then the shared base classes
                    String dsType = switch (dsQual) {
                        case "diameter"   -> "DiameterDimension";
                        case "radius"     -> "RadialDimension";
                        case "arc length" -> "ArcLengthDimension";
                        default           -> null;
                    };
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DimensionalSize"));
                    if (dsType != null)
                        triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + dsType));
                    if (!dsQual.isEmpty())
                        triple(model, graphUri, subject, iri(NS_PMI + "hasQualifier"), lit(dsQual));
                    if (dsTarget != null && !dsTarget.isEmpty() && !dsTarget.equals("$"))
                        triple(model, graphUri, subject, iri(NS_PMI + "hasTarget"), entityIri(dsTarget, entityNs, stepIdToUuid, replacements));
                }

                case "ANGULAR_SIZE" -> {
                    // ANGULAR_SIZE(applies_to, name, angle_selection).
                    DimensionSource roles=dimensionSource(units,key,feature);
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "DimensionalSize"));
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "AngularSize"));
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "AngularDimension"));
                    triple(model, graphUri, subject, iri(NS_PMI + "sourceDimensionKind"), lit(type));
                    if (isEntityRefByValue(roles.target(),stepDict))
                        triple(model, graphUri, subject, iri(NS_PMI + "hasTarget"),entityIri(roles.target(),entityNs,stepIdToUuid,replacements));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"),lit(roles.name()));
                    if(!roles.angle().isEmpty())triple(model,graphUri,subject,iri(NS_PMI+"angleRelator"),lit(roles.angle()));
                }

                case "LINEAR_SIZE" -> {
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + "Dimension"));
                    triple(model, graphUri, subject, iri(NS_PMI + "sourceDimensionKind"), lit(type));
                    triple(model, graphUri, subject, iri(NS_PMI + "normalizationIssue"),lit("UNSUPPORTED_SOURCE_KIND: LINEAR_SIZE"));
                }

                case "PLUS_MINUS_TOLERANCE" -> {
                    triple(model,graphUri,subject,RDF.TYPE,iri(NS_PMI+"SizeTolerance"));
                    triple(model,graphUri,subject,RDF.TYPE,iri(NS_PMI+"PlusMinusTolerance"));
                    String dimRef=safeGet(feature,2);
                    if(isEntityRefByValue(dimRef,stepDict))
                        triple(model,graphUri,subject,iri(NS_PMI+"hasTolerancedDimension"),entityIri(dimRef,entityNs,stepIdToUuid,replacements));
                    // Explicit-unit normalization below uses schema order LOWER, UPPER.
                }

                case "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION" -> {
                    // Numeric role selection is centralized below; the first item
                    // can be a lower limit rather than the nominal dimension.
                }

                // ---------------------------------------------------------------
                // PMI — Annotations
                // ---------------------------------------------------------------
                case "TESSELLATED_ANNOTATION_OCCURRENCE",
                     "ANNOTATION_OCCURRENCE",
                     "DRAUGHTING_ANNOTATION_OCCURRENCE" -> {
                    // TESSELLATED_ANNOTATION_OCCURRENCE('name',(#styleRef),#repItem)
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "Annotation"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                }

                case "ANNOTATION_PLANE" -> {
                    // ANNOTATION_PLANE('name',(#styleRef),#axis,(#calloutRef))
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "AnnotationPlane"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                    // Link to callout (last entity ref in feature)
                    for (int i = feature.size() - 1; i >= 2; i--) {
                        String tok = feature.get(i);
                        if (isEntityRefByValue(tok, stepDict)) {
                            triple(model, graphUri, subject, iri(NS_BREP + "hasCallout"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                            break;
                        }
                    }
                }

                case "DRAUGHTING_CALLOUT" -> {
                    // DRAUGHTING_CALLOUT('name',(#annotationOccRef))
                    triple(model, graphUri, subject, RDF.TYPE, iri(NS_BREP + "DraughtingCallout"));
                    triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));
                    for (int i = 2; i < feature.size(); i++) {
                        String tok = feature.get(i);
                        if (isEntityRefByValue(tok, stepDict))
                            triple(model, graphUri, subject, iri(NS_BREP + "hasAnnotation"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                    }
                }

                default -> { /* unrecognised entity type — skip */ }
            }
        }
        if (parameterSpaceItems > 0)
            LOG.info("StepToRdfConverter: " + parameterSpaceItems + " parameter-space (pcurve) items not emitted");

        PmiDimensionNormalizer.emit(model,graphUri,stepDict,units,
                sourceId -> entityIri(sourceId,entityNs,stepIdToUuid,replacements));

        // Post-processing: detect ClosedCircle geometries and ClosedCylindricalFace entities.
        StructuralDeduplicator.Result canonical = StructuralDeduplicator.apply(model,graphUri);
        Map<String,List<String>> canonicalDefinitions = StructuralDeduplicator.canonicalDictionary(stepDict,entityNs,stepIdToUuid,model,canonical);
        emitClosedCircleAndCylinderTypes(model, canonicalDefinitions, graphUri, entityNs, stepIdToUuid, Collections.emptyMap());

        // Post-processing: BFS-based tolerance-subgraph index per face.
        ChainClosure.emitToleranceSubgraphMembers(model, graphUri);

        if(materializeLiteral)com.example.occ.BrepLiteral.attach(model,graphUri);
        return model;
    }

    /**
     * Detects circle geometry pairs that share both endpoint vertices (forming a closed 360° arc)
     * and marks them as {@code brep:ClosedCircle}. Then marks any ADVANCED_FACE with a
     * CYLINDRICAL_SURFACE whose outer loop contains a ClosedCircle as {@code brep:ClosedCylindricalFace}.
     *
     * <p>In NIST AP242 / CATIA-exported models, cylindrical holes are represented as two or more
     * ADVANCED_FACEs (each covering 180° of the cylinder wall). Their outer loops contain circle-arc
     * EDGE_CURVEs that share both start and end vertex entities with corresponding arcs on adjacent
     * faces — together they close the 360° circle. The flat (planar) faces at the hole boundaries
     * have these same EDGE_CURVEs as inner bounds, confirming the hole topology.
     */
    static void emitClosedCircleAndCylinderTypes(
            Model model, Map<String, List<String>> stepDict, IRI graphUri, String entityNs,
            Map<String, String> stepIdToUuid, Map<String, String> replacements) {

        // Phase 1: Detect ClosedCircle candidates
        // (a) sv == ev on a single EDGE_CURVE → full 360° arc (NX-style)
        // (b) Two EDGE_CURVEs sharing the same {sv,ev} vertex pair → together 360° (CATIA-style)
        Map<String, String>         ecToGroupKey   = new HashMap<>();  // ecId → groupKey
        Set<String>                 closedCurveIds = new HashSet<>();  // CIRCLE curve entity ids
        Map<String, List<String[]>> pairToCircles  = new HashMap<>();  // pairKey → [[ecId,curveId]]

        for (Map.Entry<String, List<String>> e : stepDict.entrySet()) {
            List<String> f = e.getValue();
            if (f == null || f.size() < 5 || !"EDGE_CURVE".equals(f.get(0))) continue;
            String sv = f.get(2), ev = f.get(3), curveRef = f.get(4);
            if (sv == null || "$".equals(sv) || ev == null || "$".equals(ev)
                    || curveRef == null || "$".equals(curveRef)) continue;
            List<String> curveFeat = stepDict.get(curveRef);
            if (curveFeat == null || curveFeat.isEmpty() || !"CIRCLE".equals(curveFeat.get(0))) continue;
            if (sv.equals(ev)) {
                // Path (a): single self-closing arc; one hole entity per such arc
                ecToGroupKey.put(e.getKey(), "nx_" + e.getKey());
                closedCurveIds.add(curveRef);
            } else {
                // Path (b): group by vertex pair; pair with ≥2 arcs forms a closed circle
                String pairKey = sv.compareTo(ev) <= 0 ? sv + "_" + ev : ev + "_" + sv;
                pairToCircles.computeIfAbsent(pairKey, k -> new ArrayList<>())
                             .add(new String[]{e.getKey(), curveRef});
            }
        }
        for (Map.Entry<String, List<String[]>> e : pairToCircles.entrySet()) {
            if (e.getValue().size() < 2) continue;
            String groupKey = "catia_" + e.getKey();
            for (String[] pair : e.getValue()) {
                ecToGroupKey.put(pair[0], groupKey);
                closedCurveIds.add(pair[1]);
            }
        }

        for (String curveId : closedCurveIds)
            triple(model, graphUri, entityIri(curveId, entityNs, stepIdToUuid, replacements), RDF.TYPE, iri(NS_BREP + "ClosedCircle"));

        if (ecToGroupKey.isEmpty()) return;

        // Phase 2: Build face -> shell index
        Map<String, String> faceToShell = new HashMap<>();
        for (Map.Entry<String, List<String>> e : stepDict.entrySet()) {
            List<String> f = e.getValue();
            if (f == null || !"CLOSED_SHELL".equals(f.get(0))) continue;
            for (int i = 2; i < f.size(); i++) faceToShell.put(f.get(i), e.getKey());
        }

        // Phase 3: Collect constituent ADVANCED_FACEs per hole group
        // Only inward-oriented (orientation=False) CYLINDRICAL_SURFACE faces
        // whose outer loop references a ClosedCircle EDGE_CURVE qualify.
        Map<String, List<String>> groupToFaces = new LinkedHashMap<>();

        for (Map.Entry<String, List<String>> faceEntry : stepDict.entrySet()) {
            List<String> faceFeat = faceEntry.getValue();
            if (faceFeat == null || faceFeat.size() < 3
                    || !("ADVANCED_FACE".equals(faceFeat.get(0)) || "FACE_SURFACE".equals(faceFeat.get(0)))) continue;

            String surfRef = faceFeat.get(faceFeat.size() - 2);
            List<String> surfFeat = stepDict.get(surfRef);
            if (surfFeat == null || !"CYLINDRICAL_SURFACE".equals(surfFeat.get(0))) continue;

            if (!"False".equals(orientBool(faceFeat.get(faceFeat.size() - 1)))) continue;

            String outerBoundId = null;
            for (int i = 2; i < faceFeat.size() - 2; i++) {
                String bid = faceFeat.get(i);
                List<String> bFeat = stepDict.get(bid);
                if (bFeat != null && !bFeat.isEmpty() && "FACE_OUTER_BOUND".equals(bFeat.get(0))) {
                    outerBoundId = bid; break;
                }
            }
            if (outerBoundId == null && faceFeat.size() > 4) outerBoundId = faceFeat.get(2);
            if (outerBoundId == null) continue;

            List<String> obFeat = stepDict.get(outerBoundId);
            if (obFeat == null || obFeat.size() < 3) continue;
            List<String> loopFeat = stepDict.get(obFeat.get(2));
            if (loopFeat == null) continue;

            for (int i = 2; i < loopFeat.size(); i++) {
                String oeId = loopFeat.get(i);
                List<String> oeFeat = stepDict.get(oeId);
                if (oeFeat == null || oeFeat.size() < 5) continue;
                String groupKey = ecToGroupKey.get(oeFeat.get(4));
                if (groupKey != null) {
                    groupToFaces.computeIfAbsent(groupKey, k -> new ArrayList<>())
                                .add(faceEntry.getKey());
                    break;
                }
            }
        }

        // Phase 4: Emit synthetic ClosedCylindricalFace hole entities
        // Each group becomes one hole entity with cylindricalPart1 and cylindricalPart2.
        // A single cylindrical face fills both constituent roles.
        for (Map.Entry<String, List<String>> g : groupToFaces.entrySet()) {
            List<String> faces = g.getValue();
            if (faces.isEmpty()) continue;
            String shellId = faceToShell.get(faces.get(0));
            if (shellId == null) continue;

            IRI holeIri  = iri(entityNs + "hole_" + g.getKey());
            IRI shellIri = entityIri(shellId, entityNs, stepIdToUuid, replacements);
            IRI part1    = entityIri(faces.get(0), entityNs, stepIdToUuid, replacements);
            IRI part2    = faces.size() >= 2 ? entityIri(faces.get(1), entityNs, stepIdToUuid, replacements) : part1;

            triple(model, graphUri, holeIri,  RDF.TYPE,                          iri(NS_BREP + "ClosedCylindricalFace"));
            triple(model, graphUri, holeIri,  iri(NS_BREP + "cylindricalPart1"), part1);
            triple(model, graphUri, holeIri,  iri(NS_BREP + "cylindricalPart2"), part2);
            triple(model, graphUri, shellIri, iri(NS_BREP + "hasHole"),          holeIri);
        }
    }

    // -----------------------------------------------------------------------
    // PMI emitter helpers
    // -----------------------------------------------------------------------

    /** Emit triples for any geometric tolerance (simple or complex entity). */
    private static void emitGeometricTolerance(Model model, IRI graphUri, IRI subject,
            List<String> feature, Map<String, List<String>> stepDict, String entityNs, String rawType,
            Map<String, String> stepIdToUuid, Map<String, String> replacements) {

        String pmiClass = switch (rawType) {
            case "FLATNESS_TOLERANCE"          -> "FlatnessTolerance";
            case "STRAIGHTNESS_TOLERANCE"      -> "StraightnessTolerance";
            case "CIRCULARITY_TOLERANCE"       -> "CircularityTolerance";
            case "CYLINDRICITY_TOLERANCE"      -> "CylindricityTolerance";
            case "ROUNDNESS_TOLERANCE"         -> "RoundnessTolerance";
            case "PERPENDICULARITY_TOLERANCE"  -> "PerpendicularityTolerance";
            case "PARALLELISM_TOLERANCE"       -> "ParallelismTolerance";
            case "ANGULARITY_TOLERANCE"        -> "AngularityTolerance";
            case "POSITION_TOLERANCE"          -> "PositionTolerance";
            case "CONCENTRICITY_TOLERANCE"     -> "ConcentricityTolerance";
            case "SYMMETRY_TOLERANCE"          -> "SymmetryTolerance";
            case "LINE_PROFILE_TOLERANCE"      -> "LineProfileTolerance";
            case "SURFACE_PROFILE_TOLERANCE"   -> "SurfaceProfileTolerance";
            case "CIRCULAR_RUNOUT_TOLERANCE"   -> "CircularRunoutTolerance";
            case "TOTAL_RUNOUT_TOLERANCE"      -> "TotalRunoutTolerance";
            default                            -> "GeometricTolerance";
        };

        String gdtSymbol = switch (rawType) {
            case "FLATNESS_TOLERANCE"          -> "\u23E5";
            case "STRAIGHTNESS_TOLERANCE"      -> "\u23E4";
            case "CIRCULARITY_TOLERANCE",
                 "ROUNDNESS_TOLERANCE"         -> "\u25CB";
            case "CYLINDRICITY_TOLERANCE"      -> "\u232D";
            case "PERPENDICULARITY_TOLERANCE"  -> "\u22A5";
            case "PARALLELISM_TOLERANCE"       -> "\u2225";
            case "ANGULARITY_TOLERANCE"        -> "\u2220";
            case "POSITION_TOLERANCE"          -> "\u2295";
            case "CONCENTRICITY_TOLERANCE"     -> "\u25CE";
            case "SYMMETRY_TOLERANCE"          -> "\u2261";
            case "LINE_PROFILE_TOLERANCE"      -> "\u2312";
            case "SURFACE_PROFILE_TOLERANCE"   -> "\u2313";
            case "CIRCULAR_RUNOUT_TOLERANCE"   -> "\u21BB";
            case "TOTAL_RUNOUT_TOLERANCE"      -> "\u27F2";
            default                            -> null;
        };

        triple(model, graphUri, subject, RDF.TYPE, iri(NS_PMI + pmiClass));
        if (gdtSymbol != null)
            triple(model, graphUri, subject, iri(NS_PMI + "gdtSymbol"), lit(gdtSymbol));
        triple(model, graphUri, subject, iri(NS_BREP + "identifier"), lit(stripQuotes(safeGet(feature, 1))));

        // Magnitude ref (index 3) → look up numeric value
        String magRef = safeGet(feature, 3);
        if (magRef != null && !magRef.isEmpty() && !magRef.equals("$")) {
            double val = lookupMeasureValue(magRef, stepDict);
            if (!Double.isNaN(val))
                emitNumericMeasure(model, graphUri, subject, "hasToleranceMagnitude",
                                   "LengthMeasureValue", val);
        }

        // Shape aspect ref (index 4) -> pmi:hasTarget
        String saRef = safeGet(feature, 4);
        if (saRef != null && !saRef.isEmpty() && !saRef.equals("$") && !saRef.startsWith("'"))
            triple(model, graphUri, subject, iri(NS_PMI + "hasTarget"), entityIri(saRef, entityNs, stepIdToUuid, replacements));

        // Datum system ref: for complex entities it's after GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE,
        // for simple entities with datum it's the last paren-list ref (index 5 onwards).
        // Modifiers (MMC/LMC/tangent-plane/free-state) appear after
        // GEOMETRIC_TOLERANCE_WITH_MODIFIERS as .ENUM. tokens.
        boolean seenWithDatumRef = false;
        boolean inModifierBlock  = false;
        boolean mcEmitted        = false;
        for (int i = 5; i < feature.size(); i++) {
            String tok = feature.get(i);
            if ("GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE".equals(tok)) {
                seenWithDatumRef = true;
                inModifierBlock  = false;
            } else if ("GEOMETRIC_TOLERANCE_WITH_MODIFIERS".equals(tok)) {
                inModifierBlock  = true;
                seenWithDatumRef = false;
            } else if (inModifierBlock && tok.startsWith(".") && tok.endsWith(".") && tok.length() > 2) {
                String mc = mapMaterialConditionModifier(tok);
                if (mc != null) {
                    triple(model, graphUri, subject, iri(NS_PMI + "hasMaterialCondition"), iri(NS_PMI + mc));
                    mcEmitted = true;
                } else if (".TANGENT_PLANE.".equals(tok)) {
                    triple(model, graphUri, subject, iri(NS_PMI + "tangentPlaneModifier"), VF.createLiteral(true));
                } else if (".FREE_STATE.".equals(tok)) {
                    triple(model, graphUri, subject, iri(NS_PMI + "freeStateModifier"), VF.createLiteral(true));
                }
            } else if (seenWithDatumRef && isEntityRefByValue(tok, stepDict)) {
                triple(model, graphUri, subject, iri(NS_PMI + "hasDatumReference"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                emitDirectDatumLinks(model, graphUri, subject, tok, stepDict, entityNs, stepIdToUuid, replacements);
                seenWithDatumRef = false; // only first ref is the datum system
                inModifierBlock  = false;
            } else if (!seenWithDatumRef && !inModifierBlock && isEntityRefByValue(tok, stepDict)) {
                // simple entity with trailing (datum) — treat as datum ref
                triple(model, graphUri, subject, iri(NS_PMI + "hasDatumReference"), entityIri(tok, entityNs, stepIdToUuid, replacements));
                emitDirectDatumLinks(model, graphUri, subject, tok, stepDict, entityNs, stepIdToUuid, replacements);
            } else if (tok.matches("[A-Z][A-Z_]+")
                       && !"GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE".equals(tok)
                       && !"GEOMETRIC_TOLERANCE_WITH_MODIFIERS".equals(tok)) {
                // Another subtype token (PERPENDICULARITY_TOLERANCE etc.) — end of any active block.
                inModifierBlock  = false;
            }
        }
        // Default = Regardless Of Feature Size (RFS) if the tolerance carries a datum reference
        // but no explicit MMC/LMC modifier.
        if (!mcEmitted && hasDatumReference(feature)) {
            triple(model, graphUri, subject, iri(NS_PMI + "hasMaterialCondition"),
                   iri(NS_PMI + "RegardlessOfFeatureSize"));
        }
    }

    /** True if the feature contains a GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE marker
     *  or is a simple datum-referencing tolerance (has a trailing entity ref after magnitude/shape aspect). */
    private static boolean hasDatumReference(List<String> feature) {
        for (String tok : feature) if ("GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE".equals(tok)) return true;
        return false;
    }

    private static void emitDirectDatumLinks(Model model, IRI graphUri, Resource tolerance,
            String frameRef, Map<String, List<String>> stepDict, String entityNs,
            Map<String, String> stepIdToUuid, Map<String, String> replacements) {
        List<String> frame = stepDict.get(frameRef);
        if (frame == null || frame.isEmpty() || !"DATUM_SYSTEM".equals(frame.get(0))) return;

        IRI frameIri = entityIri(frameRef, entityNs, stepIdToUuid, replacements);
        triple(model, graphUri, tolerance, iri(NS_PMI + "hasDatumReferenceFrame"), frameIri);

        int precedence = 1;
        for (int i = 5; i < frame.size(); i++) {
            String refTok = frame.get(i);
            if (!isEntityRefByValue(refTok, stepDict)) continue;

            List<String> datumReference = stepDict.get(refTok);
            if (datumReference == null || datumReference.isEmpty()
                    || !"DATUM_REFERENCE_COMPARTMENT".equals(datumReference.get(0))) continue;

            String datumRef = findFirstEntityRefAfterBool(datumReference);
            if (datumRef == null || !isEntityRefByValue(datumRef, stepDict)) continue;

            IRI datumIri = entityIri(datumRef, entityNs, stepIdToUuid, replacements);
            triple(model, graphUri, tolerance, iri(NS_PMI + "usesDatum"), datumIri);
            switch (precedence) {
                case 1 -> triple(model, graphUri, tolerance, iri(NS_PMI + "primaryDatum"), datumIri);
                case 2 -> triple(model, graphUri, tolerance, iri(NS_PMI + "secondaryDatum"), datumIri);
                case 3 -> triple(model, graphUri, tolerance, iri(NS_PMI + "tertiaryDatum"), datumIri);
                default -> { }
            }
            precedence++;
        }
    }

    /**
     * Looks up a numeric tolerance or dimension value from a measure entity reference.
     * The measure entity is typically a complex entity like:
     * #id=(LENGTH_MEASURE_WITH_UNIT() ... MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#unit) ...)
     * After tokenisation: feature = ["LENGTH_MEASURE_WITH_UNIT","MEASURE_REPRESENTATION_ITEM",
     *   "MEASURE_WITH_UNIT","LENGTH_MEASURE","0.2","unitRef","REPRESENTATION_ITEM","''"...]
     */
    /** Extract up to 2 numeric trim parameters from TRIMMED_CURVE feature tokens.
     *  Handles both inline PARAMETER_VALUE(x) and entity-ref (#n → PARAMETER_VALUE) forms. */
    private static List<Double> extractTrimParams(List<String> feature, Map<String, List<String>> stepDict) {
        List<Double> params = new ArrayList<>();
        for (int i = 3; i < feature.size() && params.size() < 2; i++) {
            String tok = feature.get(i);
            if (tok.isEmpty() || tok.startsWith(".") || tok.startsWith("'")) continue;
            if (tok.equals("T") || tok.equals("F") || tok.equals("$")) continue;
            if (tok.chars().allMatch(c -> Character.isLetter(c) || c == '_')) continue;
            try {
                String s = tok.endsWith(".") ? tok + "0" : tok;
                params.add(Double.parseDouble(s));
                continue;
            } catch (NumberFormatException ignored) {}
            // Try as entity ref → PARAMETER_VALUE entity
            double v = lookupMeasureValue(tok, stepDict);
            if (!Double.isNaN(v)) params.add(v);
        }
        return params;
    }

    static double lookupMeasureValue(String ref, Map<String, List<String>> stepDict) {
        List<String> f = stepDict.get(ref);
        if (f == null || f.isEmpty()) return Double.NaN;
        // Scan tokens for a numeric value that is NOT an entity ref
        for (int i = 1; i < f.size(); i++) {
            String tok = f.get(i);
            if (tok.isEmpty() || tok.startsWith("'") || tok.equals("$")
                    || tok.startsWith(".") || tok.chars().allMatch(Character::isLetter)) continue;
            try {
                String s = tok.endsWith(".") ? tok + "0" : tok;
                return Double.parseDouble(s);
            } catch (NumberFormatException ignored) {}
        }
        return Double.NaN;
    }

    /**
     * Returns the last all-caps token in a feature list that looks like a STEP entity type name
     * (all uppercase letters, underscores, not a boolean .T./.F. or a ref).
     * Used to find the concrete subtype inside a complex GEOMETRIC_TOLERANCE entity.
     */
    private static String lastTypeToken(List<String> feature) {
        String result = null;
        for (int i = feature.size() - 1; i >= 1; i--) {
            String tok = feature.get(i);
            if (tok.matches("[A-Z][A-Z_]+") && !tok.equals("T") && !tok.equals("F")) {
                result = tok;
                break;
            }
        }
        return result;
    }

    /** Returns the last quoted string token ('...') stripped of quotes, or null if none. */
    private static String lastQuotedToken(List<String> feature) {
        for (int i = feature.size() - 1; i >= 1; i--) {
            String tok = feature.get(i);
            if (tok.startsWith("'") && tok.endsWith("'") && tok.length() > 1)
                return tok.substring(1, tok.length() - 1);
        }
        return null;
    }

    /** Strips surrounding single quotes from a STEP name token. */
    private static String stripQuotes(String tok) {
        if (tok == null) return "";
        String t = tok.trim();
        if (t.startsWith("'") && t.endsWith("'") && t.length() >= 2)
            return t.substring(1, t.length() - 1);
        return t;
    }

    /**
     * Returns the first entity-ref token that appears after a boolean (.T./.F.) token.
     * Used to extract the datum ref from DATUM_REFERENCE_COMPARTMENT.
     */
    private static String findFirstEntityRefAfterBool(List<String> feature) {
        boolean pastBool = false;
        for (int i = 1; i < feature.size(); i++) {
            String tok = feature.get(i);
            if (tok.equals(".T.") || tok.equals(".F.")) pastBool = true;
            else if (pastBool && tok.matches("\\d+")) return tok;
        }
        return null;
    }

    /** Returns true if tok is a pure-integer string and exists as a key in stepDict. */
    private static boolean isEntityRefByValue(String tok, Map<String, List<String>> stepDict) {
        if (tok == null || !tok.matches("\\d+")) return false;
        return stepDict.containsKey(tok);
    }

    /** Maps a STEP TOLERANCE_ZONE_FORM 'name' string to a pmi:ToleranceZoneForm individual. */
    private static String mapToleranceZoneForm(String label) {
        if (label == null) return null;
        String s = label.toLowerCase().replaceAll("\\s+", " ").trim();
        if (s.contains("cylindrical") || s.contains("circular")) return "CylindricalZoneForm";
        if (s.contains("spherical"))                             return "SphericalZoneForm";
        if (s.contains("between parallel plane"))                return "BetweenParallelPlanesZoneForm";
        if (s.contains("between parallel line"))                 return "BetweenParallelLinesZoneForm";
        if (s.contains("planar"))                                return "PlanarZoneForm";
        return null;
    }

    /**
     * Maps a STEP geometric-tolerance modifier token (e.g. ".MAXIMUM_MATERIAL_REQUIREMENT.")
     * to a pmi:MaterialConditionModifier individual name, or null for non-MMC/LMC/RFS tokens.
     */
    private static String mapMaterialConditionModifier(String tok) {
        if (tok == null) return null;
        String t = tok.replace(".", "").trim();
        return switch (t) {
            case "MAXIMUM_MATERIAL_REQUIREMENT" -> "MaximumMaterialCondition";
            case "LEAST_MATERIAL_REQUIREMENT"   -> "LeastMaterialCondition";
            default                              -> null;
        };
    }

    /** Same enumeration but the individuals are on the datum side (MMB/LMB). */
    private static String mapMaterialBoundaryModifier(String tok) {
        if (tok == null) return null;
        String t = tok.replace(".", "").trim();
        return switch (t) {
            case "MAXIMUM_MATERIAL_REQUIREMENT" -> "MaximumMaterialBoundary";
            case "LEAST_MATERIAL_REQUIREMENT"   -> "LeastMaterialBoundary";
            default                              -> null;
        };
    }

    // -----------------------------------------------------------------------
    // Geometry attribute (hasGeometry literal for CLOSED_SHELL)
    // -----------------------------------------------------------------------


    // -----------------------------------------------------------------------
    // Helpers
    // -----------------------------------------------------------------------

    static void triple(Model m, IRI graph, Resource s, IRI p, Value o) {
        if (s == null || o == null) return;
        m.add(s, p, o, graph);
    }

    private record DimensionSource(String kind,String name,String description,String relating,String related,
                                   String target,String angle,boolean angular,boolean directed) {}

    /** Source component fields, including complex inherited dimensions; no motion inference. */
    private static DimensionSource dimensionSource(StepUnitContext units,String id,List<String> flat) {
        var parts=units.sourcePmiParts(id);
        boolean angular=flat.contains("ANGULAR_LOCATION")||flat.contains("ANGULAR_SIZE");
        boolean directed=flat.contains("DIRECTED_DIMENSIONAL_LOCATION");
        String kind=angular?(flat.contains("ANGULAR_SIZE")?"ANGULAR_SIZE":"ANGULAR_LOCATION"):
                directed?"DIRECTED_DIMENSIONAL_LOCATION":safeGet(flat,0);
        boolean size=kind.equals("ANGULAR_SIZE")||kind.equals("DIMENSIONAL_SIZE");
        if(parts.isEmpty())return new DimensionSource(kind,
                stripQuotes(safeGet(flat,size?2:1)),size?"":optionalSourceDescription(safeGet(flat,2)),size?"":safeGet(flat,3),size?"":safeGet(flat,4),
                size?safeGet(flat,1):"",angular?safeGet(flat,size?3:5):"",angular,directed);
        String name="",description="",relating="",related="",target="",angle="";
        for(var part:parts){
            var a=part.args();String type=part.name();
            if(type.equals("SHAPE_ASPECT_RELATIONSHIP")&&a.size()==4){
                name=sourceString(a.get(0));description=sourceDescription(a.get(1));relating=sourceRef(a.get(2));related=sourceRef(a.get(3));
            }else if((type.equals("DIMENSIONAL_LOCATION")||type.equals("DIRECTED_DIMENSIONAL_LOCATION")||type.equals("ANGULAR_LOCATION"))&&a.size()>=4){
                name=sourceString(a.get(0));description=sourceDescription(a.get(1));relating=sourceRef(a.get(2));related=sourceRef(a.get(3));
            }else if((type.equals("DIMENSIONAL_SIZE")||type.equals("ANGULAR_SIZE"))&&a.size()>=2){
                target=sourceRef(a.get(0));name=sourceString(a.get(1));
            }
            if(type.equals("ANGULAR_LOCATION")||type.equals("ANGULAR_SIZE"))
                for(var value:a)if(value instanceof StepUnitContext.Enm e)angle="."+e.name()+".";
        }
        return new DimensionSource(kind,name,description,relating,related,target,angle,angular,directed);
    }
    private static String optionalSourceDescription(String value){return value==null||value.equals("$")?"":stripQuotes(value);}
    private static String sourceDescription(StepUnitContext.Value value){
        return value instanceof StepUnitContext.Str s?s.text():value instanceof StepUnitContext.Omitted?"":"UNSUPPORTED_SOURCE_DESCRIPTION: "+value;
    }
    private static String sourceRef(StepUnitContext.Value v){return v instanceof StepUnitContext.Ref r?r.id():"";}
    private static String sourceString(StepUnitContext.Value v){return v instanceof StepUnitContext.Str s?s.text():"";}

    private static void emitNumericMeasure(Model m, IRI graph, Resource owner,
            String propertyLocal, String valueClassLocal, double value) {
        IRI measure = iri(owner.stringValue() + "_" + propertyLocal + "Value");
        triple(m, graph, owner, iri(NS_PMI + propertyLocal), measure);
        triple(m, graph, measure, RDF.TYPE, iri(NS_PMI + valueClassLocal));
        triple(m, graph, measure, iri(NS_PMI + "numericValue"), VF.createLiteral(value));
    }

    static IRI     iri(String uri) { return VF.createIRI(uri); }
    static Literal lit(String val) { return VF.createLiteral(val != null ? val : ""); }

    private static String safeGet(List<String> list, int idx) {
        return (idx < list.size()) ? list.get(idx) : "";
    }

    /**
     * Convert STEP orientation token ({@code .T.} / {@code .F.}) to the string
     * {@code "True"} / {@code "False"} used in the brep ontology.
     */
    private static String orientBool(String val) {
        if (val == null) return "True";
        return (val.equals(".T.") || val.equalsIgnoreCase("true") || val.equals("1"))
               ? "True" : "False";
    }

    /** Ensure radius strings like {@code "5."} become {@code "5.0"} for valid xsd:double. */
    private static String normalizeRadius(String r) {
        if (r != null && r.endsWith(".")) return r + "0";
        return r != null ? r : "0.0";
    }

    /** Ensure coordinate strings like {@code "1."} become {@code "1.0"} for valid xsd:double. */
    private static String normalizeCoord(String c) {
        if (c != null && c.endsWith(".")) return c + "0";
        return c != null ? c : "0.0";
    }

    /**
     * Multiply a raw STEP length literal by the mm conversion factor and format
     * it as a valid xsd:double string. When factor == 1.0 (mm/SI file) this is
     * a no-op except for trailing-dot normalisation. Numeric values and the
     * scaled result must be finite; unknown values must not become zero.
     */
    private static String scaleLength(String raw, double factorMm) {
        if (raw == null || !Double.isFinite(factorMm) || factorMm <= 0)
            throw new IllegalArgumentException("Missing length or invalid length factor");
        double v = Double.parseDouble(raw), scaled = v * factorMm;
        if (!Double.isFinite(v) || !Double.isFinite(scaled) || (v != 0.0 && scaled == 0.0)
                || (v == 0.0 && new java.math.BigDecimal(raw).signum() != 0))
            throw new IllegalArgumentException("Nonfinite or unrepresentable normalized length " + raw);
        return factorMm == 1.0 ? normalizeCoord(raw) : Double.toString(scaled);
    }

    /** Preserve the ISO selected spindle-torus portion; never infer a missing selection. */
    private static void validateDegenerateToroidalSurface(String key, List<String> feature,
            Map<String, List<String>> stepDict) {
        String prefix = "DEGENERATE_TOROIDAL_SURFACE #" + key + ": ";
        if (feature.size() != 6 || !(feature.get(5).equals(".T.") || feature.get(5).equals(".F.")))
            throw new IllegalArgumentException(prefix + "requires placement, two radii and select_outer .T. or .F.");
        List<String> placement = stepDict.get(feature.get(2));
        if (placement == null || placement.isEmpty() || !placement.get(0).equals("AXIS2_PLACEMENT_3D"))
            throw new IllegalArgumentException(prefix + "requires an AXIS2_PLACEMENT_3D");
        try {
            double major = Double.parseDouble(feature.get(3));
            double minor = Double.parseDouble(feature.get(4));
            if (!Double.isFinite(major) || !Double.isFinite(minor) || major <= 0 || minor <= major)
                throw new IllegalArgumentException(prefix + "requires finite radii with 0 < major_radius < minor_radius");
        } catch (NumberFormatException e) {
            throw new IllegalArgumentException(prefix + "invalid radius", e);
        }
    }

    /**
     * Raw length literal of instance {@code key} in mm, using that instance's
     * unit context. Returns null (value omitted, use recorded) when the unit
     * is unresolved.
     */
    private static String scaledLength(StepUnitContext units, String key, String raw) {
        StepUnitContext.Factor f = units.length(key);
        if (!f.resolved()) {
            units.recordUnavailable(key, "length", f);
            return null;
        }
        try {
            return scaleLength(raw, f.value());
        } catch (IllegalArgumentException e) {
            units.recordUnavailable(key, "length", new StepUnitContext.Factor(
                    StepUnitContext.Status.UNSUPPORTED, Double.NaN, e.getMessage()));
            return null;
        }
    }

    /** Common production/evaluation normalization, including source-ID failure diagnostics. */
    public static String normalizedLengthValue(StepUnitContext units, String sourceId, String raw) {
        return scaledLength(units, sourceId, raw);
    }

    /** Common production/evaluation plane-angle normalization to radians. */
    public static String normalizedAngleValue(StepUnitContext units, String sourceId, String raw) {
        return scaledAngle(units, sourceId, raw);
    }

    /** Raw plane-angle literal of instance {@code key} in radians; null when unresolved or non-numeric. */
    private static String scaledAngle(StepUnitContext units, String key, String raw) {
        StepUnitContext.Factor f = units.angle(key);
        if (!f.resolved()) {
            units.recordUnavailable(key, "plane angle", f);
            return null;
        }
        try {
            double v = Double.parseDouble(raw.endsWith(".") ? raw + "0" : raw);
            double scaled = v * f.value();
            if (!Double.isFinite(v) || !Double.isFinite(scaled) || (v != 0.0 && scaled == 0.0)
                    || (v == 0.0 && new java.math.BigDecimal(raw).signum() != 0))
                throw new IllegalArgumentException("Nonfinite or unrepresentable normalized angle " + raw);
            return String.valueOf(scaled);
        } catch (IllegalArgumentException | NullPointerException e) {
            units.recordUnavailable(key, "plane angle", new StepUnitContext.Factor(
                    StepUnitContext.Status.UNSUPPORTED, Double.NaN, "non-numeric value " + raw));
            return null;
        }
    }

    private static Literal doubleLiteral(String v) { return v == null ? null : VF.createLiteral(v, XSD.DOUBLE); }

    private static Literal stringLiteral(String v) { return v == null ? null : lit(v); }

    private static boolean isEntityRef(String tok, Set<String> keys) {
        if (tok == null || tok.isEmpty()) return false;
        for (char c : tok.toCharArray()) if (!Character.isDigit(c)) return false;
        return keys.contains(tok);
    }

    private static String baseName(File f) {
        String name = f.getName();
        int dot = name.lastIndexOf('.');
        String base = (dot > 0) ? name.substring(0, dot) : name;
        String lower = base.toLowerCase();
        if (lower.endsWith("_sldprt")) base = base.substring(0, base.length() - "_sldprt".length());
        else if (lower.endsWith("_sldasm")) base = base.substring(0, base.length() - "_sldasm".length());
        return base;
    }

    /** Quote raw model-name data once, before RDF serialization and literal encoding.
     * Existing valid fragment characters retain their spelling. In particular,
     * a literal "%20" in a filename must remain distinct from a filename space.
     * STEP and JT share this boundary; consumers use the emitted graph term.
     */
    static IRI modelGraph(String rawName) {
        try {
            String fragment = new java.net.URI(null, null, rawName).getRawFragment();
            return VF.createIRI(NS_GRAPH_BASE + fragment);
        } catch (java.net.URISyntaxException e) {
            throw new IllegalArgumentException("Invalid raw model name", e);
        }
    }

    public static void main(String[] args) throws Exception {
        if (args.length < 2 || args.length>3 || (args.length==3 && !args[2].startsWith("--tolerance-context="))) {
            System.err.println("Usage: StepToRdfConverter <input.stp> <output.trig> [--tolerance-context=policy.json]");
            System.exit(1);
        }
        var context=args.length==3?java.nio.file.Path.of(args[2].substring("--tolerance-context=".length())):null;
        convert(new File(args[0]), new File(args[1]),null,context);
    }
}
