package com.example.occ;

import com.fasterxml.jackson.databind.*;
import com.fasterxml.jackson.core.JsonFactory;
import com.fasterxml.jackson.core.StreamReadConstraints;
import com.fasterxml.jackson.databind.node.ObjectNode;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.*;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import org.eclipse.rdf4j.rio.*;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.*;
import java.util.zip.*;

/** Source-neutral ontology dataset. Creating a literal does not initialize OCCT. */
public final class BrepLiteral {
    public static final String B="http://www.example.org/BrepPMIOnt/brep#";
    public static final IRI DATATYPE=iri("BrepLiteral"),HAS_GEOMETRY=iri("hasGeometry");
    private static final ValueFactory VF=SimpleValueFactory.getInstance();
    private static final ObjectMapper JSON=new ObjectMapper();
    public static final String PROFILE="ontology-brep-geometry-2";
    private static final int MAX_ARRAY_LENGTH=Integer.MAX_VALUE-8;
    private record Limits(int envelopeChars,int compressedBytes,long datasetBytes){
        static Limits configured(){return new Limits((int)limit("maxEnvelopeChars",1024L*1024*1024,MAX_ARRAY_LENGTH),(int)limit("maxCompressedBytes",512L*1024*1024,MAX_ARRAY_LENGTH),limit("maxDatasetBytes",1024L*1024*1024,Long.MAX_VALUE-1));}
        private static long limit(String name,long fallback,long maximum){
            String property="brep.geometryLiteral."+name,value=System.getProperty(property);
            if(value==null)return fallback;
            try{long result=Long.parseLong(value);if(result>0&&result<=maximum)return result;}
            catch(NumberFormatException ignored){}
            throw new IllegalArgumentException(property+" must be an integer from 1 to "+maximum);
        }
    }
    private static final class DatasetBoundExceeded extends IOException {
        DatasetBoundExceeded(){super("Geometry dataset exceeds configured bound");}
    }
    /** Counts expanded bytes without retaining a second, full uncompressed dataset. */
    private static final class DatasetInputStream extends FilterInputStream {
        private final long limit;
        private long count;
        DatasetInputStream(InputStream input,long limit){super(input);this.limit=limit;}
        private void counted(int size)throws DatasetBoundExceeded{if(size>0){count+=size;if(count>limit)throw new DatasetBoundExceeded();}}
        @Override public int read()throws IOException{int value=in.read();if(value>=0)counted(1);return value;}
        @Override public int read(byte[] bytes,int offset,int length)throws IOException{int size=in.read(bytes,offset,(int)Math.min(length,limit-count+1));counted(size);return size;}
        @Override public long skip(long size)throws IOException{long skipped=in.skip(Math.min(Math.max(0,size),limit-count));count+=skipped;return skipped;}
        @Override public boolean markSupported(){return false;}
        @Override public void reset()throws IOException{throw new IOException("Mark/reset not supported");}
    }
    private BrepLiteral(){}
    public static IRI iri(String local){return SimpleValueFactory.getInstance().createIRI(B+local);}
    public record Decoded(IRI graph,Model model,Map<String,List<String>> aliases){}
    public static boolean isGeometry(Value v){return v instanceof Literal l&&l.getDatatype().equals(DATATYPE);}
    public static String key(Literal literal){
        if(!literal.getDatatype().equals(DATATYPE))throw new IllegalArgumentException("Expected brep:BrepLiteral; regenerate legacy source-specific literals from normalized RDF");
        try{return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(literal.getLabel().getBytes(StandardCharsets.UTF_8)));}
        catch(java.security.NoSuchAlgorithmException impossible){throw new AssertionError(impossible);}
    }
    /** A digest is reusable only together with the immutable literal validated here.
     * Package-private: callers cannot supply an unrelated digest or skip payload checks. */
    static final class ValidatedLiteral {
        final Literal literal;
        final String key;
        private ValidatedLiteral(Literal literal){this.literal=literal;this.key=BrepLiteral.key(literal);}
    }
    static ValidatedLiteral validateForConstruction(Literal literal){return new ValidatedLiteral(literal);}
    /** Canonicalizes normalized RDF in place and serializes only surviving definitions. */
    public static Literal encode(Model input,IRI graph){
        com.example.pipeline.StructuralDeduplicator.apply(input,graph);
        Set<Resource> serializations=new HashSet<>(input.filter(null,iri("hasSerialization"),null,graph).objects().stream().filter(Resource.class::isInstance).map(Resource.class::cast).toList());
        try{
            ByteArrayOutputStream packed=new ByteArrayOutputStream();
            try(GZIPOutputStream zip=new GZIPOutputStream(packed)){
                RDFWriter writer=Rio.createWriter(RDFFormat.TRIG,zip);
                writer.set(org.eclipse.rdf4j.rio.helpers.BasicWriterSettings.PRETTY_PRINT,false);
                writer.set(org.eclipse.rdf4j.rio.helpers.BasicWriterSettings.INLINE_BLANK_NODES,false);
                writer.startRDF();writer.handleNamespace("brep",B);writer.handleNamespace("rdf",RDF.NAMESPACE);
                for(Statement st:input){
                    if(st.getPredicate().equals(HAS_GEOMETRY)||st.getPredicate().equals(iri("hasToleranceSubgraphMembers"))||st.getPredicate().equals(iri("hasSourceStep")))continue;
                    if(graph.equals(st.getContext())||serializations.contains(st.getContext()))writer.handleStatement(st);
                }
                writer.endRDF();
            }
            ObjectNode envelope=JSON.createObjectNode();envelope.put("@type",B+"GeometryDataset");envelope.put(B+"geometryProfile",PROFILE);
            envelope.put(B+"modelGraph",graph.stringValue());envelope.put(B+"geometryEncoding","application/trig+gzip;base64");
            envelope.put(B+"geometryDataset",Base64.getEncoder().encodeToString(packed.toByteArray()));envelope.set(B+"sourceIdentifiers",JSON.createObjectNode());
            envelope.put(B+"geometryCanonicalization",input.filter(graph,iri("canonicalizationProfile"),null,graph)
                    .objects().iterator().next().stringValue());
            return VF.createLiteral(JSON.writeValueAsString(envelope),DATATYPE);
        }catch(IOException e){throw new IllegalArgumentException("Geometry serialization failed",e);}
    }
    /** Legacy source-compatibility overload. Version 2 deliberately retains no discarded-ID aliases. */
    @Deprecated public static Literal encode(Model input,IRI graph,Map<String,? extends Collection<String>> ignored){return encode(input,graph);}
    public static Decoded decode(Literal literal){
        key(literal);
        return decodePayload(literal);
    }
    /** Reuses only datatype/digest validation; all payload validation still runs below. */
    static Decoded decode(ValidatedLiteral literal){return decodePayload(literal.literal);}
    private static Decoded decodePayload(Literal literal){
        try{
            Limits limits=Limits.configured();
            if(literal.getLabel().length()>limits.envelopeChars)throw new IllegalArgumentException("Geometry literal envelope exceeds configured bound");
            JsonFactory factory=JSON.getFactory().copy();factory.setStreamReadConstraints(StreamReadConstraints.builder().maxStringLength(limits.envelopeChars).build());
            JsonNode root;try(var parser=factory.createParser(literal.getLabel())){root=JSON.readTree(parser);}
            if(!root.path("@type").asText().equals(B+"GeometryDataset")||!Set.of(PROFILE,"ontology-brep-geometry-1").contains(root.path(B+"geometryProfile").asText())||!root.path(B+"geometryEncoding").asText().equals("application/trig+gzip;base64"))throw new IllegalArgumentException("Unsupported geometry profile/encoding");
            String encoded=root.path(B+"geometryDataset").asText();long packedSize=encoded.length()*6L/8;
            for(int index=encoded.length()-1;index>=Math.max(0,encoded.length()-2)&&encoded.charAt(index)=='=';index--)packedSize--;
            if(packedSize>limits.compressedBytes)throw new IllegalArgumentException("Compressed geometry dataset exceeds configured bound");
            byte[] zipped=Base64.getDecoder().decode(encoded);
            if(zipped.length>limits.compressedBytes)throw new IllegalArgumentException("Compressed geometry dataset exceeds configured bound");
            Model model;try(var stream=new DatasetInputStream(new GZIPInputStream(new ByteArrayInputStream(zipped)),limits.datasetBytes)){model=Rio.parse(stream,"",RDFFormat.TRIG);}
            IRI graph=VF.createIRI(root.path(B+"modelGraph").asText());
            if(model.filter(null,RDF.TYPE,null,graph).isEmpty())throw new IllegalArgumentException("Geometry model graph is absent");
            Map<String,List<String>> aliases=new LinkedHashMap<>();JsonNode names=root.path(B+"sourceIdentifiers");
            for(var it=names.fields();it.hasNext();){var e=it.next();if(!e.getValue().isArray())throw new IllegalArgumentException("Source aliases must be arrays");List<String> ids=new ArrayList<>();for(JsonNode id:e.getValue()){if(!id.isTextual())throw new IllegalArgumentException("Malformed source ID alias");ids.add(id.asText());}aliases.put(e.getKey(),List.copyOf(ids));}
            if(root.path(B+"geometryProfile").asText().equals(PROFILE)){
                String profile=root.path(B+"geometryCanonicalization").asText();
                if(!aliases.isEmpty() || !Set.of(com.example.pipeline.StructuralDeduplicator.LEGACY_PROFILE,
                        com.example.pipeline.StructuralDeduplicator.PROFILE).contains(profile))
                    throw new IllegalArgumentException("Version 2 requires canonical definitions without discarded-ID aliases");
                var stored=model.filter(graph,iri("canonicalizationProfile"),null,graph).objects();
                if ((!stored.isEmpty() || profile.equals(com.example.pipeline.StructuralDeduplicator.PROFILE))
                        && !stored.equals(Set.of(VF.createLiteral(profile))))
                    throw new IllegalArgumentException("Conflicting canonicalization profiles in geometry literal");
            }
            return new Decoded(graph,model,Map.copyOf(aliases));
        }catch(IOException|RuntimeException e){
            for(Throwable cause=e;cause!=null;cause=cause.getCause())if(cause instanceof DatasetBoundExceeded)throw new IllegalArgumentException("Geometry dataset exceeds configured bound",e);
            if(e instanceof RuntimeException runtime)throw runtime;
            throw new IllegalArgumentException("Malformed geometry literal",e);
        }
    }
    /** One full model context is shared by its shell serializations; each is cached once per query. */
    public static void attach(Model model,IRI graph){
        Literal literal=encode(model,graph);Set<Resource> holders=new LinkedHashSet<>(model.filter(null,RDF.TYPE,iri("Serialization"),graph).subjects());
        IRI context=VF.createIRI(graph.stringValue()+"/geometry");holders.add(context);model.add(context,RDF.TYPE,iri("Serialization"),graph);
        model.add(graph,iri("hasSerialization"),context,graph);
        for(Resource holder:holders){model.remove(holder,HAS_GEOMETRY,null);model.add(holder,HAS_GEOMETRY,literal,graph);}
    }
    @Deprecated public static void attach(Model model,IRI graph,Map<String,? extends Collection<String>> ignored){attach(model,graph);}
}
