package com.example.functions;

import com.example.occ.BrepLiteral;
import com.example.pipeline.StructuralDeduplicator;
import org.eclipse.rdf4j.model.*;
import org.eclipse.rdf4j.model.impl.*;
import org.eclipse.rdf4j.model.vocabulary.RDF;
import java.util.*;

/** Explicit normalized ontology fixture: 10 x 8 x 6 mm box, plus analytic carriers.
 * Faces share the same edge definitions. No native handles or alternate builder. */
final class AnalyticGeometryFixture {
    static final ValueFactory V=SimpleValueFactory.getInstance();
    static final String N="http://example.org/function-methods#";
    final IRI graph=V.createIRI(N+"model");
    final Model model=new LinkedHashModel();
    final Map<String,IRI> roles=new LinkedHashMap<>();
    final Literal geometry;
    private int serial;
    private final Map<String,IRI> directions=new HashMap<>();
    private final Map<String,IRI> edges=new HashMap<>();
    private final double[][] xyz={{0,0,0},{10,0,0},{10,8,0},{0,8,0},{0,0,6},{10,0,6},{10,8,6},{0,8,6},
            {0,0,20},{5,0,20},{10,0,20},{0,8,20},{5,8,20},{10,8,20},
            {30,0,0},{32,0,0},{32,1,0},{31,1,0},{31,2,0},{30,2,0},
            {30,0,1},{32,0,1},{32,1,1},{31,1,1},{31,2,1},{30,2,1}};
    private final IRI[] points=new IRI[xyz.length],vertices=new IRI[xyz.length];
    IRI node(String type){IRI r=V.createIRI(N+"n"+(++serial));model.add(r,RDF.TYPE,BrepLiteral.iri(type),graph);add(r,"serializationID",V.createLiteral(Integer.toString(serial)));return r;}
    void add(Resource s,String p,Value o){model.add(s,BrepLiteral.iri(p),o,graph);}
    void measure(IRI s,String p,double value){IRI v=node("RealValue");add(v,"value",V.createLiteral(value));add(s,p,v);}
    IRI point(double x,double y,double z){IRI p=node("Point");measure(p,"hasX",x);measure(p,"hasY",y);measure(p,"hasZ",z);return p;}
    IRI direction(double x,double y,double z){String key=x+","+y+","+z;return directions.computeIfAbsent(key,k->{IRI d=node("Direction");add(d,"dx",V.createLiteral(x));add(d,"dy",V.createLiteral(y));add(d,"dz",V.createLiteral(z));return d;});}
    IRI placement(IRI p,IRI axis,IRI ref){IRI a=node("Placement");add(a,"hasLocation",p);add(a,"hasAxis",axis);add(a,"hasRefDirection",ref);return a;}
    IRI edge(int a,int b){int low=Math.min(a,b),high=Math.max(a,b);return edges.computeIfAbsent(low+":"+high,k->{
        IRI vector=node("Vector");double[] u=xyz[low],v=xyz[high];add(vector,"hasDirection",direction(v[0]-u[0],v[1]-u[1],v[2]-u[2]));add(vector,"magnitude",V.createLiteral(1.0));
        IRI line=node("Line");add(line,"hasOriginPoint",points[low]);add(line,"hasLineVector",vector);
        IRI e=node("Edge");add(e,"startVertex",vertices[low]);add(e,"endVertex",vertices[high]);add(e,"hasEdgeCurve",line);add(e,"orientation",V.createLiteral(true));return e;
    });}
    IRI face(String name,int[] order,double[] normal){
        IRI loop=node("EdgeLoop");roles.put(name+"Loop",loop);List<String> ordered=new ArrayList<>();
        for(int i=0;i<order.length;i++){int a=order[i],b=order[(i+1)%order.length];IRI oe=node("OrientedEdge");add(oe,"refersToEdge",edge(a,b));add(oe,"orientation",V.createLiteral(a<b));add(loop,"hasOrientedEdge",oe);ordered.add(oe.getLocalName());}
        add(loop,"edgeOrder",V.createLiteral(ordered.toString()));IRI bound=node("FaceBound");add(bound,"hasLoop",loop);add(bound,"orientation",V.createLiteral(true));
        double[] u=xyz[order[0]],v=xyz[order[1]];IRI plane=node("Plane");add(plane,"hasPlacement",placement(points[order[0]],direction(normal[0],normal[1],normal[2]),direction(v[0]-u[0],v[1]-u[1],v[2]-u[2])));
        IRI face=node("Face");add(face,"hasSurface",plane);add(face,"hasOuterBound",bound);add(face,"orientation",V.createLiteral(true));roles.put(name,face);return face;
    }
    enum Variant { STANDARD, TILTED_PROJECTION, SAME_EDGE_TRAVERSAL }
    AnalyticGeometryFixture(){ this(Variant.STANDARD); }
    AnalyticGeometryFixture(Variant variant){ this(variant, 0, 0); }
    AnalyticGeometryFixture(Variant variant, double bottomShift, double topShift){
        for (int i = 0; i < 8; i++) xyz[i][2] += i < 4 ? bottomShift : topShift;
        double slope=variant==Variant.TILTED_PROJECTION?5e-13:0;
        if(variant==Variant.TILTED_PROJECTION){
            for(int i=0;i<8;i++) xyz[i][2]-=1e9;
            for(int i=8;i<14;i++){
                xyz[i][2]=-slope*xyz[i][0];
                xyz[i][0]+=10.00025;
            }
        }
        model.add(graph,RDF.TYPE,BrepLiteral.iri("GeometryDataset"),graph);
        roles.put("root",graph);
        for(int i=0;i<xyz.length;i++){points[i]=point(xyz[i][0],xyz[i][1],xyz[i][2]);vertices[i]=node("Vertex");add(vertices[i],"hasVertexPoint",points[i]);}
        IRI shell=node("ClosedShell");
        add(shell,"hasFace",face("bottom",new int[]{0,3,2,1},new double[]{0,0,-1}));
        add(shell,"hasFace",face("top",new int[]{4,5,6,7},new double[]{0,0,1}));
        add(shell,"hasFace",face("front",new int[]{0,1,5,4},new double[]{0,-1,0}));
        add(shell,"hasFace",face("back",new int[]{3,7,6,2},new double[]{0,1,0}));
        add(shell,"hasFace",face("left",new int[]{0,4,7,3},new double[]{-1,0,0}));
        add(shell,"hasFace",face("right",new int[]{1,2,6,5},new double[]{1,0,0}));
        IRI solid=node("Solid");add(solid,"hasShell",shell);roles.put("solid",solid);roles.put("shell",shell);
        IRI flatShell=node("OpenShell");roles.put("flatShell",flatShell);add(flatShell,"hasFace",face("flatA",new int[]{8,9,12,11},new double[]{slope,0,1}));add(flatShell,"hasFace",face("flatB",new int[]{9,10,13,12},new double[]{slope,0,1}));
        if(variant==Variant.SAME_EDGE_TRAVERSAL){
            IRI sheet=node("OpenShell");
            add(sheet,"hasFace",face("triangle",new int[]{8,9,11},new double[]{0,0,1}));
        }
        IRI lShell=node("ClosedShell");add(lShell,"hasFace",face("lBottom",new int[]{14,19,18,17,16,15},new double[]{0,0,-1}));add(lShell,"hasFace",face("lTop",new int[]{20,21,22,23,24,25},new double[]{0,0,1}));
        for(int i=0;i<6;i++){int a=14+i,b=14+(i+1)%6;String name=i==2?"notchY":i==3?"notchX":"lSide"+i;add(lShell,"hasFace",face(name,new int[]{a,b,b+6,a+6},new double[]{xyz[b][1]-xyz[a][1],xyz[a][0]-xyz[b][0],0}));}
        IRI lSolid=node("Solid");add(lSolid,"hasShell",lShell);roles.put("lSolid",lSolid);
        roles.put("origin",points[0]);roles.put("p345",point(3,4,0));roles.put("inside",point(5,4,3));roles.put("outside",point(15,4,3));
        roles.put("edge01",edge(0,1));roles.put("edge03",edge(0,3));roles.put("edge47",edge(4,7));
        roles.put("dx",direction(1,0,0));roles.put("dz",direction(0,0,1));roles.put("d45",direction(1,1,0));roles.put("minusX",direction(-1,0,0));
        for(int i=0;i<3;i++){IRI c=node("Circle");add(c,"hasPlacement",placement(point(i==2?1:0,0,12+i*3),direction(0,0,1),direction(1,0,0)));measure(c,"hasRadius",i+1);roles.put("circle"+i,c);}
        IRI tilted=node("Circle");add(tilted,"hasPlacement",placement(point(0,0,12),direction(1,0,0),direction(0,1,0)));measure(tilted,"hasRadius",1);roles.put("circleTilted",tilted);
        var replacements=StructuralDeduplicator.apply(model,graph).replacements();roles.replaceAll((k,v)->(IRI)replacements.getOrDefault(v,v));
        geometry=BrepLiteral.encode(model,graph);
        // Role labels are query metadata outside the literal, not defining geometry.
        for(var role:roles.entrySet())model.add(role.getValue(),V.createIRI(N+"role"),V.createLiteral(role.getKey()),graph);
    }
}
