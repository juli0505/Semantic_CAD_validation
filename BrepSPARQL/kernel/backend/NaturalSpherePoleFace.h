#include <TopoDS_Edge.hxx>
#pragma once
#include <Geom_SphericalSurface.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools_ReShape.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <Precision.hxx>
#include <array>
#include <cmath>
#include <stdexcept>

// Exactly two explicit, opposite poles certify the full natural spherical
// domain. Keep the original source vertices in its collapsed edges and seam.
inline TopoDS_Face makeNaturalSpherePoleFace(const Handle(Geom_Surface)& support,
                                             const std::array<TopoDS_Vertex,2>& vertices) {
    const auto sphere=Handle(Geom_SphericalSurface)::DownCast(support);
    if(sphere.IsNull())throw std::runtime_error("UnsupportedGeometry: two point bounds require spherical support");
    if(vertices[0].IsNull()||vertices[1].IsNull()||vertices[0].IsSame(vertices[1]))
        throw std::runtime_error("InvalidGeometry: natural sphere requires two distinct source pole vertices");
    const std::array<gp_Pnt,2> poles={sphere->Value(0,-M_PI/2),sphere->Value(0,M_PI/2)};
    std::array<TopoDS_Vertex,2> ordered;
    for(const auto& v:vertices){
        const double tolerance=BRep_Tool::Tolerance(v);
        const auto point=BRep_Tool::Pnt(v);
        const double south=point.Distance(poles[0]),north=point.Distance(poles[1]);
        if(!std::isfinite(tolerance)||tolerance<0||!std::isfinite(south)||!std::isfinite(north)
            ||(south<=tolerance)==(north<=tolerance))
            throw std::runtime_error("InvalidGeometry: source vertex is not a unique natural sphere pole");
        auto& selected=ordered[south<=tolerance?0:1];
        if(!selected.IsNull())throw std::runtime_error("InvalidGeometry: natural sphere point bounds repeat the same pole");
        selected=v;
    }
    BRepBuilderAPI_MakeFace natural(sphere,Precision::Confusion());
    if(!natural.IsDone())throw std::runtime_error("UnavailableGeometry: natural sphere construction failed");
    TopTools_IndexedMapOfShape generated;TopExp::MapShapes(natural.Face(),TopAbs_VERTEX,generated);
    if(generated.Extent()!=2)throw std::runtime_error("UnsupportedGeometry: natural sphere did not have two collapsed pole vertices");
    Handle(BRepTools_ReShape) context=new BRepTools_ReShape;
    std::array<bool,2> used={false,false};
    for(int i=1;i<=generated.Extent();++i){
        auto v=TopoDS::Vertex(generated(i));const auto point=BRep_Tool::Pnt(v);
        const int index=point.Distance(poles[0])<point.Distance(poles[1])?0:1;
        if(used[index]||point.Distance(poles[index])>BRep_Tool::Tolerance(v))
            throw std::runtime_error("UnsupportedGeometry: generated spherical pole correspondence failed");
        used[index]=true;context->Replace(v,ordered[index].Oriented(v.Orientation()));
    }
    auto face=TopoDS::Face(context->Apply(natural.Face()));
    BRep_Builder builder;
    // Set endpoint parameters on the unchanged analytic edge curves/pcurves.
    // BRepTools_ReShape preserves their ranges; ShapeBuild_ReShape also adjusts
    // ranges from replacement vertices, which is inappropriate here.
    for(TopExp_Explorer edges(face,TopAbs_EDGE);edges.More();edges.Next()){
        const auto edge=TopoDS::Edge(edges.Current().Oriented(TopAbs_FORWARD));
        double first,last;BRep_Tool::Range(edge,face,first,last);
        TopoDS_Vertex start,end;TopExp::Vertices(edge,start,end);
        builder.UpdateVertex(start,first,edge,face,BRep_Tool::Tolerance(start));
        builder.UpdateVertex(end,last,edge,face,BRep_Tool::Tolerance(end));
        if(!BRep_Tool::Degenerated(edge)){
            builder.UpdateVertex(start,first,edge,BRep_Tool::Tolerance(start));
            builder.UpdateVertex(end,last,edge,BRep_Tool::Tolerance(end));
        }
    }
    TopoDS_Shell shell;builder.MakeShell(shell);builder.Add(shell,face);
    if(!BRep_Tool::IsClosed(shell)||!BRepCheck_Analyzer(shell).IsValid())
        throw std::runtime_error("InvalidGeometry: source poles do not form a valid closed natural sphere");
    TopTools_IndexedMapOfShape retained;TopExp::MapShapes(face,TopAbs_VERTEX,retained);
    if(!retained.Contains(vertices[0])||!retained.Contains(vertices[1]))
        throw std::runtime_error("UnavailableGeometry: natural sphere lost an explicit source pole");
    return face;
}
