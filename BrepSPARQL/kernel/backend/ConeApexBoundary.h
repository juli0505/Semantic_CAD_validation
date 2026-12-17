#pragma once
#include <BRep_Tool.hxx>
#include <BRep_Builder.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BOPTools_AlgoTools.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <Precision.hxx>
#include <cmath>
#include <stdexcept>
#include <utility>

// A cone apex is one source point, although OCCT represents its periodic face
// boundary with a degenerate edge carrying a full-period PCurve. This private
// construction must never turn the source VertexLoop into a directional wire.
inline TopoDS_Wire makeConeApexBoundary(const TopoDS_Vertex& vertex,
    const TopoDS_Wire& outerWire, const TopoDS_Face& face,
    const Handle(Geom_Surface)& surface)
{
    auto cone = Handle(Geom_ConicalSurface)::DownCast(surface);
    if (cone.IsNull())
        throw std::runtime_error("UnsupportedGeometry: mixed VertexLoop requires a conical support");
    const double apexDistance=BRep_Tool::Pnt(vertex).Distance(cone->Apex());
    const double vertexTolerance=BRep_Tool::Tolerance(vertex);
    if (!std::isfinite(apexDistance)||!std::isfinite(vertexTolerance)||vertexTolerance<0||apexDistance>vertexTolerance)
        throw std::runtime_error("InvalidGeometry: mixed VertexLoop defining point is not the cone apex");
    const double apexV = -cone->RefRadius() / std::sin(cone->SemiAngle());
    const double period = cone->UPeriod();
    if (!std::isfinite(apexV) || !std::isfinite(period) || period <= 0)
        throw std::runtime_error("UnsupportedGeometry: cone apex parameters are not finite");

    // A connected, ordered rim may contain several source arcs. Retain every
    // occurrence; certify one constant-V turn instead of replacing their geometry.
    int occurrences=0;
    for(TopExp_Explorer ex(outerWire,TopAbs_EDGE);ex.More();ex.Next())++occurrences;
    if(!occurrences)throw std::runtime_error("UnsupportedGeometry: mixed VertexLoop outer boundary is empty");
    int visited=0;
    double winding=0, startU=0, endU=0, ringV=0;
    TopoDS_Vertex firstVertex, previousVertex;
    for(BRepTools_WireExplorer edges(outerWire,face);edges.More();edges.Next()){
        const auto edge=edges.Current();
        double first=0,last=0,curveFirst=0,curveLast=0;
        const auto pc=BRep_Tool::CurveOnSurface(edge,face,first,last);
        const auto curve=BRep_Tool::Curve(edge,curveFirst,curveLast);
        if(pc.IsNull()||curve.IsNull()
            || !std::isfinite(first)||!std::isfinite(last)||!std::isfinite(curveFirst)||!std::isfinite(curveLast)
            || !BRep_Tool::SameParameter(edge)||!BRep_Tool::SameRange(edge)
            || std::abs(first-curveFirst)>Precision::PConfusion()
            || std::abs(last-curveLast)>Precision::PConfusion()
            || GeomAdaptor_Curve(curve).GetType()!=GeomAbs_Circle
            || Geom2dAdaptor_Curve(pc).GetType()!=GeomAbs_Line)
            throw std::runtime_error("UnsupportedGeometry: mixed VertexLoop requires circular isoparametric rim arcs");
        auto p1=pc->Value(first),p2=pc->Value(last);
        if(edge.Orientation()==TopAbs_REVERSED)std::swap(p1,p2);
        else if(edge.Orientation()!=TopAbs_FORWARD)
            throw std::runtime_error("UnsupportedGeometry: cone rim edge has no directed occurrence");
        const double delta=p2.X()-p1.X();
        if(!std::isfinite(delta)||!std::isfinite(p1.Y())||!std::isfinite(p2.Y())
            || std::abs(delta)<=Precision::PConfusion()||std::abs(delta)>period+Precision::PConfusion()
            || std::abs(p2.Y()-p1.Y())>Precision::PConfusion())
            throw std::runtime_error("UnsupportedGeometry: cone rim arc is not a regular isocircle segment");
        const auto begin=TopExp::FirstVertex(edge,true),finish=TopExp::LastVertex(edge,true);
        if(begin.IsNull()||finish.IsNull())
            throw std::runtime_error("UnavailableGeometry: cone rim arc lacks source endpoints");
        if(!visited){startU=p1.X();endU=startU;ringV=p1.Y();firstVertex=begin;}
        else if(!previousVertex.IsSame(begin)||delta*winding<=0
            || std::abs(p1.Y()-ringV)>Precision::PConfusion()||std::abs(p2.Y()-ringV)>Precision::PConfusion())
            throw std::runtime_error("UnsupportedGeometry: cone rim is disconnected, backtracking or not one isocircle");
        // Independent periodic charts may differ by whole turns. Only a whole
        // period lift is allowed; never move a source endpoint or enlarge a gap.
        const double lifted=p1.X()+std::round((endU-p1.X())/period)*period;
        if(!std::isfinite(lifted)||std::abs(lifted-endU)>Precision::PConfusion())
            throw std::runtime_error("UnsupportedGeometry: cone rim has a parametric gap");
        endU=lifted+delta;winding+=delta;previousVertex=finish;++visited;
        double deviation=0,parameter=0;
        if(!BOPTools_AlgoTools::ComputeTolerance(face,edge,deviation,parameter)
            || !std::isfinite(deviation)||deviation>Precision::Confusion())
            throw std::runtime_error("UnsupportedGeometry: mixed VertexLoop outer support correspondence is not established");
    }
    const double ringRadius=cone->RefRadius()+ringV*std::sin(cone->SemiAngle());
    if(visited!=occurrences||!previousVertex.IsSame(firstVertex)
        || !std::isfinite(winding)||std::abs(std::abs(winding)-period)>Precision::PConfusion()
        || std::abs(ringV-apexV)<=Precision::PConfusion()||!std::isfinite(ringRadius)||ringRadius<=0)
        throw std::runtime_error("UnsupportedGeometry: cone rim must cover exactly one closed regular isocircle");
    const double retainedSide=(apexV-ringV)*winding;
    if(!std::isfinite(retainedSide)||retainedSide<=0)
        throw std::runtime_error("InvalidGeometry: mixed VertexLoop apex is outside the oriented retained side");

    BRep_Builder builder;
    TopoDS_Edge collapsed;
    builder.MakeEdge(collapsed);
    builder.Degenerated(collapsed, Standard_True);
    builder.Add(collapsed, vertex.Oriented(TopAbs_FORWARD));
    builder.Add(collapsed, vertex.Oriented(TopAbs_REVERSED));
    Handle(Geom2d_Line) apexCurve = new Geom2d_Line(
        gp_Pnt2d(endU, apexV), gp_Dir2d(winding > 0 ? -1 : 1, 0));
    builder.UpdateEdge(collapsed, apexCurve, face, Precision::Confusion());
    builder.Range(collapsed, face, 0, period);
    TopoDS_Wire wire;
    builder.MakeWire(wire);
    builder.Add(wire, collapsed);
    wire.Closed(Standard_True);
    return wire;
}
