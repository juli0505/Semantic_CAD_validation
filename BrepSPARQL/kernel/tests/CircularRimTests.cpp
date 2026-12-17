#include "backend/ToleranceGeometry.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <Geom_Circle.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <gp_Cylinder.hxx>
#include <cmath>
#include <iostream>

int main(){
    int count=0,failures=0;
    auto check=[&](bool condition,const char* why){++count;if(!condition){++failures;std::cerr<<why<<'\n';}};
    for(double sweep:{2*std::acos(-1.0),std::acos(-1.0)/2}){
        GeometryObject face;face.id="cylinder";face.shape=BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(gp_Pnt(0,0,0),gp_Dir(0,0,1)),5),0,sweep,0,10).Face();
        SourceFaceBoundaries boundaries;TopTools_IndexedMapOfShape edges;TopExp::MapShapes(face.shape,TopAbs_EDGE,edges);
        for(int i=1;i<=edges.Extent();++i)boundaries[face.id].occurrences["edge"+QString::number(i)].append(TopoDS::Edge(edges(i)));
        auto result=toleranceCircularRims(face,boundaries);auto rims=result.value("rims").toArray();
        check(result.value("applicable").toBool(),"analytic cylinder rims are eligible");check(rims.size()==2,"two physical circular rims");
        for(const auto& item:rims){auto rim=item.toObject();
            check(std::abs(rim.value("arcSweepRad").toDouble()-sweep)<1e-14,"actual finite arc sweep");
            check(std::abs(rim.value("lengthMm").toDouble()-5*sweep)<1e-12,"actual circular edge length");}
        double dr=.1/sweep;
        auto moved=BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(gp_Pnt(0,0,0),gp_Dir(0,0,1)),5+dr),0,sweep,0,10).Face();
        TopTools_IndexedMapOfShape movedEdges;TopExp::MapShapes(moved,TopAbs_EDGE,movedEdges);
        for(int i=1;i<=movedEdges.Extent();++i)if(BRepAdaptor_Curve(TopoDS::Edge(movedEdges(i))).GetType()==GeomAbs_Circle){
            GProp_GProps p;BRepGProp::LinearProperties(movedEdges(i),p);check(std::abs(p.Mass()-5*sweep-.1)<1e-12,"independently rebuilt rim reaches physical length limit");}
        // A small 3D/chart discrepancy is retained in the conditional length
        // model, not rounded into an assertion that the carriers are identical.
        BRep_Builder builder;
        for(int i=1;i<=edges.Extent();++i){auto edge=TopoDS::Edge(edges(i));BRepAdaptor_Curve curve(edge);
            if(curve.GetType()==GeomAbs_Circle){Handle(Geom_Circle) c=new Geom_Circle(curve.Circle());c->SetRadius(5+1e-10);builder.UpdateEdge(edge,c,1e-7);}}
        auto conditional=toleranceCircularRims(face,boundaries).value("rims").toArray();
        check(conditional.size()==2,"ordinary-tolerance source/chart mismatch has a conditional fixed-UV law");
        for(const auto& item:conditional){auto row=item.toObject();
            check(row.value("correspondence").toString().startsWith("conditional"),"conditional correspondence explicitly named");
            check(std::abs(row.value("lengthMm").toDouble()-(5+1e-10)*sweep)<1e-12,"original 3D length retained");}
        for(int i=1;i<=edges.Extent();++i)builder.UpdateEdge(TopoDS::Edge(edges(i)),1e-4);
        check(!toleranceCircularRims(face,boundaries).value("applicable").toBool(),"padded conditional correspondence excluded");
        for(int i=1;i<=edges.Extent();++i){auto edge=TopoDS::Edge(edges(i));BRepAdaptor_Curve curve(edge);
            if(curve.GetType()==GeomAbs_Circle){Handle(Geom_Circle) c=new Geom_Circle(curve.Circle());c->SetRadius(5);builder.UpdateEdge(edge,c,1e-4);}}
        check(toleranceCircularRims(face,boundaries).value("rims").toArray().size()==2,"large stored tolerance does not invalidate exact analytic circle law");
        boundaries[face.id].complete=false;
        check(!toleranceCircularRims(face,boundaries).value("applicable").toBool(),"incomplete provenance does not receive a rim law");
    }
    std::cout<<count<<" assertions, "<<failures<<" failures\n";return failures?1:0;
}
