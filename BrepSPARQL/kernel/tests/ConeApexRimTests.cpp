#include <ShapeBuild_ReShape.hxx>
#include <Geom_Circle.hxx>
#include "backend/ConeApexBoundary.h"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <ShapeFix_Face.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <gp_Circ.hxx>
#include <iostream>
#include <vector>
#include <string>
struct Fixture{
 Handle(Geom_ConicalSurface) cone;TopoDS_Face face;TopoDS_Wire wire;TopoDS_Vertex apex;std::vector<TopoDS_Edge> arcs;std::vector<TopoDS_Vertex> vertices;
 Fixture(int count,double angle,bool shifted=false){BRep_Builder b;gp_Ax3 ax(shifted?gp_Pnt(40,20,30):gp_Pnt(0,0,0),shifted?gp_Dir(1,2,3):gp_Dir(0,0,1));cone=new Geom_ConicalSurface(ax,angle,5);b.MakeFace(face,cone,Precision::Confusion());apex=BRepBuilderAPI_MakeVertex(cone->Apex()).Vertex();gp_Circ circle(gp_Ax2(ax.Location(),ax.Direction(),ax.XDirection()),5);
  for(int i=0;i<count;i++)vertices.push_back(BRepBuilderAPI_MakeVertex(cone->Value(2*M_PI*i/count,0)).Vertex());
  for(int i=0;i<count;i++){auto e=BRepBuilderAPI_MakeEdge(new Geom_Circle(circle),vertices[i],vertices[(i+1)%count],2*M_PI*i/count,2*M_PI*(i+1)/count).Edge();Handle(Geom2d_Line) pc=new Geom2d_Line(gp_Pnt2d(0,0),gp_Dir2d(1,0));b.UpdateEdge(e,pc,face,Precision::Confusion());arcs.push_back(e);}
  b.MakeWire(wire);if(angle>0){for(int i=count-1;i>=0;i--)b.Add(wire,arcs[i].Reversed());}else for(auto e:arcs)b.Add(wire,e);
 }
};
int main(){int checks=0;auto check=[&](bool v,const char* m){++checks;if(!v)throw std::runtime_error(m);};auto rejects=[&](auto fn,const char* m){bool rejected=false;try{fn();}catch(const std::exception&){rejected=true;}check(rejected,m);};
 for(int n:{1,2,6,12})for(double angle:{M_PI/4,-M_PI/4})for(bool shifted:{false,true}){
  Fixture x(n,angle,shifted);const auto collapsed=makeConeApexBoundary(x.apex,x.wire,x.face,x.cone);TopTools_IndexedMapOfShape verts;TopExp::MapShapes(collapsed,TopAbs_VERTEX,verts);check(verts.Extent()==1&&verts.Contains(x.apex),"original apex retained");
  BRep_Builder b;b.Add(x.face,x.wire);b.Add(x.face,collapsed);ShapeFix_Face fix(x.face);fix.Perform();auto f=fix.Face();check(BRepCheck_Analyzer(f).IsValid(),"split cone repaired valid");TopTools_IndexedMapOfShape edges;TopExp::MapShapes(f,TopAbs_EDGE,edges);for(auto e:x.arcs){auto resolved=fix.Context()->Apply(e);int count=0;for(TopExp_Explorer ex(resolved,TopAbs_EDGE);ex.More();ex.Next()){++count;check(edges.Contains(ex.Current()),"source arc replacement retained");}check(count>0,"source arc not dropped");}TopExp::MapShapes(f,TopAbs_VERTEX,verts);for(auto v:x.vertices){auto resolved=fix.Context()->Apply(v);check(verts.Contains(resolved),"source rim vertex retained through history");check(BRep_Tool::Pnt(TopoDS::Vertex(resolved)).Distance(BRep_Tool::Pnt(v))<1e-12,"source rim coordinates unchanged");}check(verts.Contains(fix.Context()->Apply(x.apex)),"source apex survives repair");for(TopExp_Explorer oe(x.wire,TopAbs_EDGE);oe.More();oe.Next()){auto resolved=fix.Context()->Apply(oe.Current());for(TopExp_Explorer piece(resolved,TopAbs_EDGE);piece.More();piece.Next()){bool found=false;for(TopExp_Explorer actual(f.Oriented(TopAbs_FORWARD),TopAbs_EDGE);actual.More();actual.Next())if(actual.Current().IsEqual(piece.Current()))found=true;check(found,"oriented source arc occurrence retained");}}
  GProp_GProps g;BRepGProp::SurfaceProperties(f,g);check(std::abs(g.Mass()-M_PI*25/std::abs(std::sin(angle)))<1e-7,"analytic cone lateral area");
 }
 Fixture base(6,M_PI/4);BRep_Builder b;
 rejects([&]{makeConeApexBoundary(base.apex,TopoDS::Wire(base.wire.Reversed()),base.face,base.cone);},"outside retained side rejected");
 TopoDS_Wire gap;b.MakeWire(gap);for(int i=5;i>=1;i--)b.Add(gap,base.arcs[i].Reversed());rejects([&]{makeConeApexBoundary(base.apex,gap,base.face,base.cone);},"interrupted ring rejected");
 TopoDS_Wire doubled;b.MakeWire(doubled);for(int turn=0;turn<2;turn++)for(int i=5;i>=0;i--)b.Add(doubled,base.arcs[i].Reversed());rejects([&]{makeConeApexBoundary(base.apex,doubled,base.face,base.cone);},"doubled winding rejected");
 TopoDS_Wire backtrack;b.MakeWire(backtrack);for(int i=5;i>=0;i--)b.Add(backtrack,i==3?base.arcs[i]:base.arcs[i].Reversed());rejects([&]{makeConeApexBoundary(base.apex,backtrack,base.face,base.cone);},"backtracking rejected");
 auto wrong=BRepBuilderAPI_MakeVertex(base.cone->Apex().Translated(gp_Vec(1e-4,0,0))).Vertex();rejects([&]{makeConeApexBoundary(wrong,base.wire,base.face,base.cone);},"wrong apex rejected");
 Fixture off(6,M_PI/4);Handle(Geom2d_Line) pc=new Geom2d_Line(gp_Pnt2d(0,.01),gp_Dir2d(1,0));b.UpdateEdge(off.arcs[2],pc,off.face,Precision::Confusion());rejects([&]{makeConeApexBoundary(off.apex,off.wire,off.face,off.cone);},"nonisocircle rejected");
 Fixture periodic(6,M_PI/4);for(int i=0;i<6;i++){Handle(Geom2d_Line) shifted=new Geom2d_Line(gp_Pnt2d((i%2?1:-1)*2*M_PI,0),gp_Dir2d(1,0));b.UpdateEdge(periodic.arcs[i],shifted,periodic.face,Precision::Confusion());}
 check(!makeConeApexBoundary(periodic.apex,periodic.wire,periodic.face,periodic.cone).IsNull(),"whole-period chart shifts preserve rim certificate");
 std::cout<<checks<<" checks passed\n";
}
