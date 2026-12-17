#include <gp_Pln.hxx>
#include "backend/NaturalSpherePoleFace.h"
#include "backend/MaterialModel.h"
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Geom_Plane.hxx>
#include <iostream>
int main(){int n=0;auto check=[&](bool b){++n;if(!b)throw std::runtime_error("check failed");};auto reject=[&](auto fn){bool failed=false;try{fn();}catch(const std::exception&){failed=true;}check(failed);};
 for(double radius:{.01,1.,25.})for(auto axis:{gp_Dir(0,0,1),gp_Dir(1,2,3)})for(bool swap:{false,true}){
  Handle(Geom_SphericalSurface) s=new Geom_SphericalSurface(gp_Ax3(gp_Pnt(50,20,30),axis),radius);
  std::array<TopoDS_Vertex,2> v={BRepBuilderAPI_MakeVertex(s->Value(0,-M_PI/2)),BRepBuilderAPI_MakeVertex(s->Value(0,M_PI/2))};if(swap)std::swap(v[0],v[1]);
  auto f=makeNaturalSpherePoleFace(s,v);check(BRepCheck_Analyzer(f).IsValid());TopTools_IndexedMapOfShape verts;TopExp::MapShapes(f,TopAbs_VERTEX,verts);check(verts.Extent()==2&&verts.Contains(v[0])&&verts.Contains(v[1]));
  GProp_GProps g;BRepGProp::SurfaceProperties(f,g);check(std::abs(g.Mass()-4*M_PI*radius*radius)<1e-8);
  BRep_Builder b;TopoDS_Shell sh;b.MakeShell(sh);b.Add(sh,f);auto solid=assembleMaterial(sh,{});BRepGProp::VolumeProperties(solid,g);check(std::abs(g.Mass()-4*M_PI*radius*radius*radius/3)<1e-7);
  reject([&]{makeNaturalSpherePoleFace(s,{v[0],v[0]});});
  auto same=BRepBuilderAPI_MakeVertex(BRep_Tool::Pnt(v[0])).Vertex();reject([&]{makeNaturalSpherePoleFace(s,{v[0],same});});
  auto eq=BRepBuilderAPI_MakeVertex(s->Value(0,0)).Vertex();reject([&]{makeNaturalSpherePoleFace(s,{v[0],eq});});
  auto off=BRepBuilderAPI_MakeVertex(BRep_Tool::Pnt(v[1]).Translated(gp_Vec(.001,.002,.003))).Vertex();reject([&]{makeNaturalSpherePoleFace(s,{v[0],off});});
 }
 Handle(Geom_Surface) plane=new Geom_Plane(gp_Pln(gp_Pnt(0,0,0),gp_Dir(0,0,1)));reject([&]{makeNaturalSpherePoleFace(plane,{});});std::cout<<n<<" checks passed\n";
}
