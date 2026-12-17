#include "backend/BrepOperations.h"
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRep_Builder.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <iostream>
#include <cmath>

namespace {
int passed=0,failed=0;
GeometryObject obj(const TopoDS_Shape& s){GeometryObject o;o.shape=s;return o;}
GeometryObject point(double x,double y,double z){GeometryObject o;o.point=gp_Pnt(x,y,z);return o;}
GeometryObject collection(std::initializer_list<GeometryObject> objects){BRep_Builder b;TopoDS_Compound c;b.MakeCompound(c);for(const auto& o:objects)b.Add(c,o.shape);return obj(c);}
QJsonValue call(const char* op,std::initializer_list<const GeometryObject*> input){std::vector<BrepOperand> a;for(auto* o:input)a.push_back({o,nullptr});return BrepOperations::evaluate(op,a,1).value("value");}
void check(bool b,const char* name){if(b)++passed;else{++failed;std::cerr<<"FAIL "<<name<<'\n';}}
void number(const char* op,const GeometryObject& o,double expected,const char* name){try{check(std::abs(call(op,{&o}).toDouble()-expected)<1e-7,name);}catch(const std::exception& e){++failed;std::cerr<<"FAIL "<<name<<": "<<e.what()<<'\n';}}
template<class F>void error(F f,const char* name){try{f();check(false,name);}catch(const std::exception& e){check(std::string(e.what()).find("TypeError")!=std::string::npos,name);}}
}
int main(){try{
 auto a=obj(BRepPrimAPI_MakeBox(2,2,2).Shape()),same=obj(BRepPrimAPI_MakeBox(2,2,2).Shape());
 auto overlap=obj(BRepPrimAPI_MakeBox(gp_Pnt(1,0,0),2,2,2).Shape()),touch=obj(BRepPrimAPI_MakeBox(gp_Pnt(2,0,0),2,2,2).Shape());
 auto nested=obj(BRepPrimAPI_MakeBox(gp_Pnt(.5,.5,.5),1,1,1).Shape());
 auto duplicate=collection({a,same}),repeated=collection({a,a}),cross=collection({a,overlap}),adjacent=collection({a,touch}),within=collection({a,nested});
 for(const auto& o:{duplicate,repeated,within}){number("volume",o,8,"duplicate/nested solid union volume");number("area",o,24,"duplicate/nested material boundary area");}
 number("volume",cross,12,"overlapping cubes union volume");number("area",cross,32,"overlapping cubes union boundary");
 number("volume",adjacent,16,"touching cubes union volume");number("area",adjacent,40,"internal shared face excluded");
 auto separate=obj(BRepPrimAPI_MakeBox(gp_Pnt(5,0,0),2,2,2).Shape());auto disjoint=collection({a,separate});number("volume",disjoint,16,"disjoint solid union volume");number("area",disjoint,48,"disjoint solid union area");
 gp_Trsf scale;scale.SetScale(gp_Pnt(),2);auto scaled=obj(BRepBuilderAPI_Transform(cross.shape,scale,true).Shape());number("volume",scaled,96,"aggregate volume scales cubically");number("area",scaled,128,"aggregate area scales quadratically");
 auto reversed=a;reversed.shape.Reverse();auto orientations=collection({a,reversed});number("volume",orientations,8,"solid orientation invariance");
 BRep_Builder builder;TopoDS_CompSolid cs;builder.MakeCompSolid(cs);builder.Add(cs,a.shape);builder.Add(cs,touch.shape);auto compsolid=obj(cs);number("volume",compsolid,16,"compsolid material union");
 auto outer=BRepPrimAPI_MakeBox(3,3,3).Shape(),hole=BRepPrimAPI_MakeBox(gp_Pnt(1,1,1),1,1,1).Shape();auto cavity=obj(BRepAlgoAPI_Cut(outer,hole).Shape());auto cavityUnion=collection({cavity,cavity});number("volume",cavityUnion,26,"cavity volume preserved");number("area",cavityUnion,60,"cavity boundary preserved");
 auto f=obj(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(),gp_Dir(0,0,1)),0,2,0,2).Face());
 auto g=obj(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(1,0,0),gp_Dir(0,0,1)),0,2,0,2).Face());
 auto sheets=collection({f,g}),dupSheet=collection({f,f});number("area",sheets,6,"overlapping planar surface union");number("area",dupSheet,4,"duplicate face area");
 auto flipped=obj(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(),gp_Dir(0,0,1)),0,2,0,2).Face());flipped.shape.Reverse();auto flippedUnion=collection({f,flipped});number("area",flippedUnion,4,"independent reversed coincident face union");
 auto h=obj(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(2,0,0),gp_Dir(0,0,1)),0,2,0,2).Face());
 auto perpendicular=obj(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(),gp_Dir(0,1,0)),0,2,0,2).Face());
 auto farFace=obj(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(10,0,0),gp_Dir(0,0,1)),0,2,0,2).Face());
 auto communities=collection({f,g,h,perpendicular,farFace});number("area",communities,16,"transitive area overlaps plus zero-area crossings and disjoint sheet");
 TColgp_Array2OfPnt poles(1,2,1,2);poles(1,1)=gp_Pnt(0,0,0);poles(1,2)=gp_Pnt(0,2,0);poles(2,1)=gp_Pnt(2,0,0);poles(2,2)=gp_Pnt(2,2,0);
 TColStd_Array1OfReal knots(1,2);knots(1)=0;knots(2)=1;TColStd_Array1OfInteger mults(1,2);mults(1)=mults(2)=2;
 Handle(Geom_BSplineSurface) spline=new Geom_BSplineSurface(poles,knots,knots,mults,mults,1,1);
 auto splineFace=obj(BRepBuilderAPI_MakeFace(spline,1e-7).Face());number("area",splineFace,4,"individual spline face area preserved");
 auto unproved=collection({splineFace,f});
 try{call("area",{&unproved});check(false,"unproved spline aggregate is indeterminate");}
 catch(const std::exception& e){check(std::string(e.what()).find("IndeterminateGeometry")!=std::string::npos,"unproved spline aggregate is indeterminate");}
 TopoDS_Shell shell;builder.MakeShell(shell);builder.Add(shell,f.shape);auto sheetShell=obj(shell);number("area",sheetShell,4,"open shell surface area");
 TopExp_Explorer sa(a.shape,TopAbs_SHELL),sb(touch.shape,TopAbs_SHELL);auto closedShell=obj(sa.Current()),shellUnion=collection({closedShell,obj(sb.Current())});
 number("area",shellUnion,44,"shell surface union retains shared interface once");number("volume",closedShell,8,"standalone closed shell volume retained");
 error([&]{call("volume",{&shellUnion});},"aggregate shells not silently promoted to material");
 auto p=point(0,0,0),off=point(0,0,1);auto vertex=obj(BRepBuilderAPI_MakeVertex(gp_Pnt(4,4,0)).Shape());
 auto edge=obj(BRepBuilderAPI_MakeEdge(gp_Pnt(),gp_Pnt(1,1,0)).Shape());auto planar=collection({sheetShell,edge,vertex});
 auto originVertex=obj(BRepBuilderAPI_MakeVertex(gp_Pnt()).Shape());
 auto wire=obj(BRepBuilderAPI_MakeWire(TopoDS::Edge(edge.shape)).Wire());
 std::vector<GeometryObject> topologies={originVertex,edge,wire,f,sheetShell,a,compsolid,duplicate};
 for(const auto& left:topologies){
  check(call("in",{&left,&left}).toBool(),"all eight nonempty topologies contain themselves");
  for(const auto& right:topologies){
   check(std::abs(call("minDistance",{&left,&right}).toDouble())<1e-8,"8x8 common-origin topology distance");
   check(call("intersects",{&left,&right}).toBool(),"8x8 common-origin topology intersection");
  }
 }
 check(call("coplanar",{&planar,&p}).toBool(),"recursive mixed in-plane carriers");check(!call("coplanar",{&planar,&off}).toBool(),"displaced point violates common plane");check(!call("coplanar",{&a,&p}).toBool(),"solid is not coplanar");
 auto empty=collection({}),nestedEmpty=collection({empty});auto withEmpty=collection({empty,planar});check(call("coplanar",{&withEmpty,&p}).toBool(),"empty child ignored in nonempty union");
 auto materialWithEmpty=collection({nestedEmpty,a});number("volume",materialWithEmpty,8,"empty children do not change material union volume");number("area",materialWithEmpty,24,"empty children do not change material boundary");
 auto curved=obj(BRepPrimAPI_MakeSphere(2).Face());
 for(auto* e:{&empty,&nestedEmpty}){
  error([&]{call("coplanar",{e,&p});},"empty coplanar input rejected");
  error([&]{call("coplanar",{&curved,e});},"nonplanar operand does not mask empty coplanar input");
  error([&]{call("coplanar",{e,&curved});},"empty coplanar rejection is symmetric");
  error([&]{call("withinZone",{&p,&p,e});},"empty zone reference after point rejected");
  error([&]{call("withinZone",{&p,e,&p});},"empty zone reference before point rejected");
  error([&]{call("area",{e});},"empty aggregate area rejected");error([&]{call("volume",{e});},"empty aggregate volume rejected");
 }
 auto bad=obj(BRepBuilderAPI_MakeSolid(shell).Solid()),badWrapped=collection({a,bad});
 for(auto* target:{&bad,&badWrapped}){
  error([&]{call("in",{&f,target});},"invalid target rejects shared face containment");
  error([&]{call("in",{&bad,target});},"invalid target rejects solid identity containment");
  error([&]{call("volume",{target});},"invalid solid aggregate volume rejected");
 }
 auto mixed=collection({a,f});error([&]{call("area",{&mixed});},"mixed material/surface area not guessed");
 std::cout<<passed<<" passed; "<<failed<<" failed\n";return failed?1:0;
}catch(const std::exception& e){std::cerr<<"unexpected "<<e.what()<<'\n';return 2;}}
