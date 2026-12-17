#include "backend/BrepOperations.h"
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Builder.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <gp_Circ.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <QJsonDocument>
#include <iostream>
#include <sstream>
#include <cmath>
#include <map>

// Independent construction expectations; direct OCCT controls are distinguished
// from the production dispatch. No RDF/JNI is involved in this executable.
namespace {
int assertions=0, failures=0;
QJsonArray measurements;
void check(bool ok,const std::string& label){++assertions;if(!ok){++failures;std::cerr<<"FAIL "<<label<<'\n';}}
void near(double x,double expected,const std::string& label,double eps=1e-8){measurements.append(QJsonObject{{"label",QString::fromStdString(label)},{"actual",x},{"expected",expected},{"absoluteResidual",std::abs(x-expected)},{"allowance",eps}});check(std::isfinite(x)&&std::abs(x-expected)<=eps,label+" actual="+std::to_string(x)+" expected="+std::to_string(expected));}
GeometryObject node(TopoDS_Shape s){GeometryObject v;v.shape=s;return v;}
GeometryObject point(double x,double y,double z){GeometryObject v;v.point=gp_Pnt(x,y,z);return v;}
GeometryObject direction(double x,double y,double z){GeometryObject v;v.direction=gp_Dir(x,y,z);return v;}
QJsonValue call(const char* op,std::initializer_list<const GeometryObject*> nodes,const TopoDS_Shape* root=nullptr,double factor=1){
 std::vector<BrepOperand> args;for(auto n:nodes)args.push_back({n,root});auto result=BrepOperations::evaluate(op,args,factor);auto value=result.value("value");
 const std::string method=op;bool numeric=method=="minDistance"||method=="minAngle"||method=="area"||method=="volume";
 if(result.value("type").toString()!=(numeric?"double":"boolean") || (numeric?(!value.isDouble()||!std::isfinite(value.toDouble())):!value.isBool()))throw std::runtime_error("Invalid typed native result for "+method);
 return value;
}
template<class F>void expectedError(F f,const char* category,const char* label){try{f();check(false,label);}catch(const std::exception& e){check(std::string(e.what()).find(category)!=std::string::npos,std::string(label)+" actual="+e.what());}}
TopoDS_Face rectangle(double x,double y,double z,double width,double height){BRepBuilderAPI_MakePolygon p;p.Add(gp_Pnt(x,y,z));p.Add(gp_Pnt(x+width,y,z));p.Add(gp_Pnt(x+width,y+height,z));p.Add(gp_Pnt(x,y+height,z));p.Close();return BRepBuilderAPI_MakeFace(p.Wire()).Face();}
struct Fixture {
 TopoDS_Shape root=BRepPrimAPI_MakeBox(10,8,6).Shape();
 GeometryObject body=node(root),p=point(0,0,0),q=point(3,4,0),inside=point(5,4,3),outside=point(15,4,3);
 std::map<std::string,GeometryObject> faces;
 Fixture(){for(TopExp_Explorer e(root,TopAbs_FACE);e.More();e.Next()){
  auto f=TopoDS::Face(e.Current());auto plane=BRepAdaptor_Surface(f).Plane();auto n=plane.Axis().Direction();auto c=plane.Location();
  std::string key=std::abs(n.Z())>.9?(c.Z()<3?"bottom":"top"):std::abs(n.X())>.9?(c.X()<5?"left":"right"):(c.Y()<4?"front":"back");faces.emplace(key,node(f));
 }}
};
void minDistance(Fixture& f){
 auto& bottom=f.faces.at("bottom");auto& top=f.faces.at("top");auto& front=f.faces.at("front");
 // Shared topology is evidence of contact; its absence is never evidence of separation.
 TopTools_IndexedMapOfShape a,b;TopExp::MapShapes(bottom.shape,TopAbs_EDGE,a);TopExp::MapShapes(front.shape,TopAbs_EDGE,b);int shared=0;for(int i=1;i<=a.Extent();++i)if(b.Contains(a(i)))++shared;check(shared==1,"adjacent faces share exactly one edge");
 for(auto pair:{std::make_pair(&bottom,&front),std::make_pair(&bottom,&top)}){
  double expected=pair.second==&front?0:6;BRepExtrema_DistShapeShape raw(pair.first->shape,pair.second->shape);check(raw.IsDone(),"direct OCCT solver completes");near(raw.Value(),expected,"direct OCCT construction distance");near(call("minDistance",{pair.first,pair.second}).toDouble(),expected,"dispatch distance");near(call("minDistance",{pair.second,pair.first}).toDouble(),expected,"distance symmetry");
 }
 near(call("minDistance",{&f.p,&f.q}).toDouble(),5,"3-4-5 analytic points");
 near(call("minDistance",{&f.inside,&f.body}).toDouble(),0,"solid interior distance");
 TopExp_Explorer shells(f.root,TopAbs_SHELL);auto shell=node(shells.Current());near(call("minDistance",{&f.inside,&shell}).toDouble(),3,"shell boundary distance");
 gp_Trsf tr;tr.SetTranslation(gp_Vec(17,-9,2));auto movedA=node(BRepBuilderAPI_Transform(bottom.shape,tr,true).Shape()),movedB=node(BRepBuilderAPI_Transform(top.shape,tr,true).Shape());near(call("minDistance",{&movedA,&movedB}).toDouble(),6,"translation invariance");
 tr.SetScale(gp_Pnt(0,0,0),2);movedA=node(BRepBuilderAPI_Transform(bottom.shape,tr,true).Shape());movedB=node(BRepBuilderAPI_Transform(top.shape,tr,true).Shape());near(call("minDistance",{&movedA,&movedB}).toDouble(),12,"distance scale law");
 auto copy=node(BRepBuilderAPI_Transform(bottom.shape,gp_Trsf(),true).Shape());check(!copy.shape.IsSame(bottom.shape),"coincident face has different topology");near(call("minDistance",{&bottom,&copy}).toDouble(),0,"separate topology can coincide");
}
void minAngle(Fixture& f){
 const double pi=std::acos(-1.0);auto x=direction(1,0,0),z=direction(0,0,1),minusX=direction(-1,0,0),diagonal=direction(1,1,0);
 auto& bottom=f.faces.at("bottom");auto& top=f.faces.at("top");auto& front=f.faces.at("front");
 // Test-side analytic carrier relationships: dot products 0, 1, and 1/sqrt(2).
 near(call("minAngle",{&x,&z}).toDouble(),pi/2,"perpendicular axes radians");
 near(call("minAngle",{&x,&minusX}).toDouble(),0,"opposite axes unsigned");
 near(call("minAngle",{&x,&diagonal}).toDouble(),std::acos(1/std::sqrt(2.0)),"diagonal dot-product angle");
 near(call("minAngle",{&diagonal,&x}).toDouble(),pi/4,"angle symmetry");
 near(call("minAngle",{&x,&bottom}).toDouble(),0,"line lies parallel to plane");
 near(call("minAngle",{&z,&bottom}).toDouble(),pi/2,"normal line orthogonal to plane");
 near(call("minAngle",{&bottom,&z}).toDouble(),pi/2,"mixed role symmetry");
 near(call("minAngle",{&bottom,&top}).toDouble(),0,"opposite box planes");
 near(call("minAngle",{&bottom,&front}).toDouble(),pi/2,"adjacent box planes");
 gp_Trsf tr;tr.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,2,3)),.73);auto rotated=node(BRepBuilderAPI_Transform(bottom.shape,tr,true).Shape());GeometryObject rotatedX;rotatedX.direction=x.direction->Transformed(tr);
 near(call("minAngle",{&rotatedX,&rotated}).toDouble(),0,"proper rotation preserves mixed angle");
 tr.SetScale(gp_Pnt(0,0,0),3);auto scaled=node(BRepBuilderAPI_Transform(bottom.shape,tr,true).Shape());near(call("minAngle",{&z,&scaled}).toDouble(),pi/2,"positive scale preserves angle");
}
void area(Fixture& f){
 auto& base=f.faces.at("bottom");near(call("area",{&base}).toDouble(),10*8,"rectangle area mm2");near(call("area",{&f.faces.at("front")}).toDouble(),10*6,"front area mm2");
 auto reversed=node(base.shape.Reversed());near(call("area",{&reversed}).toDouble(),80,"orientation-independent area");
 auto first=node(rectangle(0,0,0,5,8)),second=node(rectangle(5,0,0,5,8));near(call("area",{&first}).toDouble()+call("area",{&second}).toDouble(),80,"partition additivity");
 auto circle=BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(5,4,0),gp_Dir(0,0,1)),1)).Edge();auto inner=BRepBuilderAPI_MakeWire(circle).Wire();inner.Reverse();BRepBuilderAPI_MakeFace makeHole(rectangle(0,0,0,10,8));makeHole.Add(inner);auto holed=node(makeHole.Face());near(call("area",{&holed}).toDouble(),80-std::acos(-1.0),"rectangle minus circular hole");
 gp_Trsf tr;tr.SetTranslation(gp_Vec(13,-2,7));auto moved=node(BRepBuilderAPI_Transform(base.shape,tr,true).Shape());near(call("area",{&moved}).toDouble(),80,"translation area invariance");tr.SetScale(gp_Pnt(0,0,0),2);auto scaled=node(BRepBuilderAPI_Transform(base.shape,tr,true).Shape());near(call("area",{&scaled}).toDouble(),320,"area s squared");
 auto rim=node(inner);near(call("area",{&rim}).toDouble(),std::acos(-1.0),"enclosed circular hole area independently of the face");
 auto reversedRim=node(inner.Reversed());near(call("area",{&reversedRim}).toDouble(),std::acos(-1.0),"wire orientation does not change the area");
 auto open=node(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(1,0,0)).Edge()).Wire());
 expectedError([&]{call("area",{&open});},"IndeterminateGeometry","open wire has no enclosed area");
 BRepBuilderAPI_MakePolygon skew;
 skew.Add(gp_Pnt(0,0,0));skew.Add(gp_Pnt(2,0,0));skew.Add(gp_Pnt(2,2,1));skew.Add(gp_Pnt(0,2,0));skew.Close();
 auto nonplanar=node(skew.Wire());
 expectedError([&]{call("area",{&nonplanar});},"IndeterminateGeometry","closed nonplanar wire has no planar area");
 expectedError([&]{call("area",{&f.p});},"TypeError","area rejects point");
}
void volume(Fixture& f){
 const double pi=std::acos(-1.0);near(call("volume",{&f.body}).toDouble(),10*8*6,"box volume mm3");TopExp_Explorer shells(f.root,TopAbs_SHELL);auto shell=node(shells.Current());near(call("volume",{&shell}).toDouble(),480,"closed shell volume");
 auto cylinder=node(BRepPrimAPI_MakeCylinder(2,3).Shape()),sphere=node(BRepPrimAPI_MakeSphere(2).Shape());near(call("volume",{&cylinder}).toDouble(),12*pi,"cylinder analytic volume");near(call("volume",{&sphere}).toDouble(),32*pi/3,"sphere analytic volume");
 auto first=node(BRepPrimAPI_MakeBox(5,8,6).Shape()),second=node(BRepPrimAPI_MakeBox(gp_Pnt(5,0,0),5,8,6).Shape());near(call("volume",{&first}).toDouble()+call("volume",{&second}).toDouble(),480,"interior-disjoint partition additivity");
 gp_Trsf tr;tr.SetTranslation(gp_Vec(20,-3,4));auto moved=node(BRepBuilderAPI_Transform(f.body.shape,tr,true).Shape());near(call("volume",{&moved}).toDouble(),480,"translation volume invariance");tr.SetScale(gp_Pnt(0,0,0),2);auto scaled=node(BRepBuilderAPI_Transform(f.body.shape,tr,true).Shape());near(call("volume",{&scaled}).toDouble(),3840,"volume s cubed");
 BRep_Builder builder;TopoDS_Shell open;builder.MakeShell(open);for(const auto& entry:f.faces)if(entry.first!="top")builder.Add(open,entry.second.shape);auto openShell=node(open);expectedError([&]{call("volume",{&openShell});},"TypeError","open shell rejected");expectedError([&]{call("volume",{&f.faces.at("bottom")});},"TypeError","face volume rejected");
}
void parallel(Fixture& f){
 auto x=direction(1,0,0),z=direction(0,0,1),minusX=direction(-1,0,0),diagonal=direction(1,1,0);auto& base=f.faces.at("bottom");auto& top=f.faces.at("top");
 check(call("parallel",{&x,&minusX}).toBool(),"axis reversal preserves parallelism");check(!call("parallel",{&x,&diagonal}).toBool(),"45 degree axes not parallel");check(!call("parallel",{&x,&z}).toBool(),"perpendicular axes not parallel");
 expectedError([&]{call("parallel",{&x,&base});},"TypeError","line-plane parallel is outside the comparison domain");expectedError([&]{call("parallel",{&base,&x});},"TypeError","mixed-role reversal rejected");expectedError([&]{call("parallel",{&z,&base});},"TypeError","normal-plane comparison also rejected");check(call("parallel",{&base,&top}).toBool(),"offset box planes parallel");check(!call("parallel",{&base,&f.faces.at("front")}).toBool(),"adjacent box planes not parallel");
 auto sphere=node(BRepPrimAPI_MakeSphere(2).Face());check(!call("parallel",{&sphere,&base}).toBool(),"sphere normals not singleton");
 gp_Trsf tr;tr.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,2,3)),.51);auto a=node(BRepBuilderAPI_Transform(base.shape,tr,true).Shape()),b=node(BRepBuilderAPI_Transform(top.shape,tr,true).Shape());check(call("parallel",{&a,&b}).toBool(),"proper rotation preserves parallelism");
}
void orthogonal(Fixture& f){
 auto x=direction(1,0,0),y=direction(0,1,0),z=direction(0,0,1),minusX=direction(-1,0,0),diagonal=direction(1,1,0);auto& base=f.faces.at("bottom");
 check(call("orthogonal",{&x,&z}).toBool(),"perpendicular axes");check(call("orthogonal",{&minusX,&z}).toBool(),"axis reversal");check(!call("orthogonal",{&x,&diagonal}).toBool(),"45 degree axes negative");check(!call("orthogonal",{&x,&minusX}).toBool(),"parallel axes negative");
 check(call("orthogonal",{&z,&base}).toBool(),"plane normal orthogonal to plane");check(call("orthogonal",{&base,&z}).toBool(),"mixed-role symmetry");check(!call("orthogonal",{&x,&base}).toBool(),"tangent axis not orthogonal to plane");check(call("orthogonal",{&base,&f.faces.at("front")}).toBool(),"adjacent box faces");check(!call("orthogonal",{&base,&f.faces.at("top")}).toBool(),"opposite box faces negative");
 check(call("orthogonal",{&x,&y}).toBool()&&call("orthogonal",{&y,&minusX}).toBool()&&!call("orthogonal",{&x,&minusX}).toBool(),"orthogonality is not transitive");
 auto sphere=node(BRepPrimAPI_MakeSphere(2).Face());check(!call("orthogonal",{&sphere,&base}).toBool(),"varying sphere field negative");
 gp_Trsf tr;tr.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,2,3)),.73);GeometryObject a,b;a.direction=x.direction->Transformed(tr);b.direction=z.direction->Transformed(tr);check(call("orthogonal",{&a,&b}).toBool(),"rotation preserves perpendicular axes");
}
void concentric(Fixture& f){
 auto a=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0,0,12),gp_Dir(0,0,1)),1)).Edge());auto b=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0,0,15),gp_Dir(0,0,-1)),2)).Edge());auto shifted=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(1,0,18),gp_Dir(0,0,1)),3)).Edge());auto tilted=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0,0,12),gp_Dir(1,0,0)),1)).Edge());
 check(call("concentric",{&a,&b}).toBool(),"same axis with different center radius and sign");check(call("concentric",{&b,&a}).toBool(),"coaxial symmetry");check(!call("concentric",{&a,&shifted}).toBool(),"parallel radial offset negative");check(!call("concentric",{&a,&tilted}).toBool(),"same center tilted axes negative");check(!call("concentric",{&a,&f.faces.at("bottom")}).toBool(),"plane has no revolution axis");
 gp_Trsf tr;tr.SetRotation(gp_Ax1(gp_Pnt(3,4,5),gp_Dir(1,2,3)),.81);auto movedA=node(BRepBuilderAPI_Transform(a.shape,tr,true).Shape()),movedB=node(BRepBuilderAPI_Transform(b.shape,tr,true).Shape());check(call("concentric",{&movedA,&movedB}).toBool(),"common rigid motion preserves coaxiality");
 auto far=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0,0,1000012),gp_Dir(5e-13,0,1)),2)).Edge());
 check(call("concentric",{&a,&far}).toBool()&&!call("concentric",{&far,&a}).toBool(),"near-parallel axes use ordered origins");
 auto direct=BrepOperations::evaluate("concentric",{{&a,nullptr},{&b,nullptr}},1,true);
 auto planar=BrepOperations::evaluate("coplanar",{{&a,nullptr},{&b,nullptr}},1,true);
 check(direct["axisFirst"].isString() && direct["axisFirst"]==direct["axisSecond"],"exact same cardinal axis with opposite orientations");
 check(planar["axisFirst"]==direct["axisFirst"] && planar["axisSecond"]==direct["axisSecond"],"coplanar and concentric read the same native circle axes");

}
void coplanar(Fixture& f){
 auto& base=f.faces.at("bottom");auto copy=node(rectangle(20,0,0,5,8));check(call("coplanar",{&base,&copy}).toBool(),"same z=0 plane despite disjoint trims");check(call("coplanar",{&copy,&base}).toBool(),"coplanarity symmetry");check(!call("coplanar",{&base,&f.faces.at("top")}).toBool(),"parallel planes offset by6");check(!call("coplanar",{&base,&f.faces.at("front")}).toBool(),"intersecting planes not identical");check(call("coplanar",{&f.q,&base}).toBool(),"point satisfies plane equation");check(!call("coplanar",{&f.inside,&base}).toBool(),"point violates plane equation");
 auto a=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(10,0,0)).Edge()),b=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,6),gp_Pnt(0,8,6)).Edge());near(gp_Vec(0,0,6).Dot(gp_Vec(1,0,0).Crossed(gp_Vec(0,1,0))),6,"independent scalar triple product");check(!call("coplanar",{&a,&b}).toBool(),"nonzero affine determinant excludes plane");
 auto sphere=node(BRepPrimAPI_MakeSphere(2).Face());check(!call("coplanar",{&sphere,&base}).toBool(),"curved face not determined by sparse vertices");
 gp_Trsf tr;tr.SetRotation(gp_Ax1(gp_Pnt(3,4,5),gp_Dir(1,2,3)),.81);auto movedA=node(BRepBuilderAPI_Transform(base.shape,tr,true).Shape()),movedB=node(BRepBuilderAPI_Transform(copy.shape,tr,true).Shape());check(call("coplanar",{&movedA,&movedB}).toBool(),"common rigid motion preserves coplanarity");
}
void intersects(Fixture& f){
 auto& base=f.faces.at("bottom");check(call("intersects",{&base,&f.faces.at("front")}).toBool(),"shared box edge contact");check(!call("intersects",{&base,&f.faces.at("top")}).toBool(),"positive plane gap");
 auto independent=node(rectangle(0,0,0,10,8));check(!independent.shape.IsSame(base.shape),"coincident contact uses separate topology");check(call("intersects",{&base,&independent}).toBool(),"coincident independent face intersects");
 check(call("intersects",{&f.inside,&f.body}).toBool(),"analytic strict solid interior intersects");check(call("intersects",{&f.body,&f.inside}).toBool(),"intersection symmetry");check(!call("intersects",{&f.outside,&f.body}).toBool(),"outside point violates box bounds");
 auto inner=node(BRepPrimAPI_MakeBox(gp_Pnt(2,2,2),2,2,2).Shape());check(call("intersects",{&inner,&f.body}).toBool(),"nested solids intersect without crossing boundaries");
 auto circle=BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(5,4,0),gp_Dir(0,0,1)),1)).Edge();auto wire=BRepBuilderAPI_MakeWire(circle).Wire();wire.Reverse();BRepBuilderAPI_MakeFace build(rectangle(0,0,0,10,8));build.Add(wire);auto hole=node(build.Face()),center=point(5,4,0),boundary=point(6,4,0);check(!call("intersects",{&center,&hole}).toBool(),"point inside removed disk does not intersect face");check(call("intersects",{&boundary,&hole}).toBool(),"hole boundary included");
}
void skew(Fixture& f){
 auto a=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(10,0,0)).Edge()),b=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,6),gp_Pnt(0,8,6)).Edge()),samePlane=node(BRepBuilderAPI_MakeEdge(gp_Pnt(20,1,0),gp_Pnt(20,8,0)).Edge()),parallelEdge=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,1,0),gp_Pnt(10,1,0)).Edge());
 near(gp_Vec(0,0,6).Dot(gp_Vec(1,0,0).Crossed(gp_Vec(0,1,0))),6,"skew scalar triple product");check(call("skew",{&a,&b}).toBool(),"nonparallel noncoplanar support lines");check(call("skew",{&b,&a}).toBool(),"skew symmetry");check(!call("skew",{&a,&samePlane}).toBool(),"support lines intersect outside disjoint trims");check(!call("skew",{&a,&parallelEdge}).toBool(),"positive-distance parallel segments not skew");
 auto circle=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0,0,0),gp_Dir(0,0,1)),2)).Edge());check(!call("skew",{&a,&circle}).toBool(),"nonlinear edge negative");expectedError([&]{call("skew",{&f.p,&a});},"TypeError","point is not an edge");
 gp_Trsf tr;tr.SetRotation(gp_Ax1(gp_Pnt(3,4,5),gp_Dir(1,2,3)),.81);auto movedA=node(BRepBuilderAPI_Transform(a.shape,tr,true).Shape()),movedB=node(BRepBuilderAPI_Transform(b.shape,tr,true).Shape());check(call("skew",{&movedA,&movedB}).toBool(),"rigid-motion skew invariant");
}
void containment(Fixture& f){
 check(call("in",{&f.inside,&f.body}).toBool(),"strict box halfspaces contain point");check(call("in",{&f.p,&f.body}).toBool(),"box boundary included");check(!call("in",{&f.outside,&f.body}).toBool(),"violated box halfspace excludes point");TopExp_Explorer shells(f.root,TopAbs_SHELL);auto shell=node(shells.Current());check(!call("in",{&f.inside,&shell}).toBool(),"solid interior is not shell point set");check(call("in",{&f.q,&f.faces.at("bottom")}).toBool(),"on-support trimmed face interior");check(!call("in",{&f.inside,&f.faces.at("bottom")}).toBool(),"off-support point excluded");
 auto segment=node(BRepBuilderAPI_MakeEdge(gp_Pnt(2,2,2),gp_Pnt(8,6,4)).Edge());check(call("in",{&segment,&f.body}).toBool(),"convex box contains complete segment");
 auto fused=BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(2,1,1).Shape(),BRepPrimAPI_MakeBox(1,2,1).Shape()).Shape();TopExp_Explorer solids(fused,TopAbs_SOLID);if(!solids.More())throw std::runtime_error("L fixture has no solid");auto material=node(solids.Current());solids.Next();check(!solids.More(),"L fixture has exactly one solid");auto a=point(.5,1.8,.5),b=point(1.8,.5,.5),bridge=node(BRepBuilderAPI_MakeEdge(*a.point,*b.point).Edge());check(call("in",{&a,&material}).toBool()&&call("in",{&b,&material}).toBool(),"concave solid contains both endpoints");check(!call("in",{&bridge,&material}).toBool(),"endpoint containment does not prove whole segment");
 auto circle=BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(5,4,0),gp_Dir(0,0,1)),1)).Edge();auto wire=BRepBuilderAPI_MakeWire(circle).Wire();wire.Reverse();BRepBuilderAPI_MakeFace build(rectangle(0,0,0,10,8));build.Add(wire);auto hole=node(build.Face()),center=point(5,4,0),boundary=point(6,4,0);check(!call("in",{&center,&hole}).toBool(),"removed disk excludes its center");check(call("in",{&boundary,&hole}).toBool(),"hole boundary included");
}
void compoundUnion(Fixture& f){
 BRep_Builder builder;TopoDS_Compound one,many,nested,empty,nestedEmpty,mixed,shellOnly;for(auto* c:{&one,&many,&nested,&empty,&nestedEmpty,&mixed,&shellOnly})builder.MakeCompound(*c);
 auto local=BRepBuilderAPI_Copy(f.root).Shape();builder.Add(one,local);builder.Add(many,local);builder.Add(many,BRepPrimAPI_MakeBox(gp_Pnt(20,0,0),10,8,6).Shape());builder.Add(nested,many);builder.Add(nestedEmpty,empty);builder.Add(mixed,empty);builder.Add(mixed,nested);TopExp_Explorer shells(local,TopAbs_SHELL);builder.Add(shellOnly,shells.Current());
 auto first=node(one),multiple=node(many),deep=node(nested),withEmpty=node(mixed),surface=node(shellOnly),emptyObject=node(empty),nestedEmptyObject=node(nestedEmpty);auto secondPoint=point(25,4,3),gap=point(15,4,3);
 for(auto* object:{&first,&multiple,&deep,&withEmpty}){
  near(call("minDistance",{&f.inside,object}).toDouble(),0,"compound preserves child solid interior distance");near(call("minDistance",{object,&f.inside}).toDouble(),0,"compound distance symmetry");check(call("intersects",{&f.inside,object}).toBool(),"compound child interior intersects");check(call("in",{&f.inside,object}).toBool(),"compound child interior contained");check(call("withinZone",{object,&f.inside}).toBool(),"compound target meets singleton center zone");
 }
 check(call("in",{&secondPoint,&multiple}).toBool(),"union includes second solid interior");near(call("minDistance",{&gap,&multiple}).toDouble(),5,"union gap independent box bound");check(!call("in",{&gap,&deep}).toBool(),"gap outside both solids");check(!call("intersects",{&gap,&deep}).toBool(),"gap disjoint from solid union");near(call("minDistance",{&f.inside,&surface}).toDouble(),3,"compound of shell retains surface semantics");check(!call("in",{&f.inside,&surface}).toBool(),"shell compound excludes interior");
 TopoDS_CompSolid compSolid;builder.MakeCompSolid(compSolid);builder.Add(compSolid,local);auto composite=node(compSolid);near(call("minDistance",{&f.inside,&composite}).toDouble(),0,"compsolid retains child material interior");
 for(auto* object:{&emptyObject,&nestedEmptyObject}){expectedError([&]{call("minDistance",{object,object});},"TypeError","empty union self distance undefined");expectedError([&]{call("minDistance",{&f.inside,object});},"TypeError","empty union distance undefined");expectedError([&]{call("intersects",{&f.inside,object});},"TypeError","empty intersection domain rejected");expectedError([&]{call("in",{&f.inside,object});},"TypeError","empty containment domain rejected");expectedError([&]{call("in",{&f.faces.at("bottom"),object});},"TypeError","empty target rejects nonpoint containment too");}
 TopoDS_Shell emptyShell;builder.MakeShell(emptyShell);TopoDS_Wire emptyWire;builder.MakeWire(emptyWire);auto noFaces=node(emptyShell),noEdges=node(emptyWire);TopoDS_Compound emptyLeaves;builder.MakeCompound(emptyLeaves);builder.Add(emptyLeaves,emptyShell);builder.Add(emptyLeaves,emptyWire);auto noGeometry=node(emptyLeaves);
 for(auto* object:{&noFaces,&noEdges,&noGeometry}){expectedError([&]{call("minDistance",{object,object});},"TypeError","empty leaf topology self distance rejected");expectedError([&]{call("in",{&f.inside,object});},"TypeError","empty leaf topology containment rejected");}
 builder.Add(mixed,emptyWire);auto mixedLeaf=node(mixed);near(call("minDistance",{&f.inside,&mixedLeaf}).toDouble(),0,"empty leaf does not change nonempty union");
 TopoDS_Shell open;builder.MakeShell(open);builder.Add(open,BRepBuilderAPI_Copy(f.faces.at("bottom").shape).Shape());auto invalidSolid=node(BRepBuilderAPI_MakeSolid(open).Solid());TopoDS_Compound wrapped;builder.MakeCompound(wrapped);builder.Add(wrapped,invalidSolid.shape);auto invalidWrapped=node(wrapped);expectedError([&]{call("in",{&f.inside,&invalidSolid});},"TypeError","invalid bare solid rejected");expectedError([&]{call("in",{&f.inside,&invalidWrapped});},"TypeError","invalid wrapped solid rejected");
 TopoDS_Compound pointWithEmpty;builder.MakeCompound(pointWithEmpty);builder.Add(pointWithEmpty,emptyShell);builder.Add(pointWithEmpty,emptyWire);builder.Add(pointWithEmpty,BRepBuilderAPI_MakeVertex(gp_Pnt(0,0,0)).Shape());auto mixedPoint=node(pointWithEmpty);check(call("in",{&mixedPoint,&f.p}).toBool(),"empty high-dimensional children do not change source containment");check(!call("in",{&mixedPoint,&f.q}).toBool(),"mixed point union excludes displaced target");check(call("in",{&f.p,&mixedPoint}).toBool(),"mixed target includes its point");check(!call("in",{&f.q,&mixedPoint}).toBool(),"mixed target excludes displaced point");
}
std::vector<GeometryObject> flatPair(){BRepBuilderAPI_Sewing sew;sew.Add(rectangle(0,0,20,5,8));sew.Add(rectangle(5,0,20,5,8));sew.Perform();std::vector<GeometryObject> pair;for(TopExp_Explorer e(sew.SewedShape(),TopAbs_FACE);e.More();e.Next())pair.push_back(node(e.Current()));if(pair.size()!=2)throw std::runtime_error("flat pair fixture must have two faces");return pair;}
void tangent(Fixture& f){
 auto pair=flatPair();check(call("tangent",{&pair[0],&pair[1]}).toBool(),"constant coincident normals along shared straight edge");check(call("tangent",{&pair[1],&pair[0]}).toBool(),"tangent symmetry");check(!call("tangent",{&f.faces.at("bottom"),&f.faces.at("front")}).toBool(),"right-angle box adjacency not tangent");check(!call("tangent",{&f.faces.at("bottom"),&f.faces.at("top")}).toBool(),"parallel remote faces not tangent");auto separate=node(BRepBuilderAPI_Copy(pair[0].shape).Shape());check(!call("tangent",{&pair[0],&separate}).toBool(),"coincident separate topology not tangent under shared-edge contract");expectedError([&]{call("tangent",{&f.p,&f.faces.at("bottom")});},"TypeError","tangent point rejected");
}
std::vector<GeometryObject> notchPair(){auto l=BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(2,1,1).Shape(),BRepPrimAPI_MakeBox(1,2,1).Shape()).Shape();std::vector<GeometryObject> pair;for(TopExp_Explorer e(l,TopAbs_FACE);e.More();e.Next()){GProp_GProps p;BRepGProp::SurfaceProperties(e.Current(),p);auto c=p.CentreOfMass();if(c.Distance(gp_Pnt(1,1.5,.5))<1e-8||c.Distance(gp_Pnt(1.5,1,.5))<1e-8)pair.push_back(node(e.Current()));}if(pair.size()!=2)throw std::runtime_error("L notch must expose two reflex faces");return pair;}
void convex(Fixture& f){
 auto sphere=node(BRepPrimAPI_MakeSphere(2).Face()),reversed=node(sphere.shape.Reversed());check(call("convex",{&sphere}).toBool(),"outward sphere principal curvature signs");check(!call("convex",{&reversed}).toBool(),"reversing normal reverses curvature class");check(!call("convex",{&f.faces.at("bottom")}).toBool(),"plane has zero curvature");
 auto& a=f.faces.at("bottom");auto& b=f.faces.at("front");check(call("convex",{&a,&b}).toBool(),"box material wedge pi/2 convex");check(call("convex",{&b,&a}).toBool(),"binary convex symmetry");auto notch=notchPair();check(!call("convex",{&notch[0],&notch[1]}).toBool(),"L reflex wedge3pi/2 not convex");auto flat=flatPair();check(!call("convex",{&flat[0],&flat[1]}).toBool(),"flat pi wedge not strictly convex");expectedError([&]{call("convex",{&f.p,&a});},"TypeError","binary convex point rejected");
}
void concave(Fixture& f){
 auto sphere=node(BRepPrimAPI_MakeSphere(2).Face()),reversed=node(sphere.shape.Reversed());
 check(call("concave",{&reversed}).toBool(),"inward spherical wall concave");check(!call("concave",{&sphere}).toBool(),"outward sphere not concave");check(!call("concave",{&f.faces.at("bottom")}).toBool(),"plane is not strictly concave");
 auto notch=notchPair();check(call("concave",{&notch[0],&notch[1]}).toBool(),"reflex material wedge concave");check(call("concave",{&notch[1],&notch[0]}).toBool(),"concavity symmetry");
 check(!call("concave",{&f.faces.at("bottom"),&f.faces.at("front")}).toBool(),"convex box wedge not concave");auto flat=flatPair();check(!call("concave",{&flat[0],&flat[1]}).toBool(),"flat wedge neither class");
 check(!call("convex",{&notch[0],&notch[1]}).toBool(),"strict dihedral classes exclude one another");expectedError([&]{call("concave",{&f.p,&f.faces.at("bottom")});},"TypeError","concave point rejected");
}
void connected(Fixture& f){
 auto& bottom=f.faces.at("bottom");auto& top=f.faces.at("top");
 // Segment (5,4,z), 0<z<6 satisfies every strict box halfspace.
 check(call("connected",{&bottom,&top},&f.root).toBool(),"opposite box facets have certified interior segment");check(call("connected",{&top,&bottom},&f.root).toBool(),"connected symmetry");
 near(call("minDistance",{&bottom,&top}).toDouble(),6,"connected does not require contact");check(!call("intersects",{&bottom,&top}).toBool(),"connected faces can be disjoint");
 auto flat=flatPair();check(!call("connected",{&flat[0],&flat[1]},&f.root).toBool(),"coplanar boundary contact has no interior segment");
 TopoDS_Shape otherRoot=BRepBuilderAPI_Copy(f.root).Shape();std::vector<BrepOperand> different{{&bottom,&f.root},{&top,&otherRoot}};check(!BrepOperations::evaluate("connected",different).value("value").toBool(),"distinct model owners are not connected");
 expectedError([&]{call("connected",{&f.p,&top},&f.root);},"TypeError","connected requires face inputs");
}
void projOverlap(Fixture& f){
 // The planes pass OCCT's angular check. Across the height the tilted
 // target normal shifts the projection by 0.0005 mm in x. The reverse
 // projection has no x component and leaves a 0.00025 mm gap.
 const gp_Ax3 frame(gp_Pnt(1.00025,0,1e9),gp_Dir(5e-13,0,1),gp_Dir(1,0,-5e-13));
 auto low=node(rectangle(0,0,0,1,1));
 auto high=node(BRepBuilderAPI_MakeFace(gp_Pln(frame),0.,1.,0.,1.).Face());
 check(call("projOverlap",{&low,&high}).toBool(),"projection onto the tilted plane overlaps");
 check(!call("projOverlap",{&high,&low}).toBool(),"vertical projection leaves a gap");
 auto a=node(rectangle(0,0,0,10,8)),above=node(rectangle(0,0,3,10,8)),edgeTouch=node(rectangle(10,0,3,5,8)),pointTouch=node(rectangle(10,8,3,5,8)),far=node(rectangle(20,0,3,5,8));
 check(call("projOverlap",{&a,&above}).toBool(),"normal translation retains positive polygon intersection");check(call("projOverlap",{&above,&a}).toBool(),"projection overlap symmetry");check(!call("projOverlap",{&a,&edgeTouch}).toBool(),"edge-only overlap has zero area");check(!call("projOverlap",{&a,&pointTouch}).toBool(),"point-only overlap has zero area");check(!call("projOverlap",{&a,&far}).toBool(),"disjoint projected intervals");check(!call("projOverlap",{&a,&f.faces.at("front")}).toBool(),"nonparallel planes rejected");
 auto circle=BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(5,4,0),gp_Dir(0,0,1)),2)).Edge();auto wire=BRepBuilderAPI_MakeWire(circle).Wire();wire.Reverse();BRepBuilderAPI_MakeFace build(TopoDS::Face(a.shape));build.Add(wire);auto holed=node(build.Face()),inHole=node(rectangle(4.5,3.5,3,1,1));check(!call("projOverlap",{&holed,&inHole}).toBool(),"outer boxes overlap but projection lies entirely in hole");
 expectedError([&]{call("projOverlap",{&f.p,&a});},"TypeError","projection requires faces");
}
void withinZone(Fixture& f){
 auto a=point(-1,0,0),b=point(1,0,0),inside=point(0,0,.5),boundary=point(0,0,1),outside=point(0,0,2);
 // Two antipodal points have unique minimum sphere center0/radius1.
 check(call("withinZone",{&inside,&a,&b}).toBool(),"two-point sphere contains interior target");check(call("withinZone",{&boundary,&a,&b}).toBool(),"sphere boundary included");check(!call("withinZone",{&outside,&a,&b}).toBool(),"analytic target outside sphere");
 check(call("withinZone",{&inside,&b,&a,&a}).toBool(),"reference permutation and duplicates preserve minimum ball");check(!call("withinZone",{&inside,&a,&b},nullptr,.25).toBool(),"smaller fixed-reference zone excludes point");check(call("withinZone",{&outside,&a,&b},nullptr,2).toBool(),"larger fixed-reference zone includes point");
 check(call("withinZone",{&a,&a}).toBool(),"single reference has radius zero");check(!call("withinZone",{&b,&a}).toBool(),"single-point sphere excludes other point");
 auto t1=point(1,1,1),t2=point(1,-1,-1),t3=point(-1,1,-1),t4=point(-1,-1,1),yes=point(0,0,1.7),no=point(0,0,1.8);
 check(call("withinZone",{&yes,&t1,&t2,&t3,&t4}).toBool(),"regular tetrahedron radius sqrt3 interior");check(!call("withinZone",{&no,&t1,&t2,&t3,&t4}).toBool(),"regular tetrahedron radius sqrt3 exterior");
 auto sphere=node(BRepPrimAPI_MakeSphere(2).Face());expectedError([&]{call("withinZone",{&f.p,&sphere});},"IndeterminateGeometry","curved reference needs global extrema proof");
}
void asymptotic(Fixture& f){
 auto line=node(BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(10,0,0)).Edge());auto& plane=f.faces.at("bottom");check(call("asymptotic",{&line,&plane}).toBool(),"planar line has zero normal curvature");
 auto arc=node(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(5,4,0),gp_Dir(0,0,1)),1)).Edge());check(call("asymptotic",{&arc,&plane}).toBool(),"planar curved edge has zero normal curvature");check(!call("asymptotic",{&line,&f.faces.at("top")}).toBool(),"off-surface line fails containment");
 auto cylinder=BRepPrimAPI_MakeCylinder(2,6).Shape();int generators=0,circles=0;
 for(TopExp_Explorer faces(cylinder,TopAbs_FACE);faces.More();faces.Next())if(BRepAdaptor_Surface(TopoDS::Face(faces.Current())).GetType()==GeomAbs_Cylinder){auto lateral=node(faces.Current()),reversed=node(faces.Current().Reversed());for(TopExp_Explorer edges(lateral.shape,TopAbs_EDGE);edges.More();edges.Next()){
  auto edge=node(edges.Current());auto type=BRepAdaptor_Curve(TopoDS::Edge(edge.shape)).GetType();if(type==GeomAbs_Line){check(call("asymptotic",{&edge,&lateral}).toBool(),"cylinder generator normal curvature zero");check(call("asymptotic",{&edge,&reversed}).toBool(),"normal reversal preserves zero curvature");++generators;}else if(type==GeomAbs_Circle){check(!call("asymptotic",{&edge,&lateral}).toBool(),"cylinder section normal curvature nonzero");++circles;}
 }}check(generators>0&&circles>0,"cylinder controls include both curve classes");
 auto sphere=node(BRepPrimAPI_MakeSphere(2).Face());bool regular=false;for(TopExp_Explorer e(sphere.shape,TopAbs_EDGE);e.More();e.Next())if(!BRep_Tool::Degenerated(TopoDS::Edge(e.Current()))){auto edge=node(e.Current());check(!call("asymptotic",{&edge,&sphere}).toBool(),"sphere has nonzero normal curvature in every regular direction");regular=true;break;}check(regular,"regular spherical edge tested");
 expectedError([&]{call("asymptotic",{&f.p,&plane});},"TypeError","asymptotic requires an edge");
}
}
int main(int argc,char** argv){
 std::string method=argc>1?argv[1]:"minDistance";
 try{Fixture f;std::ostringstream before;BRepTools::Write(f.root,before);
  if(method=="minDistance")minDistance(f);else if(method=="minAngle")minAngle(f);else if(method=="area")area(f);else if(method=="volume")volume(f);else if(method=="parallel")parallel(f);else if(method=="orthogonal")orthogonal(f);else if(method=="concentric")concentric(f);else if(method=="coplanar")coplanar(f);else if(method=="intersects")intersects(f);else if(method=="skew")skew(f);else if(method=="in")containment(f);else if(method=="compound")compoundUnion(f);else if(method=="tangent")tangent(f);else if(method=="convex")convex(f);else if(method=="concave")concave(f);else if(method=="connected")connected(f);else if(method=="projOverlap")projOverlap(f);else if(method=="withinZone")withinZone(f);else if(method=="asymptotic")asymptotic(f);else throw std::invalid_argument("Unknown method "+method);
  std::ostringstream after;BRepTools::Write(f.root,after);check(before.str()==after.str(),"borrowed fixture unchanged");
 }catch(const Standard_Failure& e){++failures;std::cerr<<e.GetMessageString()<<'\n';}catch(const std::exception& e){++failures;std::cerr<<e.what()<<'\n';}
 std::cout<<QJsonDocument(QJsonObject{{"method",QString::fromStdString(method)},{"assertions",assertions},{"failures",failures},{"measurements",measurements}}).toJson(QJsonDocument::Compact).constData()<<'\n';return failures?1:0;
}
