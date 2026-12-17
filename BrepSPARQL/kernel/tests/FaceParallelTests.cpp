#include "backend/BrepOperations.h"
#include "backend/SplineOffsetCertificate.h"
#include "ExactOffsetFixture.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <GeomConvert.hxx>
#include <Geom2d_Line.hxx>
#include <BRep_Builder.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TopoDS.hxx>
#include <gp.hxx>
#include <QJsonDocument>
#include <sstream>
#include <iostream>
#include <cmath>

namespace {
int assertions=0,failures=0;const double pi=std::acos(-1.0);
void check(bool ok,const char* label){++assertions;if(!ok){++failures;std::cerr<<"FAIL "<<label<<'\n';}}
bool parallel(const TopoDS_Face& a,const TopoDS_Face& b){GeometryObject x,y;x.shape=a;y.shape=b;auto r=BrepOperations::evaluate("parallel",{{&x,nullptr},{&y,nullptr}});if(r.value("type")!="boolean")throw std::runtime_error("wrong result datatype");return r.value("value").toBool();}
template<class F>void indeterminate(F f,const char* label){try{f();check(false,label);}catch(const std::exception& e){check(std::string(e.what()).find("IndeterminateGeometry")!=std::string::npos,label);}}
TopoDS_Face face(const Handle(Geom_Surface)& s,double u0=0,double u1=1,double v0=0,double v1=1){auto f=BRepBuilderAPI_MakeFace(s,u0,u1,v0,v1,1e-7).Face();check(BRepCheck_Analyzer(f).IsValid(),"fixture face valid");return f;}
TopoDS_Face rectangle(double x,double y,double z,double dx,double dy){BRepBuilderAPI_MakePolygon p;p.Add(gp_Pnt(x,y,z));p.Add(gp_Pnt(x+dx,y,z));p.Add(gp_Pnt(x+dx,y+dy,z));p.Add(gp_Pnt(x,y+dy,z));p.Close();return BRepBuilderAPI_MakeFace(p.Wire()).Face();}
Handle(Geom_BSplineSurface) cylinder(double radius){
 TColgp_Array2OfPnt p(1,3,1,2);TColStd_Array2OfReal w(1,3,1,2);double xx[]={radius,radius,0},yy[]={0,radius,radius},ww[]={1,1,2};
 for(int i=1;i<=3;++i)for(int j=1;j<=2;++j){p(i,j)=gp_Pnt(xx[i-1],yy[i-1],6*(j-1));w(i,j)=ww[i-1];}
 TColStd_Array1OfReal k(1,2);k(1)=0;k(2)=1;TColStd_Array1OfInteger u(1,2),v(1,2);u.Init(3);v.Init(2);return new Geom_BSplineSurface(p,w,k,k,u,v,2,1);
}
TopoDS_Face hole(const Handle(Geom_BSplineSurface)& s){
 auto f=face(s);BRepBuilderAPI_MakeWire w;BRep_Builder builder;
 auto edge=[&](bool uIso,double fixed,double lo,double hi,bool reverse){auto e=BRepBuilderAPI_MakeEdge(uIso?s->UIso(fixed):s->VIso(fixed),lo,hi).Edge();Handle(Geom2d_Curve) pc=uIso?Handle(Geom2d_Curve)(new Geom2d_Line(gp_Pnt2d(fixed,0),gp_Dir2d(0,1))):Handle(Geom2d_Curve)(new Geom2d_Line(gp_Pnt2d(0,fixed),gp_Dir2d(1,0)));builder.UpdateEdge(e,pc,s,TopLoc_Location(),1e-7);if(reverse)e.Reverse();w.Add(e);};
 edge(true,.25,.25,.75,false);edge(false,.75,.25,.75,false);edge(true,.75,.25,.75,true);edge(false,.25,.25,.75,true);BRepBuilderAPI_MakeFace make(f);make.Add(w.Wire());check(BRepCheck_Analyzer(make.Face()).IsValid(),"exact iso-line hole valid");return make.Face();
}
void primitives(){
 auto p=rectangle(0,0,0,4,4),q=rectangle(0,0,2,4,4),far=rectangle(5,0,2,4,4),touch=rectangle(4,0,2,4,4);check(parallel(p,q),"normal-separated planes parallel");check(parallel(p,far),"parallel plane carriers ignore disjoint trims");check(parallel(p,touch),"boundary-only trim overlap does not change parallelism");
 Handle(Geom_CylindricalSurface) a=new Geom_CylindricalSurface(gp_Ax3(gp::XOY()),2),b=new Geom_CylindricalSurface(gp_Ax3(gp::XOY()),3);auto ca=face(a,0,pi,0,6),cb=face(b,pi/2,1.5*pi,1,5);check(parallel(ca,cb),"coaxial cylinders constant radial gap");check(parallel(cb,ca),"cylinder symmetry");check(parallel(ca,face(b,0,pi,8,9)),"cylinder disjoint axial trims ignored");check(parallel(face(a,0,.5,0,6),face(b,1,1.5,0,6)),"cylinder disjoint angular trims ignored");check(parallel(face(a,-.2,.2,0,6),face(b,2*pi-.1,2*pi+.1,0,6)),"periodic seams do not alter carrier identity");
 Handle(Geom_CylindricalSurface) shifted=new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(1,0,0),gp_Dir(0,0,1)),3);check(!parallel(ca,face(shifted,0,pi,0,6)),"parallel displaced cylinder axes do not mean normal offset");
 Handle(Geom_SphericalSurface) sa=new Geom_SphericalSurface(gp_Ax3(gp::XOY()),2),sb=new Geom_SphericalSurface(gp_Ax3(gp::XOY()),3);check(parallel(face(sa,0,pi,-.5,.5),face(sb,.5,1.5,-.25,.25)),"concentric spherical patches");check(parallel(face(sa,0,.5,-.5,.5),face(sb,1,1.5,-.25,.25)),"sphere disjoint radial patches ignored");check(!parallel(p,face(sa,0,pi,-.5,.5)),"sphere is not plane offset");
 Handle(Geom_ConicalSurface) co1=new Geom_ConicalSurface(gp_Ax3(gp::XOY()),.3,2),co2=new Geom_ConicalSurface(gp_Ax3(gp::XOY()),.3,3);check(parallel(face(co1,0,1,0,4),face(co2,.2,.8,0,4)),"cone normal-foot UV shift");
 Handle(Geom_ToroidalSurface) t1=new Geom_ToroidalSurface(gp_Ax3(gp::XOY()),5,1),t2=new Geom_ToroidalSurface(gp_Ax3(gp::XOY()),5,2);check(parallel(face(t1,0,pi,0,pi),face(t2,.5,1.5,.5,1.5)),"ring torus minor-radius offset");check(parallel(face(t1,0,.2,0,.2),face(t2,1,1.2,0,.2)),"torus disjoint angular trims ignored");
}
void precisionAndFrames(){
 Handle(Geom_Plane) a=new Geom_Plane(gp_Pnt(0,0,0),gp_Dir(0,0,1)),tilted=new Geom_Plane(gp_Pnt(0,0,1),gp_Dir(5e-13,0,1));
 indeterminate([&]{parallel(face(a,0,1e9,0,1),face(tilted,0,1e9,0,1));},"tiny tilt amplified over long face is never accepted");
 Handle(Geom_CylindricalSurface) cylinderA=new Geom_CylindricalSurface(gp_Ax3(gp::XOY()),2),nearAxis=new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(1e-8,0,0),gp_Dir(0,0,1)),3);
 indeterminate([&]{parallel(face(cylinderA),face(nearAxis));},"near-equal cylinder axes are not exact offsets");
 Handle(Geom_ConicalSurface) coneA=new Geom_ConicalSurface(gp_Ax3(gp::XOY()),.3,2),coneB=new Geom_ConicalSurface(gp_Ax3(gp::XOY()),.3+5e-13,3);
 indeterminate([&]{parallel(face(coneA),face(coneB));},"near-equal cone angles are not certified");
 Handle(Geom_SphericalSurface) sphereA=new Geom_SphericalSurface(gp_Ax3(gp::XOY()),2),sphereB=new Geom_SphericalSurface(gp_Ax3(gp_Pnt(1e-8,0,0),gp_Dir(0,0,1)),3);
 indeterminate([&]{parallel(face(sphereA),face(sphereB));},"near-concentric spheres remain unresolved");
 gp_Ax3 indirect(gp::XOY());indirect.YReverse();Handle(Geom_CylindricalSurface) mirrored=new Geom_CylindricalSurface(indirect,3);
 check(parallel(face(cylinderA,0,1,0,6),face(mirrored,-1,0,0,6)),"indirect frame maps handedness");check(parallel(face(cylinderA,0,1,0,6),face(mirrored,0,1,0,6)),"reflected frame ignores trim overlap");
 Handle(Geom_CylindricalSurface) backwards=new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0,0,0),gp_Dir(0,0,-1),gp_Dir(1,0,0)),3);
 check(parallel(face(cylinderA,0,1,0,6),face(backwards,-1,0,-6,0)),"opposite cylinder axes and trim directions");
 Handle(Geom_Plane) raised=new Geom_Plane(gp_Pnt(0,0,2),gp_Dir(0,0,1));
 auto bsA=GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(a,0.0,1.0,0.0,1.0)),bsB=GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(raised,0.0,1.0,0.0,1.0));
 check(parallel(face(bsA),face(bsB)),"exact spline planes retain support-normal proof");
}
void splines(){
 auto a=cylinder(2),b=cylinder(3);auto x=face(a),y=face(b);std::ostringstream before;BRepTools::Write(x,before);check(parallel(x,y),"exact rational cylinder offset");check(parallel(y,x),"rational offset symmetry");
 auto pn=cadval::test_fixture::varyingCurvatureOffset();check(parallel(face(pn.first),face(pn.second)),"genuine variable-curvature offset certified");check(parallel(face(pn.first,.1,.8,.1,.8),face(pn.second,.4,.9,.4,.9)),"partial actual trim overlap");
 for(int bits=1;bits<8;++bits){auto reversed=Handle(Geom_BSplineSurface)::DownCast(pn.second->Copy());if(bits&1)reversed->ExchangeUV();if(bits&2)reversed->UReverse();if(bits&4)reversed->VReverse();check(parallel(face(pn.first),face(reversed)),"reverse/swap chart handled");}
 auto refined=Handle(Geom_BSplineSurface)::DownCast(pn.first->Copy());refined->InsertUKnot(.5,1,0,true);check(parallel(face(refined),face(pn.second)),"compatible knot refinement");
 check(parallel(TopoDS::Face(x.Reversed()),y),"face orientation does not change truth");gp_Trsf tr;tr.SetTranslation(gp_Vec(4,-2,8));check(parallel(TopoDS::Face(BRepBuilderAPI_Transform(x,tr,true).Shape()),TopoDS::Face(BRepBuilderAPI_Transform(y,tr,true).Shape())),"common exact translation invariant");
 auto warped=Handle(Geom_BSplineSurface)::DownCast(pn.second->Copy());auto point=warped->Pole(3,2);point.SetZ(point.Z()+.001);warped->SetPole(3,2,point);indeterminate([&]{parallel(face(pn.first),face(warped));},"failed chart identity is not guessed false");
 check(parallel(face(pn.first,0,.2,0,1),face(pn.second,.8,1,0,1)),"whole-support offset certificate ignores disjoint trims");
 auto holeFace=hole(pn.second);check(parallel(face(pn.first,0,.2,0,1),holeFace),"holes preserve carrier identity");check(parallel(face(pn.first,.3,.7,.3,.7),holeFace),"hole-only trim correspondence does not change parallelism");
 auto antipodal=cylinder(-3);indeterminate([&]{parallel(x,face(antipodal));},"antipodal focal-crossing branch rejected");
 std::ostringstream after;BRepTools::Write(x,after);check(before.str()==after.str(),"borrowed source face unchanged");
}
}
void extrudedWallGaps(){
 auto inner=cylinder(2),outer=cylinder(3);
 const auto a=TopoDS::Face(face(inner).Reversed()), b=face(outer);
 auto verified=[](const TopoDS_Face& p,const TopoDS_Face& q){
     return cadval::spline_offset::withinExtrudedWallGap(p,q,1.0,1e-6);
 };
 check(verified(a,b)&&verified(b,a),"one mm wall on extruded arcs in either order");
 check(!verified(face(inner),b),"faces must face across the material");
 check(!verified(TopoDS::Face(face(inner,0,.2,0,1).Reversed()),face(outer,.8,1,0,1)),
       "disjoint trimmed arcs have no shared interior witness");
 auto swapped=Handle(Geom_BSplineSurface)::DownCast(outer->Copy());
 swapped->ExchangeUV();swapped->VReverse();
 check(verified(a,face(swapped)),"swapped and reversed extrusion chart");
 for(int j=1;j<=2;++j){
     auto p=outer->Pole(2,j);p.SetX(p.X()+.05);outer->SetPole(2,j,p);
 }
 check(!verified(a,face(outer)),"matching endpoints cannot hide a bulged middle");
}
void rotationalSupports(){
 auto s=cylinder(2);const gp_Ax1 axis(gp_Pnt(0,0,0),gp_Dir(0,0,1));std::string reason;
 auto certified=[&](const Handle(Geom_BSplineSurface)& surface,const gp_Ax1& a){return cadval::spline_offset::certifiedRotationalSupport(surface,a,&reason);};
 // Independent rational parameterization: x=2(1-t^2)/(1+t^2),
 // y=4t/(1+t^2), z=6v. Weights [1,1,2] avoid sqrt rounding.
 for(double t:{0.0,.25,.5,.75,1.0})for(double v:{0.0,.5,1.0}){
   auto p=s->Value(t,v);check(p.Distance(gp_Pnt(2*(1-t*t)/(1+t*t),4*t/(1+t*t),6*v))<1e-12,"independent rational circle equation");
 }
 check(certified(s,axis),"exact quarter cylinder rotational support");
 check(certified(s,gp_Ax1(gp_Pnt(0,0,17),gp_Dir(0,0,-1))),"axis origin shift and reversal invariant");
 for(int bits=1;bits<8;++bits){auto q=Handle(Geom_BSplineSurface)::DownCast(s->Copy());if(bits&1)q->ExchangeUV();if(bits&2)q->UReverse();if(bits&4)q->VReverse();check(certified(q,axis),"rotational certificate chart reversals/swaps");}
 auto refined=Handle(Geom_BSplineSurface)::DownCast(s->Copy());refined->IncreaseDegree(2,2);refined->InsertVKnot(.5,1,0,true);check(certified(refined,axis),"multiple exact axial knot cells");
 auto roundedRefinement=Handle(Geom_BSplineSurface)::DownCast(s->Copy());roundedRefinement->InsertUKnot(.5,1,0,true);check(!certified(roundedRefinement,axis),"rounded rational knot-insertion poles are not exact geometry");
 auto translated=Handle(Geom_BSplineSurface)::DownCast(s->Copy());translated->Translate(gp_Vec(4,-2,8));check(certified(translated,gp_Ax1(gp_Pnt(4,-2,8),gp_Dir(0,0,1))),"translated support and axis");
 check(!certified(s,gp_Ax1(gp_Pnt(.125,0,0),gp_Dir(0,0,1))),"offset axis unresolved");
 check(!certified(s,gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,0,1))),"tilted normalized axis unresolved");
 auto cone=Handle(Geom_BSplineSurface)::DownCast(s->Copy());for(int i=1;i<=3;++i){auto p=cone->Pole(i,2);p.SetX(2*p.X());p.SetY(2*p.Y());cone->SetPole(i,2,p);}check(certified(cone,axis),"nonconstant-radius exact cone support");
 auto bulged=Handle(Geom_BSplineSurface)::DownCast(s->Copy());bulged->IncreaseDegree(2,2);auto p=bulged->Pole(2,2);p.SetX(p.X()+.125);bulged->SetPole(2,2,p);check(!certified(bulged,axis),"interior bulge with unchanged circular bounds unresolved");
 auto apex=Handle(Geom_BSplineSurface)::DownCast(s->Copy());for(int i=1;i<=3;++i)apex->SetPole(i,1,gp_Pnt(0,0,0));check(!certified(apex,axis),"axis-touching singular support unresolved");
 Handle(Geom_CylindricalSurface) native=new Geom_CylindricalSurface(gp_Ax3(gp::XOY()),2);auto rounded=GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(native,0.0,pi/2,0.0,6.0));check(!certified(rounded,axis),"rounded standard conic weights not silently certified exact");
 auto evaluate=[&](const TopoDS_Face& f,const gp_Ax1& a){GeometryObject x,y;x.shape=f;y.surface=new Geom_CylindricalSurface(gp_Ax3(a.Location(),a.Direction()),2);return BrepOperations::evaluate("rotationalSupport",{{&x,nullptr},{&y,nullptr}}).value("value").toBool();};
 auto f=face(s);std::ostringstream before;BRepTools::Write(f,before);check(evaluate(f,axis),"native rotationalSupport dispatch");check(evaluate(TopoDS::Face(f.Reversed()),axis),"material orientation does not change support certificate");
 indeterminate([&]{evaluate(face(bulged),axis);},"dispatch failed spline proof is an error");
 std::ostringstream after;BRepTools::Write(f,after);check(before.str()==after.str(),"rotational proof preserves borrowed face");
 GeometryObject x,y;x.shape=f;y.surface=native;for(bool reverse:{false,true}){
  auto answer=BrepOperations::evaluate("concentric",{{reverse?&y:&x,nullptr},{reverse?&x:&y,nullptr}},1,true);
  check(answer.value("value").toBool(),"concentric certifies the mixed pair in both orders");
  check(!answer.contains("axisFirst")&&!answer.contains("axisSecond"),"pair proof supplies no reusable axis");
 }
}
int main(){try{std::cerr<<"RUN primitives\n";primitives();std::cerr<<"RUN precision/frames\n";precisionAndFrames();std::cerr<<"RUN splines\n";splines();extrudedWallGaps();std::cerr<<"RUN rotational supports\n";rotationalSupports();}catch(const std::exception& e){++failures;std::cerr<<"UNEXPECTED "<<e.what()<<'\n';}catch(const Standard_Failure& e){++failures;std::cerr<<"OCC "<<e.GetMessageString()<<'\n';}std::cout<<QJsonDocument(QJsonObject{{"assertions",assertions},{"failures",failures}}).toJson(QJsonDocument::Compact).constData()<<'\n';return failures?1:0;}
