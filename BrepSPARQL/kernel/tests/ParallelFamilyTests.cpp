#include "backend/ParallelRelation.h"
#include "ExactOffsetFixture.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <Geom_Line.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Plane.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <GeomConvert.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TopoDS.hxx>
#include <Precision.hxx>
#include <gp.hxx>
#include <QJsonDocument>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <sstream>

namespace {
int assertions=0,failures=0;
void check(bool ok,const char* message){++assertions;if(!ok){++failures;std::cerr<<"FAIL "<<message<<'\n';}}
template<class F>void error(F f,const char* kind,const char* message){try{f();check(false,message);}catch(const std::exception& e){check(std::string(e.what()).find(kind)!=std::string::npos,message);}}
GeometryObject surface(const Handle(Geom_Surface)& s){GeometryObject o;o.surface=s;return o;}
GeometryObject curve(const Handle(Geom_Curve)& c){GeometryObject o;o.curve=c;return o;}
GeometryObject direction(double x,double y,double z){GeometryObject o;o.direction=gp_Dir(x,y,z);return o;}
GeometryObject face(const Handle(Geom_Surface)& s,double u0=0,double u1=1,double v0=0,double v1=1){
    GeometryObject o;o.shape=BRepBuilderAPI_MakeFace(s,u0,u1,v0,v1,1e-7).Face();check(BRepCheck_Analyzer(o.shape).IsValid(),"independent fixture face valid");return o;
}
GeometryObject plane(double z,double u0=0,double u1=1){return face(new Geom_Plane(gp_Pnt(0,0,z),gp_Dir(0,0,1)),u0,u1);}
bool parallel(const GeometryObject& a,const GeometryObject& b){return certifiedParallel(a,b);}
void triple(const GeometryObject& a,const GeometryObject& b,const GeometryObject& c,const char* message){
    std::array<const GeometryObject*,3> values{&a,&b,&c};std::array<int,3> permutation{0,1,2};
    do{check(parallel(*values[permutation[0]],*values[permutation[1]])&&parallel(*values[permutation[1]],*values[permutation[2]])&&parallel(*values[permutation[0]],*values[permutation[2]]),message);}while(std::next_permutation(permutation.begin(),permutation.end()));
}
void negative(const GeometryObject& a,const GeometryObject& b,const GeometryObject& c,const char* message){
    check(parallel(a,b)&&!parallel(b,c)&&!parallel(a,c),message);check(parallel(b,a)&&!parallel(c,b)&&!parallel(c,a),"negative certificate symmetric");
}
Handle(Geom_BSplineSurface) splineCylinder(double radius){
    TColgp_Array2OfPnt p(1,3,1,2);TColStd_Array2OfReal w(1,3,1,2);double x[]={radius,radius,0},y[]={0,radius,radius},weight[]={1,1,2};
    for(int i=1;i<=3;++i)for(int j=1;j<=2;++j){p(i,j)=gp_Pnt(x[i-1],y[i-1],6*(j-1));w(i,j)=weight[i-1];}
    TColStd_Array1OfReal knots(1,2);knots(1)=0;knots(2)=1;TColStd_Array1OfInteger u(1,2),v(1,2);u.Init(3);v.Init(2);
    return new Geom_BSplineSurface(p,w,knots,knots,u,v,2,1);
}
void rolesAndPlanes(){
    auto x=direction(1,0,0),opposite=direction(-1,0,0),y=direction(0,1,0);
    auto line=curve(new Geom_Line(gp_Pnt(10,2,3),gp_Dir(1,0,0)));
    triple(x,opposite,line,"unoriented straight family transitive");negative(x,line,y,"straight negative propagation");
    GeometryObject edge;edge.shape=BRepBuilderAPI_MakeEdge(gp_Pnt(4,2,3),gp_Pnt(9,2,3)).Edge();check(parallel(x,edge),"straight bounded edge ignores position");
    auto a=plane(0,0,2),b=plane(1,1,4),c=plane(2,3,5);
    triple(a,b,c,"disjoint endpoint trims do not break plane transitivity");
    auto sideways=face(new Geom_Plane(gp_Pnt(0,0,0),gp_Dir(1,0,0)));negative(a,b,sideways,"plane negative propagation");
    GeometryObject reversed=a;reversed.shape=a.shape.Reversed();check(parallel(reversed,c),"face sense irrelevant");
    check(parallelDomain(x)=="line"&&parallelDomain(a)=="surface","validated direction and surface domains");
    error([&]{parallel(x,a);},"TypeError","line/plane excluded");error([&]{parallel(a,x);},"TypeError","plane/line excluded");
    auto cylinder=surface(new Geom_CylindricalSurface(gp_Ax3(gp::XOY()),2));error([&]{parallel(x,cylinder);},"TypeError","line/cylinder excluded");
    GeometryObject point;point.point=gp_Pnt();error([&]{parallelDomain(point);},"TypeError","point cannot seed a parallel inference");
    TColgp_Array1OfPnt poles(1,4);for(int i=1;i<=4;++i)poles(i)=gp_Pnt(i,2,3);
    auto splineLine=curve(new Geom_BezierCurve(poles));check(parallelDomain(splineLine)=="line"&&parallel(x,splineLine),"exact regular straight spline recognized");
    auto diagonal=direction(1,1,1),diagonalBack=direction(-1,-1,-1);check(parallel(diagonal,diagonalBack),"oblique rational products cancel exactly");
    poles(3)=gp_Pnt(3,2.125,3);auto bent=curve(new Geom_BezierCurve(poles));error([&]{parallelDomain(bent);},"IndeterminateGeometry","bent spline not assigned guessed line role");
    auto bs=GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(new Geom_Plane(gp_Pnt(0,0,8),gp_Dir(0,0,-1)),0.,1.,0.,1.));
    auto splinePlane=face(bs);triple(a,c,splinePlane,"certified spline plane shares analytic family");
    gp_Trsf move;move.SetTranslation(gp_Vec(8,-4,2));GeometryObject translatedA,translatedC;translatedA.shape=BRepBuilderAPI_Transform(a.shape,move,true).Shape();translatedC.shape=BRepBuilderAPI_Transform(c.shape,move,true).Shape();check(parallel(translatedA,translatedC),"exact common translation preserves plane family");
    gp_Trsf halfTurn;halfTurn.SetValues(-1,0,0,0,0,-1,0,0,0,0,1,0);GeometryObject rotatedA,rotatedC;rotatedA.shape=BRepBuilderAPI_Transform(a.shape,halfTurn,true).Shape();rotatedC.shape=BRepBuilderAPI_Transform(c.shape,halfTurn,true).Shape();check(parallel(rotatedA,rotatedC),"exact rigid half-turn preserves family");
}
void planarCurvesAndNearCases(){
    auto a=curve(new Geom_Circle(gp_Ax2(gp_Pnt(0,0,0),gp_Dir(0,0,1)),2));
    auto b=curve(new Geom_Ellipse(gp_Ax2(gp_Pnt(8,4,2),gp_Dir(0,0,-1)),4,2));
    auto c=curve(new Geom_Circle(gp_Ax2(gp_Pnt(-8,9,10),gp_Dir(0,0,1)),3));
    triple(a,b,c,"circle/ellipse support-plane orientation transitive");check(parallelDomain(a)=="planarCurve","planar curve domain");
    auto perpendicular=curve(new Geom_Circle(gp_Ax2(gp_Pnt(),gp_Dir(1,0,0)),2));negative(a,b,perpendicular,"planar curve negative propagation");
    error([&]{parallel(a,plane(0));},"TypeError","curve/face excluded");error([&]{parallel(a,direction(1,0,0));},"TypeError","straight/circular domains excluded");
    double epsilon=Precision::Angular();auto d0=direction(1,0,0),d1=direction(1,.75*epsilon,0),d2=direction(1,1.5*epsilon,0);
    error([&]{parallel(d0,d1);},"IndeterminateGeometry","first near-angle link unresolved");error([&]{parallel(d1,d2);},"IndeterminateGeometry","second near-angle link unresolved");check(!parallel(d0,d2),"separated tolerance-chain endpoints certified distinct");
    check(parallel(d1,d1),"exact represented near direction is reflexive");
}
void curvedAnalytic(){
    auto axis=gp_Ax3(gp::XOY());auto shiftedAxis=gp_Ax3(gp_Pnt(0,0,16),gp_Dir(0,0,-1));
    auto a=surface(new Geom_CylindricalSurface(axis,2)),b=surface(new Geom_CylindricalSurface(shiftedAxis,3)),c=surface(new Geom_CylindricalSurface(axis,4));
    triple(a,b,c,"coaxial cylinders form offset family");auto displaced=surface(new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(1,0,0),gp_Dir(0,0,1)),3));negative(a,b,displaced,"parallel displaced axes are different surface families");
    auto nearAxis=surface(new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(1e-8,0,0),gp_Dir(0,0,1)),3));error([&]{parallel(a,nearAxis);},"IndeterminateGeometry","near axis unresolved");
    auto s1=surface(new Geom_SphericalSurface(axis,2)),s2=surface(new Geom_SphericalSurface(axis,3)),s3=surface(new Geom_SphericalSurface(axis,4));triple(s1,s2,s3,"concentric spheres form offset family");
    auto otherSphere=surface(new Geom_SphericalSurface(gp_Ax3(gp_Pnt(1,0,0),gp_Dir(0,0,1)),2));negative(s1,s2,otherSphere,"sphere-center negative propagation");check(!parallel(a,s1),"distinct regular analytic families false");
    auto cone1=face(new Geom_ConicalSurface(axis,.3,2));
    auto cone2=face(new Geom_ConicalSurface(gp_Ax3(gp_Pnt(0,0,3),gp_Dir(0,0,1)),.3,3));
    auto cone3=face(new Geom_ConicalSurface(gp_Ax3(gp_Pnt(0,0,7),gp_Dir(0,0,-1)),-.3,4),0,1,-1,0);
    triple(cone1,cone2,cone3,"cone axial shifts and reversed parameter axes preserve opening");
    auto otherOpening=face(new Geom_ConicalSurface(axis,-.3,2));negative(cone1,cone2,otherOpening,"opposite cone openings are different families");
    auto negativeNappe=face(new Geom_ConicalSurface(axis,.3,2),0,1,-12,-10);check(parallel(negativeNappe,otherOpening),"negative radial branch normalizes actual opening");
    auto apex=face(new Geom_ConicalSurface(axis,.3,0),0,1,0,1);error([&]{parallelDomain(apex);},"IndeterminateGeometry","apex boundary does not seed regular-family reasoning");
    auto nearAngle=face(new Geom_ConicalSurface(axis,.3+5e-13,2));error([&]{parallel(cone1,nearAngle);},"IndeterminateGeometry","near cone angle unresolved");
    auto changedAngle=face(new Geom_ConicalSurface(axis,.4,2));check(!parallel(cone1,changedAngle),"different cone semiangles false");
    auto unboundedCone=surface(new Geom_ConicalSurface(axis,.3,2));error([&]{parallelDomain(unboundedCone);},"IndeterminateGeometry","raw cone has no certified nappe");
    auto t1=surface(new Geom_ToroidalSurface(axis,8,1)),t2=surface(new Geom_ToroidalSurface(axis,8,2)),t3=surface(new Geom_ToroidalSurface(axis,8,3));triple(t1,t2,t3,"regular tori with common spine form offset family");
    auto changedSpine=surface(new Geom_ToroidalSurface(axis,9,2));negative(t1,t2,changedSpine,"different torus spines false");
    auto horn=surface(new Geom_ToroidalSurface(axis,2,2));error([&]{parallelDomain(horn);},"IndeterminateGeometry","horn torus cannot seed reasoning");
}
void splineFamilies(){
    auto s1=splineCylinder(2),s2=splineCylinder(3),s3=splineCylinder(4);
    auto a=face(s1,0,.2,0,1),b=face(s2,.3,.6,0,1),c=face(s3,.8,1,0,1);
    triple(a,b,c,"distinct exact rational spline offsets compose despite disjoint trims");
    auto pair=cadval::test_fixture::varyingCurvatureOffset();auto reversed=Handle(Geom_BSplineSurface)::DownCast(pair.first->Copy());reversed->ExchangeUV();reversed->UReverse();
    auto p=face(pair.first,0,.2,0,1),q=face(pair.second,.8,1,0,1),r=face(reversed);
    triple(p,q,r,"variable-curvature whole-support chart maps compose");
    auto warped=Handle(Geom_BSplineSurface)::DownCast(pair.second->Copy());auto pole=warped->Pole(3,2);pole.SetZ(pole.Z()+.001);warped->SetPole(3,2,pole);
    error([&]{parallel(p,face(warped));},"IndeterminateGeometry","failed freeform proof is not false");
    auto sub=Handle(Geom_BSplineSurface)::DownCast(pair.first->Copy());sub->Segment(0,.5,0,1);
    error([&]{parallel(p,face(sub,0,.5,0,1));},"IndeterminateGeometry","different full spline domains need a separate continuation certificate");
    std::ostringstream before,after;BRepTools::Write(p.shape,before);check(parallel(p,q),"repeat exact spline certificate");BRepTools::Write(p.shape,after);check(before.str()==after.str(),"parallel leaves source BRep unchanged");
}
}
int main(){
    try{std::cerr<<"RUN roles/planes\n";rolesAndPlanes();std::cerr<<"RUN curves/near\n";planarCurvesAndNearCases();std::cerr<<"RUN curved analytic\n";curvedAnalytic();std::cerr<<"RUN spline families\n";splineFamilies();}
    catch(const std::exception& e){++failures;std::cerr<<"UNEXPECTED "<<e.what()<<'\n';}
    catch(const Standard_Failure& e){++failures;std::cerr<<"OCC "<<e.GetMessageString()<<'\n';}
    std::cout<<QJsonDocument(QJsonObject{{"assertions",assertions},{"failures",failures}}).toJson(QJsonDocument::Compact).constData()<<'\n';return failures?1:0;
}
