#include "backend/SplineOffsetCertificate.h"
#include "backend/BrepOperations.h"
#include "ExactOffsetFixture.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <GeomConvert.hxx>
#include <TopoDS.hxx>
#include <Standard_Failure.hxx>
#include <iostream>
#include <sstream>
#include <BRepTools.hxx>
using Result=cadval::spline_offset::WallGapCandidateResult;
namespace {
int assertions=0,failures=0;
void check(bool value,const char* name){++assertions;if(!value){++failures;std::cerr<<"FAIL "<<name<<'\n';}}
TopoDS_Face face(const Handle(Geom_Surface)& s){auto f=BRepBuilderAPI_MakeFace(s,0,1,0,1,1e-7).Face();check(BRepCheck_Analyzer(f).IsValid(),"fixture face valid");return f;}
Handle(Geom_BSplineSurface) cylinder(double radius){
 TColgp_Array2OfPnt p(1,3,1,2);TColStd_Array2OfReal w(1,3,1,2);double xx[]={radius,radius,0},yy[]={0,radius,radius},ww[]={1,1,2};
 for(int i=1;i<=3;++i)for(int j=1;j<=2;++j){p(i,j)=gp_Pnt(xx[i-1],yy[i-1],6*(j-1));w(i,j)=ww[i-1];}
 TColStd_Array1OfReal k(1,2);k(1)=0;k(2)=1;TColStd_Array1OfInteger u(1,2),v(1,2);u.Init(3);v.Init(2);return new Geom_BSplineSurface(p,w,k,k,u,v,2,1);
}
std::string outcome(const char* operation,const TopoDS_Face& a,const TopoDS_Face& b,double precision){
 GeometryObject x,y;x.shape=a;y.shape=b;
 try{auto value=BrepOperations::evaluate(operation,{{&x,nullptr},{&y,nullptr}},precision);return value.value("type").toString().toStdString()+":"+(value.value("value").toBool()?"true":"false");}
 catch(const std::exception& e){return e.what();}
}
void run(){
 auto inner=cylinder(2),outer=cylinder(3);auto a=TopoDS::Face(face(inner).Reversed()),b=face(outer);
 auto probe=[&](const TopoDS_Face& x,const TopoDS_Face& y,double precision,double gap,int expectedCalls,Result expected){
  int calls=0;auto actual=cadval::spline_offset::withinExtrudedWallGapCandidate(x,y,precision,[&]{++calls;return gap;});
  check(calls==expectedCalls,"measured-gap callback count");check(actual==expected,"candidate classification");
  if(actual==Result::Rejected)check(!cadval::spline_offset::withinExtrudedWallGap(x,y,gap,precision),"rejection excludes original certificate");
  else check((actual==Result::Accepted)==cadval::spline_offset::withinExtrudedWallGap(x,y,gap,precision),"deferred original certificate result");
 };
 probe(a,b,1e-6,1,1,Result::Accepted);probe(b,a,1e-6,1,1,Result::Accepted);
 probe(face(inner),b,1e-6,1,0,Result::Rejected);
 gp_Trsf move;move.SetTranslation(gp_Vec(0,0,12));auto separated=TopoDS::Face(BRepBuilderAPI_Transform(b,move,true).Shape());
 probe(a,separated,1e-6,1,0,Result::Rejected);
 gp_Trsf turn;turn.SetRotation(gp_Ax1(gp_Pnt(),gp_Dir(1,0,0)),1.5707963267948966);auto crossed=TopoDS::Face(BRepBuilderAPI_Transform(b,turn,true).Shape());
 probe(a,crossed,1e-6,1,0,Result::Rejected);
 for(int bits=0;bits<8;++bits){
  auto mapped=Handle(Geom_BSplineSurface)::DownCast(outer->Copy());int flips=0;
  if(bits&1){mapped->ExchangeUV();flips++;}if(bits&2){mapped->UReverse();flips++;}if(bits&4){mapped->VReverse();flips++;}
  auto c=face(mapped);if(flips%2)c.Reverse();probe(a,c,1e-6,1,1,Result::Accepted);
 }
 auto variable=cadval::test_fixture::varyingCurvatureOffset();auto va=TopoDS::Face(face(variable.first).Reversed()),vb=face(variable.second);
 probe(va,vb,1e-6,cadval::test_fixture::exactOffsetGap,1,Result::Accepted);
 auto bulged=Handle(Geom_BSplineSurface)::DownCast(outer->Copy());for(int j=1;j<=2;j++){auto p=bulged->Pole(2,j);p.SetX(p.X()+.05);bulged->SetPole(2,j,p);}
 probe(a,face(bulged),1e-6,1,0,Result::Rejected);
 // Callback exceptions must not be caught as bounded proof failures.
 int calls=0;try{cadval::spline_offset::withinExtrudedWallGapCandidate(a,b,1e-6,[&]()->double{++calls;throw std::runtime_error("solver sentinel");});check(false,"solver runtime error propagated");}
 catch(const std::runtime_error& error){check(std::string(error.what())=="solver sentinel"&&calls==1,"solver runtime error propagated exactly once");}
 calls=0;try{cadval::spline_offset::withinExtrudedWallGapCandidate(a,b,1e-6,[&]()->double{++calls;throw Standard_Failure("kernel sentinel");});check(false,"kernel exception propagated");}
 catch(const Standard_Failure& error){check(std::string(error.GetMessageString())=="kernel sentinel"&&calls==1,"kernel exception propagated exactly once");}
 probe(a,b,1e-6,0,1,Result::Unresolved); // Cannot substitute an estimated d.
 check(outcome("hasEqualGap",a,b,1e-6)=="boolean:true","public actual OCCT distance positive unchanged");
 check(outcome("equalGapCandidate",a,b,1e-6)=="boolean:true","candidate actual OCCT distance positive");
 // The old certificate skips readSurface resource-cap failures for every
 // chart regardless of d; these must not force an unnecessary solver call.
 auto highDegree=Handle(Geom_BSplineSurface)::DownCast(outer->Copy());highDegree->IncreaseDegree(9,1);
 probe(a,face(highDegree),1e-6,1,0,Result::Rejected);
 auto wrong=face(inner);
 check(outcome("hasEqualGap",wrong,b,1e-6)=="IndeterminateGeometry: no verified extruded spline wall correspondence at the given precision","public unsupported error unchanged");
 check(outcome("equalGapCandidate",wrong,b,1e-6)=="equalGapCandidateRejected:false","positive exclusion is non-fact marker");
 check(outcome("hasEqualGap",a,b,-1)=="IndeterminateGeometry: no verified extruded spline wall correspondence at the given precision","public invalid precision remains original native error");
 std::ostringstream before,after;BRepTools::Write(a,before);probe(a,b,1e-6,1,1,Result::Accepted);BRepTools::Write(a,after);check(before.str()==after.str(),"preflight leaves BRep unchanged");
}
}
int main(){try{run();}catch(const std::exception& e){++failures;std::cerr<<"UNEXPECTED "<<e.what()<<'\n';}catch(const Standard_Failure& e){++failures;std::cerr<<"OCCT "<<e.GetMessageString()<<'\n';}std::cout<<"assertions="<<assertions<<" failures="<<failures<<'\n';return failures?1:0;}
