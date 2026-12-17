#include "backend/BrepOperations.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <QJsonArray>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <iostream>
#include <cmath>

namespace {
int assertions=0,failures=0;
void check(bool value,const char* label){++assertions;if(!value){++failures;std::cerr<<"FAIL "<<label<<'\n';}}
void near(double actual,double expected,const char* label){check(std::abs(actual-expected)<1e-8,label);}
GeometryObject node(const TopoDS_Shape& shape){GeometryObject result;result.shape=shape;return result;}
QJsonObject call(const QString& op,const GeometryObject& a,const GeometryObject& b){return BrepOperations::evaluate(op,{{&a,nullptr},{&b,nullptr}});}
GeometryObject cylinder(gp_Pnt origin,gp_Dir axis,double radius,double low=0,double high=10){
    return node(BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(origin,axis),radius),0,2*std::acos(-1.0),low,high).Face());
}
void derivatives(const QJsonObject& result,double left,double right){
    const auto witnesses=result.value("witnesses").toArray();
    check(!witnesses.isEmpty(),"extrema witnesses present");
    for(const auto& item:witnesses){
        const auto witness=item.toObject();
        check(witness.contains("radiusDerivativeLeft"),"left radius derivative available");
        check(witness.contains("radiusDerivativeRight"),"right radius derivative available");
        near(witness.value("radiusDerivativeLeft").toDouble(),left,"left analytic sensitivity");
        near(witness.value("radiusDerivativeRight").toDouble(),right,"right analytic sensitivity");
    }
}
}

int main(){
    try{
        auto a=cylinder(gp_Pnt(0,0,0),gp_Dir(0,0,1),2);
        auto b=cylinder(gp_Pnt(8,0,0),gp_Dir(0,0,1),3);
        auto result=call("taApproxDistanceGeometry",a,b);
        near(result.value("nominal").toDouble(),3,"offset parallel cylinder nominal");
        near(result.value("nominal").toDouble(),call("minDistance",a,b).value("value").toDouble(),"nominal operator identity");
        derivatives(result,-1,-1);
        derivatives(call("taApproxDistanceGeometry",b,a),-1,-1);
        check(!result.value("uniqueMinimumEstablished").toBool(),"no invented uniqueness certificate");

        // The independent endpoint formula is sqrt((8-2-3)^2+(6-1)^2).
        // This rejects both a carrier-gap shortcut and forced unit derivatives.
        a=cylinder(gp_Pnt(0,0,0),gp_Dir(0,0,1),2,0,1);
        b=cylinder(gp_Pnt(8,0,0),gp_Dir(0,0,1),3,6,7);
        result=call("taApproxDistanceGeometry",a,b);
        near(result.value("nominal").toDouble(),std::sqrt(34.0),"trim endpoint distance");
        derivatives(result,-3/std::sqrt(34.0),-3/std::sqrt(34.0));

        a=cylinder(gp_Pnt(0,0,0),gp_Dir(0,0,1),2,-10,10);
        b=cylinder(gp_Pnt(0,8,0),gp_Dir(1,0,0),3,-10,10);
        result=call("taApproxDistanceGeometry",a,b);
        near(result.value("nominal").toDouble(),3,"skew axes cylinder nominal");
        derivatives(result,-1,-1);

        // PDF example: cylinder center (42,15), R=5, plane through (60,15)
        // with normal (cos20,sin20); exact distance is 18*cos20-5.
        const double angle=20*std::acos(-1.0)/180,cosine=std::cos(angle),sine=std::sin(angle);
        a=cylinder(gp_Pnt(42,15,0),gp_Dir(0,0,1),5,-10,10);
        b=node(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(60,15,0),gp_Dir(cosine,sine,0)),-100,100,-100,100).Face());
        result=call("taApproxDistanceGeometry",a,b);
        near(result.value("nominal").toDouble(),18*cosine-5,"PDF oblique plane-cylinder distance");
        check(result.value("directionCertificate")=="attained-analytic-carrier-bound","PDF global common-normal certificate");
        check(result.value("right").toObject().value("kind")=="plane","plane descriptor");
        for(const auto& item:result.value("witnesses").toArray()){
            auto witness=item.toObject();
            near(witness.value("radiusDerivativeLeft").toDouble(),-1,"PDF radius derivative");
            near(witness.value("direction").toArray()[0].toDouble(),cosine,"PDF x translation projection");
            near(witness.value("direction").toArray()[1].toDouble(),sine,"PDF y translation projection");
            check(!witness.contains("radiusDerivativeRight"),"plane has no invented radius derivative");
            check(witness.value("rawDirection").toArray().size()==3,"raw numerical witness direction retained");
            check(witness.value("direction").toArray()==result.value("witnesses").toArray()[0].toObject().value("direction").toArray(),
                  "all continuum minima use same established normal");
        }
        const auto reversed=call("taApproxDistanceGeometry",b,a);
        check(reversed.contains("directionCertificate"),"reversed plane-cylinder bound attained");
        for(const auto& item:reversed.value("witnesses").toArray()){
            near(item.toObject().value("direction").toArray()[0].toDouble(),-cosine,"reversed analytic direction");
            near(item.toObject().value("radiusDerivativeRight").toDouble(),-1,"reversed analytic radius rate");
        }
        auto disjoint=node(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(60,15,40),gp_Dir(cosine,sine,0)),-5,5,-5,5).Face());
        auto disjointResult=call("taApproxDistanceGeometry",a,disjoint);
        check(!disjointResult.contains("directionCertificate"),"disjoint trims do not inherit carrier normal");
        check(disjointResult.value("nominal").toDouble()>18*cosine-5,"disjoint trim distance exceeds carrier bound");
        auto crossed=cylinder(gp_Pnt(42,15,0),gp_Dir(0,.1,1),5,-10,10);
        check(!call("taApproxDistanceGeometry",crossed,b).contains("directionCertificate"),"crossed axis has no parallel-carrier certificate");
        auto intersects=cylinder(gp_Pnt(60,15,0),gp_Dir(0,0,1),5,-10,10);
        check(!call("taApproxDistanceGeometry",intersects,b).contains("directionCertificate"),"intersecting carriers have no positive common direction");
        auto planeA=node(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0,0,0),gp_Dir(0,0,1)),-10,10,-10,10).Face());
        auto planeB=node(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0,0,3),gp_Dir(0,0,1)),-10,10,-10,10).Face());
        check(call("taApproxDistanceGeometry",planeA,planeB).contains("directionCertificate"),"overlapping parallel planes attain support bound");
        auto planeAway=node(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(40,0,3),gp_Dir(0,0,1)),-10,10,-10,10).Face());
        check(!call("taApproxDistanceGeometry",planeA,planeAway).contains("directionCertificate"),"disjoint parallel planes keep endpoint direction");
        auto descriptor=BrepOperations::evaluate("taFaceDescriptor",{{&a,nullptr}});
        check(descriptor.value("axis").toArray().size()==3,"cylinder axis descriptor");
        near(descriptor.value("origin").toArray()[0].toDouble(),42,"cylinder origin descriptor");

        result=call("taApproxDistanceGeometry",a,a);
        near(result.value("nominal").toDouble(),0,"coincident nominal");
        check(result.value("witnesses").toArray().isEmpty(),"coincident faces have no invented direction");
        check(result.value("witnessStatus")=="zero-or-unresolved-separation","contact degeneracy exposed");
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 2;}
    std::cout<<assertions<<" assertions, "<<failures<<" failures\n";
    return failures?1:0;
}
