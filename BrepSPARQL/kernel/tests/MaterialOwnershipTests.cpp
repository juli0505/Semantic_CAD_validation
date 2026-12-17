#include "backend/MaterialModel.h"
#include "backend/BrepOperations.h"
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRep_Builder.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>
#include <cmath>
#include <iostream>
#include <sstream>

namespace {
int checks=0,failures=0;
void check(bool result,const char* message){++checks;if(!result){++failures;std::cerr<<message<<'\n';}}
template<class F> void rejects(F function,const char* message){try{function();check(false,message);}catch(const std::exception&){check(true,message);}catch(const Standard_Failure&){check(false,"unexpected uncaught OCCT failure");}}
TopoDS_Shell shell(const TopoDS_Shape& shape){return TopoDS::Shell(TopExp_Explorer(shape,TopAbs_SHELL).Current());}
GeometryObject face(const TopoDS_Shape& shape,const char* id){GeometryObject result;result.id=id;result.shape=TopExp_Explorer(shape,TopAbs_FACE).Current();return result;}
double volume(const TopoDS_Shape& shape){GProp_GProps properties;BRepGProp::VolumeProperties(shape,properties);return properties.Mass();}
std::string bytes(const TopoDS_Shape& shape){std::ostringstream stream;BRepTools::Write(shape,stream);return stream.str();}
bool connected(const GeometryObject& a,const GeometryObject& b,const TopoDS_Shape& root,const MaterialModel& material){return BrepOperations::evaluate("connected",{{&a,&root,&material},{&b,&root,&material}}).value("value").toBool();}
}
int main(){
    try {
        const double pi=std::acos(-1.);
        auto exterior=BRepPrimAPI_MakeSphere(10).Shape(),cavity=BRepPrimAPI_MakeSphere(5).Shape();
        auto outer=shell(exterior),inner=shell(cavity);const auto beforeOuter=bytes(outer),beforeInner=bytes(inner);
        auto hollow=assembleMaterial(outer,{inner});
        check(BRepCheck_Analyzer(hollow).IsValid(),"hollow material is valid");
        check(std::abs(volume(hollow)-4*pi*(1000-125)/3)<1e-8,"hollow volume subtracts the analytic cavity");
        auto reversedOuter=outer,reversedInner=inner;reversedOuter.Reverse();reversedInner.Reverse();
        auto reversed=assembleMaterial(reversedOuter,{reversedInner});
        check(std::abs(volume(reversed)-volume(hollow))<1e-8,"role normalization is invariant to input shell orientation");
        check(bytes(outer)==beforeOuter&&bytes(inner)==beforeInner,"material assembly preserves inspection shell bytes");
        auto filled=assembleMaterial(outer,{});
        check(std::abs(volume(filled)-4*pi*1000/3)<1e-8,"filled volume is analytic sphere volume");
        auto firstHole=shell(BRepPrimAPI_MakeSphere(gp_Pnt(-4,0,0),2).Shape());
        auto secondHole=shell(BRepPrimAPI_MakeSphere(gp_Pnt(4,0,0),2).Shape());
        auto two=assembleMaterial(outer,{firstHole,secondHole});
        check(std::abs(volume(two)-4*pi*(1000-16)/3)<1e-8,"two disjoint cavities subtract twice");
        rejects([&]{assembleMaterial(outer,{inner,shell(BRepPrimAPI_MakeSphere(2).Shape())});},"nested cavity rejected");
        rejects([&]{assembleMaterial(outer,{inner,shell(BRepPrimAPI_MakeSphere(gp_Pnt(3,0,0),4).Shape())});},"overlapping cavities rejected");
        rejects([&]{assembleMaterial(outer,{shell(BRepPrimAPI_MakeSphere(gp_Pnt(20,0,0),2).Shape())});},"outside cavity rejected");
        rejects([&]{assembleMaterial(outer,{shell(BRepPrimAPI_MakeSphere(gp_Pnt(9,0,0),2).Shape())});},"crossing exterior rejected");
        rejects([&]{assembleMaterial(outer,{shell(BRepPrimAPI_MakeSphere(gp_Pnt(8,0,0),2).Shape())});},"touching exterior rejected");
        rejects([&]{assembleMaterial(outer,{firstHole,firstHole});},"duplicate cavity rejected");
        rejects([&]{assembleMaterial(TopoDS_Shell(),{});},"missing exterior rejected");
        BRep_Builder builder;TopoDS_Shell open;builder.MakeShell(open);
        builder.Add(open,BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0,0,0),gp_Dir(0,0,1)),0,1,0,1).Face());
        rejects([&]{assembleMaterial(open,{});},"open material boundary rejected");
        TopoDS_Shell disconnected;builder.MakeShell(disconnected);
        for(const auto& part:{firstHole,secondHole})for(TopExp_Explorer ex(part,TopAbs_FACE);ex.More();ex.Next())builder.Add(disconnected,ex.Current());
        rejects([&]{assembleMaterial(disconnected,{});},"disconnected source shell rejected");
        GeometryObject inside=face(cavity,"inner"),outside=face(exterior,"outer");
        MaterialModel material;material.regions["owner"]={{"inner","outer"},hollow,{}};
        check(!connected(inside,inside,exterior,material),"inner sphere chords are void, not material");
        check(connected(outside,inside,exterior,material)&&connected(inside,outside,exterior,material),"outer to inner radial material chord in both orders");
        material.regions["owner"]={{"outer"},filled,{}};
        check(connected(outside,outside,exterior,material),"filled sphere self connection has material witness");
        material.regions["other"]={{"inner"},assembleMaterial(inner,{}),{}};
        check(!connected(outside,inside,exterior,material)&&!connected(inside,outside,exterior,material),"complete distinct source owners are negative");
        material.regions["broken"]={{"inner"},TopoDS_Solid(),"damaged source boundary"};
        rejects([&]{connected(outside,inside,exterior,material);},"relevant broken owner errors alongside unrelated good owners");
        rejects([&]{connected(inside,outside,exterior,material);},"broken owner error is order independent");
        material.regions.remove("broken");material.regions.remove("other");
        rejects([&]{connected(outside,inside,exterior,material);},"missing source ownership errors instead of false");
        check(connected(outside,outside,exterior,material),"unrelated unavailable source face does not poison verified material");
        rejects([&]{BrepOperations::evaluate("connected",{{&outside,&exterior},{&inside,&exterior}});},"legacy missing-membership fallback errors instead of false");
        auto box=BRepPrimAPI_MakeBox(10,8,6).Shape();GeometryObject bottom;bottom.id="bottom";
        for(TopExp_Explorer ex(box,TopAbs_FACE);ex.More();ex.Next()){
            BRepAdaptor_Surface support(TopoDS::Face(ex.Current()));
            if(support.GetType()==GeomAbs_Plane&&std::abs(support.Plane().Axis().Direction().Z())>.99
                &&std::abs(support.Plane().Location().Z())<1e-12)bottom.shape=ex.Current();
        }
        check(!bottom.shape.IsNull(),"box bottom source face found");
        auto sheet=[](double z,const char* id){GeometryObject object;object.id=id;
            object.shape=BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0,0,z),gp_Dir(0,0,1)),0,10,0,8).Face();return object;};
        auto distant=sheet(20,"sheet"),overlap=sheet(3,"sheet"),touching=sheet(6,"sheet"),near=sheet(6+5e-8,"sheet");
        MaterialModel boxMaterial;boxMaterial.regions["box"]={{"bottom"},TopoDS::Solid(box),{}};
        const auto boxBefore=bytes(box),sheetBefore=bytes(distant.shape);
        check(!connected(bottom,distant,box,boxMaterial)&&!connected(distant,bottom,box,boxMaterial),"unowned distant sheet is certified negative in both orders");
        auto reversedBottom=bottom,reversedSheet=distant;reversedBottom.shape.Reverse();reversedSheet.shape.Reverse();
        check(!connected(reversedBottom,distant,box,boxMaterial)&&!connected(distant,reversedBottom,box,boxMaterial)
            &&!connected(bottom,reversedSheet,box,boxMaterial)&&!connected(reversedSheet,bottom,box,boxMaterial),"bounds exclusion is independent of both face orientations");
        rejects([&]{connected(bottom,overlap,box,boxMaterial);},"intersecting unowned face remains unresolved");
        rejects([&]{connected(overlap,bottom,box,boxMaterial);},"intersecting unowned face remains unresolved in reverse");
        rejects([&]{connected(bottom,touching,box,boxMaterial);},"touching bounds cannot certify a negative");
        rejects([&]{connected(bottom,near,box,boxMaterial);},"OCCT tolerance-inclusive bounds reject a sub-tolerance gap");
        auto otherDistant=sheet(30,"otherSheet");
        rejects([&]{connected(distant,otherDistant,box,boxMaterial);},"two unowned disjoint faces remain unresolved");
        boxMaterial.regions["broken"]={{"bottom"},TopoDS_Solid(),"damaged source boundary"};
        rejects([&]{connected(bottom,distant,box,boxMaterial);},"malformed known owner cannot use distant bounds exclusion");
        boxMaterial.regions["broken"].faces={"sheet"};
        rejects([&]{connected(bottom,distant,box,boxMaterial);},"malformed second owner is not treated as missing ownership");
        boxMaterial.regions.remove("broken");
        boxMaterial.regions["tall"]={{"bottom"},TopoDS::Solid(BRepPrimAPI_MakeBox(10,8,30).Shape()),{}};
        rejects([&]{connected(bottom,distant,box,boxMaterial);},"every verified known owner must be disjoint");
        boxMaterial.regions.remove("tall");
        GeometryObject top;top.id="top";
        for(TopExp_Explorer ex(box,TopAbs_FACE);ex.More();ex.Next()){
            BRepAdaptor_Surface support(TopoDS::Face(ex.Current()));
            if(support.GetType()==GeomAbs_Plane && std::abs(support.Plane().Axis().Direction().Z())>.99
                && std::abs(support.Plane().Location().Z()-6)<1e-8)top.shape=ex.Current();
        }
        auto voidShell=shell(BRepPrimAPI_MakeSphere(gp_Pnt(5,4,3),1).Shape());
        MaterialModel shared;
        shared.regions["z-full"]={{"bottom","top"},TopoDS::Solid(box),{}};
        shared.regions["a-with-cavity"]={{"bottom","top"},assembleMaterial(shell(box),{voidShell}),{}};
        auto previousBudget=qgetenv("CADVAL_CONNECTED_MAX_CANDIDATES");
        for(int budget:{1,2}){
            qputenv("CADVAL_CONNECTED_MAX_CANDIDATES",QByteArray::number(budget));
            check(connected(top,bottom,box,shared)==(budget==2),"budget reaches second material owner only on attempt two");
            check(connected(bottom,top,box,shared)==(budget==2),"same ordered regions for swapped faces");
        }
        if(previousBudget.isNull())qunsetenv("CADVAL_CONNECTED_MAX_CANDIDATES");
        else qputenv("CADVAL_CONNECTED_MAX_CANDIDATES",previousBudget);
        GeometryObject unbounded;unbounded.id="sheet";unbounded.shape=BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0,0,20),gp_Dir(0,0,1))).Face();
        rejects([&]{connected(bottom,unbounded,box,boxMaterial);},"unbounded other face cannot use finite bounds certificate");
        check(bytes(box)==boxBefore&&bytes(distant.shape)==sheetBefore,"bounds exclusions preserve input BReps");
    }catch(const std::exception& error){check(false,error.what());}catch(const Standard_Failure& error){check(false,error.GetMessageString());}
    std::cout<<checks<<" assertions, "<<failures<<" failures\n";return failures?1:0;
}
