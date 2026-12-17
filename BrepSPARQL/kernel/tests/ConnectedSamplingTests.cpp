#include "backend/BrepOperations.h"
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <QJsonDocument>
#include <QtGlobal>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>

namespace {
int checks=0,failures=0;
void check(bool ok,const char* label){++checks;if(!ok){++failures;std::cerr<<"FAIL "<<label<<'\n';}}
GeometryObject node(const TopoDS_Shape& s){GeometryObject o;o.shape=s;return o;}
bool connected(const GeometryObject& a,const GeometryObject& b,const TopoDS_Shape* root){
    auto r=BrepOperations::evaluate("connected",{{&a,root},{&b,root}});
    if(r.value("type")!="boolean"||!r.value("value").isBool())throw std::runtime_error("expected Boolean");
    return r.value("value").toBool();
}
template<class F>void error(F&& f,const char* expected){
    try{f();check(false,expected);}catch(const std::exception& e){check(std::string(e.what()).find(expected)!=std::string::npos,expected);}
}
GeometryObject xFace(const TopoDS_Shape& s,double x){
    for(TopExp_Explorer e(s,TopAbs_FACE);e.More();e.Next()){
        auto f=TopoDS::Face(e.Current());BRepAdaptor_Surface surface(f);
        if(surface.GetType()==GeomAbs_Plane&&std::abs(surface.Plane().Axis().Direction().X())>.99&&
           std::abs(surface.Plane().Location().X()-x)<1e-9)return node(f);
    }
    throw std::runtime_error("missing analytic fixture face");
}
std::string bytes(const TopoDS_Shape& s){std::ostringstream out;BRepTools::Write(s,out);return out.str();}
}
int main(int argc,char** argv){
    const QByteArray previous=qgetenv("CADVAL_CONNECTED_MAX_CANDIDATES");
    const bool hadPrevious=qEnvironmentVariableIsSet("CADVAL_CONNECTED_MAX_CANDIDATES");
    const bool baseline=argc>1&&std::string(argv[1])=="--baseline";
    QJsonArray budgets,baselineBridge;
    try{
        // Two full plates joined by an off-center rectangular material bridge.
        // Independent witness: (x,6,4.5), 0<x<10, is strictly inside the solid.
        auto left=BRepPrimAPI_MakeBox(1,8,6).Shape();
        auto right=BRepPrimAPI_MakeBox(gp_Pnt(9,0,0),1,8,6).Shape();
        auto bridge=BRepPrimAPI_MakeBox(gp_Pnt(.5,5,3.75),9,2,1.5).Shape();
        BRepAlgoAPI_Fuse first(left,bridge);check(first.IsDone(),"first union succeeds");
        BRepAlgoAPI_Fuse second(first.Shape(),right);check(second.IsDone(),"second union succeeds");
        auto root=second.Shape();check(BRepCheck_Analyzer(root).IsValid(),"bridge solid valid");
        auto a=xFace(root,0),b=xFace(root,10);const auto before=bytes(root);
        GProp_GProps props;BRepGProp::VolumeProperties(root,props);
        check(std::abs(props.Mass()-120)<1e-7,"bridge volume120 from three analytic boxes");
        // Midpoint grid chord y=4,z=3 is outside the bridge. Near x=1 and9,
        // no chord from that center can reach the off-center bridge interior.
        if(baseline){
            qputenv("CADVAL_CONNECTED_MAX_CANDIDATES","64");
            int misses=0;
            for(bool reversed:{false,true})try{
                bool result=reversed?connected(b,a,&root):connected(a,b,&root);
                check(result,"baseline returned witness must agree with analytic positive");baselineBridge.append(result);
            }catch(const std::exception& e){
                check(std::string(e.what()).find("witness search budget exhausted")!=std::string::npos,"baseline bounded-search error");
                ++misses;baselineBridge.append(QString::fromUtf8(e.what()));
            }
            check(misses>0,"old prefix misses a real bridge connection in at least one order");
        }else{
            bool found=false;
            for(int budget:{1,2,3,7,16,31,63,64,65,99,256}){
                qputenv("CADVAL_CONNECTED_MAX_CANDIDATES",QByteArray::number(budget));
                bool forward=connected(a,b,&root),reverse=connected(b,a,&root);
                check(forward==reverse,"same result with reversed operands at every budget");
                check(!found||forward,"larger budget retains discovered witness");
                if(budget==1)check(!forward,"budget1 intentionally misses existing bridge witness");
                if(budget>=64)check(forward,"balanced default budget finds off-center bridge");
                check(connected(a,b,&root)==forward,"repeat result is deterministic");
                budgets.append(QJsonObject{{"budget",budget},{"forward",forward},{"reverse",reverse}});
                found=found||forward;
            }
            qputenv("CADVAL_CONNECTED_MAX_CANDIDATES","64");
            gp_Trsf move;move.SetTranslation(gp_Vec(13,-7,4));
            auto moved=BRepBuilderAPI_Transform(root,move,true).Shape();
            auto movedA=xFace(moved,13),movedB=xFace(moved,23);
            check(connected(movedA,movedB,&moved),"translated bridge retains analytic positive");
            qputenv("CADVAL_CONNECTED_MAX_CANDIDATES","0");
            error([&]{connected(a,b,&root);},"TypeError");
            qputenv("CADVAL_CONNECTED_MAX_CANDIDATES","64");
        }
        check(bytes(root)==before,"all connected calls preserve exact bridge BRep");
        auto box=BRepPrimAPI_MakeBox(10,8,6).Shape();auto x0=xFace(box,0),x10=xFace(box,10);
        for(int budget:{1,2,3,63,64}){
            qputenv("CADVAL_CONNECTED_MAX_CANDIDATES",QByteArray::number(budget));
            check(connected(x0,x10,&box)&&connected(x10,x0,&box),"opposite box faces true at every tested budget");
            check(!connected(x0,x0,&box),"coplanar same-face chord is an established negative");
        }
        qputenv("CADVAL_CONNECTED_MAX_CANDIDATES","64");
        if(!baseline){
            // Paper B1 reuse of interior samples: only operands with reuseIntermediates read or
            // write the frozen slot (B0 never does), and the value is unchanged by reuse.
            auto x0r=xFace(box,0),x10r=xFace(box,10);
            x0r.interiorSampleCache.frozenShape=x0r.shape;x10r.interiorSampleCache.frozenShape=x10r.shape;
            auto call=[&](bool reuse){
                BrepOperand first{&x0r,&box},second{&x10r,&box};first.reuseIntermediates=second.reuseIntermediates=reuse;
                return BrepOperations::evaluate("connected",{first,second});
            };
            auto direct=call(false);
            check(!x0r.interiorSampleCache.value&&!x10r.interiorSampleCache.value,"B0 path writes no interior samples");
            check(!direct.contains("orderInvariant"),"B0 result carries no GR1 certificate");
            auto reused=call(true);
            check(x0r.interiorSampleCache.value&&x10r.interiorSampleCache.value,"B1 path stores interior samples");
            check(reused.value("value")==direct.value("value"),"B1 reuse returns the B0 value");
            check(!reused.contains("orderInvariant"),"operands without material ownership are not GR1-certified");
            check(call(true).value("value")==direct.value("value"),"second B1 call from cached samples returns the B0 value");
            // The slot is really read: an empty cached sample list leaves no candidate segment.
            auto saved=x0r.interiorSampleCache.value;
            x0r.interiorSampleCache.value=std::make_shared<const std::vector<gp_Pnt>>();
            check(!call(true).value("value").toBool(),"B1 reads the cached samples");
            check(call(false).value("value")==direct.value("value"),"B0 ignores the slot");
            // A replaced shape invalidates the slot: the samples are recomputed, not read.
            x0r.interiorSampleCache.frozenShape=x10r.shape;
            check(call(true).value("value")==direct.value("value"),"changed shape bypasses the slot");
            x0r.interiorSampleCache.value=saved;x0r.interiorSampleCache.frozenShape=x0r.shape;
        }
        auto outer=BRepPrimAPI_MakeCylinder(5,6).Shape(),hole=BRepPrimAPI_MakeCylinder(3,6).Shape();
        BRepAlgoAPI_Cut cut(outer,hole);check(cut.IsDone(),"analytic tube cut succeeds");
        auto tube=cut.Shape();check(BRepCheck_Analyzer(tube).IsValid(),"analytic tube valid");
        GeometryObject inner;
        for(TopExp_Explorer e(tube,TopAbs_FACE);e.More();e.Next()){
            BRepAdaptor_Surface s(TopoDS::Face(e.Current()));
            if(s.GetType()==GeomAbs_Cylinder&&std::abs(s.Cylinder().Radius()-3)<1e-9)inner=node(e.Current());
        }
        check(!inner.shape.IsNull(),"inner cylindrical face found");
        if(baseline)error([&]{connected(inner,inner,&tube);},"witness search budget exhausted");
        else check(!connected(inner,inner,&tube),"inner cylinder chords lie in convex void, not material");
        GeometryObject p;p.point=gp_Pnt(0,0,0);
        error([&]{connected(p,a,&root);},"TypeError");
        if(!baseline)error([&]{connected(a,b,nullptr);},"TypeError");
        // No valid closed region: do not turn a geometry-precondition failure into false.
        TopoDS_Shape open=a.shape;
        error([&]{connected(a,b,&open);},"no valid closed material region");
    }catch(const std::exception& e){check(false,e.what());}
    if(hadPrevious)qputenv("CADVAL_CONNECTED_MAX_CANDIDATES",previous);else qunsetenv("CADVAL_CONNECTED_MAX_CANDIDATES");
    std::cout<<QJsonDocument(QJsonObject{{"baseline",baseline},{"assertions",checks},{"failures",failures},{"bridgeBudgets",budgets},{"baselineBridge",baselineBridge}}).toJson(QJsonDocument::Compact).constData()<<'\n';
    return failures?1:0;
}
