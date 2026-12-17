#include "backend/ParallelRelation.h"
#include "backend/BrepOperations.h"
#include "ExactOffsetFixture.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRep_Builder.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <Geom_Plane.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <TopoDS.hxx>
#include <gp.hxx>
#include <thread>
#include <atomic>
#include <sstream>
#include <iostream>

namespace {
int count=0,failures=0;
void check(bool value,const char* message){++count;if(!value){++failures;std::cerr<<"FAIL "<<message<<'\n';}}
GeometryObject face(const Handle(Geom_Surface)& surface){GeometryObject o;o.shape=BRepBuilderAPI_MakeFace(surface,0,1,0,1,1e-7).Face();return o;}
std::string outcome(const GeometryObject& a,const GeometryObject& b,const char* operation="parallel"){
    try{const auto value=BrepOperations::evaluate(operation,{{&a,nullptr},{&b,nullptr}});
        return value.value("type").toString().toStdString()+":"+(value.value("value").toBool()?"true":"false");}
    catch(const std::exception& e){return e.what();}
}
void run(){
    auto plane=face(new Geom_Plane(gp_Pnt(0,0,0),gp_Dir(0,0,1)));
    auto above=face(new Geom_Plane(gp_Pnt(0,0,2),gp_Dir(0,0,1)));
    auto cross=face(new Geom_Plane(gp_Pnt(),gp_Dir(1,0,0)));
    auto near=face(new Geom_Plane(gp_Pnt(),gp_Dir(1e-13,0,1)));
    const auto nearError=outcome(plane,near);
    check(nearError.find("IndeterminateGeometry: parallel:")==0,"near error retains original prefix");
    enableParallelFaceCache(plane);enableParallelFaceCache(above);enableParallelFaceCache(near);
    check(!plane.parallelFaceCache.value&&!above.parallelFaceCache.value,"cache payload allocation is lazy");
    std::atomic<int> errors{0};std::vector<std::thread> threads;
    for(int i=0;i<8;++i)threads.emplace_back([&]{for(int j=0;j<20;++j)try{if(!certifiedParallel(plane,above)||rejectParallelCandidate(plane,above))++errors;}catch(...){++errors;}});
    for(auto& thread:threads)thread.join();check(errors==0,"concurrent first use and repeated cache reads");
    check(plane.parallelFaceCache.value&&above.parallelFaceCache.value,"first read installs object-owned cache");
    check(outcome(plane,near)==nearError,"cached public near error unchanged");
    auto copy=plane;check(!copy.parallelFaceCache.value,"copy construction drops cache");
    copy.shape=cross.shape;check(!certifiedParallel(copy,above),"mutated copy uses current face");
    copy=plane;check(!copy.parallelFaceCache.value,"copy assignment drops cache");
    plane.shape=cross.shape;check(!certifiedParallel(plane,above),"replaced cached face bypasses stale carrier");
    plane.shape=above.shape;gp_Trsf turn;turn.SetValues(0,0,1,0,0,1,0,0,-1,0,0,0);
    plane.shape.Location(TopLoc_Location(turn));check(!certifiedParallel(plane,above),"location change bypasses stale carrier");
    auto apex=face(new Geom_ConicalSurface(gp_Ax3(gp::XOY()),.3,0));
    const auto apexError=outcome(apex,apex);enableParallelFaceCache(apex);
    check(apexError.find("IndeterminateGeometry: parallel:")==0 && outcome(apex,apex)==apexError,"classification exception cached with original type/text");
    check(outcome(apex,apex,"parallelCandidate")==apexError,"unrejected unknown preserves error");
    GeometryObject bad;TopoDS_Face invalid;BRep_Builder builder;builder.MakeFace(invalid);bad.shape=invalid;
    const auto invalidError=outcome(bad,above);enableParallelFaceCache(bad);
    check(invalidError.find("TypeError: parallel:")==0 && outcome(bad,above)==invalidError,"invalid cached face retains error");
    check(outcome(bad,above,"parallelCandidate")==invalidError,"unknown descriptor cannot suppress invalid error");
    auto pair=cadval::test_fixture::varyingCurvatureOffset();auto a=face(pair.first),b=face(pair.second);
    check(BRepCheck_Analyzer(a.shape).IsValid()&&BRepCheck_Analyzer(b.shape).IsValid(),"exact offset fixtures valid");
    std::ostringstream before,after;BRepTools::Write(a.shape,before);
    enableParallelFaceCache(a);enableParallelFaceCache(b);
    check(!rejectParallelCandidate(a,b)&&certifiedParallel(a,b),"rational varying-curvature positive survives");
    for(int swap=0;swap<2;++swap)for(int ru=0;ru<2;++ru)for(int rv=0;rv<2;++rv){
        auto mapped=Handle(Geom_BSplineSurface)::DownCast(pair.second->Copy());
        if(swap)mapped->ExchangeUV();if(ru)mapped->UReverse();if(rv)mapped->VReverse();auto c=face(mapped);
        check(!rejectParallelCandidate(a,c)&&certifiedParallel(a,c),"positive survives all eight chart maps");
    }
    auto warped=Handle(Geom_BSplineSurface)::DownCast(pair.second->Copy());auto corner=warped->Pole(1,1);corner.SetZ(corner.Z()+.125);warped->SetPole(1,1,corner);auto c=face(warped);
    const auto original=outcome(a,c);
    check(original.find("IndeterminateGeometry: parallel:")==0,"corner mismatch remains public indeterminate");
    check(rejectParallelCandidate(a,c)&&rejectParallelCandidate(c,a),"corner mismatch rejection symmetric");
    check(outcome(a,c,"parallelCandidate")=="parallelCandidateRejected:false","rejection is distinct non-fact marker");
    for(auto* object:{&a,&b,&c}){gp_Trsf transform;transform.SetValues(0,-1,0,4,1,0,0,-2,0,0,1,8);object->shape.Location(TopLoc_Location(transform));}
    check(!rejectParallelCandidate(a,b)&&certifiedParallel(a,b),"located positive uses transformed surface coordinates");
    check(rejectParallelCandidate(a,c),"located negative uses transformed surface coordinates");
    auto cylinder=face(new Geom_CylindricalSurface(gp_Ax3(gp::XOY()),2));
    check(rejectParallelCandidate(a,cylinder),"spline and analytic cylinder cannot share accepted family");
    auto flat=face(new Geom_Plane(gp_Pnt(),gp_Dir(0,0,1)));
    check(rejectParallelCandidate(a,flat),"noncoplanar pole subset excludes plane family");
    GeometryObject direction;direction.direction=gp_Dir(0,0,1);
    check(!rejectParallelCandidate(direction,flat)&&outcome(direction,flat,"parallelCandidate")==outcome(direction,flat),"nonface roles retain original errors");
    // Restore location solely to compare unchanged serialized source topology.
    a.shape.Location(TopLoc_Location());BRepTools::Write(a.shape,after);
    check(before.str()==after.str(),"preparation and rejection do not mutate source topology");
}
}
int main(){try{run();}catch(const std::exception& e){++failures;std::cerr<<e.what()<<'\n';}catch(const Standard_Failure& e){++failures;std::cerr<<e.GetMessageString()<<'\n';}std::cout<<"assertions="<<count<<" failures="<<failures<<'\n';return failures?1:0;}
