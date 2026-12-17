#include "backend/EdgeCarrier.h"
#include "backend/BrepOperations.h"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRep_Builder.hxx>
#include <Geom_Circle.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Trsf.hxx>
#include <iostream>
#include <cmath>

namespace {
int checks=0,failures=0;
void check(bool value,const char* name){++checks;if(!value){++failures;std::cerr<<name<<'\n';}}
TopoDS_Wire wire(std::initializer_list<TopoDS_Shape> edges){BRep_Builder b;TopoDS_Wire w;b.MakeWire(w);for(const auto& e:edges)b.Add(w,e);return w;}
}
int main(){
 const double pi=std::acos(-1.0);
 Handle(Geom_Circle) c=new Geom_Circle(gp_Ax2(gp_Pnt(0,0,0),gp_Dir(0,0,1)),5);
 const auto whole=BRepBuilderAPI_MakeEdge(c,0,2*pi).Edge();
 const auto a=BRepBuilderAPI_MakeEdge(c,0,pi).Edge(),b=BRepBuilderAPI_MakeEdge(c,pi,2*pi).Edge();
 const auto parts=wire({a,b});
 const auto good=certifyEdgeCarrierPartition(whole,parts);
 check(bool(good)&&good->parts==2,"exact two-part same-curve partition");
 check(bool(certifyEdgeCarrierPartition(whole,wire({b.Reversed(),a.Reversed()}))),"reversed occurrence order preserves curve trace");
 check(bool(certifyEdgeCarrierPartition(TopoDS::Edge(whole.Reversed()),parts.Reversed())),"reversed source and wire");
 check(!certifyEdgeCarrierPartition(whole,wire({a})),"incomplete domain rejected");
 check(!certifyEdgeCarrierPartition(whole,wire({a,a,b})),"duplicate interval rejected");
 check(!certifyEdgeCarrierPartition(whole,wire({a,BRepBuilderAPI_MakeEdge(c,pi+1e-10,2*pi).Edge()})),"tiny parameter gap rejected without tolerance");
 check(!certifyEdgeCarrierPartition(whole,wire({a,BRepBuilderAPI_MakeEdge(c,pi-1e-10,2*pi).Edge()})),"tiny overlap rejected");
 Handle(Geom_Circle) copy=Handle(Geom_Circle)::DownCast(c->Copy());
 check(!certifyEdgeCarrierPartition(whole,wire({a,BRepBuilderAPI_MakeEdge(copy,pi,2*pi).Edge()})),"equal-looking different curve handle rejected");
 gp_Trsf translation;translation.SetTranslation(gp_Vec(1,0,0));
 check(!certifyEdgeCarrierPartition(whole,wire({a,b.Moved(TopLoc_Location(translation))})),"different location rejected");
 check(!certifyEdgeCarrierPartition(whole,wire({a.Oriented(TopAbs_INTERNAL),b})),"internal occurrence rejected");
 check(!certifyEdgeCarrierPartition(whole,parts.Oriented(TopAbs_EXTERNAL)),"external wire rejected");
 check(!certifyEdgeCarrierPartition(whole,whole),"ordinary edge is not split wire");
 BRep_Builder builder;auto deg=BRepBuilderAPI_MakeEdge(c,pi,2*pi).Edge();builder.Degenerated(deg,true);
 check(!certifyEdgeCarrierPartition(whole,wire({a,deg})),"degenerate interval rejected");
 GeometryObject original,split,uncertified,point;original.shape=whole;split.shape=parts;split.sourceEdgeCarrier=whole;uncertified.shape=parts;point.point=gp_Pnt(0,0,0);
 for(const char* op:{"minAngle","parallel","orthogonal","concentric","coplanar","skew"}){
  try {auto direct=BrepOperations::evaluate(op,{{&original,nullptr},{&original,nullptr}},1);
   auto adapted=BrepOperations::evaluate(op,{{&split,nullptr},{&original,nullptr}},1);
   check(direct==adapted,op);
  }catch(const std::exception& e){std::cerr<<op<<": "<<e.what()<<'\n';check(false,"carrier operation threw");}
 }
 const auto direct=BrepOperations::evaluate("minDistance",{{&point,nullptr},{&original,nullptr}},1);
 const auto adapted=BrepOperations::evaluate("minDistance",{{&point,nullptr},{&split,nullptr}},1);
 check(std::abs(direct["value"].toDouble()-adapted["value"].toDouble())<1e-12,"distance uses complete visible wire");
 bool rejected=false;try{BrepOperations::evaluate("skew",{{&uncertified,nullptr},{&original,nullptr}},1);}catch(const std::exception&){rejected=true;}
 check(rejected,"ordinary uncertified wire not accepted as edge carrier");
 std::cout<<checks<<" checks, "<<failures<<" failures\n";return failures?1:0;
}
