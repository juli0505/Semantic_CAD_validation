#include "EdgeCarrier.h"
#include <BRep_Tool.hxx>
#include <Geom_Curve.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopLoc_Location.hxx>
#include <Precision.hxx>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {
bool ordinary(TopAbs_Orientation o){return o==TopAbs_FORWARD||o==TopAbs_REVERSED;}
bool bounded(double a,double b){return std::isfinite(a)&&std::isfinite(b)&&
    !Precision::IsInfinite(a)&&!Precision::IsInfinite(b)&&a<b;}
}
std::optional<EdgeCarrierCertificate> certifyEdgeCarrierPartition(
    const TopoDS_Edge& original,const TopoDS_Shape& replacement){
    if(original.IsNull()||replacement.IsNull()||replacement.ShapeType()!=TopAbs_WIRE||
       !ordinary(original.Orientation())||!ordinary(replacement.Orientation())||BRep_Tool::Degenerated(original))return {};
    TopLoc_Location originalLocation;double first=0,last=0;
    const auto curve=BRep_Tool::Curve(original,originalLocation,first,last);
    if(curve.IsNull()||!bounded(first,last))return {};
    std::vector<std::pair<double,double>> ranges;
    for(TopoDS_Iterator it(replacement,true,true);it.More();it.Next()){
        const auto& part=it.Value();
        if(part.ShapeType()!=TopAbs_EDGE||!ordinary(part.Orientation()))return {};
        const auto edge=TopoDS::Edge(part);if(BRep_Tool::Degenerated(edge))return {};
        TopLoc_Location location;double a=0,b=0;
        const auto partCurve=BRep_Tool::Curve(edge,location,a,b);
        if(partCurve.IsNull()||partCurve!=curve||!location.IsEqual(originalLocation)||!bounded(a,b))return {};
        ranges.emplace_back(a,b);
    }
    if(ranges.empty())return {};
    std::sort(ranges.begin(),ranges.end());
    if(ranges.front().first!=first||ranges.back().second!=last)return {};
    for(size_t i=1;i<ranges.size();i++)if(ranges[i-1].second!=ranges[i].first)return {};
    return EdgeCarrierCertificate{original,first,last,int(ranges.size())};
}
