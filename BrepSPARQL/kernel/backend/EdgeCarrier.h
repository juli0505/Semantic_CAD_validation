#pragma once
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <optional>

// Certificate for the curve trace/parameter domain, not tolerance-displaced vertices.
// The actual visible replacement remains the complete wire in the query hierarchy.
struct EdgeCarrierCertificate {
    TopoDS_Edge original;
    double first=0.,last=0.;
    int parts=0;
};
std::optional<EdgeCarrierCertificate> certifyEdgeCarrierPartition(
    const TopoDS_Edge& original,const TopoDS_Shape& replacement);
