#pragma once
#include <TopoDS_Shape.hxx>

// Numerical integration accuracy, independent of geometric/model tolerances.
// Successive adaptive agreement is an estimate, never a rigorous enclosure.
namespace ShapeMeasures {
constexpr double RelativeAgreement = 1e-8;
double area(const TopoDS_Shape& shape, bool skipShared = false);
double signedVolume(const TopoDS_Shape& shape, bool onlyClosed = false,
                    bool skipShared = false);
}
