#pragma once

#include <Geom_BSplineSurface.hxx>
#include <gp_Pln.hxx>
#include <gp_Ax1.hxx>
#include <TopoDS_Face.hxx>
#include <string>
#include <array>
#include <functional>

namespace cadval::spline_offset {

// Sufficient local wall test for oppositely oriented, trimmed spline extrusions.
// The measured gap and permitted displacement error are lengths in model units.
bool withinExtrudedWallGap(const TopoDS_Face& a, const TopoDS_Face& b, double gap, double precision);

// Internal positive-filter specialization. Rejected excludes every supported
// chart before measuring distance; it is not a public false/error result.
// Unknown preflight cases use the original certificate with the actual measured
// gap. The callback runs at most once and its exceptions are never intercepted.
enum class WallGapCandidateResult { Rejected, Accepted, Unresolved };
WallGapCandidateResult withinExtrudedWallGapCandidate(
    const TopoDS_Face& a, const TopoDS_Face& b, double precision,
    const std::function<double()>& measureGap);


// Coordinates below are normalized independently to each support's [0,1]^2.
// bU = reverseU ? 1-x : x, x = swapUV ? aV : aU;
// bV = reverseV ? 1-y : y, y = swapUV ? aU : aV.
struct ChartMap {
    bool swapUV = false;
    bool reverseU = false;
    bool reverseV = false;
};

struct Result {
    bool certified = false;
    // Reporting approximation only. The proof uses the exact rational below.
    double squaredGap = 0.0;
    std::string squaredGapExact;
    std::string reason;
    ChartMap map;
};

// Sufficient exact certificate over the WHOLE closed support rectangle, under
// the given affine chart. The caller must establish actual open trim overlap.
// Inputs are interpreted as exact stored binary doubles. No sampling/tolerance
// establishes a positive result. Failure means Indeterminate, never false.
// Supports bounded nonperiodic, clamped, positive-weight, C1 rational splines;
// certifies both surfaces regular and the tangent correspondence positive
// definite, excluding a focal crossing along the straight normal-offset
// homotopy. Makes no nearest-distance/injectivity claim.
Result certify(const Handle(Geom_BSplineSurface)& a,
               const Handle(Geom_BSplineSurface)& b,
               ChartMap map = {});

// Exact coplanarity of Euclidean poles, positive weights, and certified regular
// support. The returned gp_Pln normal is a floating reporting/kernel value;
// no floating tolerance participates in the coplanarity proof.
bool certifiedPlane(const Handle(Geom_BSplineSurface)& surface,
                    gp_Pln& plane, std::string* reason = nullptr,
                    std::array<std::string,3>* exactNormal = nullptr);

// Sufficient exact LOCAL surface-of-revolution support certificate about the
// supplied axis: the rotational vector field is everywhere tangent, the whole
// support is regular, and it never touches the axis. Same spline/resource domain
// as certify(). Does not certify a complete revolution of the trimmed face,
// unique axis, material side, adjacency, or a fillet role. Failure is unresolved.
bool certifiedRotationalSupport(const Handle(Geom_BSplineSurface)& surface,
                               const gp_Ax1& axis,
                               std::string* reason = nullptr);

} // namespace cadval::spline_offset
