#pragma once
#include "GeometryHierarchy.h"
#include <vector>

// Certificates for the limited fixed-axis radial-size variation model. Throws
// IndeterminateGeometry when a regular trimmed branch cannot be established.
QJsonObject toleranceRadialGeometry(const GeometryObject& left,const GeometryObject& right,bool forAngle);

// Approximate DLM support. Descriptors use analytic carrier placement, while
// witnesses are extrema of the actual trimmed faces. The caller supplies the
// ordinary minDistance result; no carrier gap replaces that nominal value.
QJsonObject toleranceFaceDescriptor(const GeometryObject& object);
QJsonObject toleranceApproxDistanceGeometry(const GeometryObject& left,const GeometryObject& right,double nominal);

// Restricted whole-model affine submodel: one complete source-owned material
// region, planar faces and straight physical source edges. This only inspects
// geometry; no manufacturing deviations or altered topology are introduced.
QJsonObject toleranceAffineEdgeModel(const TopoDS_Shape& root,const MaterialModel& material,
    const SourceFaceBoundaries& boundaries,const std::vector<const GeometryObject*>& faces);

// Actual source-owned analytic circular rims of a cylindrical face. Unsupported
// boundary representations remain explicit; no near-circular spline inference.
QJsonObject toleranceCircularRims(const GeometryObject& face,const SourceFaceBoundaries& boundaries);

// Model-owned source edge graph for conditional finite common similarities.
// Arclengths belong to original source edge occurrences, not repaired fragments.
// Incomplete records remain in the graph with explicit validity/coverage flags.
QJsonObject tolerancePhysicalEdgeModel(const SourceFaceBoundaries& boundaries,
    const std::vector<const GeometryObject*>& faces);

// Optional propagated axial station model for complete orthogonal polyhedra.
QJsonObject toleranceAxialEdgeModel(const GeometryObject& left,const GeometryObject& right,
    const TopoDS_Shape& root,const MaterialModel& material,const SourceFaceBoundaries& boundaries,
    const std::vector<const GeometryObject*>& faces);
