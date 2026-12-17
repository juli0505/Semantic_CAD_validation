#pragma once
#include <QMap>
#include <QSet>
#include <QString>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <vector>

// Source incidence is independent of private copied/reoriented material topology.
struct MaterialRegion {
    QSet<QString> faces;
    TopoDS_Solid solid;
    QString failure;
};
struct MaterialModel {
    QMap<QString, MaterialRegion> regions;
};
// Working precision in mm for solid repair. Measurement predicates keep their own precision.
inline constexpr double solidRepairPrecisionMm=0.001;
// Requires complete closed source shells. A failed repair or ambiguous cavity is an error.
TopoDS_Solid assembleMaterial(const TopoDS_Shell& outer,
                             const std::vector<TopoDS_Shell>& cavities);
