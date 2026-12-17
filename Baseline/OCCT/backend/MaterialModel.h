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
// Requires complete source shells. Throws on invalid, touching, intersecting,
// outside or nested cavities; never repairs a damaged material boundary.
TopoDS_Solid assembleMaterial(const TopoDS_Shell& outer,
                             const std::vector<TopoDS_Shell>& cavities);
