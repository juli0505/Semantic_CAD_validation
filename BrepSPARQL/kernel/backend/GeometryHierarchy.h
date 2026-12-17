#pragma once
#include "BrepLoader.h"
#include "BrepQuerySource.h"
#include "MaterialModel.h"
#include <QJsonObject>
#include <QJsonArray>
#include <gp_Pnt.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Dir.hxx>
#include <gp_Ax2.hxx>
#include <gp_Vec.hxx>
#include <memory>
#include <map>
#include <optional>
#include <vector>

struct PreparedParallelFace;
// Cache ownership never propagates to local copies, whose geometry can be changed.
struct ParallelFaceCacheSlot {
    TopoDS_Shape frozenShape;
    mutable std::shared_ptr<PreparedParallelFace> value;
    ParallelFaceCacheSlot() = default;
    ParallelFaceCacheSlot(const ParallelFaceCacheSlot&) {}
    ParallelFaceCacheSlot& operator=(const ParallelFaceCacheSlot&) { value.reset(); frozenShape.Nullify(); return *this; }
};
// Paper configuration B1 (reuse of computed points): sampled interior points of an
// immutable query-owned face. Same copy semantics as ParallelFaceCacheSlot.
struct InteriorSampleCacheSlot {
    TopoDS_Shape frozenShape;
    mutable std::shared_ptr<const std::vector<gp_Pnt>> value;
    InteriorSampleCacheSlot() = default;
    InteriorSampleCacheSlot(const InteriorSampleCacheSlot&) {}
    InteriorSampleCacheSlot& operator=(const InteriorSampleCacheSlot&) { value.reset(); frozenShape.Nullify(); return *this; }
};
struct GeometryObject {
    ParallelFaceCacheSlot parallelFaceCache;
    InteriorSampleCacheSlot interiorSampleCache;
    QString id,kind,sourceId,status="available";
    TopoDS_Shape shape;
    // Read-only 3-D source carrier, certified against the complete visible split wire.
    // Never used instead of shape for point-set/topology operations.
    TopoDS_Edge sourceEdgeCarrier;
    Handle(Geom_Curve) curve;
    Handle(Geom_Surface) surface;
    std::optional<gp_Pnt> point;
    std::optional<gp_Dir> direction;
    std::optional<gp_Ax2> placement;
    QJsonObject properties;
};
struct SourceFaceBoundary {
    QMap<QString,QList<TopoDS_Edge>> occurrences;
    // Defining source vertex identities, never inferred from coincident points.
    QMap<QString,QStringList> endpointVertices;
    QMap<QString,gp_Pnt> vertexPositions;
    bool complete=true;
};
using SourceFaceBoundaries = QMap<QString,SourceFaceBoundary>;
// Owns borrowed native objects once per reconstructed model, never process-global.
struct GeometryHierarchy {
    MaterialModel material;
    SourceFaceBoundaries boundaries;
    std::map<QString,std::unique_ptr<GeometryObject>> objects;
    QJsonArray unavailable;
    QJsonObject sourceCoverage;
    QJsonObject describe(bool fingerprints=false) const;
    void index(BrepLoader& loader,BrepQuerySource& source,const TopoDS_Shape& visible,
               QMap<QString,TopoDS_Shape>* displayShapes = nullptr);
};
