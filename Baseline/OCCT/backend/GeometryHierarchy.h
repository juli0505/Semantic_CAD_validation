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

struct GeometryObject {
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
// Owns borrowed native objects once per reconstructed model, never process-global.
struct GeometryHierarchy {
    MaterialModel material;
    std::map<QString,std::unique_ptr<GeometryObject>> objects;
    QJsonArray unavailable;
    QJsonObject sourceCoverage;
    QJsonObject describe(bool fingerprints=false) const;
    void index(BrepLoader& loader,BrepQuerySource& source,const TopoDS_Shape& visible);
};
