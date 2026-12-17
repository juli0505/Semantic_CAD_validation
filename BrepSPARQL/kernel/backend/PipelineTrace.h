#pragma once

// Optional measurement-only JSONL trace. No healing, meshing or BRepCheck calls.
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QDebug>
#include <QDir>
#include <BRep_Tool.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <GProp_GProps.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Face.hxx>
#include <cmath>

namespace PipelineTrace {
inline bool enabled() { return !qEnvironmentVariableIsEmpty("CADVAL_TRACE"); }
inline QJsonArray point(const gp_Pnt& p) { return {p.X(), p.Y(), p.Z()}; }
inline void write(const QString& stage, const QString& source, const TopoDS_Shape& shape,
                  const QJsonObject& details = {})
{
    if (!enabled()) return;
    QJsonObject row = details;
    row["stage"] = stage;
    row["source"] = source;
    row["null"] = shape.IsNull();
    try {
        if (!shape.IsNull()) {
            row["shapeType"] = int(shape.ShapeType());
            row["orientation"] = int(shape.Orientation());
            row["identity"] = QString::number(reinterpret_cast<quintptr>(shape.TShape().get()), 16);
            TopTools_IndexedMapOfShape edges;
            TopExp::MapShapes(shape, TopAbs_EDGE, edges);
            row["edges"] = edges.Extent();
            if (shape.ShapeType() == TopAbs_FACE || shape.ShapeType() == TopAbs_SHELL) {
                GProp_GProps props;
                BRepGProp::SurfaceProperties(shape, props);
                row["area"] = props.Mass();
            }
            if (shape.ShapeType() == TopAbs_FACE) {
                const auto face = TopoDS::Face(shape);
                Standard_Real u1, u2, v1, v2;
                BRepTools::UVBounds(face, u1, u2, v1, v2);
                row["uv"] = QJsonArray{u1, u2, v1, v2};
                auto surface = BRep_Tool::Surface(face);
                if (!surface.IsNull()) row["surfaceType"] = surface->DynamicType()->Name();
                const QString dumpDir = qEnvironmentVariable("CADVAL_TRACE_BREP_DIR");
                if (!dumpDir.isEmpty() && source == qEnvironmentVariable("CADVAL_TRACE_BREP_SOURCE") &&
                    (stage == "face-before-repair" || stage == "face-after-fix-orientation" ||
                     stage == "after-shells-and-solids" || stage == "native-transfer-result")) {
                    QDir().mkpath(dumpDir);
                    const QString file = QDir(dumpDir).filePath(source + "-" + stage + ".brep");
                    row["brepSnapshot"] = file;
                    if (!BRepTools::Write(face, file.toUtf8().constData()))
                        row["snapshotFailure"] = true;
                }
            }
            if (shape.ShapeType() == TopAbs_EDGE) {
                const auto edge = TopoDS::Edge(shape);
                row["degenerated"] = bool(BRep_Tool::Degenerated(edge));
                row["sameParameter"] = bool(BRep_Tool::SameParameter(edge));
                row["sameRange"] = bool(BRep_Tool::SameRange(edge));
                row["tolerance"] = BRep_Tool::Tolerance(edge);
                TopoDS_Vertex v1, v2;
                TopExp::Vertices(edge, v1, v2, Standard_True);
                if (!v1.IsNull()) row["start"] = point(BRep_Tool::Pnt(v1));
                if (!v2.IsNull()) row["end"] = point(BRep_Tool::Pnt(v2));
                Standard_Real first, last;
                auto curve = BRep_Tool::Curve(edge, first, last);
                if (!curve.IsNull()) {
                    row["curveType"] = curve->DynamicType()->Name();
                    row["range"] = QJsonArray{first, last};
                    if (std::isfinite(first) && std::isfinite(last)) {
                        row["curveStart"] = point(curve->Value(first));
                        row["curveMid"] = point(curve->Value((first + last) / 2));
                        row["curveEnd"] = point(curve->Value(last));
                    }
                }
            }
        }
    } catch (const Standard_Failure& e) {
        row["traceFailure"] = QString::fromUtf8(e.GetMessageString());
    }
    static QFile output;
    const QString path = qEnvironmentVariable("CADVAL_TRACE");
    if (output.isOpen() && output.fileName() != path) output.close();
    if (!output.isOpen()) output.setFileName(path);
    if (!output.isOpen() && !output.open(QIODevice::WriteOnly | QIODevice::Append)) {
        qCritical() << "Cannot append pipeline trace:" << output.errorString();
        return;
    }
    output.write(QJsonDocument(row).toJson(QJsonDocument::Compact) + "\n");
}
}
