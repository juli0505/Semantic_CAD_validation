#include "backend/ShapeVerifier.h"

#include <QJsonArray>

#include <BOPAlgo_ArgumentAnalyzer.hxx>
#include <BOPAlgo_CheckResult.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_ListOfStatus.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>

#include <algorithm>

namespace {

const TopAbs_ShapeEnum kCheckedTypes[] = {
    TopAbs_VERTEX, TopAbs_EDGE, TopAbs_WIRE, TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
};

QString typeName(int t)
{
    switch (t) {
    case TopAbs_VERTEX: return "vertices";
    case TopAbs_EDGE:   return "edges";
    case TopAbs_WIRE:   return "wires";
    case TopAbs_FACE:   return "faces";
    case TopAbs_SHELL:  return "shells";
    case TopAbs_SOLID:  return "solids";
    default:            return QString("type%1").arg(t);
    }
}

QString bopStatusName(BOPAlgo_CheckStatus s)
{
    switch (s) {
    case BOPAlgo_CheckUnknown:            return "Unknown";
    case BOPAlgo_BadType:                 return "BadType";
    case BOPAlgo_SelfIntersect:           return "SelfIntersect";
    case BOPAlgo_TooSmallEdge:            return "TooSmallEdge";
    case BOPAlgo_NonRecoverableFace:      return "NonRecoverableFace";
    case BOPAlgo_IncompatibilityOfVertex: return "IncompatibilityOfVertex";
    case BOPAlgo_IncompatibilityOfEdge:   return "IncompatibilityOfEdge";
    case BOPAlgo_IncompatibilityOfFace:   return "IncompatibilityOfFace";
    case BOPAlgo_OperationAborted:        return "OperationAborted";
    case BOPAlgo_GeomAbs_C0:              return "GeomAbs_C0";
    case BOPAlgo_InvalidCurveOnSurface:   return "InvalidCurveOnSurface";
    case BOPAlgo_NotValid:                return "NotValid";
    }
    return "Unknown";
}

QString failureText(const Standard_Failure& e)
{
    return QString("%1: %2").arg(e.DynamicType()->Name(),
                                 QString::fromUtf8(e.GetMessageString()));
}

// Collects every non-NoError status of a sub-shape: its own and those in each context.
void collectStatuses(const Handle(BRepCheck_Result)& res, QMap<int, int>& out, bool& bad)
{
    if (res.IsNull()) return;
    for (const BRepCheck_Status st : res->Status()) {
        if (st == BRepCheck_NoError) continue;
        out[static_cast<int>(st)]++;
        bad = true;
    }
    for (res->InitContextIterator(); res->MoreShapeInContext(); res->NextShapeInContext()) {
        for (const BRepCheck_Status st : res->StatusOnShape()) {
            if (st == BRepCheck_NoError) continue;
            out[static_cast<int>(st)]++;
            bad = true;
        }
    }
}

void checkTopology(const TopoDS_Shape& shape,
                   const QMap<QString, TopoDS_Face>& faceUris,
                   ShapeReport& rep)
{
    try {
        BRepCheck_Analyzer ana(shape, Standard_True);
        rep.shapeValid = ana.IsValid();
        for (const TopAbs_ShapeEnum type : kCheckedTypes) {
            ShapeReport::TypeStats& ts = rep.topology[type];
            TopTools_IndexedMapOfShape subs;
            TopExp::MapShapes(shape, type, subs);
            ts.total = subs.Extent();
            for (int i = 1; i <= subs.Extent(); ++i) {
                bool bad = !ana.IsValid(subs(i));
                collectStatuses(ana.Result(subs(i)), ts.errors, bad);
                if (!bad) continue;
                ts.invalid++;
                if (type == TopAbs_FACE && ts.examples.size() < 5) {
                    for (auto it = faceUris.cbegin(); it != faceUris.cend(); ++it) {
                        if (it.value().IsSame(subs(i))) {
                            ts.examples.append(it.key().section('#', -1));
                            break;
                        }
                    }
                }
            }
        }
        rep.topologyComplete = true;
    } catch (const Standard_Failure& e) {
        rep.analyzerFailure = failureText(e);
    }
}

void checkShells(const TopoDS_Shape& shape, ShapeReport& rep)
{
    TopTools_MapOfShape facesInShells;
    for (TopExp_Explorer sx(shape, TopAbs_SHELL); sx.More(); sx.Next()) {
        const TopoDS_Shape& shell = sx.Current();
        ShapeReport::ShellStats st;

        TopTools_IndexedMapOfShape faces, edges, vertices, wires;
        TopExp::MapShapes(shell, TopAbs_FACE, faces);
        TopExp::MapShapes(shell, TopAbs_EDGE, edges);
        TopExp::MapShapes(shell, TopAbs_VERTEX, vertices);
        TopExp::MapShapes(shell, TopAbs_WIRE, wires);
        st.faces = faces.Extent();
        st.edges = edges.Extent();
        st.vertices = vertices.Extent();
        st.wires = wires.Extent();
        for (int i = 1; i <= faces.Extent(); ++i) facesInShells.Add(faces(i));

        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndUniqueAncestors(shell, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        for (int i = 1; i <= edgeFaces.Extent(); ++i) {
            const TopoDS_Edge& e = TopoDS::Edge(edgeFaces.FindKey(i));
            const TopTools_ListOfShape& adj = edgeFaces(i);
            if (BRep_Tool::Degenerated(e)) { st.degeneratedEdges++; continue; }
            const int nFaces = adj.Extent();
            int uses = 0;
            if (nFaces == 1) {
                for (TopExp_Explorer use(adj.First(), TopAbs_EDGE); use.More(); use.Next())
                    if (use.Current().IsSame(e)) ++uses;
            }
            const bool seam = nFaces == 1 && uses == 2 &&
                              BRep_Tool::IsClosed(e, TopoDS::Face(adj.First()));
            if (seam)             st.seamEdges++;
            else if (nFaces == 1) st.freeEdges++;
            else if (nFaces > 2)  st.nonManifoldEdges++;
        }
        st.closed = st.faces > 0 && st.freeEdges == 0 && st.nonManifoldEdges == 0;
        st.eulerLhs = st.vertices - st.edges + 2 * st.faces - st.wires;

        try {
            GProp_GProps surf;
            BRepGProp::SurfaceProperties(shell, surf);
            st.area = surf.Mass();
            if (st.closed) {
                GProp_GProps vol;
                BRepGProp::VolumeProperties(shell, vol);
                st.volume = vol.Mass();
            }
        } catch (const Standard_Failure& e) {
            st.gpropFailure = failureText(e);
        }
        rep.shells.append(st);
    }
    for (TopExp_Explorer fx(shape, TopAbs_FACE); fx.More(); fx.Next())
        if (!facesInShells.Contains(fx.Current())) rep.freeFaces++;
}

void checkTolerances(const TopoDS_Shape& shape, ShapeReport& rep)
{
    for (TopExp_Explorer x(shape, TopAbs_VERTEX); x.More(); x.Next())
        rep.maxTolVertex = std::max(rep.maxTolVertex, BRep_Tool::Tolerance(TopoDS::Vertex(x.Current())));
    for (TopExp_Explorer x(shape, TopAbs_EDGE); x.More(); x.Next())
        rep.maxTolEdge = std::max(rep.maxTolEdge, BRep_Tool::Tolerance(TopoDS::Edge(x.Current())));
    for (TopExp_Explorer x(shape, TopAbs_FACE); x.More(); x.Next())
        rep.maxTolFace = std::max(rep.maxTolFace, BRep_Tool::Tolerance(TopoDS::Face(x.Current())));
}

void checkBop(const TopoDS_Shape& shape, ShapeReport& rep)
{
    rep.bopRun = true;
    try {
        BOPAlgo_ArgumentAnalyzer ana;
        ana.SetShape1(shape);
        ana.ArgumentTypeMode()   = Standard_True;
        ana.SelfInterMode()      = Standard_True;
        ana.SmallEdgeMode()      = Standard_True;
        ana.RebuildFaceMode()    = Standard_True;
        ana.ContinuityMode()     = Standard_True;
        ana.CurveOnSurfaceMode() = Standard_True;
        ana.Perform();
        for (const BOPAlgo_CheckResult& r : ana.GetCheckResult())
            rep.bopFaults[bopStatusName(r.GetCheckStatus())]++;
    } catch (const Standard_Failure& e) {
        rep.bopFailure = failureText(e);
    }
}

} // namespace

ShapeReport ShapeVerifier::verify(const TopoDS_Shape& shape,
                                  const QMap<QString, TopoDS_Face>& faceUris,
                                  const Options& opt)
{
    ShapeReport rep;
    rep.nullShape = shape.IsNull();
    if (rep.nullShape) return rep;
    checkTopology(shape, faceUris, rep);
    try {
        checkShells(shape, rep);
        checkTolerances(shape, rep);
    } catch (const Standard_Failure& e) {
        rep.measurementFailure = failureText(e);
    }
    if (opt.runBop) checkBop(shape, rep);
    return rep;
}

QString ShapeVerifier::statusName(int code)
{
    switch (code) {
    case BRepCheck_NoError:                           return "NoError";
    case BRepCheck_InvalidPointOnCurve:               return "InvalidPointOnCurve";
    case BRepCheck_InvalidPointOnCurveOnSurface:      return "InvalidPointOnCurveOnSurface";
    case BRepCheck_InvalidPointOnSurface:             return "InvalidPointOnSurface";
    case BRepCheck_No3DCurve:                         return "No3DCurve";
    case BRepCheck_Multiple3DCurve:                   return "Multiple3DCurve";
    case BRepCheck_Invalid3DCurve:                    return "Invalid3DCurve";
    case BRepCheck_NoCurveOnSurface:                  return "NoCurveOnSurface";
    case BRepCheck_InvalidCurveOnSurface:             return "InvalidCurveOnSurface";
    case BRepCheck_InvalidCurveOnClosedSurface:       return "InvalidCurveOnClosedSurface";
    case BRepCheck_InvalidSameRangeFlag:              return "InvalidSameRangeFlag";
    case BRepCheck_InvalidSameParameterFlag:          return "InvalidSameParameterFlag";
    case BRepCheck_InvalidDegeneratedFlag:            return "InvalidDegeneratedFlag";
    case BRepCheck_FreeEdge:                          return "FreeEdge";
    case BRepCheck_InvalidMultiConnexity:             return "InvalidMultiConnexity";
    case BRepCheck_InvalidRange:                      return "InvalidRange";
    case BRepCheck_EmptyWire:                         return "EmptyWire";
    case BRepCheck_RedundantEdge:                     return "RedundantEdge";
    case BRepCheck_SelfIntersectingWire:              return "SelfIntersectingWire";
    case BRepCheck_NoSurface:                         return "NoSurface";
    case BRepCheck_InvalidWire:                       return "InvalidWire";
    case BRepCheck_RedundantWire:                     return "RedundantWire";
    case BRepCheck_IntersectingWires:                 return "IntersectingWires";
    case BRepCheck_InvalidImbricationOfWires:         return "InvalidImbricationOfWires";
    case BRepCheck_EmptyShell:                        return "EmptyShell";
    case BRepCheck_RedundantFace:                     return "RedundantFace";
    case BRepCheck_InvalidImbricationOfShells:        return "InvalidImbricationOfShells";
    case BRepCheck_UnorientableShape:                 return "UnorientableShape";
    case BRepCheck_NotClosed:                         return "NotClosed";
    case BRepCheck_NotConnected:                      return "NotConnected";
    case BRepCheck_SubshapeNotInShape:                return "SubshapeNotInShape";
    case BRepCheck_BadOrientation:                    return "BadOrientation";
    case BRepCheck_BadOrientationOfSubshape:          return "BadOrientationOfSubshape";
    case BRepCheck_InvalidPolygonOnTriangulation:     return "InvalidPolygonOnTriangulation";
    case BRepCheck_InvalidToleranceValue:             return "InvalidToleranceValue";
    case BRepCheck_EnclosedRegion:                    return "EnclosedRegion";
    case BRepCheck_CheckFail:                         return "CheckFail";
    default:                                          return QString("Status%1").arg(code);
    }
}

QJsonObject ShapeReport::toJson() const
{
    QJsonObject o;
    o["nullShape"] = nullShape;
    o["topologyComplete"] = topologyComplete;
    o["shapeValid"] = topologyComplete ? QJsonValue(shapeValid) : QJsonValue(QJsonValue::Null);
    o["bopRun"] = bopRun;
    if (!measurementFailure.isEmpty()) o["measurementFailure"] = measurementFailure;
    QJsonObject topo;
    for (auto it = topology.cbegin(); it != topology.cend(); ++it) {
        QJsonObject t;
        t["total"] = it->total;
        t["invalid"] = it->invalid;
        QJsonObject errs;
        for (auto e = it->errors.cbegin(); e != it->errors.cend(); ++e)
            errs[ShapeVerifier::statusName(e.key())] = e.value();
        t["errors"] = errs;
        if (!it->examples.isEmpty()) t["examples"] = QJsonArray::fromStringList(it->examples);
        topo[typeName(it.key())] = t;
    }
    o["topology"] = topo;
    if (!analyzerFailure.isEmpty()) o["analyzerFailure"] = analyzerFailure;

    QJsonArray sh;
    int closed = 0, freeEdges = 0, nonManifold = 0;
    double area = 0.0, volume = 0.0;
    for (const ShellStats& s : shells) {
        QJsonObject j;
        j["faces"] = s.faces; j["edges"] = s.edges; j["vertices"] = s.vertices; j["wires"] = s.wires;
        j["freeEdges"] = s.freeEdges; j["nonManifoldEdges"] = s.nonManifoldEdges;
        j["seamEdges"] = s.seamEdges; j["degeneratedEdges"] = s.degeneratedEdges;
        j["closed"] = s.closed; j["eulerLhs"] = s.eulerLhs;
        j["area"] = s.area;
        if (s.closed) j["volume"] = s.volume;
        if (!s.gpropFailure.isEmpty()) j["gpropFailure"] = s.gpropFailure;
        sh.append(j);
        closed += s.closed ? 1 : 0;
        freeEdges += s.freeEdges;
        nonManifold += s.nonManifoldEdges;
        area += s.area;
        if (s.closed) volume += s.volume;
    }
    o["shells"] = sh;
    QJsonObject closure;
    closure["shells"] = shells.size();
    closure["closedShells"] = closed;
    closure["freeEdges"] = freeEdges;
    closure["nonManifoldEdges"] = nonManifold;
    closure["freeFaces"] = freeFaces;
    o["closure"] = closure;
    QJsonObject phys;
    phys["area"] = area;
    phys["volumeClosedShells"] = volume;
    o["physical"] = phys;
    QJsonObject tol;
    tol["vertex"] = maxTolVertex; tol["edge"] = maxTolEdge; tol["face"] = maxTolFace;
    o["maxTolerance"] = tol;
    if (bopRun) {
        QJsonObject bop;
        for (auto it = bopFaults.cbegin(); it != bopFaults.cend(); ++it) bop[it.key()] = it.value();
        o["bopFaults"] = bop;
        if (!bopFailure.isEmpty()) o["bopFailure"] = bopFailure;
    }
    return o;
}

QStringList ShapeReport::toText() const
{
    QStringList out;
    if (!analyzerFailure.isEmpty())
        out << QString("  BRepCheck aborted: %1").arg(analyzerFailure);
    for (auto it = topology.cbegin(); it != topology.cend(); ++it) {
        QStringList errs;
        for (auto e = it->errors.cbegin(); e != it->errors.cend(); ++e)
            errs << QString("%1=%2").arg(ShapeVerifier::statusName(e.key())).arg(e.value());
        out << QString("  %1: %2/%3 valid%4%5")
                   .arg(typeName(it.key()), -9)
                   .arg(it->total - it->invalid).arg(it->total)
                   .arg(errs.isEmpty() ? "" : "  [" + errs.join(", ") + "]")
                   .arg(it->examples.isEmpty() ? "" : "  e.g. " + it->examples.join(", "));
    }
    int closed = 0, freeEdges = 0, nonManifold = 0;
    double volume = 0.0;
    for (const ShellStats& s : shells) {
        closed += s.closed ? 1 : 0;
        freeEdges += s.freeEdges;
        nonManifold += s.nonManifoldEdges;
        if (s.closed) volume += s.volume;
    }
    out << QString("  closure: %1/%2 shells closed, free edges=%3, non-manifold edges=%4, faces outside shells=%5")
               .arg(closed).arg(shells.size()).arg(freeEdges).arg(nonManifold).arg(freeFaces);
    for (int i = 0; i < shells.size(); ++i) {
        const ShellStats& s = shells[i];
        out << QString("    shell[%1] F=%2 E=%3 V=%4 L=%5 free=%6 seam=%7 degen=%8 euler(V-E+2F-L)=%9 area=%10%11%12")
                   .arg(i).arg(s.faces).arg(s.edges).arg(s.vertices).arg(s.wires)
                   .arg(s.freeEdges).arg(s.seamEdges).arg(s.degeneratedEdges).arg(s.eulerLhs)
                   .arg(s.area, 0, 'g', 10)
                   .arg(s.closed ? QString(" volume=%1").arg(s.volume, 0, 'g', 10) : QString(" (open)"))
                   .arg(s.gpropFailure.isEmpty() ? QString() : " GProp aborted: " + s.gpropFailure);
    }
    out << QString("  max tolerance: vertex=%1 edge=%2 face=%3")
               .arg(maxTolVertex, 0, 'g', 4).arg(maxTolEdge, 0, 'g', 4).arg(maxTolFace, 0, 'g', 4);
    if (bopRun) {
        QStringList b;
        for (auto it = bopFaults.cbegin(); it != bopFaults.cend(); ++it)
            b << QString("%1=%2").arg(it.key()).arg(it.value());
        out << QString("  BOP check: %1").arg(!bopFailure.isEmpty() ? "aborted: " + bopFailure
                                                : b.isEmpty() ? QString("no faults") : b.join(", "));
    }
    return out;
}
