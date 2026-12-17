#include <TopoDS_Iterator.hxx>
#include "NaturalSpherePoleFace.h"
#include "ConeApexBoundary.h"
// BrepLoader.cpp — C++ port of brep_loader.py
// Builds OCC B-Rep shapes bottom-up from RDF geometry triples.
//
// Build pipeline:
//  1. CartesianPoint, Direction
//  2. Axis2Placement3D
//  3. Line, Circle, Ellipse, TrimmedCurve, BSplineCurve
//  4. EdgeCurve  → TopoDS_Edge
//  5. OrientedEdge
//  6. EdgeLoop   → TopoDS_Wire
//  7. FaceBound
//  8. Plane / CylindricalSurface / ConicalSurface / SphericalSurface /
//     ToroidalSurface / BSplineSurface
//  9. AdvancedFace → TopoDS_Face
// 10. ClosedShell  → TopoDS_Shell (+ TopoDS_Solid)
// 11. OpenShell    → TopoDS_Shell

#include "backend/BrepLoader.h"
#include "backend/BrepQuerySource.h"
#include "backend/ParseUtils.h"
#include "backend/PipelineTrace.h"

#include <QDebug>
#include <QUrl>

// gp
#include <gp_Pnt.hxx>
#include <gp_Dir.hxx>
#include <gp_Vec.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Lin.hxx>
#include <gp_Elips.hxx>

// Geom curves
#include <Geom_Line.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BoundedCurve.hxx>

// Geom surfaces
#include <Geom_Plane.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <ElSLib.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_OffsetSurface.hxx>
#include <ShapeAlgo_AlgoContainer.hxx>

// BRep builders
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRep_Builder.hxx>
#include <BRepLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepLib_MakeEdge.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_Curve.hxx>

// Geom2d
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>

// Shape healing
#include <ShapeFix_Wire.hxx>
#include <ShapeFix_Face.hxx>
#include <GeomProjLib.hxx>
#include <Bnd_Box2d.hxx>
#include "ProjectionBounds.h"
#include <GeomAdaptor_Surface.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <BOPTools_AlgoTools.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeFix_Edge.hxx>
#include <ShapeBuild_Edge.hxx>
#include <ShapeConstruct_ProjectCurveOnSurface.hxx>
#include <ShapeFix_Shell.hxx>
#include <ShapeFix_Solid.hxx>
#include "MaterialModel.h"
#include <ShapeFix_Shape.hxx>
#include <ShapeAnalysis_Surface.hxx>

// BRep_Tool for PCurves
#include <BRep_Tool.hxx>

// TColgp / TColStd arrays
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array2OfReal.hxx>

// TopoDS
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shape.hxx>

// ─────────────────────────────────────────────────────────────────────────────
// Parse helpers moved to backend/ParseUtils.h (mirror brep_utils.py, now unit
// tested there). Pull the names into this file's scope unqualified.
// ─────────────────────────────────────────────────────────────────────────────

using ParseUtils::parseList;
using ParseUtils::parseDoubles;
using ParseUtils::parseInts;
using ParseUtils::parseBool;
using ParseUtils::nsOf;

// ─────────────────────────────────────────────────────────────────────────────
// OCC geometry helpers
// ─────────────────────────────────────────────────────────────────────────────

static gp_Ax3 makeAx3(const QVector<double>& a)
{
    return gp_Ax3(
        gp_Pnt(a[0], a[1], a[2]),
        gp_Dir(a[3], a[4], a[5]),
        gp_Dir(a[6], a[7], a[8])
    );
}

static gp_Vec sweptVector(double x, double y, double z, double magnitude)
{
    // Match StepToGeom::MakeDirection; also reject arithmetic overflow rather
    // than exposing gp_Dir's possible zero components after an infinite norm.
    if (!std::isfinite(magnitude) || magnitude <= 0)
        throw std::runtime_error("InvalidGeometry: swept vector magnitude must be positive");
    const gp_Vec raw(x,y,z);
    if (Precision::IsInfinite(x) || Precision::IsInfinite(y) || Precision::IsInfinite(z)
        || !std::isfinite(raw.SquareMagnitude()) || raw.SquareMagnitude() == 0)
        throw std::runtime_error("InvalidGeometry: invalid swept direction norm");
    const gp_Vec result = gp_Vec(gp_Dir(raw)) * magnitude;
    if (!std::isfinite(result.SquareMagnitude()) || result.SquareMagnitude() == 0)
        throw std::runtime_error("InvalidGeometry: invalid swept vector norm");
    return result;
}

// ─────────────────────────────────────────────────────────────────────────────
// Shell builder (below) and face builder are now member functions of BrepLoader
// to access the geometry maps. Wire/edge building happens inside face context.
// ─────────────────────────────────────────────────────────────────────────────

// ─────────────────────────────────────────────────────────────────────────────
// Shell builder (mirrors _make_shell in Python)
// ─────────────────────────────────────────────────────────────────────────────

static TopoDS_Shape makeShell(const QList<TopoDS_Face>& faces, Handle(ShapeBuild_ReShape)* history)
{
    // Direct assembly (matching OCC STEP reader) — shared vertices make
    // sewing unnecessary. Each face is already topologically connected.
    BRep_Builder B;
    TopoDS_Shell shell;
    B.MakeShell(shell);
    for (const TopoDS_Face& f : faces) B.Add(shell, f);

    // Fix face orientation within the shell
    ShapeFix_Shell sfShell(shell);
    sfShell.FixOrientationMode() = 1;
    sfShell.Perform();
    if (history) *history=sfShell.Context();
    TopoDS_Shell fixedShell = sfShell.Shell();
    if (fixedShell.IsNull()) fixedShell = shell;

    fixedShell.Closed(BRep_Tool::IsClosed(fixedShell));

    BRepCheck_Analyzer checker(fixedShell);
    if (!checker.IsValid()) {
        const auto repaired = sfShell.Shape();
        if (!repaired.IsNull() && repaired.ShapeType() == TopAbs_COMPOUND) {
            TopTools_IndexedMapOfShape wanted, seen;
            TopExp::MapShapes(fixedShell, TopAbs_FACE, wanted);
            int components = 0;
            bool complete = true;
            for (TopoDS_Iterator child(repaired); child.More() && complete; child.Next()) {
                const auto& part = child.Value();
                complete = part.ShapeType() == TopAbs_SHELL && BRepCheck_Analyzer(part).IsValid();
                ++components;
                int count = 0;
                for (TopExp_Explorer f(part, TopAbs_FACE); f.More(); f.Next()) {
                    const int index = wanted.FindIndex(f.Current());
                    if (!index || !wanted(index).IsEqual(f.Current()) || seen.Contains(f.Current())) {
                        complete = false;
                        break;
                    }
                    seen.Add(f.Current());
                    ++count;
                }
                complete = complete && count != 0;
            }
            if (complete && components > 1 && seen.Extent() == wanted.Extent())
                return repaired;
        }
        qWarning() << "BrepLoader: shell is geometrically invalid after fixers";
    }

    return fixedShell;
}

// ─────────────────────────────────────────────────────────────────────────────
// BrepLoader implementation
// ─────────────────────────────────────────────────────────────────────────────

BrepLoader::BrepLoader() = default;

// ── SPARQL helper ─────────────────────────────────────────────────────────────

SparqlResult BrepLoader::q(BrepQuerySource& store, const QString& selectVars,
                             const QString& pattern) const
{
    // RDF4J decodes percent-encoding when storing URIs, so spaces and other
    // chars may appear literally. Re-encode them for embedding in SPARQL <IRI>.
    QString safeUri = QString::fromLatin1(
        QUrl(_graphUri, QUrl::TolerantMode).toEncoded());

    QString sparql = QString(
        "PREFIX brepp: <http://www.example.org/BrepPMIOnt/brep#>\n"
        "SELECT %1\n"
        "WHERE { GRAPH <%2> { %3 } }")
        .arg(selectVars, safeUri, pattern);

    auto rows=store.query(sparql);
    if(!store.lastQueryError().isEmpty())
        throw std::runtime_error(("GeometryQueryFailed: "+store.lastQueryError()).toStdString());
    return rows;
}

// ── Public API ────────────────────────────────────────────────────────────────

void BrepLoader::load(BrepQuerySource& store, const QString& graphUri)
{
    _graphUri = graphUri;
    QString dbgSafe = QString::fromLatin1(QUrl(_graphUri, QUrl::TolerantMode).toEncoded());
    qDebug() << "BrepLoader::load graphUri  =" << _graphUri;
    qDebug() << "BrepLoader::load safeUri   =" << dbgSafe;
    _registry.clear();
    _shellHistory.clear();
    _pts.clear(); _dirs.clear(); _ax2.clear();
    _lines.clear(); _circles.clear(); _ellipses.clear();
    _trimmed.clear(); _bsc.clear(); _bss.clear();
    _extrusions.clear(); _declaredExtrusions.clear();
    _revolutions.clear(); _declaredRevolutions.clear();
    _offsets.clear(); _declaredOffsets.clear();
    _sweptLines.clear(); _sweptCurveFailures.clear();
    _ec.clear(); _oe.clear(); _loops.clear(); _fb.clear();
    _vertexLoops.clear(); _loopVertexPoints.clear(); _invalidVertexLoops.clear();
    _nonConicalPoleFaces.clear(); _conicalApexFaces.clear();
    _naturalBoundFaces.clear(); _singularBoundFaces.clear(); _buildFailures.clear();
    _declaredDegenerateTori.clear(); _torusSelectOuter.clear();
    _planes.clear(); _cyls.clear(); _cones.clear();
    _spheres.clear(); _tori.clear(); _af.clear();
    _shellsData.clear(); _openShellsData.clear();
    _vertexHandles.clear(); _edgeHandles.clear();
    _wireHandles.clear(); _fbHandles.clear(); _faceHandles.clear(); _faceParts.clear();

    queryAll(store);
    buildAll();

    qDebug() << "BrepLoader: faces=" << _faceHandles.size()
             << "shells=" << _shellsData.size()
             << "in registry=" << _registry.size();
}

TopoDS_Compound BrepLoader::compound() const
{
    BRep_Builder builder;
    TopoDS_Compound comp;
    builder.MakeCompound(comp);

    // The diagnostic compound uses shells when available, then solids, then faces.
    QList<TopoDS_Shape> solids, shells, faces;
    for (auto it = _registry.cbegin(); it != _registry.cend(); ++it) {
        const TopoDS_Shape& sh = it.value();
        if      (sh.ShapeType() == TopAbs_SOLID) solids.append(sh);
        else if (sh.ShapeType() == TopAbs_SHELL) shells.append(sh);
        else if (sh.ShapeType() == TopAbs_FACE)  faces.append(sh);
        else if (sh.ShapeType() == TopAbs_COMPOUND &&
                 (_shellsData.contains(it.key()) || _openShellsData.contains(it.key()))) {
            for (TopoDS_Iterator part(sh); part.More(); part.Next()) shells.append(part.Value());
        }
    }

    const QList<TopoDS_Shape>& shapes = !shells.isEmpty() ? shells
                                      : !solids.isEmpty() ? solids
                                      : faces;
    for (const TopoDS_Shape& s : shapes)
        builder.Add(comp, s);

    qDebug() << "BrepLoader::compound: solids=" << solids.size()
             << "shells=" << shells.size()
             << "faces=" << faces.size();
    return comp;
}

int BrepLoader::registryCount(TopAbs_ShapeEnum shapeType) const
{
    int count = 0;
    for (auto it = _registry.cbegin(); it != _registry.cend(); ++it) {
        if (it.value().ShapeType() == shapeType)
            ++count;
    }
    return count;
}

int BrepLoader::builtShellCount() const
{
    return registryCount(TopAbs_SHELL);
}

int BrepLoader::builtSolidCount() const
{
    return registryCount(TopAbs_SOLID);
}

int BrepLoader::displayShapeCount() const
{
    const int solids = builtSolidCount();
    if (solids > 0) return solids;

    const int shells = builtShellCount();
    if (shells > 0) return shells;

    return builtFaceCount();
}

// ── Query methods ─────────────────────────────────────────────────────────────

void BrepLoader::queryAll(BrepQuerySource& store)
{
    // Inventory independently of constructor joins: incomplete definitions must
    // remain visible to source-coverage diagnostics even when no native object builds.
    const QString topologyTypes = "brepp:Face brepp:FaceBound brepp:EdgeLoop brepp:VertexLoop "
        "brepp:OrientedEdge brepp:Edge brepp:Vertex brepp:ClosedShell brepp:OpenShell brepp:Solid";
    const auto inventory = q(store,"?u ?type ?order",
        "?u a ?type . VALUES ?type { "+topologyTypes+" } OPTIONAL { ?u brepp:edgeOrder ?order }");
    const auto references = q(store,"?u ?relation ?target ?targetType",
        "?u a ?ownerType . VALUES ?ownerType { "+topologyTypes+" } "
        "?u ?relation ?target . VALUES ?relation { brepp:hasOuterBound brepp:hasBound "
        "brepp:hasLoop brepp:hasOrientedEdge brepp:refersToEdge brepp:startVertex "
        "brepp:endVertex brepp:hasVertexPoint brepp:hasVertex brepp:hasEdgeCurve brepp:hasSurface "
        "brepp:hasFace brepp:hasShell } OPTIONAL { ?target a ?targetType }");
    _sourceCoverage.capture(inventory,references);
    _sourceIds.clear();
    if (PipelineTrace::enabled()) {
        for (const auto& row : q(store, "?u ?id", "?u brepp:serializationID ?id"))
            _sourceIds[row["u"]] = row["id"];
    }
    queryPoints(store);
    queryDirections(store);
    queryAx2(store);
    queryLines(store);
    queryCircles(store);
    queryEllipses(store);
    queryTrimmedCurves(store);
    queryBSplineCurves(store);
    queryEdgeCurves(store);
    queryOrientedEdges(store);
    queryEdgeLoops(store);
    queryVertexLoops(store);
    queryPlanes(store);
    queryCylinders(store);
    queryCones(store);
    querySpheres(store);
    queryTori(store);
    queryBSplineSurfaces(store);
    querySweptSurfaces(store);
    queryOffsetSurfaces(store);
    queryFaceBounds(store);
    queryAdvancedFaces(store);
    queryShells(store);
    queryOpenShells(store);

    qDebug() << "BrepLoader queries: pts=" << _pts.size()
             << "dirs=" << _dirs.size()
             << "ax2=" << _ax2.size()
             << "circles=" << _circles.size()
             << "ellipses=" << _ellipses.size()
             << "edges=" << _ec.size()
             << "loops=" << _loops.size()
             << "faces=" << _af.size()
             << "shells=" << _shellsData.size()
             << "open_shells=" << _openShellsData.size();
}

void BrepLoader::queryPoints(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?x ?y ?z",
        "?u a brepp:Point; brepp:hasX/brepp:value ?x; "
        "brepp:hasY/brepp:value ?y; brepp:hasZ/brepp:value ?z"))
    {
        bool validX=false,validY=false,validZ=false;
        const double x=row["x"].toDouble(&validX), y=row["y"].toDouble(&validY), z=row["z"].toDouble(&validZ);
        if(!validX||!validY||!validZ||!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)){
            _buildFailures[row["u"]]="InvalidGeometry: point coordinates must be finite numeric values";
            continue;
        }
        _pts[row["u"]] = {x,y,z};
    }
}

void BrepLoader::queryDirections(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?dx ?dy ?dz",
        "?u a brepp:Direction; brepp:dx ?dx; brepp:dy ?dy; brepp:dz ?dz"))
    {
        _dirs[row["u"]] = { row["dx"].toDouble(), row["dy"].toDouble(), row["dz"].toDouble() };
    }
}

void BrepLoader::queryAx2(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?o ?a ?r",
        "?u a brepp:Placement; brepp:hasLocation ?o . FILTER NOT EXISTS { ?u a brepp:Axis1Placement } "
        "OPTIONAL { ?u brepp:hasAxis ?a } "
        "OPTIONAL { ?u brepp:hasRefDirection ?r }"))
    {
        auto oIt = _pts.find(row["o"]);
        if (oIt == _pts.end()) continue;

        std::array<double,3> aVec = { 0.0, 0.0, 1.0 };
        std::array<double,3> rVec = { 1.0, 0.0, 0.0 };

        if (!row["a"].isEmpty()) {
            auto aIt = _dirs.find(row["a"]);
            if (aIt != _dirs.end()) aVec = aIt.value();
        }
        if (!row["r"].isEmpty()) {
            auto rIt = _dirs.find(row["r"]);
            if (rIt != _dirs.end()) rVec = rIt.value();
        }

        const auto& o = oIt.value();
        QVector<double> ax9 = {
            o[0], o[1], o[2],
            aVec[0], aVec[1], aVec[2],
            rVec[0], rVec[1], rVec[2]
        };
        _ax2[row["u"]] = ax9;
    }
}

void BrepLoader::queryLines(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?pt ?d",
        "?u a brepp:Line; brepp:hasOriginPoint ?pt; "
        "brepp:hasLineVector ?vec . ?vec brepp:hasDirection ?d"))
    {
        auto ptIt = _pts.find(row["pt"]);
        auto dIt  = _dirs.find(row["d"]);
        if (ptIt == _pts.end() || dIt == _dirs.end()) continue;
        const auto& pt = ptIt.value();
        const auto& d  = dIt.value();
        _lines[row["u"]] = { pt[0], pt[1], pt[2], d[0], d[1], d[2] };
    }
}

void BrepLoader::queryCircles(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?ax ?r",
        "?u a brepp:Circle; brepp:hasPlacement ?ax; brepp:hasRadius/brepp:value ?r"))
    {
        auto axIt = _ax2.find(row["ax"]);
        if (axIt == _ax2.end()) continue;
        QVector<double> c = axIt.value();
        c.append(row["r"].toDouble());
        _circles[row["u"]] = c;
    }
}

void BrepLoader::queryEllipses(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?ax ?r1 ?r2",
        "?u a brepp:Ellipse; brepp:hasPlacement ?ax; "
        "brepp:hasSemiAxis1/brepp:value ?r1; brepp:hasSemiAxis2/brepp:value ?r2"))
    {
        auto axIt = _ax2.find(row["ax"]);
        if (axIt == _ax2.end()) continue;
        QVector<double> e = axIt.value();
        e.append(row["r1"].toDouble());
        e.append(row["r2"].toDouble());
        _ellipses[row["u"]] = e;
    }
}

void BrepLoader::queryTrimmedCurves(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?basis",
        "?u a brepp:TrimmedCurve; brepp:hasBasisCurve ?basis"))
    {
        _trimmed[row["u"]] = row["basis"];
    }
}

void BrepLoader::queryBSplineCurves(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?deg ?cpts ?mults ?knots",
        "?u a brepp:BSplineCurve; brepp:degree ?deg; "
        "brepp:controlPoints ?cpts; brepp:knotMultiplicities ?mults; "
        "brepp:knotValues ?knots"))
    {
        BSplineCurveData d;
        d.degree = static_cast<int>(row["deg"].toDouble());
        QString base = nsOf(row["u"]);
        for (const QString& p : parseList(row["cpts"]))
            d.poleUris.append(base + p);
        d.mults = parseInts(row["mults"]);
        d.knots = parseDoubles(row["knots"]);
        _bsc[row["u"]] = d;
    }
    // Fetch weights separately
    for (auto& row : q(store, "?u ?w",
        "?u a brepp:BSplineCurve; brepp:weights ?w"))
    {
        auto it = _bsc.find(row["u"]);
        if (it != _bsc.end())
            it->weights = parseDoubles(row["w"]);
    }
}

void BrepLoader::queryEdgeCurves(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?s ?sp ?e ?ep ?c ?ori",
        "?u a brepp:Edge; brepp:startVertex ?s; brepp:endVertex ?e; "
        "brepp:hasEdgeCurve ?c; brepp:orientation ?ori . "
        "OPTIONAL { ?s brepp:hasVertexPoint ?sp } "
        "OPTIONAL { ?e brepp:hasVertexPoint ?ep }"))
    {
        EdgeCurveData d;
        d.startVertexUri = row["s"];
        d.endVertexUri   = row["e"];
        d.startPointUri  = !row["sp"].isEmpty() ? row["sp"] : row["s"];
        d.endPointUri    = !row["ep"].isEmpty() ? row["ep"] : row["e"];
        d.curveUri       = row["c"];
        d.orientation    = parseBool(row["ori"]);
        _ec[row["u"]] = d;
    }
}

void BrepLoader::queryOrientedEdges(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?c ?ori",
        "?u a brepp:OrientedEdge; brepp:refersToEdge ?c; brepp:orientation ?ori"))
    {
        OrientedEdgeData d;
        d.edgeCurveUri = row["c"];
        d.orientation  = parseBool(row["ori"]);
        _oe[row["u"]] = d;
    }
}

void BrepLoader::queryEdgeLoops(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?order",
        "?u a brepp:EdgeLoop; brepp:edgeOrder ?order"))
    {
        QStringList ids  = parseList(row["order"]);
        QString     base = nsOf(row["u"]);
        QStringList uris;
        for (const QString& id : ids)
            uris.append(base + id);
        _loops[row["u"]] = uris;
    }
}

void BrepLoader::queryPlanes(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?ax",
        "?u a brepp:Plane; brepp:hasPlacement ?ax"))
    {
        auto axIt = _ax2.find(row["ax"]);
        if (axIt != _ax2.end())
            _planes[row["u"]] = axIt.value();
    }
}

void BrepLoader::queryCylinders(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?ax ?r",
        "?u a brepp:CylindricalSurface; brepp:hasPlacement ?ax; "
        "brepp:hasRadius/brepp:value ?r"))
    {
        auto axIt = _ax2.find(row["ax"]);
        if (axIt == _ax2.end()) continue;
        QVector<double> c = axIt.value();
        c.append(row["r"].toDouble());
        _cyls[row["u"]] = c;
    }
}

void BrepLoader::queryCones(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?ax ?r ?a",
        "?u a brepp:ConicalSurface; brepp:hasPlacement ?ax; "
        "brepp:hasRadius/brepp:value ?r; brepp:hasSemiAngle/brepp:value ?a"))
    {
        auto axIt = _ax2.find(row["ax"]);
        if (axIt == _ax2.end()) continue;
        QVector<double> c = axIt.value();
        c.append(row["r"].toDouble());
        c.append(row["a"].toDouble());
        _cones[row["u"]] = c;
    }
}

void BrepLoader::querySpheres(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?ax ?r",
        "?u a brepp:SphericalSurface; brepp:hasPlacement ?ax; "
        "brepp:hasRadius/brepp:value ?r"))
    {
        auto axIt = _ax2.find(row["ax"]);
        if (axIt == _ax2.end()) continue;
        QVector<double> s = axIt.value();
        s.append(row["r"].toDouble());
        _spheres[row["u"]] = s;
    }
}

void BrepLoader::queryVertexLoops(BrepQuerySource& store)
{
    QSet<QString> ambiguousVertices;
    for (const auto& row : q(store, "?u ?vertex ?point",
        "?u a brepp:VertexLoop . OPTIONAL { ?u brepp:hasVertex ?vertex . "
        "OPTIONAL { ?vertex a brepp:Vertex; brepp:hasVertexPoint ?point } }")) {
        const auto id = row["u"], vertex = row["vertex"], point = row["point"];
        if (vertex.isEmpty() || point.isEmpty()
            || (_vertexLoops.contains(id) && _vertexLoops.value(id) != vertex)
            || (_loopVertexPoints.contains(vertex) && _loopVertexPoints.value(vertex) != point))
            _invalidVertexLoops.insert(id);
        if (point.isEmpty() || (_loopVertexPoints.contains(vertex) && _loopVertexPoints.value(vertex) != point))
            ambiguousVertices.insert(vertex);
        _vertexLoops[id] = vertex;
        _loopVertexPoints[vertex] = point;
    }
    for (auto loop=_vertexLoops.cbegin();loop!=_vertexLoops.cend();++loop)
        if (ambiguousVertices.contains(loop.value())) _invalidVertexLoops.insert(loop.key());
}

void BrepLoader::queryTori(BrepQuerySource& store)
{
    // Exact type queries also work without an OWL reasoner and on JT-origin RDF.
    for (const auto& row : q(store, "?u ?outer",
        "?u a brepp:DegenerateToroidalSurface . OPTIONAL { ?u brepp:selectOuter ?outer . "
        "FILTER(datatype(?outer) = <http://www.w3.org/2001/XMLSchema#boolean>) }")) {
        const auto id = row["u"], flag = row["outer"];
        _declaredDegenerateTori.insert(id);
        if (flag != "true" && flag != "false" && flag != "1" && flag != "0") {
            _buildFailures[id] = "UnsupportedGeometry: degenerate torus requires one explicit boolean selectOuter";
            continue;
        }
        const bool outer = parseBool(flag);
        if (_torusSelectOuter.contains(id) && _torusSelectOuter.value(id) != outer)
            _buildFailures[id] = "UnsupportedGeometry: conflicting selectOuter values";
        _torusSelectOuter[id] = outer;
    }
    for (auto& row : q(store, "?u ?ax ?major ?minor",
        "?u a ?type . VALUES ?type { brepp:ToroidalSurface brepp:DegenerateToroidalSurface } "
        "?u brepp:hasPlacement ?ax; "
        "brepp:hasMajorRadius/brepp:value ?major; "
        "brepp:hasMinorRadius/brepp:value ?minor"))
    {
        auto axIt = _ax2.find(row["ax"]);
        if (axIt == _ax2.end()) continue;
        QVector<double> t = axIt.value();
        t.append(row["major"].toDouble());
        t.append(row["minor"].toDouble());
        _tori[row["u"]] = t;
    }
}

void BrepLoader::queryBSplineSurfaces(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?ud ?vd ?nr ?nc ?cpts ?um ?uk ?vm ?vk",
        "?u a brepp:BSplineSurface; brepp:uDegree ?ud; brepp:vDegree ?vd; "
        "brepp:nRows ?nr; brepp:nCols ?nc; brepp:controlPoints ?cpts; "
        "brepp:uKnotMultiplicities ?um; brepp:uKnotValues ?uk; "
        "brepp:vKnotMultiplicities ?vm; brepp:vKnotValues ?vk"))
    {
        BSplineSurfaceData d;
        d.uDegree = static_cast<int>(row["ud"].toDouble());
        d.vDegree = static_cast<int>(row["vd"].toDouble());
        d.nRows   = static_cast<int>(row["nr"].toDouble());
        d.nCols   = static_cast<int>(row["nc"].toDouble());
        QString base = nsOf(row["u"]);
        for (const QString& p : parseList(row["cpts"]))
            d.poleUris.append(base + p);
        d.uMults = parseInts(row["um"]);
        d.uKnots = parseDoubles(row["uk"]);
        d.vMults = parseInts(row["vm"]);
        d.vKnots = parseDoubles(row["vk"]);
        _bss[row["u"]] = d;
    }
    // Fetch rational weights separately
    for (auto& row : q(store, "?u ?w",
        "?u a brepp:BSplineSurface; brepp:weights ?w"))
    {
        auto it = _bss.find(row["u"]);
        if (it != _bss.end())
            it->weights = parseDoubles(row["w"]);
    }
}

void BrepLoader::queryOffsetSurfaces(BrepQuerySource& store)
{
    for (const auto& row : q(store, "?u ?basis ?distance ?selfIntersect",
        "?u a brepp:OffsetSurface . OPTIONAL { ?u brepp:basisSurface ?basis } "
        "OPTIONAL { ?u brepp:offsetDistance ?distance } OPTIONAL { ?u brepp:selfIntersect ?selfIntersect }")) {
        const auto id = row["u"];
        if (_declaredOffsets.contains(id)) {
            _offsets.remove(id);
            _buildFailures[id] = "InvalidGeometry: ambiguous offset surface definition";
            continue;
        }
        _declaredOffsets.insert(id);
        bool ok=false; const double distance=row["distance"].toDouble(&ok);
        const auto logical=row["selfIntersect"];
        if (row["basis"].isEmpty() || !ok || !std::isfinite(distance)
            || (logical!="true" && logical!="false" && logical!="unknown")) {
            _buildFailures[id] = "InvalidGeometry: incomplete or nonfinite offset surface definition";
            continue;
        }
        _offsets.insert(id,{row["basis"],distance});
    }
}

void BrepLoader::querySweptSurfaces(BrepQuerySource& store)
{
    // OPTIONAL joins retain incomplete declarations for unavailable diagnostics.
    // Read numeric direction components here strictly: legacy direction parsing
    // must not turn an invalid extrusion component into an invented zero.
    for (const auto& row : q(store, "?u ?curve ?vector ?direction ?magnitude ?dx ?dy ?dz",
        "?u a brepp:SurfaceOfLinearExtrusion . "
        "OPTIONAL { ?u brepp:sweptCurve ?curve } "
        "OPTIONAL { ?u brepp:extrusionVector ?vector . "
        "OPTIONAL { ?vector a brepp:Vector; brepp:magnitude ?magnitude } "
        "OPTIONAL { ?vector a brepp:Vector; brepp:hasDirection ?direction . "
        "?direction a brepp:Direction; brepp:dx ?dx; brepp:dy ?dy; brepp:dz ?dz } }"))
    {
        const QString id = row["u"];
        if (_declaredExtrusions.contains(id)) {
            _extrusions.remove(id);
            _buildFailures[id] = "InvalidGeometry: ambiguous linear extrusion definition";
            continue;
        }
        _declaredExtrusions.insert(id);
        bool okX=false, okY=false, okZ=false, okM=false;
        const double x=row["dx"].toDouble(&okX), y=row["dy"].toDouble(&okY),
                     z=row["dz"].toDouble(&okZ), m=row["magnitude"].toDouble(&okM);
        if (row["curve"].isEmpty() || row["vector"].isEmpty() || row["direction"].isEmpty()
            || !okX || !okY || !okZ || !okM || !std::isfinite(x) || !std::isfinite(y)
            || !std::isfinite(z) || !std::isfinite(m) || m <= 0) {
            _buildFailures[id] = "InvalidGeometry: incomplete or nonfinite linear extrusion curve/vector definition";
            continue;
        }
        _extrusions[id] = {row["curve"], {x,y,z}, m};
    }
    for (const auto& row : q(store, "?u ?curve ?axis ?origin ?direction ?x ?y ?z ?dx ?dy ?dz",
        "?u a brepp:SurfaceOfRevolution . OPTIONAL { ?u brepp:sweptCurve ?curve } "
        "OPTIONAL { ?u brepp:revolutionAxis ?axis . "
        "OPTIONAL { ?axis a brepp:Axis1Placement; brepp:hasLocation ?origin . "
        "?origin a brepp:Point; brepp:hasX/brepp:value ?x; brepp:hasY/brepp:value ?y; brepp:hasZ/brepp:value ?z } "
        "OPTIONAL { ?axis a brepp:Axis1Placement; brepp:hasAxis ?direction . "
        "?direction a brepp:Direction; brepp:dx ?dx; brepp:dy ?dy; brepp:dz ?dz } }")) {
        const auto id = row["u"];
        if (_declaredRevolutions.contains(id) || _declaredExtrusions.contains(id)) {
            _revolutions.remove(id);
            _buildFailures[id] = "InvalidGeometry: ambiguous swept surface definition";
            continue;
        }
        _declaredRevolutions.insert(id);
        try {
            auto number = [&](const QString& key) {
                bool ok = false;
                double n = row.value(key).toDouble(&ok);
                if (!ok || !std::isfinite(n)) throw std::runtime_error("InvalidGeometry: missing or nonfinite revolution axis");
                return n;
            };
            if (row["curve"].isEmpty()) throw std::runtime_error("InvalidGeometry: missing revolution profile");
            const gp_Pnt origin(number("x"), number("y"), number("z"));
            const gp_Dir direction(sweptVector(number("dx"), number("dy"), number("dz"), 1.0));
            _revolutions.insert(id, {row["curve"], gp_Ax1(origin, direction)});
        } catch (const std::exception& e) { _buildFailures[id] = e.what(); }
          catch (const Standard_Failure&) { _buildFailures[id] = "InvalidGeometry: invalid revolution axis"; }
    }
    if (_declaredExtrusions.isEmpty() && _declaredRevolutions.isEmpty()) return;
    // Validate only newly supported swept dependencies; historical edge callers
    // retain their existing reconstruction behavior.
    const QString swept = "?surface brepp:sweptCurve ?u . ";
    QSet<QString> seenLines;
    for (const auto& row : q(store, "DISTINCT ?u ?point ?x ?y ?z ?vector ?direction ?dx ?dy ?dz ?magnitude",
        swept + "?u a brepp:Line . "
        "OPTIONAL { ?u brepp:hasOriginPoint ?point . ?point a brepp:Point; "
        "brepp:hasX/brepp:value ?x; brepp:hasY/brepp:value ?y; brepp:hasZ/brepp:value ?z } "
        "OPTIONAL { ?u brepp:hasLineVector ?vector . "
        "OPTIONAL { ?vector a brepp:Vector; brepp:magnitude ?magnitude } "
        "OPTIONAL { ?vector a brepp:Vector; brepp:hasDirection ?direction . "
        "?direction a brepp:Direction; brepp:dx ?dx; brepp:dy ?dy; brepp:dz ?dz } }"))
    {
        const QString id=row["u"];
        if (seenLines.contains(id)) {
            _sweptLines.remove(id);
            _sweptCurveFailures[id]="InvalidGeometry: ambiguous swept line definition";
            continue;
        }
        seenLines.insert(id);
        try {
            QVector<double> values;
            for (const auto& key : {"x","y","z","dx","dy","dz","magnitude"}) {
                bool ok=false;const double value=row[key].toDouble(&ok);
                if (!ok || !std::isfinite(value)) throw std::runtime_error("InvalidGeometry: incomplete or nonfinite swept line definition");
                values.append(value);
            }
            if (row["point"].isEmpty() || row["vector"].isEmpty() || row["direction"].isEmpty())
                throw std::runtime_error("InvalidGeometry: missing swept line dependency");
            const gp_Vec vector=sweptVector(values[3],values[4],values[5],values[6]);
            if (vector.SquareMagnitude() < Precision::Confusion()*Precision::Confusion())
                throw std::runtime_error("InvalidGeometry: swept line vector is below OCCT resolution");
            _sweptLines[id]=new Geom_Line(gp_Pnt(values[0],values[1],values[2]),gp_Dir(vector));
        } catch (const std::exception& failure) { _sweptCurveFailures[id]=failure.what(); }
          catch (const Standard_Failure&) { _sweptCurveFailures[id]="InvalidGeometry: swept line construction failed"; }
    }
    QSet<QString> seenSplines;
    for (const auto& row : q(store, "DISTINCT ?u ?deg ?cpts ?mults ?knots ?weights ?rational (BOUND(?weights) AS ?hasWeights)",
        swept + "?u a brepp:BSplineCurve . OPTIONAL { ?u brepp:degree ?deg } "
        "OPTIONAL { ?u brepp:controlPoints ?cpts } OPTIONAL { ?u brepp:knotMultiplicities ?mults } "
        "OPTIONAL { ?u brepp:knotValues ?knots } OPTIONAL { ?u brepp:weights ?weights } "
        "OPTIONAL { ?u brepp:isRational ?rational }"))
    {
        const QString id=row["u"];
        if (seenSplines.contains(id)) {
            _sweptCurveFailures[id]="InvalidGeometry: ambiguous swept spline definition";
            continue;
        }
        seenSplines.insert(id);
        try {
            if (!_bsc.contains(id)) throw std::runtime_error("InvalidGeometry: incomplete swept spline definition");
            const QString rational = row["rational"].toLower();
            if (!rational.isEmpty()) {
                const bool withWeights = row["hasWeights"]=="true";
                if ((rational!="true" && rational!="1" && rational!="false" && rational!="0")
                    || ((rational=="true" || rational=="1") != withWeights))
                    throw std::runtime_error("InvalidGeometry: swept spline rationality disagrees with its weights");
            }
            const auto& spline=_bsc[id];
            if (spline.poleUris.size()<2 || spline.knots.size()<2 || spline.mults.size()!=spline.knots.size()
                || (!spline.weights.isEmpty() && spline.weights.size()!=spline.poleUris.size()))
                throw std::runtime_error("InvalidGeometry: inconsistent swept spline tuple sizes");
            for (const auto& point : spline.poleUris) if (!_pts.contains(point))
                throw std::runtime_error("InvalidGeometry: missing swept spline control point");
            bool ok=false;const double degree=row["deg"].toDouble(&ok);
            if (!ok || !std::isfinite(degree) || degree<1 || degree>Geom_BSplineCurve::MaxDegree() || degree!=std::floor(degree))
                throw std::runtime_error("InvalidGeometry: invalid swept spline degree");
            for (const auto& key : {"cpts","mults","knots","weights"}) {
                // The JNI row adapter represents an unbound variable with an empty string.
                // BOUND distinguishes absent optional weights from a malformed empty literal.
                if (QString(key)=="weights" && row["hasWeights"]=="false") continue;
                const QString raw=row[key].trimmed();
                if (!raw.startsWith('[') || !raw.endsWith(']'))
                    throw std::runtime_error("InvalidGeometry: invalid swept spline tuple");
                const auto items=raw.mid(1,raw.size()-2).split(',');
                double previous=0;bool first=true;
                for (QString item : items) {
                    item=item.trimmed();
                    if ((item.startsWith('\'') && item.endsWith('\'')) || (item.startsWith('"') && item.endsWith('"')))
                        item=item.mid(1,item.size()-2);
                    if (item.isEmpty()) throw std::runtime_error("InvalidGeometry: empty swept spline tuple item");
                    if (QString(key)=="cpts") continue;
                    const double value=item.toDouble(&ok);
                    if (!ok || !std::isfinite(value)
                        || (QString(key)=="mults" && (value<1 || value>degree+1 || value!=std::floor(value)))
                        || (QString(key)=="weights" && value<=0)
                        || (QString(key)=="knots" && !first && value<=previous))
                        throw std::runtime_error("InvalidGeometry: invalid swept spline numeric tuple");
                    if (QString(key)=="mults") {
                        item.toInt(&ok);
                        if (!ok) throw std::runtime_error("InvalidGeometry: swept spline multiplicity must use integer syntax");
                    }
                    previous=value;first=false;
                }
            }
        } catch (const std::exception& failure) { _sweptCurveFailures[id]=failure.what(); }
    }
    auto checkProfile = [&](const QString& curve) {
        if (_bsc.contains(curve) && !seenSplines.contains(curve))
            _sweptCurveFailures[curve]="InvalidGeometry: swept spline definition was not verified";
    };
    for (const auto& e : _extrusions) checkProfile(e.curveUri);
    for (const auto& r : _revolutions) checkProfile(r.curveUri);
}

void BrepLoader::queryFaceBounds(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?loop ?ori",
        "?u a brepp:FaceBound; brepp:hasLoop ?loop; brepp:orientation ?ori"))
    {
        FaceBoundData d;
        d.edgeLoopUri = row["loop"];
        d.orientation = parseBool(row["ori"]);
        _fb[row["u"]] = d;
    }
}

void BrepLoader::queryAdvancedFaces(BrepQuerySource& store)
{
    // Outer bound
    for (auto& row : q(store, "?u ?outer ?surf ?ori",
        "?u a brepp:Face; brepp:hasOuterBound ?outer; "
        "brepp:hasSurface ?surf; brepp:orientation ?ori"))
    {
        AdvancedFaceData d;
        d.outerFaceBoundUri = row["outer"];
        d.surfaceUri        = row["surf"];
        d.orientation       = parseBool(row["ori"]);
        auto previous = _af.constFind(row["u"]);
        if(previous != _af.cend() && (previous->outerFaceBoundUri != d.outerFaceBoundUri
            || previous->surfaceUri != d.surfaceUri || previous->orientation != d.orientation))
            _buildFailures[row["u"]]="InvalidGeometry: ambiguous face outer bound, support or sense";
        _af[row["u"]] = d;
    }
    // Inner bounds (all FaceBound that are NOT outer)
    for (auto& row : q(store, "?face ?inner",
        "?face a brepp:Face; brepp:hasBound ?inner . "
        "FILTER NOT EXISTS { ?face brepp:hasOuterBound ?inner }"))
    {
        auto it = _af.find(row["face"]);
        if (it != _af.end())
            it->innerFaceBoundUris.append(row["inner"]);
    }
}

void BrepLoader::queryShells(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?f",
        "?u a brepp:ClosedShell; brepp:hasFace ?f"))
    {
        _shellsData[row["u"]].append(row["f"]);
    }
}

void BrepLoader::queryOpenShells(BrepQuerySource& store)
{
    for (auto& row : q(store, "?u ?f",
        "?u a brepp:OpenShell; brepp:hasFace ?f"))
    {
        _openShellsData[row["u"]].append(row["f"]);
    }
}

// ── Build methods ─────────────────────────────────────────────────────────────

void BrepLoader::buildAll()
{
    buildVertices();
    _traceVertexPositions.clear();
    traceVertices("vertices-initial");
    qDebug() << "BrepLoader: vertices=" << _vertexHandles.size();
    buildFaces();
    // Propagate replacement history to every source face before shell assembly.
    _sourceFaceParts = _faceParts;
    for (auto it = _faceHandles.cbegin(); it != _faceHandles.cend(); ++it) _registry.remove(it.key());
    _faceHandles.clear(); _faceParts.clear();
    for (auto source = _sourceFaceParts.cbegin(); source != _sourceFaceParts.cend(); ++source) {
        QList<TopoDS_Face> resolved;
        for (const auto& oldPart : source.value()) {
            const auto result = _faceContext->Apply(oldPart);
            if (result.IsNull()) continue;
            if (result.ShapeType() == TopAbs_FACE) resolved.append(TopoDS::Face(result));
            else for (TopExp_Explorer ex(result, TopAbs_FACE); ex.More(); ex.Next())
                resolved.append(TopoDS::Face(ex.Current()));
        }
        if (resolved.isEmpty()) {
            qWarning() << "Replacement history returned no faces for" << source.key();
            continue;
        }
        _faceParts[source.key()] = resolved;
        for (int part=0; part<resolved.size(); ++part) {
            const QString key = resolved.size()==1 ? source.key()
                : source.key()+"/reconstruction/part/"+QString::number(part);
            _sourceIds[key] = _sourceIds.value(source.key(),source.key());
            _faceHandles[key] = resolved[part]; _registry[key] = resolved[part];
        }
    }

    traceFaces("all-faces-built");
    qDebug() << "BrepLoader: faces=" << _faceHandles.size() << "/" << _af.size()
             << "edges=" << _edgeHandles.size();
    buildShells();
    traceFaces("after-shells-and-solids");
    buildOpenShells();
    traceFaces("after-open-shells");
    validateAssembledSingularFaces();
}

void BrepLoader::validateAssembledSingularFaces()
{
    auto certifiedSingularFaces = _nonConicalPoleFaces;
    certifiedSingularFaces.unite(_conicalApexFaces);
    for (const auto& faceUri : certifiedSingularFaces) {
        auto resolve = [&](TopoDS_Shape value) {
            if (!value.IsNull()) value = _faceContext->Apply(value);
            for (const auto& history : _shellHistory)
                if (!value.IsNull()) value = history->Apply(value);
            return value;
        };
        const auto sourceParts = _sourceFaceParts.value(faceUri);
        bool valid = !sourceParts.isEmpty();
        TopTools_IndexedMapOfShape finalMembers;
        for (const auto& part : sourceParts) {
            const auto final = resolve(part);
            if (final.IsNull()) { valid = false; break; }
            // Use the same contextual validity check as the direct STEP benchmark.
            // OCCT evaluates each curve on its face using the repaired edge tolerance.
            try {
                valid = BRepCheck_Analyzer(final).IsValid();
            } catch (const Standard_Failure&) {
                valid = false;
            }
            if (!valid) break;
            for (TopExp_Explorer faces(final, TopAbs_FACE); faces.More(); faces.Next())
                TopExp::MapShapes(faces.Current(), finalMembers);
        }
        for (const auto& bound : _singularBoundFaces.value(faceUri)) {
            const auto vertexUri = _vertexLoops.value(_fb.value(bound).edgeLoopUri);
            const auto vertex = resolve(_vertexHandles.value(vertexUri));
            valid = valid && !vertex.IsNull() && finalMembers.Contains(vertex);
            const auto& point = _pts.value(_loopVertexPoints.value(vertexUri));
            if (!vertex.IsNull() && vertex.ShapeType() == TopAbs_VERTEX)
                valid = valid && BRep_Tool::Pnt(TopoDS::Vertex(vertex)).Distance(gp_Pnt(point[0],point[1],point[2])) <= Precision::Confusion();
            else valid = false;
        }
        const auto& definition = _af.value(faceUri);
        auto bounds = definition.innerFaceBoundUris;
        bounds.prepend(definition.outerFaceBoundUri);
        for (const auto& bound : bounds) {
            if (_vertexLoops.contains(_fb.value(bound).edgeLoopUri)) continue;
            for (TopExp_Explorer edge(_fbHandles.value(bound), TopAbs_EDGE); edge.More(); edge.Next()) {
                const auto replacement = resolve(edge.Current());
                bool any = false;
                for (TopExp_Explorer part(replacement, TopAbs_EDGE); part.More(); part.Next()) {
                    any = true;
                    valid = valid && finalMembers.Contains(part.Current());
                }
                valid = valid && any;
            }
        }
        if (!valid) {
            for (auto shell = _shellsData.cbegin(); shell != _shellsData.cend(); ++shell)
                if (shell.value().contains(faceUri))
                    _buildFailures[shell.key()]=_conicalApexFaces.contains(faceUri)
                        ? "IncompleteGeometry: a declared cone apex face failed final validation"
                        : "IncompleteGeometry: a declared pole face failed final validation";
            for (auto shell = _openShellsData.cbegin(); shell != _openShellsData.cend(); ++shell)
                if (shell.value().contains(faceUri))
                    _buildFailures[shell.key()]=_conicalApexFaces.contains(faceUri)
                        ? "IncompleteGeometry: a declared cone apex face failed final validation"
                        : "IncompleteGeometry: a declared pole face failed final validation";
        }
    }
}

void BrepLoader::traceFaces(const QString& stage) const
{
    if (!PipelineTrace::enabled()) return;
    for (auto it = _faceHandles.cbegin(); it != _faceHandles.cend(); ++it)
        PipelineTrace::write(stage, _sourceIds.value(it.key(), it.key()), it.value());
}

void BrepLoader::traceVertices(const QString& stage)
{
    if (!PipelineTrace::enabled()) return;
    for (auto it = _vertexHandles.cbegin(); it != _vertexHandles.cend(); ++it) {
        const gp_Pnt p = BRep_Tool::Pnt(it.value());
        const std::array<double, 3> now = {p.X(), p.Y(), p.Z()};
        auto previous = _traceVertexPositions.constFind(it.key());
        if (previous == _traceVertexPositions.cend() || previous.value() != now) {
            QJsonObject details{{"position", PipelineTrace::point(p)},
                                {"tolerance", BRep_Tool::Tolerance(it.value())}};
            if (previous != _traceVertexPositions.cend())
                details["previousPosition"] = QJsonArray{previous->at(0), previous->at(1), previous->at(2)};
            PipelineTrace::write(stage, _sourceIds.value(it.key(), it.key()), it.value(), details);
            _traceVertexPositions[it.key()] = now;
        }
    }
}

// ── Surface geometry extractor ────────────────────────────────────────────────

Handle(Geom_Curve) BrepLoader::sweptProfile(const QString& curveUri) const
{
    if (_sweptCurveFailures.contains(curveUri))
        throw std::runtime_error(_sweptCurveFailures[curveUri].toStdString());
    // The legacy edge path uses the untrimmed carrier. That is insufficient
    // for a swept support's natural U domain, so do not silently reuse it.
    if (_trimmed.contains(curveUri))
        throw std::runtime_error("UnsupportedGeometry: trimmed swept curve requires its complete trim definition");
    if (_bsc.contains(curveUri)) {
        const auto& spline = _bsc[curveUri];
        if (spline.poleUris.size() < 2 || spline.knots.size() < 2
            || spline.mults.size() != spline.knots.size()
            || (!spline.weights.isEmpty() && spline.weights.size() != spline.poleUris.size()))
            throw std::runtime_error("InvalidGeometry: incomplete swept spline definition");
        for (double value : spline.knots) if (!std::isfinite(value))
            throw std::runtime_error("InvalidGeometry: nonfinite swept spline knot");
        for (double value : spline.weights) if (!std::isfinite(value))
            throw std::runtime_error("InvalidGeometry: nonfinite swept spline weight");
    }
    if (_lines.contains(curveUri) && !_sweptLines.contains(curveUri))
        throw std::runtime_error("InvalidGeometry: swept line definition was not verified");
    const Handle(Geom_Curve) curve = _sweptLines.contains(curveUri)
        ? _sweptLines[curveUri] : edgeCurveGeom(curveUri);
    if (curve.IsNull())
        throw std::runtime_error("UnsupportedGeometry: swept curve is unavailable");
    return curve;
}

Handle(Geom_Surface) BrepLoader::faceSurfaceGeom(const QString& su) const
{
    if (_declaredOffsets.contains(su)) {
        // Resolve chains iteratively: preserve each signed normal offset and reject
        // cycles without consuming the C++ call stack. Face sense is independent.
        QSet<QString> seen; QVector<double> distances; QString basis=su;
        while (_declaredOffsets.contains(basis)) {
            if (seen.contains(basis)) throw std::runtime_error("InvalidGeometry: cyclic offset basis");
            seen.insert(basis);
            if (_buildFailures.contains(basis) || !_offsets.contains(basis))
                throw std::runtime_error(_buildFailures.value(basis,"InvalidGeometry: incomplete offset surface").toStdString());
            const auto& data=_offsets[basis]; distances.append(data.distance); basis=data.basis;
        }
        Handle(Geom_Surface) surface=faceSurfaceGeom(basis);
        if (surface.IsNull()) throw std::runtime_error("UnsupportedGeometry: offset basis surface unavailable");
        for (auto it=distances.crbegin(); it!=distances.crend(); ++it) {
            // Match OCCT 7.9.3 StepToGeom::MakeSurface's offset regularity gate.
            // Geom_OffsetSurface alone accepts some C0 bases through midpoint
            // G1 isocurve checks; that is weaker than the STEP translation path.
            if (surface->Continuity()==GeomAbs_C0) {
                surface=Handle(Geom_Surface)::DownCast(surface->Copy());
                const BRepBuilderAPI_MakeFace face(surface,Precision::Confusion());
                if (face.IsDone()) {
                    // A local container avoids changing OCCT's global algorithm
                    // registry. Its public method performs C1 shape division.
                    const ShapeAlgo_AlgoContainer algorithms;
                    const auto converted=algorithms.C0ShapeToC1Shape(face.Face(),std::abs(*it));
                    if (!converted.IsNull() && converted.ShapeType()==TopAbs_FACE)
                        surface=BRep_Tool::Surface(TopoDS::Face(converted));
                }
                if (surface.IsNull() || surface->Continuity()==GeomAbs_C0)
                    throw std::runtime_error("UnsupportedGeometry: offset basis C0-to-C1 conversion did not yield one regular face");
            }
            surface=new Geom_OffsetSurface(surface,*it);
        }
        return surface;
    }
    if (_declaredRevolutions.contains(su)) {
        if (_buildFailures.contains(su) || !_revolutions.contains(su))
            throw std::runtime_error(_buildFailures.value(su,"InvalidGeometry: incomplete revolution").toStdString());
        const auto& data = _revolutions[su];
        if (!_bsc.contains(data.curveUri) && !_lines.contains(data.curveUri))
            throw std::runtime_error("UnsupportedGeometry: revolution requires a supported line or spline profile");
        return new Geom_SurfaceOfRevolution(sweptProfile(data.curveUri), data.axis);
    }
    if (_declaredExtrusions.contains(su)) {
        if (_buildFailures.contains(su) || !_extrusions.contains(su))
            throw std::runtime_error(_buildFailures.value(su,
                "InvalidGeometry: incomplete linear extrusion definition").toStdString());
        const auto& data = _extrusions[su];
        const auto curve = sweptProfile(data.curveUri);
        // OCCT 7.9.3 StepToGeom::MakeSurfaceOfLinearExtrusion: the vector
        // magnitude affects admissibility, not the metric V parameter. Negative
        // magnitudes violate STEP vector WR1 and are rejected at the boundary.
        const gp_Dir direction(sweptVector(data.direction[0], data.direction[1], data.direction[2],data.magnitude));
        const auto line = Handle(Geom_Line)::DownCast(curve);
        if (!line.IsNull() && line->Lin().Direction().IsParallel(direction, Precision::Angular()))
            throw std::runtime_error("InvalidGeometry: swept line is parallel to the extrusion direction");
        return new Geom_SurfaceOfLinearExtrusion(curve, direction);
    }
    if (_planes.contains(su)) {
        const QVector<double>& a = _planes[su];
        return new Geom_Plane(makeAx3(a));
    }
    if (_cyls.contains(su)) {
        const QVector<double>& a = _cyls[su];
        return new Geom_CylindricalSurface(makeAx3(a), a[9]);
    }
    if (_cones.contains(su)) {
        const QVector<double>& a = _cones[su];
        return new Geom_ConicalSurface(makeAx3(a), a[10], a[9]);
    }
    if (_spheres.contains(su)) {
        const QVector<double>& a = _spheres[su];
        return new Geom_SphericalSurface(makeAx3(a), a[9]);
    }
    if (_tori.contains(su)) {
        const QVector<double>& a = _tori[su];
        Handle(Geom_Surface) torus = new Geom_ToroidalSurface(makeAx3(a), a[9], a[10]);
        if (!_declaredDegenerateTori.contains(su)) return torus;
        if (_buildFailures.contains(su) || !_torusSelectOuter.contains(su)
            || !std::isfinite(a[9]) || !std::isfinite(a[10]) || !(a[9] > 0 && a[9] < a[10]))
            throw std::runtime_error("UnsupportedGeometry: invalid or incomplete degenerate torus definition");
        // ISO10303-42 4.5.64: retain its parameterisation and selected manifold portion.
        const double phi = std::acos(-a[9] / a[10]);
        const bool outer = _torusSelectOuter.value(su);
        // Trim V alone: trimming the full U interval would discard periodicity
        // and construct two separate meridian edges instead of one shared seam.
        return new Geom_RectangularTrimmedSurface(torus,
            outer ? -phi : phi, outer ? phi : 2*M_PI-phi, Standard_False, Standard_True);
    }
    if (_bss.contains(su)) {
        const BSplineSurfaceData& bsd = _bss[su];
        int nr = bsd.nRows, nc = bsd.nCols;
        if (bsd.poleUris.size() != nr * nc) return nullptr;

        TColgp_Array2OfPnt poles(1, nr, 1, nc);
        for (int i = 0; i < nr; ++i) {
            for (int j = 0; j < nc; ++j) {
                const QString& pu = bsd.poleUris[i * nc + j];
                auto pit = _pts.find(pu);
                if (pit == _pts.end()) return nullptr;
                poles.SetValue(i + 1, j + 1,
                    gp_Pnt(pit->at(0), pit->at(1), pit->at(2)));
            }
        }
        int nku = bsd.uKnots.size();
        int nkv = bsd.vKnots.size();
        TColStd_Array1OfReal    uks(1, nku), vks(1, nkv);
        TColStd_Array1OfInteger ums(1, nku), vms(1, nkv);
        for (int i = 0; i < nku; ++i) {
            uks.SetValue(i+1, bsd.uKnots[i]);
            ums.SetValue(i+1, bsd.uMults[i]);
        }
        for (int i = 0; i < nkv; ++i) {
            vks.SetValue(i+1, bsd.vKnots[i]);
            vms.SetValue(i+1, bsd.vMults[i]);
        }
        Handle(Geom_BSplineSurface) spline;
        if (!bsd.weights.isEmpty()) {
            TColStd_Array2OfReal ws(1, nr, 1, nc);
            for (int i = 0; i < nr; ++i)
                for (int j = 0; j < nc; ++j)
                    ws.SetValue(i+1, j+1, bsd.weights[i * nc + j]);
            spline = new Geom_BSplineSurface(
                poles, ws, uks, vks, ums, vms,
                bsd.uDegree, bsd.vDegree);
        } else {
            spline = new Geom_BSplineSurface(
                poles, uks, vks, ums, vms,
                bsd.uDegree, bsd.vDegree);
        }
        // A closed tensor-product direction needs its periodic chart even when
        // its source representation is clamped. Otherwise a boundary crossing
        // the closure can be projected onto the extrapolated polynomial branch.
        // For a fully clamped direction SetPeriodic drops the last pole row
        // and lowers both endpoint multiplicities from degree+1 to degree.
        // This preserves the bounded rational equation only when the dropped
        // homogeneous row equals the first row. IsClosed alone uses Confusion
        // and also accepts unequal rational endpoint weights. Do not turn an
        // approximate closure into different geometry. Keep the established
        // unclamped normalization; mixed clamping remains unchanged.
        auto canNormalizeDirection = [&](bool uDirection) {
            const int degree = uDirection ? spline->UDegree() : spline->VDegree();
            const int firstMult = uDirection ? spline->UMultiplicity(1) : spline->VMultiplicity(1);
            const int lastMult = uDirection ? spline->UMultiplicity(spline->NbUKnots())
                                            : spline->VMultiplicity(spline->NbVKnots());
            if (firstMult < degree+1 && lastMult < degree+1) return true;
            if (firstMult != degree+1 || lastMult != degree+1) return false;
            const int count = uDirection ? spline->NbVPoles() : spline->NbUPoles();
            for (int i=1; i<=count; ++i) {
                const int firstU = uDirection ? 1 : i, firstV = uDirection ? i : 1;
                const int lastU = uDirection ? spline->NbUPoles() : i;
                const int lastV = uDirection ? i : spline->NbVPoles();
                const auto& firstPole = spline->Pole(firstU,firstV);
                const auto& lastPole = spline->Pole(lastU,lastV);
                if (firstPole.X()!=lastPole.X() || firstPole.Y()!=lastPole.Y()
                    || firstPole.Z()!=lastPole.Z()
                    || spline->Weight(firstU,firstV)!=spline->Weight(lastU,lastV)) return false;
            }
            return true;
        };
        double u1, u2, v1, v2;
        spline->Bounds(u1, u2, v1, v2);
        if (spline->UDegree() > 1 && !spline->IsUPeriodic() && spline->IsUClosed()
            && canNormalizeDirection(true))
            spline->SetUPeriodic();
        if (spline->VDegree() > 1 && !spline->IsVPeriodic() && spline->IsVClosed()
            && canNormalizeDirection(false))
            spline->SetVPeriodic();
        double a, b, c, d;
        spline->Bounds(a, b, c, d);
        if (u1 != a || u2 != b || v1 != c || v2 != d)
            throw std::runtime_error("Surface normalization changed its natural domain");
        return spline;
    }
    return nullptr;
}

// ── Build edge in face context (matching OCC TranslateEdgeLoop) ──────────────

TopoDS_Edge BrepLoader::buildEdgeInFaceContext(
    const QString& ecUri, bool oeOrientation,
    const TopoDS_Face& face, const Handle(Geom_Surface)& surf)
{
    auto ecIt = _ec.find(ecUri);
    if (ecIt == _ec.end()) return TopoDS_Edge();
    const EdgeCurveData& d = ecIt.value();

    // Bind geometry once per source edge, while attaching PCurves in each face.
    // Degenerated edges remain face-local, as in StepToTopoDS_TranslateEdge.
    auto addPCurves = [&](TopoDS_Edge& edge) {
        ShapeFix_Edge edgeFixer;
        auto record = [&](const QString& stage) {
            if (PipelineTrace::enabled())
                PipelineTrace::write(stage, _sourceIds.value(ecUri, ecUri), edge,
                    {{"seamOnFace", bool(BRep_Tool::IsClosed(edge, face))}});
        };
        bool freshSingularProjection = false, unusableSingularProjection = false;
        try {
            double first = 0., last = 0., beforeFirst = 0., beforeLast = 0.;
            const bool hadPCurve = !BRep_Tool::CurveOnSurface(edge, face, first, last).IsNull();
            TopLoc_Location beforeLocation;
            const auto beforeCurve = BRep_Tool::Curve(edge, beforeLocation, beforeFirst, beforeLast);
            const auto projector = edgeFixer.Projector();
            projector->BuildCurveMode() = false; // derive PCurves, never rebuild the source 3-D curve
            const bool added = edgeFixer.FixAddPCurve(edge, face, false, Precision::Confusion());
            if (added && !hadPCurve && edgeFixer.Status(ShapeExtend_DONE2)) {
                TopLoc_Location afterLocation; double afterFirst = 0., afterLast = 0.;
                const auto afterCurve = BRep_Tool::Curve(edge, afterLocation, afterFirst, afterLast);
                const bool unchanged3d = !beforeCurve.IsNull() && beforeCurve == afterCurve &&
                    beforeLocation.IsEqual(afterLocation) && beforeFirst == afterFirst && beforeLast == afterLast;
                unusableSingularProjection = !unchanged3d || edgeFixer.Status(ShapeExtend_FAIL) ||
                    projector->Status(ShapeExtend_FAIL) || projector->Status(ShapeExtend_DONE3);
                freshSingularProjection = !unusableSingularProjection;
            }
        } catch (...) {}
        if (unusableSingularProjection)
            throw std::runtime_error("Singular PCurve projection failed or changed source 3-D geometry");
        // OCCT's wire fixer consumes the fresh-projection singularity status while
        // splitting edges and recording replacements in the shared face context.
        // An existing PCurve suppresses that transaction. Defer only a freshly
        // generated, nonseam singular representation; preserve all other supports.
        if (freshSingularProjection && !_activeFaceSeamEdges.contains(ecUri) &&
            !BRep_Tool::IsClosed(edge, face)) {
            ShapeBuild_Edge().RemovePCurve(edge, face);
            double first = 0., last = 0.;
            if (!BRep_Tool::CurveOnSurface(edge, face, first, last).IsNull())
                throw std::runtime_error("Cannot defer singular PCurve to its wire transaction");
            PipelineTrace::write("pcurve-singularity-deferred", _sourceIds.value(ecUri, ecUri), edge);
            return;
        }
        // Certify optional projection replacement against unchanged 3-D geometry.
        // A source seam's existing dual representation must remain paired.
        try {
            double oldDistance=0, oldAt=0;
            if (!BRep_Tool::IsClosed(edge,face) &&
                BOPTools_AlgoTools::ComputeTolerance(face,edge,oldDistance,oldAt) &&
                std::isfinite(oldDistance) && oldDistance > Precision::Confusion()) {
                double first=0, last=0, reached=Precision::Confusion();
                const auto geometry=BRep_Tool::Curve(edge,first,last);
                if (!geometry.IsNull() && std::isfinite(first) && std::isfinite(last)) {
                    const auto proposal=GeomProjLib::Curve2d(geometry,first,last,surf,reached);
                    if (!proposal.IsNull()) {
                        auto probe=TopoDS::Edge(BRepBuilderAPI_Copy(edge,Standard_False,Standard_False).Shape());
                        BRep_Builder builder;
                        builder.UpdateEdge(probe,proposal,face,0.);
                        builder.Range(probe,face,first,last);
                        double proposedDistance=0, proposedAt=0;
                        // A spatially exact preimage may leave a surface's natural parameter chart.
                        Bnd_Box2d uvBounds;
                        double minU=0,minV=0,maxU=0,maxV=0;
                        bool inNaturalChart=ProjectionBounds::enclose(proposal,first,last,uvBounds);
                        if (inNaturalChart) {
                            uvBounds.Get(minU,minV,maxU,maxV);
                            double u1,u2,v1,v2; surf->Bounds(u1,u2,v1,v2);
                            GeomAdaptor_Surface adaptor(surf);
                            const double uResolution=adaptor.UResolution(Precision::Confusion());
                            const double vResolution=adaptor.VResolution(Precision::Confusion());
                            if (!surf->IsUPeriodic()) {
                                inNaturalChart=inNaturalChart && std::isfinite(uResolution) && uResolution>=0;
                                const double allowance=std::max(Precision::PConfusion(),uResolution);
                                if (!Precision::IsInfinite(u1)) inNaturalChart=inNaturalChart && minU>=u1-allowance;
                                if (!Precision::IsInfinite(u2)) inNaturalChart=inNaturalChart && maxU<=u2+allowance;
                            }
                            if (!surf->IsVPeriodic()) {
                                inNaturalChart=inNaturalChart && std::isfinite(vResolution) && vResolution>=0;
                                const double allowance=std::max(Precision::PConfusion(),vResolution);
                                if (!Precision::IsInfinite(v1)) inNaturalChart=inNaturalChart && minV>=v1-allowance;
                                if (!Precision::IsInfinite(v2)) inNaturalChart=inNaturalChart && maxV<=v2+allowance;
                            }
                        }
                        // Only measure a replacement that stays in the allowed surface parameter range.
                        const bool measured=inNaturalChart &&
                            BOPTools_AlgoTools::ComputeTolerance(face,probe,proposedDistance,proposedAt);
                        const bool certified=measured && std::isfinite(proposedDistance) &&
                            proposedDistance <= Precision::Confusion() && proposedDistance < oldDistance;
                        PipelineTrace::write("pcurve-quality-proposal",_sourceIds.value(ecUri,ecUri),edge,
                            {{"previousDistance",oldDistance},{"proposedDistance",measured ? QJsonValue(proposedDistance) : QJsonValue(QJsonValue::Null)},
                             {"inNaturalChart",inNaturalChart},{"proposalUVBounds",QJsonArray{minU,minV,maxU,maxV}},
                             {"measured",measured},{"certified",certified},{"returnedApproximation",reached}});
                        if (certified) {
                            builder.UpdateEdge(edge,proposal,face,0.);
                            builder.Range(edge,face,first,last);
                        }
                    }
                }
            }
        } catch (const Standard_Failure& failure) {
            PipelineTrace::write("pcurve-quality-unavailable",_sourceIds.value(ecUri,ecUri),edge,
                {{"failure",QString::fromUtf8(failure.GetMessageString())}});
        }
        record("edge-after-primary-pcurve");
        if ((surf->IsUPeriodic() || surf->IsVPeriodic()) && _activeFaceSeamEdges.contains(ecUri)) {
            double first, last;
            Handle(Geom2d_Curve) pc = BRep_Tool::CurveOnSurface(edge, face, first, last);
            if (!pc.IsNull()) {
                try {
                    edgeFixer.FixAddPCurve(edge, face, true, Precision::Confusion());
                } catch (...) {}
            }
        }
        record("edge-after-seam-pcurve");
        try { edgeFixer.FixSameParameter(edge); } catch (...) {}
        record("edge-after-same-parameter");
    };
    auto cached = _edgeHandles.constFind(ecUri);
    if (cached != _edgeHandles.cend()) {
        TopoDS_Edge edge = cached.value();
        PipelineTrace::write("edge-before-reuse", _sourceIds.value(ecUri, ecUri), edge);
        addPCurves(edge);
        PipelineTrace::write("edge-after-reuse", _sourceIds.value(ecUri, ecUri), edge);
        if (!d.orientation) edge.Reverse();
        if (!oeOrientation) edge.Reverse();
        return edge;
    }

    auto v1It = _vertexHandles.find(d.startVertexUri);
    auto v2It = _vertexHandles.find(d.endVertexUri);
    if (v1It == _vertexHandles.end() || v2It == _vertexHandles.end())
        return TopoDS_Edge();

    TopoDS_Vertex V1 = v1It.value();
    TopoDS_Vertex V2 = v2It.value();
    // Select the geometric forward interval before periodic normalization.
    if (!d.orientation) std::swap(V1, V2);
    gp_Pnt P1 = BRep_Tool::Pnt(V1);
    gp_Pnt P2 = BRep_Tool::Pnt(V2);

    Handle(Geom_Curve) curve = edgeCurveGeom(d.curveUri);
    if (curve.IsNull()) return TopoDS_Edge();

    // Source topology determines closure. Nearby distinct endpoints do not
    // authorize replacing a periodic trim by a complete period. At the current
    // builder precision this case cannot survive projection/repair reliably;
    // preserve an explicit unsupported result rather than fabricate zero/full
    // length. Use the stable builder precision, not order-dependent tolerances
    // previously grown by another edge. This is not a source-validity verdict.
    const bool isClosed = V1.IsSame(V2);
    if (!isClosed && curve->IsPeriodic() && P1.Distance(P2) < Precision::Confusion())
        throw std::runtime_error("UnsupportedGeometry: distinct-endpoint periodic trim cannot be preserved at current representation precision");
    if (isClosed) {
        V2 = V1;
        V2.Orientation(TopAbs_REVERSED);
    }

    BRep_Builder B;
    ShapeAnalysis_Curve sac;
    ShapeAnalysis_Surface sas(surf);

    // Check if this is a DEGENERATED edge:
    // A degenerated edge has zero length in 3D but nonzero in parameter space.
    // This only happens at surface singularities (poles of sphere/cone/torus).
    gp_Pnt2d uv1 = sas.ValueOfUV(P1, Precision::Confusion());
    gp_Pnt2d uv2 = sas.ValueOfUV(P2, Precision::Confusion());
    bool isDegenerated = false;
    if (sas.IsDegenerated(P1, Precision::Confusion())) {
        // The vertex lies on a surface singularity. Check if the 3D curve
        // is truly negligible by sampling several points along it.
        double f = curve->FirstParameter();
        double l = curve->LastParameter();
        double maxDev = 0.0;
        for (int i = 0; i <= 10; ++i) {
            double t = f + (l - f) * i / 10.0;
            maxDev = std::max(maxDev, P1.Distance(curve->Value(t)));
        }
        if (maxDev < Precision::Confusion())
            isDegenerated = true;
    }

    TopoDS_Edge edge;

    if (isDegenerated) {
        // Degenerated edge: no 3D curve, only a PCurve at the singularity
        B.MakeEdge(edge);
        B.Degenerated(edge, Standard_True);
        B.Add(edge, V1.Oriented(TopAbs_FORWARD));
        B.Add(edge, V2.Oriented(TopAbs_REVERSED));
        // PCurve is a line in parameter space at constant u or v
        gp_Lin2d pcLine(uv1, gp_Dir2d(uv2.X() - uv1.X(), uv2.Y() - uv1.Y()));
        Handle(Geom2d_Line) pcurve2d = new Geom2d_Line(pcLine);
        B.UpdateEdge(edge, pcurve2d, face, Precision::Confusion());
        B.Range(edge, face, 0.0, uv1.Distance(uv2));
    } else {
        // Normal edge: build with 3D curve + shared vertices
        gp_Pnt proj1, proj2;
        double t1 = 0, t2 = 0;
        sac.Project(curve, P1, Precision::Confusion(), proj1, t1);
        sac.Project(curve, P2, Precision::Confusion(), proj2, t2);

        if (isClosed && std::abs(t2 - t1) < Precision::PConfusion()) {
            if (curve->IsPeriodic()) {
                // The seam vertex may be anywhere on the periodic curve.
                // Keep its projected parameter and traverse one full period.
                t2 = t1 + curve->Period();
            } else {
                t1 = curve->FirstParameter();
                t2 = curve->LastParameter();
            }
        }

        // Native-derived open bounded-curve case only; preserve curve and vertex positions.
        if (curve->IsKind(STANDARD_TYPE(Geom_BoundedCurve)) && !curve->IsClosed()) {
            const double first = curve->FirstParameter(), last = curve->LastParameter();
            const double old1 = t1, old2 = t2;
            t1 = std::max(first, std::min(last, t1));
            t2 = std::max(first, std::min(last, t2));
            if (t1 != old1 || t2 != old2) {
                proj1 = curve->Value(t1);
                proj2 = curve->Value(t2);
                PipelineTrace::write("bounded-range-adjusted", _sourceIds.value(ecUri, ecUri), TopoDS_Shape(),
                    {{"previous", QJsonArray{old1, old2}}, {"adjusted", QJsonArray{t1, t2}},
                     {"endpointResidual", QJsonArray{P1.Distance(proj1), P2.Distance(proj2)}}});
            }
        }

        // Grow vertex tolerances to cover projection gaps
        double dist1 = P1.Distance(proj1);
        double dist2 = P2.Distance(proj2);
        if (dist1 > BRep_Tool::Tolerance(V1))
            B.UpdateVertex(V1, 1.0001 * dist1);
        if (dist2 > BRep_Tool::Tolerance(V2))
            B.UpdateVertex(V2, 1.0001 * dist2);

        BRepLib_MakeEdge mk(curve, V1, V2, t1, t2);
        if (!mk.IsDone()) return TopoDS_Edge();
        edge = mk.Edge();

        PipelineTrace::write("edge-constructed", _sourceIds.value(ecUri, ecUri), edge,
                             {{"sameSense", d.orientation}, {"occurrenceOrientation", oeOrientation}});
        addPCurves(edge);
        PipelineTrace::write("edge-after-pcurves", _sourceIds.value(ecUri, ecUri), edge);
        // Keep the canonical orientation; occurrence orientation is applied below.
        _edgeHandles.insert(ecUri, edge);
    }

    // Apply edge_curve.same_sense
    if (!d.orientation)
        edge = TopoDS::Edge(edge.Reversed());

    // Apply oriented_edge orientation
    if (!oeOrientation)
        edge = TopoDS::Edge(edge.Reversed());

    return edge;
}

// ── Build wire in face context ───────────────────────────────────────────────

TopoDS_Wire BrepLoader::buildWireInFaceContext(
    const QString& loopUri, const TopoDS_Face& face,
    const Handle(Geom_Surface)& surf)
{
    auto loopIt = _loops.find(loopUri);
    if (loopIt == _loops.end()) return TopoDS_Wire();
    const QStringList& oeUris = loopIt.value();

    QList<TopoDS_Edge> edges;
    for (const QString& oeUri : oeUris) {
        auto oeIt = _oe.find(oeUri);
        if (oeIt == _oe.end()) continue;

        TopoDS_Edge edge = buildEdgeInFaceContext(
            oeIt->edgeCurveUri, oeIt->orientation, face, surf);

        if (!edge.IsNull()) {
            edges.append(edge);
        }
    }
    if (edges.size() != oeUris.size())
        _buildFailures[loopUri]="IncompleteGeometry: a declared oriented edge was not constructed";
    if (edges.isEmpty()) return TopoDS_Wire();

    // Preserve native occurrence order; process wires only after all face bounds are attached.
    BRep_Builder builder;
    TopoDS_Wire wire;
    builder.MakeWire(wire);
    for (const auto& edge : edges) builder.Add(wire, edge);
    _wireHandles[loopUri]=wire;
    PipelineTrace::write("wire-before-repair", _sourceIds.value(loopUri, loopUri), wire);
    PipelineTrace::write("wire-after-repair", _sourceIds.value(loopUri, loopUri), wire);
    return wire;
}

Handle(Geom_Curve) BrepLoader::edgeCurveGeom(const QString& curveUri) const
{
    if (_trimmed.contains(curveUri))
        return edgeCurveGeom(_trimmed[curveUri]);

    if (_lines.contains(curveUri)) {
        const QVector<double>& ld = _lines[curveUri];
        return new Geom_Line(
            gp_Lin(gp_Pnt(ld[0], ld[1], ld[2]),
                   gp_Dir(ld[3], ld[4], ld[5])));
    }
    if (_circles.contains(curveUri)) {
        const QVector<double>& cd = _circles[curveUri];
        return new Geom_Circle(
            gp_Ax2(gp_Pnt(cd[0], cd[1], cd[2]),
                   gp_Dir(cd[3], cd[4], cd[5]),
                   gp_Dir(cd[6], cd[7], cd[8])),
            cd[9]);
    }
    if (_ellipses.contains(curveUri)) {
        const QVector<double>& ed = _ellipses[curveUri];
        return new Geom_Ellipse(
            gp_Elips(gp_Ax2(gp_Pnt(ed[0], ed[1], ed[2]),
                            gp_Dir(ed[3], ed[4], ed[5]),
                            gp_Dir(ed[6], ed[7], ed[8])),
                     ed[9], ed[10]));
    }
    if (_bsc.contains(curveUri)) {
        const BSplineCurveData& bd = _bsc[curveUri];
        int n = bd.poleUris.size();
        TColgp_Array1OfPnt poles(1, n);
        for (int i = 0; i < n; ++i) {
            auto it = _pts.find(bd.poleUris[i]);
            if (it == _pts.end()) return nullptr;
            poles.SetValue(i + 1, gp_Pnt(it->at(0), it->at(1), it->at(2)));
        }
        int nk = bd.knots.size();
        TColStd_Array1OfReal    ks(1, nk);
        TColStd_Array1OfInteger ms(1, nk);
        for (int i = 0; i < nk; ++i) {
            ks.SetValue(i + 1, bd.knots[i]);
            ms.SetValue(i + 1, bd.mults[i]);
        }
        Handle(Geom_BSplineCurve) spline;
        if (!bd.weights.isEmpty()) {
            TColStd_Array1OfReal ws(1, n);
            for (int i = 0; i < n; ++i)
                ws.SetValue(i + 1, bd.weights[i]);
            spline = new Geom_BSplineCurve(poles, ws, ks, ms, bd.degree);
        } else {
            spline = new Geom_BSplineCurve(poles, ks, ms, bd.degree);
        }
        // Canonical representation of an already closed, unclamped spline.
        // Closed and periodic source declarations remain distinct: this derives
        // an equivalent periodic representation, not a new source metadata flag.
        // Do not extend/scale the natural parameter interval or move poles by hand.
        if (spline->Degree() > 1 && !spline->IsPeriodic() && spline->IsClosed()
            && spline->Multiplicity(1) < spline->Degree() + 1
            && spline->Multiplicity(spline->NbKnots()) < spline->Degree() + 1) {
            const double first = spline->FirstParameter(), last = spline->LastParameter();
            spline->SetPeriodic();
            if (spline->FirstParameter() != first || spline->LastParameter() != last)
                throw std::runtime_error("Spline normalization changed its natural interval");
        }
        return spline;
    }
    return nullptr;
}

void BrepLoader::buildVertices()
{
    BRep_Builder B;
    for (auto it = _ec.cbegin(); it != _ec.cend(); ++it) {
        const EdgeCurveData& d = it.value();
        for (const QString& vUri : {d.startVertexUri, d.endVertexUri}) {
            if (_vertexHandles.contains(vUri)) continue;
            const QString& ptUri = (vUri == d.startVertexUri) ? d.startPointUri : d.endPointUri;
            auto ptIt = _pts.find(ptUri);
            if (ptIt == _pts.end()) continue;
            TopoDS_Vertex V;
            B.MakeVertex(V, gp_Pnt(ptIt->at(0), ptIt->at(1), ptIt->at(2)),
                         Precision::Confusion());
            _vertexHandles[vUri] = V;
        }
    }
    // A VertexLoop's defining point need not be an endpoint of an EDGE_CURVE.
    for (auto it = _loopVertexPoints.cbegin(); it != _loopVertexPoints.cend(); ++it) {
        if (_vertexHandles.contains(it.key()) || !_pts.contains(it.value())) continue;
        const auto& p = _pts[it.value()];
        TopoDS_Vertex vertex;
        B.MakeVertex(vertex, gp_Pnt(p[0],p[1],p[2]), Precision::Confusion());
        _vertexHandles[it.key()] = vertex;
    }
}

// A spherical VertexLoop is a collapsed natural pole, not an additional
// directional source edge. Its analytic PCurve spans the natural U interval;
// the winding keeps the sphere domain on the left. As in OCCT's mixed VertexLoop
// transfer, repair receives all source wires together to construct the seams.
static TopoDS_Wire makeSpherePoleBoundary(const TopoDS_Vertex& vertex,
    const gp_Pnt& point, const TopoDS_Face& face, const Handle(Geom_Surface)& surface)
{
    const auto sphere = Handle(Geom_SphericalSurface)::DownCast(surface);
    if (sphere.IsNull())
        throw std::runtime_error("UnsupportedGeometry: mixed VertexLoop requires spherical support");
    // Certify the immutable source coordinate at the original construction
    // precision; an earlier face's tolerance changes must not admit a false pole.
    const double tolerance = Precision::Confusion();
    const double north = point.Distance(sphere->Value(0, M_PI / 2));
    const double south = point.Distance(sphere->Value(0, -M_PI / 2));
    if (!std::isfinite(tolerance) || tolerance < 0 || !std::isfinite(north)
        || !std::isfinite(south) || (north <= tolerance) == (south <= tolerance)
        || point.Distance(BRep_Tool::Pnt(vertex)) > tolerance)
        throw std::runtime_error("InvalidGeometry: mixed VertexLoop defining point is not a unique sphere pole");
    BRep_Builder builder;
    TopoDS_Edge collapsed;
    builder.MakeEdge(collapsed);
    builder.Degenerated(collapsed, Standard_True);
    builder.Add(collapsed, vertex.Oriented(TopAbs_FORWARD));
    builder.Add(collapsed, vertex.Oriented(TopAbs_REVERSED));
    const bool isNorth = north <= tolerance;
    Handle(Geom2d_Line) curve = new Geom2d_Line(
        gp_Pnt2d(isNorth ? sphere->UPeriod() : 0, isNorth ? M_PI / 2 : -M_PI / 2),
        gp_Dir2d(isNorth ? -1 : 1, 0));
    builder.UpdateEdge(collapsed, curve, face, Precision::Confusion());
    builder.Range(collapsed, face, 0, sphere->UPeriod());
    TopoDS_Wire wire;
    builder.MakeWire(wire);
    builder.Add(wire, collapsed);
    wire.Closed(Standard_True);
    return wire;
}

// A clamped boundary of a tensor-product spline interpolates its complete
// boundary control row. Coincident Euclidean poles give a constant boundary
// for a rational spline as well. Check all four sides and reject ambiguity.
static bool uniqueCollapsedSplineBoundary(const Handle(Geom_BSplineSurface)& spline,
                                          const gp_Pnt& sourcePoint)
{
    if (spline.IsNull()) return false;
    int matches = 0;
    for (bool fixedU : {false, true}) {
        if (fixedU ? spline->IsUPeriodic() || !spline->IsVClosed()
                   : spline->IsVPeriodic() || !spline->IsUClosed()) continue;
        const int fixedCount = fixedU ? spline->NbUPoles() : spline->NbVPoles();
        const int varyingCount = fixedU ? spline->NbVPoles() : spline->NbUPoles();
        const int knotCount = fixedU ? spline->NbUKnots() : spline->NbVKnots();
        const int degree = fixedU ? spline->UDegree() : spline->VDegree();
        for (bool last : {false, true}) {
            const int knot = last ? knotCount : 1;
            const int mult = fixedU ? spline->UMultiplicity(knot) : spline->VMultiplicity(knot);
            if (mult != degree + 1) continue;
            const int fixed = last ? fixedCount : 1;
            const auto& first = fixedU ? spline->Pole(fixed, 1) : spline->Pole(1, fixed);
            if (!(first.Distance(sourcePoint) <= Precision::Confusion())) continue;
            bool collapsed = true;
            for (int i = 2; i <= varyingCount; ++i) {
                const auto& pole = fixedU ? spline->Pole(fixed, i) : spline->Pole(i, fixed);
                if (pole.X() != first.X() || pole.Y() != first.Y() || pole.Z() != first.Z()) {
                    collapsed = false;
                    break;
                }
            }
            if (collapsed) ++matches;
        }
    }
    return matches == 1;
}

// Follow the STEP reader for mixed vertex-loop bounds. Face repair supplies
// the parametric representation using the actual support and all source wires.
static TopoDS_Wire makeSplinePoleBoundary(const TopoDS_Vertex& vertex)
{
    BRep_Builder builder;
    TopoDS_Edge edge;
    builder.MakeEdge(edge);
    builder.Add(edge, vertex.Oriented(TopAbs_FORWARD));
    builder.Add(edge, vertex.Oriented(TopAbs_REVERSED));
    builder.Degenerated(edge, Standard_True);
    TopoDS_Wire wire;
    builder.MakeWire(wire);
    builder.Add(wire, edge);
    wire.Closed(Standard_True);
    return wire;
}

void BrepLoader::buildFaces()
{
    _faceContext = new ShapeBuild_ReShape;
    for (auto it = _af.cbegin(); it != _af.cend(); ++it) {
        const QString&          faceUri = it.key();
        AdvancedFaceData d = it.value();

        try {
            if(_buildFailures.contains(faceUri))throw std::runtime_error(_buildFailures.value(faceUri).toStdString());
            // Step 1: Create surface geometry
            Handle(Geom_Surface) surf = faceSurfaceGeom(d.surfaceUri);
            if (surf.IsNull()) throw std::runtime_error("UnavailableGeometry: source face support was not constructed");

            bool splinePointBounds = false;
            const auto spline = Handle(Geom_BSplineSurface)::DownCast(surf);
            if (!spline.IsNull() && !d.innerFaceBoundUris.isEmpty()) {
                auto bounds = d.innerFaceBoundUris;
                bounds.prepend(d.outerFaceBoundUri);
                bool hasEdge = false, hasPoint = false, complete = true;
                for (const auto& bound : bounds) {
                    const auto loop = _fb.value(bound).edgeLoopUri;
                    if (_loops.contains(loop)) { hasEdge = true; continue; }
                    const auto vertex = _vertexLoops.value(loop);
                    const auto point = _loopVertexPoints.value(vertex);
                    if (_invalidVertexLoops.contains(loop) || !_pts.contains(point) || !_vertexHandles.contains(vertex)) {
                        complete = false; break;
                    }
                    const auto& xyz = _pts[point];
                    if (!uniqueCollapsedSplineBoundary(spline, gp_Pnt(xyz[0], xyz[1], xyz[2]))) {
                        complete = false; break;
                    }
                    hasPoint = true;
                }
                splinePointBounds = complete && hasPoint && hasEdge;
            }
            // A point has no outer-wire role. Some normalized faces designate
            // their first point bound as outer; choose an edge-loop construction
            // anchor while preserving every bound and its original orientation.
            if ((splinePointBounds || !Handle(Geom_SphericalSurface)::DownCast(surf).IsNull())
                && _vertexLoops.contains(_fb.value(d.outerFaceBoundUri).edgeLoopUri)) {
                for (int index = 0; index < d.innerFaceBoundUris.size(); ++index) {
                    if (!_loops.contains(_fb.value(d.innerFaceBoundUris[index]).edgeLoopUri)) continue;
                    const auto pointBound = d.outerFaceBoundUri;
                    d.outerFaceBoundUri = d.innerFaceBoundUris[index];
                    d.innerFaceBoundUris[index] = pointBound;
                    break;
                }
            }

            // ISO inner-torus normal opposes the support's parametric normal.
            const bool reverseSupport = _declaredDegenerateTori.contains(d.surfaceUri)
                && _torusSelectOuter.contains(d.surfaceUri) && !_torusSelectOuter.value(d.surfaceUri);
            const bool effectiveSameSense = d.orientation != reverseSupport;
            // Step 2: Create face with surface (no wires yet)
            BRep_Builder b;
            TopoDS_Face face;
            b.MakeFace(face, surf, Precision::Confusion());

            // A seam is an opposite repeated source-edge occurrence on this face.
            _activeFaceSeamEdges.clear();
            QMap<QString, int> forwardUses, reverseUses;
            QStringList boundUris = d.innerFaceBoundUris;
            boundUris.prepend(d.outerFaceBoundUri);
            boundUris.removeDuplicates();
            bool hasVertexLoop = false;
            QString mixedVertexBound;
            bool mixedPoleFace = false;
            QStringList singularBounds;
            for (const auto& boundUri : boundUris)
                if (_fb.contains(boundUri) && _vertexLoops.contains(_fb.value(boundUri).edgeLoopUri))
                    hasVertexLoop = true;
            const bool naturalSpherePair = !Handle(Geom_SphericalSurface)::DownCast(surf).IsNull()
                && boundUris.size()==2
                && std::all_of(boundUris.cbegin(),boundUris.cend(),[&](const QString& bound){
                    return _fb.contains(bound)&&_vertexLoops.contains(_fb.value(bound).edgeLoopUri);
                });
            if(naturalSpherePair){
                std::array<TopoDS_Vertex,2> poles;
                for(int index=0;index<2;++index){
                    const auto loop=_fb.value(boundUris[index]).edgeLoopUri;
                    const auto vertexUri=_vertexLoops.value(loop);
                    const auto pointUri=_loopVertexPoints.value(vertexUri);
                    if(_invalidVertexLoops.contains(loop)||!_vertexHandles.contains(vertexUri)||!_pts.contains(pointUri))
                        throw std::runtime_error("UnavailableGeometry: natural sphere pole lacks a unique source vertex and point");
                    poles[index]=_vertexHandles.value(vertexUri);
                    const auto& point=_pts[pointUri];
                    const double residual=BRep_Tool::Pnt(poles[index]).Distance(gp_Pnt(point[0],point[1],point[2]));
                    if(!std::isfinite(residual)||residual>BRep_Tool::Tolerance(poles[index]))
                        throw std::runtime_error("InvalidGeometry: natural sphere source vertex disagrees with its defining point");
                }
                face=makeNaturalSpherePoleFace(surf,poles);
                singularBounds=boundUris;
            }
            if(hasVertexLoop && boundUris.size()!=1 && !naturalSpherePair){
                // Preserve the previous inspection reconstruction for mixed
                // bounds, but do not certify it by silently discarding a loop.
                mixedPoleFace = (splinePointBounds || !Handle(Geom_SphericalSurface)::DownCast(surf).IsNull())
                    && _fb.contains(d.outerFaceBoundUri)
                    && _loops.contains(_fb.value(d.outerFaceBoundUri).edgeLoopUri);
                if (mixedPoleFace) {
                    // Every edge loop is built normally; every explicit point
                    // is independently checked below, including multiple poles.
                } else if (boundUris.size()==2 && d.innerFaceBoundUris.size()==1
                    && _fb.contains(d.outerFaceBoundUri)
                    && _loops.contains(_fb.value(d.outerFaceBoundUri).edgeLoopUri)
                    && _fb.contains(d.innerFaceBoundUris.first())
                    && _vertexLoops.contains(_fb.value(d.innerFaceBoundUris.first()).edgeLoopUri))
                    mixedVertexBound=d.innerFaceBoundUris.first();
                else _buildFailures[faceUri]="UnsupportedGeometry: mixed or multiple VertexLoop bounds require a certified cone-apex construction; retained inspection shape is not a certified operand";
                hasVertexLoop=false;
            }
            if (hasVertexLoop && !naturalSpherePair) {
                if (boundUris.size() != 1 || !_fb.contains(d.outerFaceBoundUri))
                    throw std::runtime_error("UnsupportedGeometry: mixed or multiple VertexLoop bounds require a singular-boundary construction");
                const auto loop = _fb.value(d.outerFaceBoundUri).edgeLoopUri;
                if (_invalidVertexLoops.contains(loop) || !_vertexHandles.contains(_vertexLoops.value(loop)))
                    throw std::runtime_error("UnavailableGeometry: VertexLoop has no unique defining vertex and point");
                if (_tori.contains(d.surfaceUri) && !_declaredDegenerateTori.contains(d.surfaceUri)) {
                    const auto& torus = _tori[d.surfaceUri];
                    if (!(torus[9] > torus[10] && torus[10] > 0))
                        throw std::runtime_error("UnsupportedGeometry: unrestricted singular torus is not a closed manifold domain");
                }
                double u1,u2,v1,v2; surf->Bounds(u1,u2,v1,v2);
                if (!std::isfinite(u1) || !std::isfinite(u2) || !std::isfinite(v1) || !std::isfinite(v2)
                    || Precision::IsInfinite(u1) || Precision::IsInfinite(u2)
                    || Precision::IsInfinite(v1) || Precision::IsInfinite(v2))
                    throw std::runtime_error("UnsupportedGeometry: VertexLoop natural domain must be bounded and closed");
                const auto vertex = _vertexHandles.value(_vertexLoops.value(loop));
                const auto markerPoint = BRep_Tool::Pnt(vertex);
                double markerResidual = std::numeric_limits<double>::infinity();
                if (_declaredDegenerateTori.contains(d.surfaceUri)) {
                    // Torus point-extrema may be undefined at a generatrix centre
                    // or on the axis, even though an exact surface inverse exists.
                    double u,v;
                    ElSLib::Parameters(GeomAdaptor_Surface(surf).Torus(), markerPoint, u, v);
                    v += std::ceil((v1-v)/(2*M_PI))*2*M_PI;
                    if(v >= v1 && v <= v2)markerResidual=surf->Value(u,v).Distance(markerPoint);
                    // Evaluating outside a trimmed domain is legal in OCCT, so
                    // explicitly test its boundary rather than accepting that value.
                    markerResidual=std::min({markerResidual,surf->Value(u,v1).Distance(markerPoint),surf->Value(u,v2).Distance(markerPoint)});
                } else {
                    GeomAPI_ProjectPointOnSurf projection(markerPoint, surf);
                    if(projection.IsDone() && projection.NbPoints()>0)markerResidual=projection.LowerDistance();
                }
                if (markerResidual > BRep_Tool::Tolerance(vertex))
                    throw std::runtime_error("InvalidGeometry: VertexLoop defining point is not on the selected support");
                BRepBuilderAPI_MakeFace natural(surf, Precision::Confusion());
                if (!natural.IsDone()) throw std::runtime_error("UnavailableGeometry: natural face construction failed");
                face = natural.Face();
                TopoDS_Shell naturalShell; b.MakeShell(naturalShell); b.Add(naturalShell, face);
                if (!BRep_Tool::IsClosed(naturalShell) || !BRepCheck_Analyzer(naturalShell).IsValid())
                    throw std::runtime_error("UnsupportedGeometry: VertexLoop does not establish a valid closed natural face");
            }
            for (const auto& boundUri : boundUris) {
                auto bound = _fb.constFind(boundUri);
                if (bound == _fb.cend()) continue;
                for (const auto& oeUri : _loops.value(bound->edgeLoopUri)) {
                    auto occurrence = _oe.constFind(oeUri);
                    if (occurrence == _oe.cend()) continue;
                    if (occurrence->orientation) ++forwardUses[occurrence->edgeCurveUri];
                    else ++reverseUses[occurrence->edgeCurveUri];
                }
            }
            for (auto use = forwardUses.cbegin(); use != forwardUses.cend(); ++use)
                if (use.value() > 0 && reverseUses.value(use.key()) > 0)
                    _activeFaceSeamEdges.insert(use.key());

            // Step 3: Build outer wire IN face context
            auto outerFbIt = _fb.find(d.outerFaceBoundUri);
            if (outerFbIt == _fb.end()) throw std::runtime_error("UnavailableGeometry: outer bound was not read");

            if (!hasVertexLoop) {
            TopoDS_Wire outerWire = buildWireInFaceContext(
                outerFbIt->edgeLoopUri, face, surf);
            if (outerWire.IsNull()) throw std::runtime_error("UnavailableGeometry: outer wire was not constructed");

            if (outerFbIt->orientation != effectiveSameSense)
                outerWire = TopoDS::Wire(outerWire.Reversed());
            b.Add(face, outerWire);
            _fbHandles[d.outerFaceBoundUri]=outerWire;

            // Step 4: Build inner wires IN face context
            for (const QString& ibUri : d.innerFaceBoundUris) {
                auto ibIt = _fb.find(ibUri);
                if (ibIt == _fb.end()) {
                    _buildFailures[faceUri]="IncompleteGeometry: an inner bound was not read; retained inspection shape is not a certified face operand";
                    continue;
                }

                if (_vertexLoops.contains(ibIt->edgeLoopUri)) {
                    if (mixedPoleFace || ibUri == mixedVertexBound) {
                        try {
                            const auto loop = ibIt->edgeLoopUri;
                            const auto vertexUri = _vertexLoops.value(loop);
                            const auto pointUri = _loopVertexPoints.value(vertexUri);
                            if (_invalidVertexLoops.contains(loop) || !_vertexHandles.contains(vertexUri)
                                || !_pts.contains(pointUri))
                                throw std::runtime_error("UnavailableGeometry: mixed VertexLoop has no unique defining vertex and point");
                            const auto vertex = _vertexHandles.value(vertexUri);
                            const auto& point = _pts[pointUri];
                            const double pointDistance=BRep_Tool::Pnt(vertex).Distance(gp_Pnt(point[0],point[1],point[2]));
                            const double pointTolerance=BRep_Tool::Tolerance(vertex);
                            if (!std::isfinite(pointDistance)||!std::isfinite(pointTolerance)||pointTolerance<0||pointDistance>pointTolerance)
                                throw std::runtime_error("InvalidGeometry: mixed VertexLoop source vertex disagrees with its defining point");
                            const auto apexWire = splinePointBounds ? makeSplinePoleBoundary(vertex) : mixedPoleFace ? makeSpherePoleBoundary(vertex,
                                gp_Pnt(point[0],point[1],point[2]), face, surf)
                                : makeConeApexBoundary(vertex, outerWire, face, surf);
                            b.Add(face, apexWire);
                            singularBounds.append(ibUri);
                        } catch (const std::exception& failure) {
                            _buildFailures[faceUri] = QString::fromUtf8(failure.what())
                                + "; retained inspection shape is not a certified operand";
                        } catch (const Standard_Failure& failure) {
                            _buildFailures[faceUri] = "UnsupportedGeometry: mixed VertexLoop singular-boundary construction failed: "
                                + QString::fromUtf8(failure.GetMessageString())
                                + "; retained inspection shape is not a certified operand";
                        }
                    }
                    // A point boundary has no source wire or directional sense.
                    continue;
                }

                TopoDS_Wire innerWire = buildWireInFaceContext(
                    ibIt->edgeLoopUri, face, surf);
                if (innerWire.IsNull()) {
                    _buildFailures[faceUri]="IncompleteGeometry: an inner wire was not constructed; retained inspection shape is not a certified face operand";
                    continue;
                }

                if (ibIt->orientation != effectiveSameSense)
                    innerWire = TopoDS::Wire(innerWire.Reversed());
                b.Add(face, innerWire);
                _fbHandles[ibUri]=innerWire;
            }
            if (_declaredDegenerateTori.contains(d.surfaceUri) && boundUris.size()==1) {
                // A winding isocircle bounds a cap ending at a declared natural
                // pole. OCCT's one-wire pole synthesis dispatches on the exact
                // untrimmed surface class, so it misses a selected torus portion.
                // Supply that implied degenerate boundary without altering the
                // source edge. Its generic two-wire seam transaction then applies.
                TopExp_Explorer sourceEdges(outerWire,TopAbs_EDGE);
                if(sourceEdges.More()){
                    auto edge=TopoDS::Edge(sourceEdges.Current());sourceEdges.Next();
                    double first=0,last=0,curveFirst=0,curveLast=0;
                    auto pc=BRep_Tool::CurveOnSurface(edge,face,first,last);
                    const auto curve=BRep_Tool::Curve(edge,curveFirst,curveLast);
                    if(!sourceEdges.More()&&!pc.IsNull()&&!curve.IsNull()
                        &&BRep_Tool::SameParameter(edge)&&BRep_Tool::SameRange(edge)
                        &&std::abs(first-curveFirst)<=Precision::PConfusion()
                        &&std::abs(last-curveLast)<=Precision::PConfusion()
                        &&GeomAdaptor_Curve(curve).GetType()==GeomAbs_Circle
                        &&Geom2dAdaptor_Curve(pc).GetType()==GeomAbs_Line){
                        const auto p1=pc->Value(first),p2=pc->Value(last);
                        const double orientation=edge.Orientation()==TopAbs_REVERSED?-1:1;
                        const double winding=orientation*(p2.X()-p1.X());
                        const double period=surf->UPeriod();
                        double u1,u2,v1,v2;surf->Bounds(u1,u2,v1,v2);
                        if(std::abs(std::abs(winding)-period)<=Precision::PConfusion()
                            &&std::abs(p2.Y()-p1.Y())<=Precision::PConfusion()
                            &&p1.Y()>v1&&p1.Y()<v2){
                            double deviation=0,parameter=0;
                            if(!BOPTools_AlgoTools::ComputeTolerance(face,edge,deviation,parameter)
                                ||!std::isfinite(deviation)||deviation>Precision::Confusion())
                                throw std::runtime_error("UnsupportedGeometry: isocircle support correspondence is not established");
                            const double poleV=winding>0?v2:v1;
                            const auto& definition=_tori[d.surfaceUri];
                            const double poleRadius=definition[9]+definition[10]*std::cos(poleV);
                            if(std::abs(poleRadius)>Precision::Confusion())
                                throw std::runtime_error("UnsupportedGeometry: selected natural boundary is not a collapsed pole");
                            const double endU=orientation>0?p2.X():p1.X();
                            TopoDS_Vertex pole;b.MakeVertex(pole,surf->Value(endU,poleV),Precision::Confusion());
                            TopoDS_Edge degenerate;b.MakeEdge(degenerate);b.Degenerated(degenerate,Standard_True);
                            b.Add(degenerate,pole.Oriented(TopAbs_FORWARD));b.Add(degenerate,pole.Oriented(TopAbs_REVERSED));
                            Handle(Geom2d_Line) poleCurve=new Geom2d_Line(gp_Pnt2d(endU,poleV),gp_Dir2d(winding>0?-1:1,0));
                            b.UpdateEdge(degenerate,poleCurve,face,Precision::Confusion());b.Range(degenerate,face,0,period);
                            TopoDS_Wire poleWire;b.MakeWire(poleWire);b.Add(poleWire,degenerate);poleWire.Closed(Standard_True);b.Add(face,poleWire);
                            PipelineTrace::write("selected-natural-pole",_sourceIds.value(faceUri,faceUri),face,
                                {{"sourceWinding",winding},{"selectedV",poleV},{"sourceCurveDeviation",deviation}});
                        }
                    }
                }
            }
            }

            // On the inner degenerate-torus portion ISO normal opposes dU x dV.
            if (!effectiveSameSense) face.Reverse();
            PipelineTrace::write("face-before-repair", _sourceIds.value(faceUri, faceUri), face);

            // One face-context processing transaction, after source orientation is established.
            ShapeFix_Face fixer(face);
            fixer.SetContext(_faceContext);
            fixer.Perform();
            const auto processed = fixer.Result();
            QList<TopoDS_Face> parts;
            if (!processed.IsNull()) {
                if (processed.ShapeType() == TopAbs_FACE) parts.append(TopoDS::Face(processed));
                else for (TopExp_Explorer ex(processed, TopAbs_FACE); ex.More(); ex.Next())
                    parts.append(TopoDS::Face(ex.Current()));
            }
            if (parts.isEmpty())
                throw std::runtime_error("Face processing returned no faces; explicit source coverage failure");
            if(_declaredDegenerateTori.contains(d.surfaceUri))for(const auto& part:parts)
                if(!BRepCheck_Analyzer(part).IsValid())
                    throw std::runtime_error("UnsupportedGeometry: selected torus trims have no valid native representation");
            for (const auto& bound : singularBounds) {
                const auto vertex = _faceContext->Apply(_vertexHandles.value(_vertexLoops.value(_fb.value(bound).edgeLoopUri)));
                const auto vertexId = _vertexLoops.value(_fb.value(bound).edgeLoopUri);
                const auto point = _pts.value(_loopVertexPoints.value(vertexId));
                if (vertex.IsNull() || vertex.ShapeType()!=TopAbs_VERTEX ||
                    BRep_Tool::Pnt(TopoDS::Vertex(vertex)).Distance(gp_Pnt(point[0],point[1],point[2]))>Precision::Confusion())
                    _buildFailures[faceUri]="InvalidGeometry: repaired pole disagrees with its source point";
                bool found = false;
                for (const auto& part : parts) {
                    if (!BRepCheck_Analyzer(part).IsValid())
                        _buildFailures[faceUri]="InvalidGeometry: singular-boundary face is invalid after repair; retained inspection shape is not a certified operand";
                    for (TopExp_Explorer vertices(part,TopAbs_VERTEX); vertices.More(); vertices.Next())
                        if (!vertex.IsNull() && vertices.Current().IsSame(vertex)) found=true;
                }
                if (!found) _buildFailures[faceUri]="UnavailableGeometry: explicit singular source vertex did not survive face repair; retained inspection shape is not a certified operand";
            }
            if ((mixedPoleFace || !mixedVertexBound.isEmpty()) && !_buildFailures.contains(faceUri)) {
                // A pole must not certify a face whose repair dropped a source
                // edge. Require every contextual edge (and every replacement
                // part) to remain in this face, not merely elsewhere in a shell.
                TopTools_IndexedMapOfShape retainedEdges;
                for (const auto& part : parts) TopExp::MapShapes(part, TopAbs_EDGE, retainedEdges);
                for (const auto& bound : boundUris) {
                    const auto loop = _fb.value(bound).edgeLoopUri;
                    if (_vertexLoops.contains(loop)) continue;
                    const auto wire = _fbHandles.value(bound);
                    for (TopExp_Explorer ex(wire, TopAbs_EDGE); ex.More(); ex.Next()) {
                        const auto replacement = _faceContext->Apply(ex.Current());
                        bool found = false, complete = !replacement.IsNull();
                        for (TopExp_Explorer edges(replacement, TopAbs_EDGE); edges.More(); edges.Next()) {
                            found = true;
                            complete = complete && retainedEdges.Contains(edges.Current());
                            bool orientedOccurrence = false;
                            for (const auto& part : parts) {
                                for (TopExp_Explorer retained(part.Oriented(TopAbs_FORWARD), TopAbs_EDGE);
                                     retained.More(); retained.Next()) {
                                    if (retained.Current().IsEqual(edges.Current())) orientedOccurrence = true;
                                }
                            }
                            complete = complete && orientedOccurrence;
                        }
                        if (!found || !complete)
                            _buildFailures[faceUri]=mixedPoleFace
                                ? "UnavailableGeometry: pole face lost an oriented source edge during repair; retained inspection shape is not a certified operand"
                                : "UnavailableGeometry: cone apex face lost an oriented source edge during repair; retained inspection shape is not a certified operand";
                    }
                }
            }
            for (const auto& bound : boundUris) {
                const auto failure = _buildFailures.constFind(_fb.value(bound).edgeLoopUri);
                if (failure != _buildFailures.cend()) {
                    const auto reason = failure.value();
                    _buildFailures[bound] = reason;
                    if (!_buildFailures.contains(faceUri)) _buildFailures[faceUri] = reason;
                }
            }
            _faceParts[faceUri] = parts;
            if (hasVertexLoop && !naturalSpherePair) _naturalBoundFaces[faceUri] = boundUris;
            if (!singularBounds.isEmpty() && !_buildFailures.contains(faceUri))
                _singularBoundFaces[faceUri] = singularBounds;
            if (mixedPoleFace && !_buildFailures.contains(faceUri)) _nonConicalPoleFaces.insert(faceUri);
            if (!mixedVertexBound.isEmpty() && !_buildFailures.contains(faceUri)) _conicalApexFaces.insert(faceUri);
            for (int part = 0; part < parts.size(); ++part) {
                const QString key = parts.size() == 1 ? faceUri
                    : faceUri + "/reconstruction/part/" + QString::number(part);
                _sourceIds[key] = _sourceIds.value(faceUri, faceUri);
                _faceHandles[key] = parts[part];
                _registry[key] = parts[part];
                PipelineTrace::write("face-after-repair", _sourceIds.value(faceUri, faceUri), parts[part],
                    {{"partIndex", part}, {"partCount", parts.size()}, {"sourceFaceUri", faceUri}});
            }
            traceVertices("vertices-after-face-repair:" + _sourceIds.value(faceUri, faceUri));
        } catch (const std::exception& e) {
            const auto failure = QString::fromUtf8(e.what());
            if(!_buildFailures.contains(faceUri))_buildFailures[faceUri]=failure;
            else if(_buildFailures.value(faceUri)!=failure)_buildFailures[faceUri]+="; "+failure;
            qWarning() << "AdvancedFace" << faceUri.split('#').last()
                       << "build exception:" << e.what();
        } catch (...) {
            _buildFailures[faceUri] = "UnavailableGeometry: native face construction failed";
            qWarning() << "AdvancedFace" << faceUri.split('#').last()
                       << "build exception (unknown)";
        }
    }
}

void BrepLoader::buildShells()
{
    for (auto it = _shellsData.cbegin(); it != _shellsData.cend(); ++it) {
        const QString&     shellUri  = it.key();
        const QStringList& faceUris  = it.value();

        QList<TopoDS_Face> faces;
        for (const QString& fu : faceUris) {
            faces.append(_faceParts.value(fu));
            if(_faceParts.value(fu).isEmpty() || _buildFailures.contains(fu)){
                _buildFailures[shellUri]="IncompleteGeometry: a declared shell face was not constructed";
                _buildFailures[shellUri+"#solid"]=_buildFailures[shellUri];
            }
        }
        if (faces.isEmpty()) continue;

        Handle(ShapeBuild_ReShape) history;
        auto result = makeShell(faces, &history);
        if (!history.IsNull()) _shellHistory.append(history);
        if (result.IsNull()) continue;
        _registry[shellUri] = result;
        if (result.ShapeType() != TopAbs_SHELL) {
            _buildFailures[shellUri] = "UnavailableGeometry: source shell transferred to multiple disjoint shells";
            continue;
        }
        const auto shell = TopoDS::Shell(result);
        traceFaces("after-shell-assembly:" + _sourceIds.value(shellUri, shellUri));
        // Keep the established inspection shape; GeometryHierarchy withholds
        // incomplete source operands independently of display/repair topology.

        try {
            ShapeFix_Solid sfSolid;
            sfSolid.SetPrecision(solidRepairPrecisionMm);
            // Solid repair may update its input. Keep source operands outside this transaction.
            BRepBuilderAPI_Copy solidInput(shell,true,false);
            if(!solidInput.IsDone())throw std::runtime_error("solid boundary copy failed");
            const auto privateShell=TopoDS::Shell(solidInput.Shape());
            TopoDS_Solid solid = sfSolid.SolidFromShell(privateShell);
            if (solid.IsNull()) {
                BRepBuilderAPI_MakeSolid ms(privateShell);
                if (!ms.IsDone()) {
                    qWarning() << "BrepLoader: MakeSolid failed for" << shellUri;
                    continue;
                }
                solid = ms.Solid();
            }
            sfSolid.Init(solid);
            sfSolid.Perform();
            traceFaces("after-solid-repair:" + _sourceIds.value(shellUri, shellUri));
            TopoDS_Shape fixedShape = sfSolid.Shape();

            // Extract sub-solids (ShapeFix_Solid may return a Compound)
            QList<TopoDS_Solid> subSolids;
            if (fixedShape.ShapeType() == TopAbs_SOLID) {
                subSolids.append(TopoDS::Solid(fixedShape));
            } else {
                TopExp_Explorer exp(fixedShape, TopAbs_SOLID);
                while (exp.More()) {
                    subSolids.append(TopoDS::Solid(exp.Current()));
                    exp.Next();
                }
            }
            if (subSolids.isEmpty())
                subSolids.append(solid);

            for (int i = 0; i < subSolids.size(); ++i) {
                TopoDS_Solid s = subSolids[i];
                try { BRepLib::OrientClosedSolid(s); } catch (...) {}
                QString key = shellUri + "#solid"
                            + (subSolids.size() > 1 ? "_" + QString::number(i) : "");
                _registry[key] = s;
            }
            qDebug() << "BrepLoader: solid fixed OK"
                     << shellUri.split('#').last()
                     << subSolids.size() << "sub-solid(s)";
        } catch (const std::exception& e) {
            qWarning() << "BrepLoader: solid creation:" << e.what();
        } catch (...) {
            qWarning() << "BrepLoader: solid creation (unknown exception)";
        }
    }
}

void BrepLoader::buildOpenShells()
{
    for (auto it = _openShellsData.cbegin(); it != _openShellsData.cend(); ++it) {
        const QString&     shellUri = it.key();
        const QStringList& faceUris = it.value();

        QList<TopoDS_Face> faces;
        for (const QString& fu : faceUris) {
            faces.append(_faceParts.value(fu));
            if(_faceParts.value(fu).isEmpty() || _buildFailures.contains(fu))
                _buildFailures[shellUri]="IncompleteGeometry: a declared shell face was not constructed";
        }
        if (faces.isEmpty()) continue;

        Handle(ShapeBuild_ReShape) history;
        auto result = makeShell(faces, &history);
        if (!history.IsNull()) _shellHistory.append(history);
        if (result.IsNull()) continue;
        _registry[shellUri] = result;
        if (result.ShapeType() != TopAbs_SHELL)
            _buildFailures[shellUri] = "UnavailableGeometry: source shell transferred to multiple disjoint shells";
    }
}
