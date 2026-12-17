#pragma once

#include <QString>
#include <QMap>
#include <ShapeBuild_ReShape.hxx>
#include <QSet>
#include <QVector>
#include <QStringList>
#include <array>

#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shape.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopoDS_Vertex.hxx>
#include <Standard_Handle.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <Geom2d_Curve.hxx>
#include <gp_Ax1.hxx>
#include "SourceCoverage.h"

class BrepQuerySource;
struct GeometryHierarchy;
using SparqlRow    = QMap<QString, QString>;
using SparqlResult = QVector<SparqlRow>;

class BrepLoader
{
public:
    BrepLoader();

    void            load(BrepQuerySource& store, const QString& graphUri);
    TopoDS_Compound compound() const;

    const QMap<QString, TopoDS_Face>& faceRegistry() const { return _faceHandles; }
    int sourceFaceCount() const { return _af.size(); }
    const QMap<QString, QList<TopoDS_Face>>& sourceFaceParts() const { return _faceParts; }
    int builtFaceCount() const { return _faceHandles.size(); }
    int builtShellCount() const;
    int builtSolidCount() const;
    int displayShapeCount() const;

private:
    friend struct GeometryHierarchy;
    QList<Handle(ShapeBuild_ReShape)> _shellHistory;
    // ── Data structures ──────────────────────────────────────────────────────
    struct EdgeCurveData {
        QString startVertexUri, endVertexUri;
        QString startPointUri, endPointUri;
        QString curveUri;
        bool orientation = true;
    };
    struct OrientedEdgeData {
        QString edgeCurveUri;
        bool orientation = true;
    };
    struct FaceBoundData {
        QString edgeLoopUri;
        bool orientation = true;
    };
    struct AdvancedFaceData {
        QString     outerFaceBoundUri;
        QStringList innerFaceBoundUris;
        QString     surfaceUri;
        bool        orientation = true;
    };
    struct BSplineCurveData {
        int             degree = 1;
        QStringList     poleUris;
        QVector<int>    mults;
        QVector<double> knots;
        QVector<double> weights;
    };
    struct BSplineSurfaceData {
        int             uDegree = 1, vDegree = 1;
        int             nRows = 0, nCols = 0;
        QStringList     poleUris;
        QVector<int>    uMults, vMults;
        QVector<double> uKnots, vKnots;
        QVector<double> weights;
    };
    struct RevolutionData { QString curveUri; gp_Ax1 axis; };
    struct LinearExtrusionData {
        QString curveUri;
        std::array<double,3> direction;
        double magnitude = 0;
    };

    // ── SPARQL helpers ────────────────────────────────────────────────────────
    SparqlResult q(BrepQuerySource& store, const QString& selectVars,
                   const QString& pattern) const;

    void queryAll            (BrepQuerySource& store);
    void queryPoints         (BrepQuerySource& store);
    void queryDirections     (BrepQuerySource& store);
    void queryAx2            (BrepQuerySource& store);
    void queryLines          (BrepQuerySource& store);
    void queryCircles        (BrepQuerySource& store);
    void queryEllipses       (BrepQuerySource& store);
    void queryTrimmedCurves  (BrepQuerySource& store);
    void queryBSplineCurves  (BrepQuerySource& store);
    void queryEdgeCurves     (BrepQuerySource& store);
    void queryOrientedEdges  (BrepQuerySource& store);
    void queryEdgeLoops      (BrepQuerySource& store);
    void queryVertexLoops    (BrepQuerySource& store);
    void queryPlanes         (BrepQuerySource& store);
    void queryCylinders      (BrepQuerySource& store);
    void queryCones          (BrepQuerySource& store);
    void querySpheres        (BrepQuerySource& store);
    void queryTori           (BrepQuerySource& store);
    void queryBSplineSurfaces(BrepQuerySource& store);
    void queryOffsetSurfaces(BrepQuerySource& store);
    void querySweptSurfaces(BrepQuerySource& store);
    Handle(Geom_Curve) sweptProfile(const QString& curveUri) const;
    void queryFaceBounds     (BrepQuerySource& store);
    void queryAdvancedFaces  (BrepQuerySource& store);
    void queryShells         (BrepQuerySource& store);
    void queryOpenShells     (BrepQuerySource& store);

    // ── Build helpers ────────────────────────────────────────────────────────
    void buildAll       ();
    void buildVertices  ();
    void buildFaces     ();
    void validateAssembledSingularFaces();
    void buildShells    ();
    void buildOpenShells();

    Handle(Geom_Curve)   edgeCurveGeom(const QString& curveUri) const;
    Handle(Geom_Surface) faceSurfaceGeom(const QString& surfUri) const;

    TopoDS_Edge buildEdgeInFaceContext(
        const QString& ecUri, bool oeOrientation,
        const TopoDS_Face& face, const Handle(Geom_Surface)& surf);

    TopoDS_Wire buildWireInFaceContext(
        const QString& loopUri, const TopoDS_Face& face,
        const Handle(Geom_Surface)& surf);

    int registryCount(TopAbs_ShapeEnum shapeType) const;
    void traceFaces(const QString& stage) const;
    void traceVertices(const QString& stage);
    QMap<QString, QString> _sourceIds; // diagnostic source labels only
    SourceCoverage _sourceCoverage;
    QMap<QString, std::array<double, 3>> _traceVertexPositions;

    // ── Geometry data maps ───────────────────────────────────────────────────
    QMap<QString, std::array<double,3>>  _pts;
    QMap<QString, std::array<double,3>>  _dirs;
    QMap<QString, QVector<double>>       _ax2;       // 9 floats
    QMap<QString, QVector<double>>       _lines;     // 6 floats
    QMap<QString, QVector<double>>       _circles;   // 10 floats
    QMap<QString, QVector<double>>       _ellipses;  // 11 floats
    QMap<QString, QString>               _trimmed;   // → basisCurveUri
    QMap<QString, BSplineCurveData>      _bsc;
    QMap<QString, BSplineSurfaceData>    _bss;
    QMap<QString, LinearExtrusionData>  _extrusions;
    QSet<QString>                       _declaredExtrusions, _declaredRevolutions;
    struct OffsetSurfaceData { QString basis; double distance; };
    QMap<QString, OffsetSurfaceData> _offsets;
    QSet<QString> _declaredOffsets;
    QMap<QString, RevolutionData>           _revolutions;
    QMap<QString, Handle(Geom_Curve)>    _sweptLines;
    QMap<QString, QString>              _sweptCurveFailures;
    QMap<QString, EdgeCurveData>         _ec;
    QMap<QString, OrientedEdgeData>      _oe;
    QMap<QString, QStringList>           _loops;
    QMap<QString, QString>               _vertexLoops, _loopVertexPoints;
    QSet<QString>                       _invalidVertexLoops;
    // Successful natural-bound interpretation is not a fabricated source wire.
    QMap<QString, QStringList>          _naturalBoundFaces;
    // Explicit collapsed bounds are public vertices; construction wires stay private.
    QMap<QString, QStringList>          _singularBoundFaces;
    QSet<QString>                       _nonConicalPoleFaces;
    QSet<QString>                       _conicalApexFaces;
    QMap<QString, QString>              _buildFailures;
    QMap<QString, FaceBoundData>         _fb;
    QMap<QString, QVector<double>>       _planes;    // 9 floats
    QMap<QString, QVector<double>>       _cyls;      // 10 floats
    QMap<QString, QVector<double>>       _cones;     // 11 floats
    QMap<QString, QVector<double>>       _spheres;   // 10 floats
    QMap<QString, QVector<double>>       _tori;      // 11 floats
    QSet<QString>                       _declaredDegenerateTori;
    QMap<QString, bool>                 _torusSelectOuter;
    QMap<QString, AdvancedFaceData>      _af;
    QMap<QString, QStringList>           _shellsData;
    QMap<QString, QStringList>           _openShellsData;

    // ── Built OCC shapes ─────────────────────────────────────────────────────
    QMap<QString, TopoDS_Vertex> _vertexHandles;
    QMap<QString, TopoDS_Edge>   _edgeHandles;
    QMap<QString, TopoDS_Wire>   _wireHandles;
    QMap<QString, TopoDS_Wire>   _fbHandles;
    Handle(ShapeBuild_ReShape) _faceContext;
    QMap<QString, QList<TopoDS_Face>> _sourceFaceParts; // Result of each source face transfer.
    QMap<QString, QList<TopoDS_Face>> _faceParts; // Synchronized boundaries used to assemble shells.
    QMap<QString, TopoDS_Face>   _faceHandles;
    QMap<QString, TopoDS_Shape>  _registry;   // uri → face/shell/solid

    QSet<QString> _activeFaceSeamEdges;
    QString _graphUri;
};
