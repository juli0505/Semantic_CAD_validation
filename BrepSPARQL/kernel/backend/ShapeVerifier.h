#pragma once

// ShapeVerifier — measurement-only verification of B-Rep shapes built by BrepLoader.
//
// All checks report what OCCT finds; nothing is repaired or filtered. A check that
// throws is recorded as aborted (with the exception text), never as passed.

#include <QJsonObject>
#include <QMap>
#include <QString>
#include <QStringList>
#include <QVector>

#include <TopAbs_ShapeEnum.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

struct ShapeReport
{
    bool nullShape = false;
    bool topologyComplete = false;
    bool shapeValid = false;
    QString measurementFailure;
    // BRepCheck_Analyzer over the whole shape: every sub-shape checked in its context.
    struct TypeStats {
        int total   = 0;
        int invalid = 0;
        QMap<int, int> errors;        // BRepCheck_Status -> occurrences
        QStringList    examples;      // face URI fragments (faces only), first few
    };
    QMap<int, TypeStats> topology;    // key: TopAbs_ShapeEnum (VERTEX..SOLID)
    QString analyzerFailure;          // non-empty if BRepCheck_Analyzer threw

    // Shell closure from edge -> face adjacency (per shell).
    struct ShellStats {
        int faces = 0, edges = 0, vertices = 0, wires = 0;
        int freeEdges = 0;            // used by exactly one face, not seam, not degenerated
        int nonManifoldEdges = 0;     // used by more than two faces
        int seamEdges = 0;            // closed on a face (used twice by the same face)
        int degeneratedEdges = 0;
        bool closed = false;          // freeEdges == 0 && nonManifoldEdges == 0
        // Euler-Poincare for one closed shell: V - E + 2F - L = 2(1 - G)
        int eulerLhs = 0;             // V - E + 2F - L
        double area = 0.0;            // BRepGProp::SurfaceProperties
        double volume = 0.0;          // BRepGProp::VolumeProperties (meaningful only if closed)
        QString gpropFailure;
    };
    QVector<ShellStats> shells;
    int freeFaces = 0;                // faces not contained in any shell

    // Maximum tolerances (growth beyond the model precision hides geometric gaps).
    double maxTolVertex = 0.0, maxTolEdge = 0.0, maxTolFace = 0.0;

    // Optional BOPAlgo_ArgumentAnalyzer (self-intersection, small edges, curve-on-surface, ...).
    bool bopRun = false;
    QMap<QString, int> bopFaults;     // check status name -> count
    QString bopFailure;

    QJsonObject toJson() const;
    QStringList toText() const;
};

class ShapeVerifier
{
public:
    struct Options { bool runBop = false; };

    // faceUris: URI -> face as built by BrepLoader (used to name invalid faces).
    static ShapeReport verify(const TopoDS_Shape& shape,
                              const QMap<QString, TopoDS_Face>& faceUris,
                              const Options& opt);

    static QString statusName(int brepCheckStatus);
};
