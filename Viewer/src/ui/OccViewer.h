#pragma once

#include <QMap>
#include <QString>
#include <QStringList>
#include <QVector>
#include <QWidget>
#include <Standard_Handle.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <AIS_Shape.hxx>
#include <AIS_ColoredShape.hxx>
#include <AIS_TextLabel.hxx>

class OcctQtWidget;
class AIS_InteractiveContext;
class V3d_View;
struct LabelSpec;

class OccViewer : public QWidget
{
    Q_OBJECT

public:
    explicit OccViewer(QWidget* parent = nullptr);

    const Handle(AIS_InteractiveContext)& context() const;
    const Handle(V3d_View)&              view()    const;

    bool isReady() const;

    void fitAll();
    void setViewIso();
    void setViewFront();

    void displayShape(const TopoDS_Shape& shape);
    void clear();

    // Exact URI lookup; each request replaces the previous highlight set.
    // Returns the number of distinct URIs with drawable faces/edges.
    int highlightEntities(const QStringList& uris,
                          const QMap<QString, TopoDS_Shape>& registry);
    int highlightedEntityCount() const { return myHighlightedEntityCount; }
    // Kept for PMI callers.
    void highlightFaces(const QStringList& uris,
                        const QMap<QString, TopoDS_Face>& registry);
    void clearHighlights();

    // PMI 3D labels
    void displayPmiLabels(const QVector<LabelSpec>& specs);
    void clearPmiLabels();

signals:
    void occReady();   // forwarded from OcctQtWidget::initialized

private:
    OcctQtWidget*               myCanvas    = nullptr;
    Handle(AIS_ColoredShape)    myAisShape;
    int                        myHighlightedEntityCount = 0;
    QList<Handle(AIS_Shape)>    myHighlights;
    QList<Handle(AIS_TextLabel)> myPmiLabels;
    QList<Handle(AIS_Shape)>    myPmiLeaders;
};
