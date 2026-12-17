#pragma once

#include <QWidget>
#include <QVector>
#include <QPointF>
#include <QColor>

class QGraphicsScene;
class QGraphicsView;
class QLabel;
class Rdf4jClient;

struct GNode {
    QString uri;
    QString rdfClass;
    QPointF pos;
};

struct GEdge {
    int     src;
    int     dst;
    QString predicate;
};

class GraphPanel : public QWidget
{
    Q_OBJECT
public:
    explicit GraphPanel(QWidget* parent = nullptr);

    void load(Rdf4jClient* client, const QString& graphUri);
    void clear();

private slots:
    void onSelectionChanged();

private:
    friend class GraphPanelTests;
    void fetchGraph(Rdf4jClient& client, const QString& graphUri);
    void springLayout(int iterations);
    void buildScene();
    QString shortUri(const QString& uri) const;
    QColor  nodeColor(const QString& rdfClass) const;

    QGraphicsScene* myScene  = nullptr;
    QGraphicsView*  myView   = nullptr;
    qint64          myTotal = -1;
    QLabel*         myCounts = nullptr;
    QLabel*         myLegend = nullptr;
    QLabel*         myStatus = nullptr;

    QVector<GNode> myNodes;
    QVector<GEdge> myEdges;
};
