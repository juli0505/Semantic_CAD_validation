#define _USE_MATH_DEFINES
#include <cmath>

#include "ui/GraphPanel.h"
#include "backend/Rdf4jClient.h"

#include <QApplication>
#include <QGraphicsEllipseItem>
#include <QGraphicsScene>
#include <QEventLoop>
#include <QGraphicsView>
#include <QHash>
#include <QLabel>
#include <QPainter>
#include <QUrl>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QSet>
#include <QResizeEvent>
#include <QFont>
#include <QGraphicsPathItem>
#include <QPainterPath>
#include <QPushButton>
#include <QHBoxLayout>
#include <QLocale>
#include <QElapsedTimer>
#include <QDebug>

#include <algorithm>
#include <cmath>

static const QString NS_BREP = "http://www.example.org/BrepPMIOnt/brep#";
static constexpr double NODE_R = 15.0;
static constexpr int PATH_NODES = 480;
static constexpr int MAX_NODES = 680;

static QString groupName(const QString& type)
{
    const QString name = type.section('#', -1);
    if (name.endsWith("Shell")) return "Shell";
    if (name.endsWith("Face")) return "Face";
    if (name == "FaceBound" || name == "EdgeLoop") return "Boundary";
    if (name.endsWith("Edge")) return "Edge";
    if (name == "Vertex") return "Vertex";
    if (name == "CartesianPoint" || name == "Direction" || name == "Point") return "Point / direction";
    return "Geometry";
}

class ZoomView : public QGraphicsView {
public:
    using QGraphicsView::QGraphicsView;
protected:
    void wheelEvent(QWheelEvent* e) override {
        if (!e->angleDelta().y()) return;
        double factor = e->angleDelta().y() > 0 ? 1.15 : (1.0 / 1.15);
        if (transform().m11() * factor > 0.005 && transform().m11() * factor < 20.0)
            scale(factor, factor);
    }
    void resizeEvent(QResizeEvent* event) override {
        QGraphicsView::resizeEvent(event);
        if (scene() && !scene()->items().isEmpty())
            fitInView(scene()->sceneRect(), Qt::KeepAspectRatio);
    }
};

// ── Constructor ───────────────────────────────────────────────────────────────

GraphPanel::GraphPanel(QWidget* parent) : QWidget(parent)
{
    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(2);

    auto* header = new QHBoxLayout;
    auto* title = new QLabel("RDF graph", this);
    auto* fit = new QPushButton("Fit graph", this);
    fit->setFlat(true);
    connect(fit, &QPushButton::clicked, this, [this] {
        myScene->clearSelection();
        myView->fitInView(myScene->sceneRect(), Qt::KeepAspectRatio);
    });
    title->setStyleSheet("font-weight: bold; padding: 6px;");
    header->addWidget(title);
    header->addStretch();
    header->addWidget(fit);
    lay->addLayout(header);
    myCounts = new QLabel(this);
    myCounts->setWordWrap(true);
    myCounts->setStyleSheet("padding: 2px 6px 6px; color: #607995; font-size: 12px;");
    lay->addWidget(myCounts);
    myScene = new QGraphicsScene(this);
    myLegend = new QLabel(this);
    myLegend->setWordWrap(true);
    myLegend->setStyleSheet("background: #16161c; color: #e7edf5; padding: 8px;");

    myView = new ZoomView(myScene, this);
    myView->setObjectName("rdfGraphView");
    myView->setRenderHint(QPainter::Antialiasing);
    myView->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    myView->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    myView->setDragMode(QGraphicsView::ScrollHandDrag);
    myView->setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    myView->setBackgroundBrush(QColor(22, 22, 28));
    lay->addWidget(myView, 1);
    lay->addWidget(myLegend);

    myStatus = new QLabel("Select a model to view its RDF graph", this);
    myStatus->setStyleSheet("color: #888; font-size: 11px; padding: 2px 4px;");
    myStatus->setTextFormat(Qt::PlainText);
    myStatus->setWordWrap(true);
    myStatus->setMaximumHeight(36);
    lay->addWidget(myStatus);

    connect(myScene, &QGraphicsScene::selectionChanged,
            this,    &GraphPanel::onSelectionChanged);
}

// ── Public API ────────────────────────────────────────────────────────────────

void GraphPanel::load(Rdf4jClient* client, const QString& graphUri)
{
    clear();
    myStatus->setText("Querying RDF graph…");
    QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

    if (!client) { myStatus->setText("No RDF connection."); return; }
    QElapsedTimer timer;
    timer.start();
    fetchGraph(*client, graphUri);

    if (myNodes.isEmpty()) {
        myStatus->setText(client->lastError().isEmpty() ? "No linked face boundaries found." : client->lastError());
        return;
    }

    springLayout(125);
    buildScene();
    myView->fitInView(myScene->sceneRect(), Qt::KeepAspectRatio);
    const auto fmt = QLocale(QLocale::English, QLocale::UnitedStates);
    const auto total = myTotal < 0 ? QString("Total unavailable") :
        QString("%1 triples in model").arg(fmt.toString(myTotal));
    myCounts->setText(QString("%1\nShowing %2 triples between %3 instances")
                      .arg(total,fmt.toString(myEdges.size()),fmt.toString(myNodes.size())));
    myStatus->setText("Click a node to focus  |  Scroll to zoom");
    qInfo() << "RDF graph" << graphUri << myTotal << "total" << myEdges.size()
            << "shown" << myNodes.size() << "instances in" << timer.elapsed() << "ms";
}

void GraphPanel::clear()
{
    myScene->blockSignals(true);
    myScene->clear();
    myScene->blockSignals(false);
    myCounts->clear();
    myStatus->clear();
    myLegend->clear();
    myNodes.clear();
    myEdges.clear();
    myTotal = -1;
}

void GraphPanel::fetchGraph(Rdf4jClient& client, const QString& graphUri)
{
    // Count statements in the selected named graph, including literals and types.
    const auto count = client.query(QString("SELECT (COUNT(*) AS ?n) WHERE { GRAPH <%1> { ?s ?p ?o } }").arg(graphUri));
    bool ok = false;
    if (!count.isEmpty()) {
        const auto n = count.first().value("n").toLongLong(&ok);
        if (ok) myTotal = n;
    }
    // Leave rdf:type out of the path join. Inferred supertypes multiply rows.
    const auto rows = client.query("PREFIX b: <" + NS_BREP + "> " + QString(R"(
        SELECT ?shell ?face ?surface ?bound ?role ?loop ?use ?edge ?curve ?start ?end WHERE {
          GRAPH <%1> {
            ?shell b:hasFace ?face .
            ?face b:hasSurface ?surface ; ?role ?bound .
            VALUES ?role { b:hasOuterBound b:hasBound }
            ?bound b:hasLoop ?loop .
            ?loop b:hasOrientedEdge ?use .
            ?use b:refersToEdge ?edge .
            ?edge b:hasEdgeCurve ?curve ; b:startVertex ?start ; b:endVertex ?end .
          }
        } LIMIT 1024
    )").arg(graphUri));
    if (rows.isEmpty()) return;
    QHash<QString,int> indices;
    QSet<QString> links;
    const auto node = [&](const QString& id, const QString& type) {
        if (indices.contains(id)) return indices.value(id);
        const int index = myNodes.size();
        indices.insert(id,index);
        myNodes.append({id, NS_BREP+type, {}});
        return index;
    };
    const auto link = [&](int from, int to, const QString& predicate) {
        const QString key = QString::number(from) + "/" + QString::number(to) + "/" + predicate;
        if (links.contains(key)) return;
        links.insert(key);
        myEdges.append({from,to,predicate});
    };
    // Visit one path per face in turn, so a perforated face cannot fill the panel.
    QHash<QString, int> faceIndex;
    QVector<QVector<int>> paths;
    for (int i=0; i<rows.size(); ++i) {
        const auto& row = rows[i];
        if (row.value("shell") != rows.first().value("shell")) continue;
        const QString id = row.value("face");
        if (!faceIndex.contains(id)) {
            if (paths.size() >= 32) continue;
            faceIndex.insert(id,paths.size());
            paths.append(QVector<int>{});
        }
        paths[faceIndex.value(id)].append(i);
    }
    for (int depth=0; myNodes.size()+10<=PATH_NODES; ++depth) {
        bool more = false;
        for (const auto& facePaths : paths) {
            if (depth>=facePaths.size()) continue;
            if (myNodes.size()+10>PATH_NODES) break;
            more = true;
            const auto& row = rows[facePaths[depth]];
            const int shell = node(row.value("shell"),"Shell");
            const int face = node(row.value("face"),"Face");
            const int bound = node(row.value("bound"),"FaceBound");
            const int loop = node(row.value("loop"),"EdgeLoop");
            const int use = node(row.value("use"),"OrientedEdge");
            const int edge = node(row.value("edge"),"Edge");
            link(shell,face,NS_BREP+"hasFace");
            link(face,node(row.value("surface"),"Surface"),NS_BREP+"hasSurface");
            link(face,bound,row.value("role"));
            link(bound,loop,NS_BREP+"hasLoop");
            link(loop,use,NS_BREP+"hasOrientedEdge");
            link(use,edge,NS_BREP+"refersToEdge");
            link(edge,node(row.value("start"),"Vertex"),NS_BREP+"startVertex");
            link(edge,node(row.value("end"),"Vertex"),NS_BREP+"endVertex");
            link(edge,node(row.value("curve"),"Curve"),NS_BREP+"hasEdgeCurve");
        }
        if (!more) break;
    }

    // Read additional instance links and class labels directly from the same graph.
    QStringList values;
    for (const auto& n : myNodes) values << "<" + n.uri + ">";
    const auto extra = client.query(QString(R"(
        SELECT ?s ?p ?o WHERE { GRAPH <%1> {
          VALUES ?s { %2 }
          ?s ?p ?o . FILTER(isIRI(?o))
        } } LIMIT 12000
    )").arg(graphUri,values.join(' ')));
    const QHash<QString,QString> expand {
        {"hasVertexPoint","CartesianPoint"}, {"startVertexPoint","CartesianPoint"},
        {"endVertexPoint","CartesianPoint"}, {"hasOriginPoint","CartesianPoint"},
        {"hasPlacement","Placement"}, {"hasSurfacePlacement","Placement"},
        {"hasEdgeCurvePlacement","Placement"}, {"hasRadius","Radius"},
        {"hasLineVector","Vector"}, {"hasDirection","Direction"}
    };
    for (const auto& row : extra) {
        const int from = indices.value(row.value("s"), -1);
        if (from<0) continue;
        const auto p = row.value("p"), o = row.value("o");
        if (p == "http://www.w3.org/1999/02/22-rdf-syntax-ns#type") {
            if (!o.startsWith(NS_BREP)) continue;
            auto& current = myNodes[from].rdfClass;
            const auto type = shortUri(current);
            const auto cls = shortUri(o);
            if ((type=="Surface" || type=="Curve") && cls!="Surface" && cls!="Curve" &&
                    cls!="GeometricRepresentationItem" && cls!="RepresentationItem") current=o;
            else if ((cls.endsWith("Face") || cls.endsWith("Edge") || cls.endsWith("Shell"))
                    && cls.endsWith(type) && cls.size()>type.size()) current=o;
            continue;
        }
        int to = indices.value(o,-1);
        if (to<0 && myNodes.size()<MAX_NODES && p.startsWith(NS_BREP) && expand.contains(shortUri(p)))
            to=node(o,expand.value(shortUri(p)));
        if (to>=0) link(from,to,p);
    }
}

void GraphPanel::springLayout(int iterations)
{
    const int n = myNodes.size();
    if (n == 0) return;
    if (n == 1) { myNodes[0].pos = QPointF(); return; }

    // Deterministic disk seed; no hard canvas boundaries and no artificial
    // class wells. Links, rather than RDF class labels, define the clusters.
    const double k = 48.0;
    const double goldenAngle = M_PI * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < n; ++i) {
        const double radius = k * 0.55 * std::sqrt(i + 0.5);
        const double angle = goldenAngle * i;
        myNodes[i].pos = QPointF(radius * std::cos(angle), radius * std::sin(angle));
    }
    QVector<QPointF> disp(n);
    double temperature = k * 1.5;
    int settled = 0;
    for (int iter = 0; iter < iterations; ++iter) {
        std::fill(disp.begin(), disp.end(), QPointF());
        // The bounded snapshot permits exact pairwise repulsion.
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                const QPointF delta = myNodes[i].pos - myNodes[j].pos;
                const double squared = delta.x()*delta.x() + delta.y()*delta.y();
                const QPointF force = delta * (k*k / std::max(squared, 1.0));
                disp[i] += force;
                disp[j] -= force;
            }
        }
        for (const GEdge& edge : myEdges) {
            const QPointF delta = myNodes[edge.src].pos - myNodes[edge.dst].pos;
            const double distance = std::hypot(delta.x(), delta.y());
            const QPointF force = delta * (distance / k);
            disp[edge.src] -= force;
            disp[edge.dst] += force;
        }
        // Soft centering contains disconnected components without piling
        // nodes onto a rectangular border or imposing a circular boundary.
        QPointF center;
        for (const auto& node : myNodes) center += node.pos;
        center /= n;
        double largestMove = 0;
        for (int i = 0; i < n; ++i) {
            disp[i] -= (myNodes[i].pos - center) * 0.8;
            const double length = std::hypot(disp[i].x(), disp[i].y());
            if (length > 0) {
                const double move = std::min(length, temperature);
                myNodes[i].pos += disp[i] * (move / length);
                largestMove = std::max(largestMove, move);
            }
        }
        temperature *= 0.94;
        settled = largestMove < 0.15 ? settled + 1 : 0;
        if (settled >= 5) break;
    }
    QPointF center;
    for (const auto& node : myNodes) center += node.pos;
    center /= n;
    // Use the tall side panel without stretching the node glyphs.
    QRectF bounds;
    for (auto& node : myNodes) {
        node.pos -= center;
        bounds |= QRectF(node.pos,QSizeF(0.01,0.01));
    }
    const double aspect = double(myView->viewport()->height()) / std::max(1,myView->viewport()->width());
    const double stretch = std::clamp(aspect*bounds.width()/bounds.height(),1.0,2.25);
    for (auto& node : myNodes) node.pos.ry() *= stretch;
}

// ── Scene construction ────────────────────────────────────────────────────────

void GraphPanel::buildScene()
{
    myScene->clear();

    QVector<int> degree(myNodes.size(), 0);
    for (const auto& edge : myEdges) { ++degree[edge.src]; ++degree[edge.dst]; }

    // Keep distinct predicates between the same two resources visible.
    QHash<QPair<int,int>,int> multiplicity;
    for (const GEdge& e : myEdges) ++multiplicity[{e.src,e.dst}];
    QHash<QPair<int,int>,int> placed;
    for (const GEdge& e : myEdges) {
        const auto key = qMakePair(e.src,e.dst);
        const QPointF& sp = myNodes[e.src].pos;
        const QPointF& dp = myNodes[e.dst].pos;
        const QPointF delta = dp - sp;
        const double bend = (placed[key]++ - (multiplicity[key]-1)*0.5) * 55;
        QPainterPath path(sp);
        const double length = std::max(1.,std::hypot(delta.x(),delta.y()));
        path.quadTo((sp+dp)/2 + QPointF(-delta.y(), delta.x())*(bend/length),dp);
        auto* line = myScene->addPath(path, QPen(QColor(132,168,204,145), 0.9));
        QPen pen = line->pen();
        pen.setCosmetic(true);
        line->setPen(pen);
        line->setData(1,e.src);
        line->setData(2,e.dst);
        line->setToolTip(myNodes[e.src].uri + "\n  " + e.predicate + "\n" + myNodes[e.dst].uri);
        line->setZValue(-1);
    }

    // Nodes: small colored dots, no text, tooltip shows URI
    for (int i = 0; i < myNodes.size(); ++i) {
        const GNode& nd = myNodes[i];
        QColor fill = nodeColor(nd.rdfClass);
        const double radius = NODE_R + std::min(20.0, std::sqrt(double(degree[i])) * 3.2);
        auto* ell = myScene->addEllipse(
            nd.pos.x() - radius, nd.pos.y() - radius, radius*2, radius*2,
            QPen(fill.darker(160), 0.6),
            QBrush(fill));
        ell->setToolTip(shortUri(nd.rdfClass) + "\n" + nd.uri);
        ell->setData(0, i);
        ell->setFlag(QGraphicsItem::ItemIsSelectable);
        ell->setCursor(Qt::PointingHandCursor);
        ell->setZValue(0);
    }

    QStringList legend;
    QSet<QString> groups;
    for (const auto& n : myNodes) {
        const QString group = groupName(n.rdfClass);
        if (groups.contains(group)) continue;
        groups.insert(group);
        legend << QString("<span style='color:%1'>&#9679;</span>&nbsp;%2")
                  .arg(nodeColor(n.rdfClass).name(), group);
    }
    myLegend->setText(legend.join(" &nbsp; "));
    myScene->setSceneRect(myScene->itemsBoundingRect().adjusted(-35,-35,35,35));
}

// ── Helpers ───────────────────────────────────────────────────────────────────

QString GraphPanel::shortUri(const QString& uri) const
{
    int h = uri.lastIndexOf('#');
    if (h >= 0) return uri.mid(h + 1);
    int s = uri.lastIndexOf('/');
    if (s >= 0) return uri.mid(s + 1);
    return uri;
}

QColor GraphPanel::nodeColor(const QString& cls) const
{
    const QString group = groupName(cls);
    if (group == "Shell") return QColor("#ff887d");
    if (group == "Face") return QColor("#ffcc65");
    if (group == "Boundary") return QColor("#b39bff");
    if (group == "Edge") return QColor("#55b9ff");
    if (group == "Vertex") return QColor("#49d6aa");
    if (group == "Point / direction") return QColor("#fa94d9");
    return QColor("#e6ecf5");
}

void GraphPanel::onSelectionChanged()
{
    const auto selected = myScene->selectedItems();
    const int idx = selected.isEmpty() ? -1 : selected.first()->data(0).toInt();
    QSet<int> visible;
    if (idx >= 0 && idx < myNodes.size()) {
        visible.insert(idx);
        for (const auto& e : myEdges) {
            if (e.src == idx) visible.insert(e.dst);
            if (e.dst == idx) visible.insert(e.src);
        }
        const auto& n = myNodes[idx];
        myStatus->setText(QString("%1  |  %2  |  %3 neighbours")
                          .arg(shortUri(n.uri),shortUri(n.rdfClass)).arg(visible.size()-1));
        myStatus->setToolTip(n.uri);
    } else {
        myStatus->setText("Click a node to focus  |  Scroll to zoom");
        myStatus->setToolTip({});
    }
    for (auto* item : myScene->items()) {
        const bool edge = item->data(1).isValid();
        const bool active = edge ? item->data(1).toInt()==idx || item->data(2).toInt()==idx
                                 : visible.contains(item->data(0).toInt());
        item->setOpacity(visible.isEmpty() || active ? 1 : (edge ? 0.09 : 0.2));
    }
}
