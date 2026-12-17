#include <QtTest>
#include <QElapsedTimer>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QGraphicsEllipseItem>
#include <QLabel>
#include <cmath>
#include "ui/GraphPanel.h"
#include "backend/Rdf4jClient.h"

class GraphPanelTests : public QObject {
    Q_OBJECT
    static void populate(GraphPanel& panel, int count) {
        for (int i=0; i<count; ++i)
            panel.myNodes.append({QString("urn:node:%1").arg(i),
                "http://www.example.org/BrepPMIOnt/brep#Face", {}});
        // Several connected communities plus a disconnected component and isolates.
        for (int i=1; i<count-12; ++i) {
            const int root=(i/40)*40;
            if (i!=root) panel.myEdges.append({root,i,"urn:link"});
            if (i>root+1) panel.myEdges.append({i-1,i,"urn:neighbor"});
            if (i==root && i<280) panel.myEdges.append({root-40,root,"urn:bridge"});
        }
    }
private slots:
    void emptyAndSingleton() {
        GraphPanel panel; panel.springLayout(120); panel.buildScene();
        QVERIFY(panel.myNodes.isEmpty());
        populate(panel,1); panel.springLayout(120); panel.buildScene();
        QCOMPARE(panel.myNodes[0].pos,QPointF());
        QCOMPARE(panel.myScene->items().size(),1);
        panel.clear(); QVERIFY(panel.myScene->items().isEmpty());
    }
    void boundedNaturalLayout() {
        GraphPanel panel; populate(panel,400);
        const int edges=panel.myEdges.size();
        QElapsedTimer timer; timer.start(); panel.springLayout(120);
        const qint64 elapsed=timer.elapsed();
        qInfo()<<"400-node layout ms:"<<elapsed;
        QVERIFY2(elapsed<1500,"400-node layout exceeded interactive budget");
        QCOMPARE(panel.myNodes.size(),400); QCOMPARE(panel.myEdges.size(),edges);
        QRectF bounds(panel.myNodes[0].pos,QSizeF());
        for(const auto& node:panel.myNodes){
            QVERIFY(std::isfinite(node.pos.x()) && std::isfinite(node.pos.y()));
            bounds|=QRectF(node.pos,QSizeF(0.001,0.001));
        }
        int border=0;
        for(const auto& node:panel.myNodes)
            if(node.pos.x()<bounds.left()+1 || node.pos.x()>bounds.right()-1 ||
               node.pos.y()<bounds.top()+1 || node.pos.y()>bounds.bottom()-1) ++border;
        QVERIFY2(border<40,"Nodes accumulated on rectangular bounding edges");
        const auto positions=panel.myNodes; panel.springLayout(120);
        for(int i=0;i<positions.size();++i) QCOMPARE(positions[i].pos,panel.myNodes[i].pos);
        timer.restart(); panel.buildScene();
        qInfo()<<"400-node scene ms:"<<timer.elapsed()<<"links:"<<edges;
        QCOMPARE(panel.myScene->items().size(),400+edges);
        panel.resize(620,780); panel.show(); QTest::qWait(40);
        if(!qEnvironmentVariableIsEmpty("CADVAL_GRAPH_SCREENSHOT"))
            QVERIFY(panel.grab().save(qEnvironmentVariable("CADVAL_GRAPH_SCREENSHOT")));
    }
    void compareWithRepository() {
        const auto url=qEnvironmentVariable("CADVAL_TEST_GRAPH_ENDPOINT");
        if (url.isEmpty()) QSKIP("Set CADVAL_TEST_GRAPH_ENDPOINT for the live RDF4J check");
        Rdf4jClient client(url);
        GraphPanel panel;
        const auto graphs=client.modelGraphs();
        QVERIFY(!graphs.isEmpty());
        for(const auto& graph:graphs) {
            panel.load(&client,graph);
            QVERIFY2(client.lastError().isEmpty(),qPrintable(client.lastError()));
            QVERIFY(!panel.myNodes.isEmpty());
            QVERIFY(panel.myNodes.size()<=680);
            QVERIFY(panel.myTotal>=panel.myEdges.size());
            QSet<QString> triples;
            QStringList batch;
            for(int i=0;i<panel.myEdges.size();++i) {
                const auto& edge=panel.myEdges[i];
                auto triple=QString("(<%1> <%2> <%3>)").arg(panel.myNodes[edge.src].uri,
                                                           edge.predicate,panel.myNodes[edge.dst].uri);
                QVERIFY(!triples.contains(triple));
                triples.insert(triple);
                batch.append(triple);
                if(batch.size()==200 || i==panel.myEdges.size()-1) {
                    auto verified=client.query(QString("SELECT (COUNT(*) AS ?n) WHERE { "
                        "VALUES (?s ?p ?o) { %1 } GRAPH <%2> { ?s ?p ?o } }").arg(batch.join(' '),graph));
                    QVERIFY2(!verified.isEmpty(),qPrintable(client.lastError()));
                    QCOMPARE(verified.first().value("n").toInt(),batch.size());
                    batch.clear();
                }
            }
        }
    }
    void loadingAndSelection() {
        class Client : public Rdf4jClient {
        public:
            int queries=0;
            Client():Rdf4jClient("http://unused.invalid"){}
            SparqlResult query(const QString& query) override {
                ++queries;
                if (query.contains("COUNT(*)")) return {SparqlRow{{"n","35000"}}};
                if (query.contains("VALUES ?s")) {
                    const QString ns = "http://www.example.org/BrepPMIOnt/brep#";
                    SparqlRow extra{{"s","urn:edge"},{"p",ns+"endVertexPoint"},{"o","urn:point"}};
                    return {extra,extra,{{"s","urn:other"},{"p",ns+"hasPlacement"},{"o","urn:ignored"}}};
                }
                if (!query.contains("LIMIT 1024")) return {};
                SparqlRow path{{"shell","urn:shell"},{"face","urn:face"},{"surface","urn:surface"},
                    {"supportType","urn:plane"},{"role","urn:hasBound"},{"bound","urn:bound"},
                    {"loop","urn:loop"},{"use","urn:use"},{"edge","urn:edge"},{"curve","urn:curve"},
                    {"curveType","urn:circle"},{"start","urn:v"},{"end","urn:v"}};
                auto other = path;
                other["shell"] = "urn:other";
                return {path,path,other};
            }
        } client;
        GraphPanel panel; panel.load(&client,"urn:graph");
        QCOMPARE(client.queries,3); QVERIFY(panel.myCounts->text().contains("35,000 triples")); QCOMPARE(panel.myNodes.size(),10);
        QCOMPARE(panel.myEdges.size(),10); QCOMPARE(panel.myScene->items().size(),20);
        QVERIFY(panel.myLegend->text().contains("Face"));
        QVERIFY(panel.myLegend->text().contains("Edge"));
        for(auto* item:panel.myScene->items())if(auto* node=qgraphicsitem_cast<QGraphicsEllipseItem*>(item)){
            node->setSelected(true); QVERIFY(panel.myStatus->text().startsWith("urn:")); break;
        }
        int dimmed = 0;
        for(auto* item:panel.myScene->items()) if(item->opacity()<1) ++dimmed;
        QVERIFY(dimmed>0 && dimmed<panel.myScene->items().size());
        panel.myScene->clearSelection();
        for(auto* item:panel.myScene->items()) QCOMPARE(item->opacity(),1.);
        panel.clear(); QVERIFY(panel.myNodes.isEmpty()); QVERIFY(panel.myEdges.isEmpty());
        panel.load(nullptr,"urn:graph"); QCOMPARE(panel.myStatus->text(),QString("No RDF connection."));
    }
};
QTEST_MAIN(GraphPanelTests)
#include "test_graph_panel.moc"
