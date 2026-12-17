#include "ui/MainWindow.h"
#include "ui/OccViewer.h"
#include "ui/ModelPanel.h"
#include "ui/SparqlPanel.h"
#include "ui/PmiPanel.h"
#include "ui/GraphPanel.h"
#include "backend/Rdf4jClient.h"
#include "backend/BrepLoader.h"
#include "backend/GeometryHierarchy.h"

#include <QAction>
#include <QLabel>
#include <QMenuBar>
#include <QSplitter>
#include <QStatusBar>
#include <QTabWidget>
#include <QWidget>
#include <QVBoxLayout>
#include <QDebug>
#include <QSet>
#include <Standard_Failure.hxx>
#include <exception>

MainWindow::MainWindow(QWidget* parent)
: QMainWindow(parent)
{
    setWindowTitle("BrepSPARQL");
    const QString datasetLabel = qEnvironmentVariable("CADVAL_DATASET_LABEL").trimmed();
    if (!datasetLabel.isEmpty())
        setWindowTitle(windowTitle() + " - " + datasetLabel);
    resize(1400, 850);
    buildUi();
    buildMenu();
    statusBar()->showMessage("Initialising 3-D viewer…");
}

MainWindow::~MainWindow()
{
    delete myLoader;
    delete myClient;
}

void MainWindow::buildUi()
{
    // ── Left sidebar ─────────────────────────────────────────────────────────
    mySidebar = new QTabWidget(this);

    myModelPanel = new ModelPanel(this);
    mySidebar->addTab(myModelPanel, "Models");

    mySparqlPanel = new SparqlPanel(this);
    mySidebar->addTab(mySparqlPanel, "SPARQL");

    myPmiPanel = new PmiPanel(this);
    mySidebar->addTab(myPmiPanel, "PMI");

    connect(myPmiPanel, &PmiPanel::faceHighlightRequested,
            this, &MainWindow::onEntitiesHighlighted);
    mySidebar->setMinimumWidth(1);

    connect(myModelPanel, &ModelPanel::graphSelected,
            this,         &MainWindow::onGraphSelected);

    connect(mySparqlPanel, &SparqlPanel::entitiesHighlighted,
            this, &MainWindow::onEntitiesHighlighted);

    // ── OCC 3-D viewer ───────────────────────────────────────────────────────
    myViewer = new OccViewer(this);
    connect(myPmiPanel, &PmiPanel::labelsRequested,
            myViewer, &OccViewer::displayPmiLabels);
    connect(myPmiPanel, &PmiPanel::labelsCleared,
            myViewer, &OccViewer::clearPmiLabels);
    connect(myViewer, &OccViewer::occReady, this, &MainWindow::onOccReady);

    // ── RDF graph panel ───────────────────────────────────────────────────────
    myGraphPanel = new GraphPanel(this);
    myGraphPanel->setMinimumWidth(100);

    // ── Inner splitter: viewer | graph ───────────────────────────────────────
    myViewerSplit = new QSplitter(Qt::Horizontal, this);
    myViewerSplit->addWidget(myViewer);
    myViewerSplit->addWidget(myGraphPanel);
    myViewerSplit->setSizes({800, 400});
    myViewerSplit->setCollapsible(0, false);
    myViewerSplit->setCollapsible(1, true);

    // ── Root splitter: sidebar | viewers ─────────────────────────────────────
    myRootSplit = new QSplitter(Qt::Horizontal, this);
    myRootSplit->addWidget(mySidebar);
    myRootSplit->addWidget(myViewerSplit);
    myRootSplit->setSizes({395, 1005});
    myRootSplit->setCollapsible(0, true);
    myRootSplit->setCollapsible(1, false);

    setCentralWidget(myRootSplit);
}

void MainWindow::buildMenu()
{
    // ── View menu ─────────────────────────────────────────────────────────────
    QMenu* viewMenu = menuBar()->addMenu("&View");

    auto addAct = [&](const QString& label, auto fn) {
        QAction* a = new QAction(label, this);
        connect(a, &QAction::triggered, fn);
        viewMenu->addAction(a);
    };

    addAct("Isometric",  [this]{ myViewer->setViewIso();   });
    addAct("Front",      [this]{ myViewer->setViewFront(); });
    addAct("Fit All",    [this]{ myViewer->fitAll();       });
}

void MainWindow::onOccReady()
{
    statusBar()->showMessage("3-D viewer ready — connecting to RDF4J…");
    initClient();
}

void MainWindow::initClient()
{
    const QString repository = qEnvironmentVariable("CADVAL_RDF_REPOSITORY",
        "http://localhost:8080/rdf4j-server/repositories/example").trimmed();
    myClient = new Rdf4jClient(repository, this);

    mySparqlPanel->setClient(myClient);

    statusBar()->showMessage("Querying model graphs…");
    myModelPanel->populate(myClient);
    if (!myClient->lastError().isEmpty()) { statusBar()->showMessage(myClient->lastError()); return; }
    if (myCurrentGraphUri.isEmpty()) statusBar()->showMessage("Ready — select a model from the list");
}

void MainWindow::onGraphSelected(const QString& graphUri)
{
    myCurrentGraphUri = graphUri;
    resetHighlightRegistry();
    myViewer->clearPmiLabels();
    myViewer->clear();
    myGraphPanel->clear();
    mySparqlPanel->setGraphUri({});
    // Graph URIs are like http://…/part21#MODEL_NAME — name is the fragment
    int hashIdx = graphUri.lastIndexOf('#');
    QString shortName = (hashIdx >= 0)
        ? graphUri.mid(hashIdx + 1)
        : graphUri.split('/').last();
    if (shortName.endsWith(".trig", Qt::CaseInsensitive))
        shortName.chop(5);

    statusBar()->showMessage(QString("Loading: %1").arg(shortName));

    if (!myLoader)
        myLoader = new BrepLoader();

    try {
        myLoader->load(*myClient, graphUri);
    } catch(const Standard_Failure& failure) {
        statusBar()->showMessage(QString("Geometry load failed: %1").arg(failure.GetMessageString()));
        return;
    } catch(const std::exception& failure) {
        statusBar()->showMessage(QString("Geometry load failed: %1").arg(failure.what()));
        return;
    }

    TopoDS_Compound comp = myLoader->compound();
    if (comp.IsNull()) {
        statusBar()->showMessage("Model loaded but geometry is empty");
        return;
    }

    myViewer->displayShape(comp);
    mySparqlPanel->setGraphUri(graphUri);

    // Load PMI annotations
    myPmiPanel->load(myClient, graphUri, &myLoader->faceRegistry());

    // Populate RDF graph panel
    myGraphPanel->load(myClient, graphUri);

    statusBar()->showMessage(QString("Loaded: %1  (%2 faces)")
        .arg(shortName)
        .arg(myLoader->builtFaceCount()));
}

void MainWindow::resetHighlightRegistry()
{
    myHighlightRegistry.clear();
    myHighlightRegistryIndexed = false;
    myUnavailableShapeBindings = 0;
    myViewer->clearHighlights();
}

void MainWindow::onEntitiesHighlighted(const QStringList& uris)
{
    // Empty results/reset must clear the previous presentation without indexing.
    if (uris.isEmpty()) {
        myViewer->clearHighlights();
        statusBar()->showMessage("Highlights cleared");
        return;
    }
    if (!myLoader || !myClient || myLoader->compound().IsNull()) {
        myViewer->clearHighlights();
        statusBar()->showMessage("No loaded model for result highlighting");
        return;
    }
    if (!myHighlightRegistryIndexed) {
        GeometryHierarchy hierarchy;
        QSet<QString> eligibleIds;
        try {
            // Result rows also contain shell/bound/loop witnesses. Only RDF
            // face and edge IDs may select geometry; split faces can still map
            // to a verified compound of their displayed face parts.
            const auto rows = myClient->query(
                "PREFIX brep: <http://www.example.org/BrepPMIOnt/brep#> "
                "SELECT DISTINCT ?id WHERE { GRAPH <" + myCurrentGraphUri
                + "> { ?id a ?type . VALUES ?type { brep:Face brep:Edge brep:OrientedEdge } } }");
            if (!myClient->lastError().isEmpty()) {
                const QString error = myClient->lastError();
                resetHighlightRegistry();
                statusBar()->showMessage("Cannot index model highlight types: " + error);
                return;
            }
            for (const auto& row : rows)
                if (!row.value("id").isEmpty()) eligibleIds.insert(row.value("id"));
            hierarchy.index(*myLoader, *myClient, myLoader->compound(), &myHighlightRegistry);
            if (!myClient->lastError().isEmpty()) {
                const QString error = myClient->lastError();
                resetHighlightRegistry();
                statusBar()->showMessage("Cannot index model highlights: " + error);
                return;
            }
        } catch (const Standard_Failure& error) {
            resetHighlightRegistry();
            statusBar()->showMessage(QString("Cannot index model highlights: %1")
                .arg(QString::fromUtf8(error.GetMessageString())));
            return;
        } catch (const std::exception& error) {
            resetHighlightRegistry();
            statusBar()->showMessage(QString("Cannot index model highlights: %1")
                .arg(QString::fromUtf8(error.what())));
            return;
        }
        for (auto it = myHighlightRegistry.begin(); it != myHighlightRegistry.end(); )
            if (!eligibleIds.contains(it.key())) it = myHighlightRegistry.erase(it);
            else ++it;
        myUnavailableShapeBindings = eligibleIds.size() - myHighlightRegistry.size();
        myHighlightRegistryIndexed = true;
        qInfo() << "Viewer highlight registry:" << myHighlightRegistry.size()
                << "visible face/edge bindings," << myUnavailableShapeBindings
                << "unavailable native face/edge bindings";
    }
    const int matched = myViewer->highlightEntities(uris, myHighlightRegistry);
    QString status = QString("Highlighted %1 faces and edges").arg(matched);
    if (myUnavailableShapeBindings)
        status += QString(" | %1 model bindings unavailable").arg(myUnavailableShapeBindings);
    statusBar()->showMessage(status);
}
