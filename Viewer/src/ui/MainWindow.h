#pragma once

#include <QMainWindow>
#include <QMap>
#include <QStringList>
#include <TopoDS_Shape.hxx>

class OccViewer;
class QSplitter;
class QTabWidget;
class Rdf4jClient;
class BrepLoader;
class ModelPanel;
class SparqlPanel;
class PmiPanel;
class GraphPanel;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow();

private slots:
    void onOccReady();
    void onGraphSelected(const QString& graphUri);
    void onEntitiesHighlighted(const QStringList& uris);

private:
    void buildUi();
    void buildMenu();
    void initClient();
    void resetHighlightRegistry();

    OccViewer*   myViewer       = nullptr;
    QTabWidget*  mySidebar      = nullptr;
    QSplitter*   myRootSplit    = nullptr;
    QSplitter*   myViewerSplit  = nullptr;
    Rdf4jClient* myClient       = nullptr;
    BrepLoader*  myLoader       = nullptr;
    ModelPanel*  myModelPanel   = nullptr;
    SparqlPanel* mySparqlPanel  = nullptr;
    PmiPanel*    myPmiPanel     = nullptr;
    GraphPanel*  myGraphPanel   = nullptr;
    // Viewer-local references to the currently displayed model, never JNI state.
    QMap<QString, TopoDS_Shape> myHighlightRegistry;
    QString myCurrentGraphUri;
    bool myHighlightRegistryIndexed = false;
    int myUnavailableShapeBindings = 0;
};
