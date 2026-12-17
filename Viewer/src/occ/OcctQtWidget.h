#pragma once

#include <QPoint>
#include <QWidget>

// Forward declarations — avoids pulling all OCC headers into every TU
// that includes this header.
class AIS_InteractiveContext;
class V3d_View;
class V3d_Viewer;
class QPaintEvent;
class QResizeEvent;
class QShowEvent;

// OCC smart-handle type
#include <Standard_Handle.hxx>

class QPaintEngine;

class OcctQtWidget : public QWidget
{
    Q_OBJECT

public:
    explicit OcctQtWidget(QWidget* parent = nullptr);
    ~OcctQtWidget() override;

    // Accessors used by OccViewer and future panels
    const Handle(AIS_InteractiveContext)& context() const { return myContext; }
    const Handle(V3d_View)&              view()    const { return myView; }
    const Handle(V3d_Viewer)&            viewer()  const { return myViewer; }

    bool isReady() const { return myIsInitialized && myHasWindow; }

    // Navigation helpers
    void fitAll();
    void setViewIso();
    void setViewFront();

signals:
    void initialized();   // emitted once after the OCC view has a render window

protected:
    // QWidget overrides
    QPaintEngine* paintEngine() const override;
    void showEvent(QShowEvent* e) override;
    void paintEvent(QPaintEvent* e) override;
    void resizeEvent(QResizeEvent* e) override;

    // Mouse / wheel navigation
    void mousePressEvent  (QMouseEvent*  e) override;
    void mouseMoveEvent   (QMouseEvent*  e) override;
    void mouseReleaseEvent(QMouseEvent*  e) override;
    void wheelEvent       (QWheelEvent*  e) override;

private:
    Handle(V3d_Viewer)             myViewer;
    Handle(V3d_View)               myView;
    Handle(AIS_InteractiveContext) myContext;

    bool myIsInitialized = false;
    bool myHasWindow     = false;
    WId myWindowId = 0;

    enum class NavMode { None, Rotate, Pan };
    NavMode myNavMode = NavMode::None;
    QPoint  myLastPos;

    void initViewer();
    void attachWindow();
};
