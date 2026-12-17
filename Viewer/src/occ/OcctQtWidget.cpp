// OcctQtWidget.cpp
// Integrates OpenCASCADE's 3-D viewer into a native Qt widget.
//
// This follows the OCCT Qt sample style: Qt provides a native child
// window, and OCC owns OpenGL rendering into that native window handle.

#include "occ/OcctQtWidget.h"

#include <QMouseEvent>
#include <QPaintEngine>
#include <QPaintEvent>
#include <QResizeEvent>
#include <QShowEvent>
#include <QTimer>
#include <QWheelEvent>

// OCC display + driver
#include <Aspect_DisplayConnection.hxx>
#include <OpenGl_GraphicDriver.hxx>
#ifdef _WIN32
#include <WNT_Window.hxx>
#else
#include <Xw_Window.hxx>
#endif

// Viewer / view / context
#include <AIS_InteractiveContext.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>

// Appearance
#include <Aspect_TypeOfTriedronPosition.hxx>
#include <Quantity_Color.hxx>

OcctQtWidget::OcctQtWidget(QWidget* parent)
: QWidget(parent)
{
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);

    setAttribute(Qt::WA_NativeWindow);
    setAttribute(Qt::WA_PaintOnScreen);
    setAttribute(Qt::WA_NoSystemBackground);
    setAttribute(Qt::WA_OpaquePaintEvent);
    setAutoFillBackground(false);

    initViewer();
}

OcctQtWidget::~OcctQtWidget()
{
    if (!myContext.IsNull())
        myContext->RemoveAll(Standard_False);
    myContext.Nullify();
    myView.Nullify();
    myViewer.Nullify();
}

QPaintEngine* OcctQtWidget::paintEngine() const
{
    return nullptr;
}

void OcctQtWidget::initViewer()
{
    if (myIsInitialized) return;
    myIsInitialized = true;

    Handle(Aspect_DisplayConnection) aDisp = new Aspect_DisplayConnection();
    Handle(OpenGl_GraphicDriver) aDriver =
        new OpenGl_GraphicDriver(aDisp, Standard_False);
    aDriver->ChangeOptions().buffersOpaqueAlpha = Standard_True;

    myViewer = new V3d_Viewer(aDriver);
    myViewer->SetDefaultLights();
    myViewer->SetLightOn();
    myViewer->SetDefaultTypeOfView(V3d_PERSPECTIVE);

    myView = myViewer->CreateView();
    myView->SetImmediateUpdate(Standard_False);
    myView->ChangeRenderingParams().IsAntialiasingEnabled = Standard_True;
    myView->ChangeRenderingParams().ToShowStats = Standard_False;

    myContext = new AIS_InteractiveContext(myViewer);

    myView->SetBackgroundColor(Quantity_NOC_GRAY20);
    myView->TriedronDisplay(Aspect_TOTP_LEFT_LOWER,
                            Quantity_NOC_WHITE, 0.08, V3d_ZBUFFER);
}

void OcctQtWidget::attachWindow()
{
    // Qt can replace a native handle while parenting the widget into splitters.
    // Bind only once visible, and rebind if the native window has changed.
    if (myView.IsNull() || !isVisible() || width() <= 0 || height() <= 0)
        return;
    const WId currentId = winId();
    if (myHasWindow && myWindowId == currentId) return;

#ifdef _WIN32
    Handle(WNT_Window) aWin = new WNT_Window((Aspect_Handle)currentId);
#else
    Handle(Xw_Window) aWin = new Xw_Window(
        myViewer->Driver()->GetDisplayConnection(), (Aspect_Drawable)currentId);
#endif
    myView->SetWindow(aWin);

    if (!aWin->IsMapped())
        aWin->Map();

    myView->MustBeResized();
    myView->FitAll();
    myView->ZFitAll();

    const bool firstAttachment = !myHasWindow;
    myHasWindow = true;
    myWindowId = currentId;
    if (firstAttachment)
        QTimer::singleShot(0, this, [this] { emit initialized(); });
}

void OcctQtWidget::showEvent(QShowEvent* e)
{
    QWidget::showEvent(e);
    attachWindow();
}

void OcctQtWidget::resizeEvent(QResizeEvent* e)
{
    QWidget::resizeEvent(e);
    attachWindow();

    if (!myView.IsNull() && !myView->Window().IsNull()) {
        myView->Window()->DoResize();
        myView->MustBeResized();
        myView->Invalidate();
    }
}

void OcctQtWidget::paintEvent(QPaintEvent* e)
{
    e->accept();
    attachWindow();
    if (myView.IsNull() || myView->Window().IsNull())
        return;

    // Resize events may precede the native X11/Win32 geometry update. Refresh
    // the drawable at paint time so OpenGL never keeps the initial tiny viewport.
    myView->Window()->DoResize();
    myView->MustBeResized();
    myView->InvalidateImmediate();
    myView->Redraw();
}

void OcctQtWidget::fitAll()
{
    if (myView.IsNull()) return;
    if (!myView->Window().IsNull()) {
        myView->Window()->DoResize();
        myView->MustBeResized();
    }
    myView->FitAll();
    myView->ZFitAll();
    update();
}

void OcctQtWidget::setViewIso()
{
    if (myView.IsNull()) return;
    myView->SetProj(V3d_XposYnegZpos);
    fitAll();
}

void OcctQtWidget::setViewFront()
{
    if (myView.IsNull()) return;
    myView->SetProj(V3d_Yneg);
    fitAll();
}

void OcctQtWidget::mousePressEvent(QMouseEvent* e)
{
    myLastPos = e->pos();
    if      (e->button() == Qt::LeftButton)   myNavMode = NavMode::Rotate;
    else if (e->button() == Qt::MiddleButton) myNavMode = NavMode::Pan;
}

void OcctQtWidget::mouseMoveEvent(QMouseEvent* e)
{
    if (myView.IsNull() || myNavMode == NavMode::None) return;

    const QPoint pos = e->pos();

    if (myNavMode == NavMode::Rotate) {
        myView->StartRotation(myLastPos.x(), myLastPos.y());
        myView->Rotation(pos.x(), pos.y());
    } else if (myNavMode == NavMode::Pan) {
        myView->Pan(pos.x() - myLastPos.x(),
                    myLastPos.y() - pos.y());
    }

    myLastPos = pos;
    update();
}

void OcctQtWidget::mouseReleaseEvent(QMouseEvent*)
{
    myNavMode = NavMode::None;
}

void OcctQtWidget::wheelEvent(QWheelEvent* e)
{
    if (myView.IsNull()) return;
    const double factor = e->angleDelta().y() > 0 ? 1.15 : (1.0 / 1.15);
    myView->SetZoom(factor);
    update();
}
