#include <QApplication>
#include <QSurfaceFormat>

#include "ui/MainWindow.h"

int main(int argc, char* argv[])
{
    // Must be set before any OpenGL context is created.
    QSurfaceFormat fmt;
    fmt.setDepthBufferSize(24);
    fmt.setStencilBufferSize(8);
    fmt.setSamples(0);          // MSAA off by default; OCC has its own AA
    fmt.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    QSurfaceFormat::setDefaultFormat(fmt);

    // High-DPI support
    QApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);

    QApplication app(argc, argv);
    app.setApplicationName("BrepSPARQL");
    app.setOrganizationName("SemBRep");

    MainWindow w;
    w.show();

    return app.exec();
}
