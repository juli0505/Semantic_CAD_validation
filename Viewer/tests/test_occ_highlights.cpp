#include "ui/OccViewer.h"

#include <AIS_InteractiveContext.hxx>
#include <AIS_ListOfInteractive.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <QtTest/QtTest>
#include <QCryptographicHash>
#include <sstream>

// Requires a real X11/Win32 display (xvfb-run with Mesa works on Linux).
class OccHighlightTests : public QObject
{
    Q_OBJECT
private slots:
    void mixedEntitiesAndReset()
    {
        OccViewer viewer;
        viewer.resize(640, 480);
        viewer.show();
        QTRY_VERIFY_WITH_TIMEOUT(viewer.isReady(), 15000);
        const TopoDS_Shape box = BRepPrimAPI_MakeBox(10, 20, 30).Shape();
        const TopoDS_Face face = TopoDS::Face(TopExp_Explorer(box, TopAbs_FACE).Current());
        const TopoDS_Shape edge = TopExp_Explorer(face, TopAbs_EDGE).Current();
        const QString faceId = "urn:test:canonical:face";
        const QString edgeId = "urn:test:canonical:edge";
        const QMap<QString, TopoDS_Shape> registry{{faceId, face}, {edgeId, edge}};
        viewer.displayShape(box);
        auto geometryHash = [&]() {
            std::ostringstream stream;
            // Exclude presentation triangulation, retaining exact B-Rep data.
            BRepTools::Write(box, stream, Standard_False, Standard_False,
                             TopTools_FormatVersion_CURRENT);
            return QCryptographicHash::hash(QByteArray::fromStdString(stream.str()),
                                             QCryptographicHash::Sha256);
        };
        const auto beforeHighlights = geometryHash();

        auto displayed = [&]() {
            AIS_ListOfInteractive objects;
            viewer.context()->DisplayedObjects(objects);
            return objects;
        };
        auto coloredBase = [&]() {
            for (const auto& object : displayed()) {
                auto colored = Handle(AIS_ColoredShape)::DownCast(object);
                if (!colored.IsNull()) return colored;
            }
            return Handle(AIS_ColoredShape)();
        };

        QCOMPARE(viewer.highlightEntities({faceId, edgeId, faceId, "urn:unknown"}, registry), 2);
        QCOMPARE(viewer.highlightedEntityCount(), 2);
        QCOMPARE(displayed().Size(), 2); // original colored model plus one wire
        QVERIFY(!coloredBase().IsNull());
        QCOMPARE(coloredBase()->CustomAspectsMap().Extent(), 1);
        QVERIFY(coloredBase()->Shape().IsSame(box));

        // Unknown values also replace the prior result; no UUID guessing.
        QCOMPARE(viewer.highlightEntities({"canonical:face", "urn:unknown"}, registry), 0);
        QCOMPARE(displayed().Size(), 1);
        QCOMPARE(coloredBase()->CustomAspectsMap().Extent(), 0);

        // Empty/reset must repaint removal of the last highlighted entity.
        QCOMPARE(viewer.highlightEntities({edgeId}, registry), 1);
        QCOMPARE(viewer.highlightEntities({}, registry), 0);
        QCOMPARE(displayed().Size(), 1);
        viewer.highlightFaces({faceId}, {{faceId, face}}); // retained PMI wrapper
        QCOMPARE(viewer.highlightedEntityCount(), 1);
        QCOMPARE(coloredBase()->CustomAspectsMap().Extent(), 1);
        viewer.clearHighlights();
        QCOMPARE(coloredBase()->CustomAspectsMap().Extent(), 0);

        viewer.highlightEntities({faceId, edgeId}, registry);
        viewer.displayShape(BRepPrimAPI_MakeBox(4, 5, 6).Shape());
        QCOMPARE(viewer.highlightedEntityCount(), 0);
        QCOMPARE(displayed().Size(), 1);
        QCOMPARE(coloredBase()->CustomAspectsMap().Extent(), 0);
        viewer.clear();
        QCOMPARE(displayed().Size(), 0);
        QCOMPARE(geometryHash(), beforeHighlights);
    }
};

QTEST_MAIN(OccHighlightTests)
#include "test_occ_highlights.moc"
