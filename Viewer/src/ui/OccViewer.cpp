#include "ui/OccViewer.h"
#include "ui/PmiPanel.h"
#include "occ/OcctQtWidget.h"

#include <AIS_InteractiveContext.hxx>
#include <AIS_Shape.hxx>
#include <AIS_TextLabel.hxx>
#include <Aspect_TypeOfDisplayText.hxx>
#include <Aspect_PolygonOffsetMode.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <Quantity_Color.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TopoDS_Edge.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <Graphic3d_ZLayerId.hxx>

#include <QStringList>
#include <QVector>
#include <QVBoxLayout>
#include <QSet>

OccViewer::OccViewer(QWidget* parent)
: QWidget(parent)
{
    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(0);

    myCanvas = new OcctQtWidget(this);
    lay->addWidget(myCanvas);

    connect(myCanvas, &OcctQtWidget::initialized,
            this,     &OccViewer::occReady);
}

const Handle(AIS_InteractiveContext)& OccViewer::context() const
{ return myCanvas->context(); }

const Handle(V3d_View)& OccViewer::view() const
{ return myCanvas->view(); }

bool OccViewer::isReady() const
{ return myCanvas->isReady(); }

void OccViewer::fitAll()       { myCanvas->fitAll(); }
void OccViewer::setViewIso()   { myCanvas->setViewIso(); }
void OccViewer::setViewFront() { myCanvas->setViewFront(); }

void OccViewer::displayShape(const TopoDS_Shape& shape)
{
    auto ctx = myCanvas->context();
    if (ctx.IsNull()) return;

    clearHighlights();
    if (!myAisShape.IsNull()) {
        ctx->Remove(myAisShape, Standard_False);
        myAisShape.Nullify();
    }

    if (shape.IsNull()) return;

    myAisShape = new AIS_ColoredShape(shape);
    ctx->Display(myAisShape, AIS_Shaded, -1, Standard_False);
    myCanvas->fitAll();
}

void OccViewer::clear()
{
    auto ctx = myCanvas->context();
    if (ctx.IsNull()) return;
    clearHighlights();
    if (!myAisShape.IsNull()) {
        ctx->Remove(myAisShape, Standard_True);
        myAisShape.Nullify();
    }
    myCanvas->update();
}

void OccViewer::clearHighlights()
{
    auto ctx = myCanvas->context();
    myHighlightedEntityCount = 0;
    if (!myAisShape.IsNull()) {
        myAisShape->ClearCustomAspects();
        if (!ctx.IsNull())
            ctx->Redisplay(myAisShape, Standard_False);
    }
    for (auto& h : myHighlights) {
        if (!ctx.IsNull() && !h.IsNull())
            ctx->Remove(h, Standard_False);
    }
    myHighlights.clear();
    myCanvas->update();
}

void OccViewer::clearPmiLabels()
{
    auto ctx = myCanvas->context();
    if (ctx.IsNull()) return;
    for (auto& lbl : myPmiLabels) {
        if (!lbl.IsNull())
            ctx->Remove(lbl, Standard_False);
    }
    for (auto& lead : myPmiLeaders) {
        if (!lead.IsNull())
            ctx->Remove(lead, Standard_False);
    }
    myPmiLabels.clear();
    myPmiLeaders.clear();
    myCanvas->update();
}

void OccViewer::displayPmiLabels(const QVector<LabelSpec>& specs)
{
    auto ctx = myCanvas->context();
    if (ctx.IsNull()) return;

    clearPmiLabels();

    Quantity_Color yellow(1.0, 1.0, 0.0, Quantity_TOC_RGB);

    for (const LabelSpec& ls : specs) {
        // Text label at the offset position
        Handle(AIS_TextLabel) lbl = new AIS_TextLabel();
        lbl->SetText(TCollection_ExtendedString(ls.text.toStdWString().c_str()));
        lbl->SetPosition(ls.position);
        lbl->SetDisplayType(Aspect_TODT_SUBTITLE);
        lbl->SetColorSubTitle(Quantity_Color(0.15, 0.15, 0.15, Quantity_TOC_RGB));
        lbl->SetColor(yellow);
        lbl->SetHeight(14.0);
        lbl->SetZoomable(Standard_False);  // fixed screen-pixel size regardless of zoom
        lbl->SetFlipping(Standard_True);   // always face the camera
        ctx->Display(lbl, Standard_False);
        myPmiLabels.append(lbl);

        // Leader line from face centroid to label
        gp_Pnt tip  = ls.leaderTip;
        gp_Pnt root = ls.position;
        // Skip degenerate leader (centroid coincides with label)
        if (tip.Distance(root) > 1e-6) {
            BRepBuilderAPI_MakeEdge mkEdge(tip, root);
            if (mkEdge.IsDone()) {
                Handle(AIS_Shape) leader = new AIS_Shape(mkEdge.Edge());
                leader->SetColor(yellow);
                leader->SetWidth(1.5);
                ctx->Display(leader, AIS_WireFrame, -1, Standard_False);
                myPmiLeaders.append(leader);
            }
        }
    }

    if (!myPmiLabels.isEmpty())
        myCanvas->update();
}

void OccViewer::highlightFaces(const QStringList& uris,
                                const QMap<QString, TopoDS_Face>& registry)
{
    QMap<QString, TopoDS_Shape> shapes;
    for (auto it = registry.cbegin(); it != registry.cend(); ++it)
        shapes.insert(it.key(), it.value());
    highlightEntities(uris, shapes);
}

int OccViewer::highlightEntities(const QStringList& uris,
                                const QMap<QString, TopoDS_Shape>& registry)
{
    clearHighlights();
    auto ctx = myCanvas->context();
    if (ctx.IsNull() || myAisShape.IsNull()) return 0;

    const Quantity_Color red(1.0, 0.15, 0.1, Quantity_TOC_RGB);
    const Quantity_Color cyan(0.0, 1.0, 1.0, Quantity_TOC_RGB);
    QSet<QString> seen;
    TopTools_IndexedMapOfShape faces, edges;
    for (const QString& uri : uris) {
        if (seen.contains(uri)) continue;
        seen.insert(uri);
        const auto it = registry.constFind(uri);
        if (it == registry.cend() || it.value().IsNull()) continue;
        bool drawable = false;
        for (TopExp_Explorer face(it.value(), TopAbs_FACE); face.More(); face.Next()) {
            faces.Add(face.Current());
            drawable = true;
        }
        // Face boundaries retain the ordinary presentation. Explicit edge/wire
        // results (and loose edges in containers) get their own wire highlight.
        for (TopExp_Explorer edge(it.value(), TopAbs_EDGE, TopAbs_FACE);
             edge.More(); edge.Next()) {
            edges.Add(edge.Current());
            drawable = true;
        }
        if (drawable) ++myHighlightedEntityCount;
    }

    for (int i = 1; i <= faces.Extent(); ++i)
        myAisShape->SetCustomColor(faces(i), red);
    if (!faces.IsEmpty())
        ctx->Redisplay(myAisShape, Standard_False);

    for (int i = 1; i <= edges.Extent(); ++i) {
        Handle(AIS_Shape) ais = new AIS_Shape(edges(i));
        ais->SetColor(cyan);
        ais->SetWidth(4.0);
        // Top keeps depth testing against the existing model (unlike Topmost).
        // A small bias makes coincident source edges visible without moving them.
        ais->SetZLayer(Graphic3d_ZLayerId_Top);
        ais->SetPolygonOffsets(Aspect_POM_Line, -1.0f, -1.0f);
        ctx->Display(ais, AIS_WireFrame, -1, Standard_False);
        myHighlights.append(ais);
    }

    myCanvas->update();
    return myHighlightedEntityCount;
}
