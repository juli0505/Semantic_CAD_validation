#include "ui/PmiPanel.h"
#include "backend/Rdf4jClient.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GeomLProp_SLProps.hxx>
#include <GProp_GProps.hxx>
#include <TopAbs_Orientation.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <QCheckBox>
#include <QLabel>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

#include <cmath>

// ── Constructor ───────────────────────────────────────────────────────────────

PmiPanel::PmiPanel(QWidget* parent) : QWidget(parent)
{
    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(4, 4, 4, 4);
    lay->setSpacing(4);

    auto* header = new QLabel("PMI", this);
    header->setStyleSheet("font-weight: bold; font-size: 13px;");
    lay->addWidget(header);

    myTree = new QTreeWidget(this);
    myTree->setHeaderLabels({"Symbol", "Value", "Faces"});
    myTree->setColumnWidth(0, 80);
    myTree->setColumnWidth(1, 70);
    myTree->setSelectionMode(QAbstractItemView::SingleSelection);
    myTree->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    lay->addWidget(myTree, 1);

    myShowCb = new QCheckBox("Show 3D Labels", this);
    lay->addWidget(myShowCb);

    connect(myTree, &QTreeWidget::itemClicked,
            this,   &PmiPanel::onItemClicked);
    connect(myShowCb, &QCheckBox::toggled,
            this,     &PmiPanel::onShowLabels);
}

// ── Public API ────────────────────────────────────────────────────────────────

void PmiPanel::load(Rdf4jClient* client,
                    const QString& graphUri,
                    const QMap<QString, TopoDS_Face>* faceRegistry)
{
    myFaceReg = faceRegistry;
    myShowCb->setChecked(false);
    emit labelsCleared();

    myLoader.load(*client, graphUri);

    myTree->clear();

    auto* gdtCat = categoryItem("GD&T Tolerances");
    auto* dimCat = categoryItem("Dimensional Sizes");
    auto* datCat = categoryItem("Datums");

    for (const PmiEntry& e : myLoader.entries()) {
        QString valStr = std::isnan(e.value) ? ""
                       : QString::number(e.value, 'f', 3);

        // Compact face count/IDs for display
        QString faceCol;
        if (!e.faceUris.isEmpty()) {
            if (e.faceUris.size() == 1) {
                const QString& uri = e.faceUris.first();
                int h = uri.lastIndexOf('#');
                faceCol = (h >= 0) ? uri.mid(h + 1) : uri.split('/').last();
            } else {
                faceCol = QString("%1 faces").arg(e.faceUris.size());
            }
        }

        auto* item = new QTreeWidgetItem(QStringList{e.symbol, valStr, faceCol});
        item->setData(0, Qt::UserRole, e.uri);
        // Store face URI list as QStringList in UserRole+1
        item->setData(0, Qt::UserRole + 1, e.faceUris);
        item->setToolTip(0, e.uri);
        item->setToolTip(2, e.faceUris.join(", "));

        switch (e.kind) {
            case PmiEntry::Kind::GDT:            gdtCat->addChild(item); break;
            case PmiEntry::Kind::DimensionalSize: dimCat->addChild(item); break;
            case PmiEntry::Kind::Datum:           datCat->addChild(item); break;
        }
    }

    auto cleanCat = [&](QTreeWidgetItem* cat) {
        if (cat->childCount() == 0)
            delete myTree->invisibleRootItem()->takeChild(
                myTree->invisibleRootItem()->indexOfChild(cat));
        else
            cat->setExpanded(true);
    };
    cleanCat(gdtCat);
    cleanCat(dimCat);
    cleanCat(datCat);
}

void PmiPanel::clear()
{
    myTree->clear();
    myFaceReg = nullptr;
    myShowCb->setChecked(false);
    emit labelsCleared();
}

// ── Private helpers ───────────────────────────────────────────────────────────

QTreeWidgetItem* PmiPanel::categoryItem(const QString& name)
{
    auto* item = new QTreeWidgetItem(myTree, QStringList{name});
    QFont f = item->font(0);
    f.setBold(true);
    item->setFont(0, f);
    item->setFlags(item->flags() & ~Qt::ItemIsSelectable);
    return item;
}

gp_Pnt PmiPanel::faceCentroid(const TopoDS_Face& face) const
{
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    return props.CentreOfMass();
}

gp_Vec PmiPanel::faceNormal(const TopoDS_Face& face) const
{
    BRepAdaptor_Surface surf(face, Standard_False);
    double u = (surf.FirstUParameter() + surf.LastUParameter()) * 0.5;
    double v = (surf.FirstVParameter() + surf.LastVParameter()) * 0.5;
    GeomLProp_SLProps props(surf.Surface().Surface(), u, v, 1, 1e-6);
    if (!props.IsNormalDefined())
        return gp_Vec(0, 0, 1);
    gp_Dir n = props.Normal();
    if (face.Orientation() == TopAbs_REVERSED)
        return gp_Vec(-n.X(), -n.Y(), -n.Z());
    return gp_Vec(n.X(), n.Y(), n.Z());
}

// ── Slots ─────────────────────────────────────────────────────────────────────

void PmiPanel::onItemClicked(QTreeWidgetItem* item, int)
{
    QStringList faceUris = item->data(0, Qt::UserRole + 1).toStringList();
    if (!faceUris.isEmpty())
        emit faceHighlightRequested(faceUris);
}

void PmiPanel::onShowLabels(bool checked)
{
    if (!checked) {
        emit labelsCleared();
        return;
    }
    if (!myFaceReg) return;

    QVector<LabelSpec> specs;
    for (const PmiEntry& e : myLoader.entries()) {
        if (e.faceUris.isEmpty()) continue;

        // Average centroid and normal over all resolved faces
        gp_Pnt centroid(0, 0, 0);
        gp_Vec avgNormal(0, 0, 0);
        double totalArea = 0.0;
        int resolved = 0;
        for (const QString& uri : e.faceUris) {
            auto it = myFaceReg->find(uri);
            if (it == myFaceReg->end()) continue;
            const TopoDS_Face& face = it.value();

            GProp_GProps gprops;
            BRepGProp::SurfaceProperties(face, gprops);
            double area = gprops.Mass();
            gp_Pnt c    = gprops.CentreOfMass();

            centroid.SetX(centroid.X() + c.X());
            centroid.SetY(centroid.Y() + c.Y());
            centroid.SetZ(centroid.Z() + c.Z());

            gp_Vec n = faceNormal(face);
            avgNormal += n;
            totalArea += area;
            ++resolved;
        }
        if (resolved == 0) continue;

        centroid.SetX(centroid.X() / resolved);
        centroid.SetY(centroid.Y() / resolved);
        centroid.SetZ(centroid.Z() / resolved);

        // Normalize average normal; fall back to +Z if degenerate
        double nlen = avgNormal.Magnitude();
        if (nlen < 1e-6)
            avgNormal = gp_Vec(0, 0, 1);
        else
            avgNormal /= nlen;

        // Offset label along normal; scale with face size
        double offset = std::sqrt(std::max(totalArea / resolved, 1.0)) * 1.5;
        gp_Pnt labelPos = centroid.Translated(avgNormal * offset);

        LabelSpec ls;
        ls.uri       = e.uri;
        ls.leaderTip = centroid;
        ls.position  = labelPos;
        QString valStr = std::isnan(e.value) ? "" : QString::number(e.value, 'f', 3);
        ls.text = e.symbol + (valStr.isEmpty() ? "" : " " + valStr);
        specs.append(ls);
    }

    emit labelsRequested(specs);
}
