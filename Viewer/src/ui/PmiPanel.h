#pragma once

#include <QMap>
#include <QString>
#include <QStringList>
#include <QWidget>
#include <gp_Pnt.hxx>
#include <TopoDS_Face.hxx>

#include "backend/PmiLoader.h"

class QCheckBox;
class QPushButton;
class QTreeWidget;
class QTreeWidgetItem;
class Rdf4jClient;

struct LabelSpec {
    QString uri;
    gp_Pnt  position;   // offset label anchor (above face)
    gp_Pnt  leaderTip;  // face centroid (arrow tip)
    QString text;
};

class PmiPanel : public QWidget
{
    Q_OBJECT

public:
    explicit PmiPanel(QWidget* parent = nullptr);

    void load(Rdf4jClient* client,
              const QString& graphUri,
              const QMap<QString, TopoDS_Face>* faceRegistry);
    void clear();

signals:
    void faceHighlightRequested(QStringList faceUris);
    void labelsRequested(QVector<LabelSpec> labels);
    void labelsCleared();

private slots:
    void onItemClicked(QTreeWidgetItem* item, int col);
    void onShowLabels(bool checked);

private:
    QTreeWidgetItem* categoryItem(const QString& name);
    gp_Pnt           faceCentroid(const TopoDS_Face& face) const;
    gp_Vec           faceNormal  (const TopoDS_Face& face) const;

    QTreeWidget* myTree   = nullptr;
    QCheckBox*   myShowCb = nullptr;

    PmiLoader                        myLoader;
    const QMap<QString, TopoDS_Face>* myFaceReg = nullptr;
};
