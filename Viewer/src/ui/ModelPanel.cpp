#include "ui/ModelPanel.h"
#include "backend/Rdf4jClient.h"

#include <QLabel>
#include <QListWidget>
#include <QUrl>
#include <QVBoxLayout>

ModelPanel::ModelPanel(QWidget* parent)
: QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(4, 4, 4, 4);
    layout->setSpacing(4);

    auto* header = new QLabel("Models", this);
    header->setStyleSheet("font-weight: bold; font-size: 13px;");
    layout->addWidget(header);

    myList = new QListWidget(this);
    myList->setSelectionMode(QAbstractItemView::SingleSelection);
    myList->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    layout->addWidget(myList, 1);

    connect(myList, &QListWidget::itemClicked,
            this,   &ModelPanel::onItemClicked);
}

void ModelPanel::populate(Rdf4jClient* client)
{
    myList->clear();
    const QStringList uris = client->modelGraphs();
    for (const QString& uri : uris) {
        // Graph URIs are like http://…/part21#MODEL_NAME — name is the fragment
        int hashIdx = uri.lastIndexOf('#');
        QString segment = (hashIdx >= 0)
            ? uri.mid(hashIdx + 1)          // fragment after '#'
            : uri.split('/').last();         // fallback: last path segment
        if (segment.endsWith(".trig", Qt::CaseInsensitive))
            segment.chop(5);
        segment = QUrl::fromPercentEncoding(segment.toUtf8());

        auto* item = new QListWidgetItem(segment, myList);
        item->setData(Qt::UserRole, uri);
    }
    if (myList->count()) {
        myList->setCurrentRow(0);
        onItemClicked(myList->currentItem());
    }
}

void ModelPanel::onItemClicked(QListWidgetItem* item)
{
    emit graphSelected(item->data(Qt::UserRole).toString());
}
