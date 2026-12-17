#include "SparqlPanel.h"
#include <QComboBox>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QFileDialog>
#include <QFile>
#include <QHBoxLayout>
#include <QVBoxLayout>

SparqlPanel::SparqlPanel(QWidget* parent):QWidget(parent)
{
 auto* layout=new QVBoxLayout(this);layout->setContentsMargins(4,4,4,4);
 myPresets=new QComboBox(this);myPresets->setObjectName("queryPresets");myPresets->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);myPresets->setMinimumContentsLength(20);layout->addWidget(myPresets);
 myDescription=new QLabel(this);myDescription->setTextFormat(Qt::PlainText);myDescription->setWordWrap(true);layout->addWidget(myDescription);
 myEditor=new QPlainTextEdit(this);myEditor->setObjectName("queryEditor");myEditor->setFont(QFont("DejaVu Sans Mono",9));myEditor->setMinimumHeight(130);myEditor->setMaximumHeight(300);layout->addWidget(myEditor);
 auto* buttons=new QHBoxLayout();myRunBtn=new QPushButton("Run",this);myRunBtn->setObjectName("runQuery");myRunBtn->setEnabled(false);buttons->addWidget(myRunBtn);
 auto* reset=new QPushButton("Reset query",this);
 reset->setObjectName("resetQuery");
 connect(reset,&QPushButton::clicked,this,[this]{ onPresetChanged(myPresets->currentIndex()); });
 buttons->addWidget(reset);
 auto* clear=new QPushButton("Clear marks",this);clear->setObjectName("clearQueryMarks");buttons->addWidget(clear);layout->addLayout(buttons);
 auto* imports=new QHBoxLayout();auto* load=new QPushButton("Load .rq",this);auto* catalog=new QPushButton("Load catalog",this);imports->addWidget(load);imports->addWidget(catalog);layout->addLayout(imports);
 myStatus=new QLabel(this);myStatus->setObjectName("queryStatus");myStatus->setTextFormat(Qt::PlainText);myStatus->setWordWrap(true);layout->addWidget(myStatus);
 myTable=new QTableWidget(this);myTable->setObjectName("queryResults");myTable->setEditTriggers(QAbstractItemView::NoEditTriggers);myTable->setSelectionBehavior(QAbstractItemView::SelectRows);myTable->horizontalHeader()->setStretchLastSection(true);myTable->horizontalHeader()->setMaximumSectionSize(260);layout->addWidget(myTable,1);
 myTable->setSelectionMode(QAbstractItemView::SingleSelection);
 connect(myTable, &QTableWidget::itemSelectionChanged, this, [this] {
     QStringList iris;
     for (const auto* item : myTable->selectedItems())
         if (item->data(Qt::UserRole + 1).toBool())
             iris.append(item->data(Qt::UserRole).toString());
     emit entitiesHighlighted(iris);
 });
 connect(myPresets,QOverload<int>::of(&QComboBox::currentIndexChanged),this,&SparqlPanel::onPresetChanged);
 connect(myRunBtn,&QPushButton::clicked,this,&SparqlPanel::onRunClicked);
 connect(clear,&QPushButton::clicked,this,[this]{emit entitiesHighlighted({});myStatus->setText("Marks cleared; result rows retained.");});
 connect(load,&QPushButton::clicked,this,[this]{auto file=QFileDialog::getOpenFileName(this,"Load SPARQL query",{},"SPARQL (*.rq *.sparql);;All files (*)");if(file.isEmpty())return;QFile input(file);if(!input.open(QIODevice::ReadOnly)){myStatus->setText("Cannot read query file");return;}QString error;auto text=QueryCatalog::forGraph(QString::fromUtf8(input.readAll()),myGraphUri,&error);if(!error.isEmpty()){myStatus->setText(error);return;}myEditor->setPlainText(text);myDescription->setText("External SELECT query. Every returned canonical face/edge IRI is marked.");});
 connect(catalog,&QPushButton::clicked,this,[this]{auto path=QFileDialog::getOpenFileName(this,"Load query catalog",{},"Catalog (*.json)");if(!path.isEmpty())loadCatalog(path);});
 loadCatalog(qEnvironmentVariable("CADVAL_QUERY_CATALOG",":/tube-queries/catalog.json"));
}
void SparqlPanel::loadCatalog(const QString& path)
{
 QString error;auto tube=QueryCatalog::load(path,&error);if(!error.isEmpty()){myStatus->setText(error);if(!myQueries.isEmpty())return;}
 const QString prefix="PREFIX brep: <http://www.example.org/BrepPMIOnt/brep#>\n";
 myQueries=tube;
 myQueries.append({"custom","Custom SELECT","Edit or load a SELECT query. All returned face and edge IRI bindings are marked.",prefix+"SELECT DISTINCT ?face WHERE { GRAPH <{{GRAPH}}> { ?face a brep:Face } }","custom",false});
 myPresets->blockSignals(true);myPresets->clear();for(const auto& q:myQueries){myPresets->addItem(q.label);myPresets->setItemData(myPresets->count()-1,q.description,Qt::ToolTipRole);}myPresets->blockSignals(false);onPresetChanged(0);
}
void SparqlPanel::setClient(Rdf4jClient* client){myClient=client;myRunBtn->setEnabled(myClient&&!myGraphUri.isEmpty());}
void SparqlPanel::setGraphUri(const QString& uri){myGraphUri=uri;myTable->clear();myTable->setRowCount(0);myTable->setColumnCount(0);emit entitiesHighlighted({});myStatus->setText("Results cleared for the selected model.");myRunBtn->setEnabled(myClient&&!uri.isEmpty());onPresetChanged(myPresets->currentIndex());}
void SparqlPanel::onPresetChanged(int index)
{
 if(index<0||index>=myQueries.size())return;myTable->clear();myTable->setRowCount(0);myTable->setColumnCount(0);emit entitiesHighlighted({});myStatus->clear();const auto& preset=myQueries[index];myDescription->setText(preset.description);
 QString error;QString text=QueryCatalog::forGraph(preset.query,myGraphUri,&error);myEditor->setPlainText(error.isEmpty()?text:preset.query);
}
void SparqlPanel::onRunClicked()
{
 if(!myClient)return;myRunBtn->setEnabled(false);emit entitiesHighlighted({});myStatus->setText("Executing SELECT query...");auto rows=myClient->query(myEditor->toPlainText());const QString error=myClient->lastError();const QStringList returnedUris=myClient->lastUriBindings();populateResults(rows);
 if(!error.isEmpty()){myStatus->setText("Query failed: "+error);emit entitiesHighlighted({});}
 else{emit entitiesHighlighted(returnedUris);myStatus->setText(QString("%1 rows").arg(rows.size()));}
 myRunBtn->setEnabled(myClient&&!myGraphUri.isEmpty());
}
void SparqlPanel::populateResults(const SparqlResult& rows)
{
 myTable->clear();QStringList columns=myClient?myClient->lastColumns():QStringList{};for(const auto& r:rows)for(const auto& key:r.keys())if(!columns.contains(key))columns.append(key);
 myTable->setColumnCount(columns.size());myTable->setHorizontalHeaderLabels(columns);myTable->setRowCount(rows.size());
 for (int r = 0; r < rows.size(); ++r) {
     for (int c = 0; c < columns.size(); ++c) {
         const auto value = rows[r].value(columns[c]);
         const bool bound = myClient && myClient->lastBoundColumns().value(r).contains(columns[c]);
         QString display = bound ? value : "[unbound]";
         if (bound && value.isEmpty()) display = "\"\"";
         const bool isIri = bound && myClient->lastUriColumns().at(r).contains(columns[c]);
         if (isIri) {
             display = value.section('#', -1);
             if (display.size() > 24) display = display.left(9) + "..." + display.right(8);
         }
         auto* item = new QTableWidgetItem(display);
         item->setData(Qt::UserRole, value);
         item->setData(Qt::UserRole + 1, isIri);
         item->setToolTip(value);
         myTable->setItem(r,c,item);
     }
 }
 myTable->resizeColumnsToContents();
}
