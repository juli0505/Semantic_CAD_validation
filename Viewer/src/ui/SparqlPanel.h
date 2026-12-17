#pragma once
#include <QWidget>
#include <QStringList>
#include "backend/Rdf4jClient.h"
#include "QueryCatalog.h"
class QComboBox;class QPlainTextEdit;class QPushButton;class QTableWidget;class QLabel;
class SparqlPanel:public QWidget {
 Q_OBJECT
public:
 explicit SparqlPanel(QWidget* parent=nullptr);
 void setClient(Rdf4jClient* client);
 void setGraphUri(const QString& uri);
signals:
 void entitiesHighlighted(QStringList uris);
private slots:
 void onPresetChanged(int index);
 void onRunClicked();
private:
 void populateResults(const SparqlResult& rows);
 void loadCatalog(const QString& path);
 QComboBox* myPresets=nullptr;QPlainTextEdit* myEditor=nullptr;QPushButton* myRunBtn=nullptr;
 QTableWidget* myTable=nullptr;QLabel* myDescription=nullptr;QLabel* myStatus=nullptr;
 Rdf4jClient* myClient=nullptr;QString myGraphUri;QVector<QueryPreset> myQueries;
};
