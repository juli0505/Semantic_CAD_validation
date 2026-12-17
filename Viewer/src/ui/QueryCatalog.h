#pragma once
#include <QString>
#include <QVector>

struct QueryPreset {
    QString id,label,description,query,category;
    bool requiresFunctions=false;
};
class QueryCatalog {
public:
    static QVector<QueryPreset> load(const QString& file,QString* error=nullptr);
    static QString forGraph(const QString& query,const QString& graph,QString* error=nullptr);
};
