#include "QueryCatalog.h"
#include <QFile>
#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QSet>
#include <QUrl>

QVector<QueryPreset> QueryCatalog::load(const QString& file,QString* error)
{
    if(error)error->clear();QFile input(file);
    auto fail=[&](const QString& message){if(error)*error=message;return QVector<QueryPreset>{};};
    if(!input.open(QIODevice::ReadOnly))return fail("Cannot read query catalog: "+file);
    QJsonParseError parse;auto doc=QJsonDocument::fromJson(input.readAll(),&parse);
    if(parse.error!=QJsonParseError::NoError||!doc.isObject()||doc.object().value("version").toInt()!=1||!doc.object().value("queries").isArray())return fail("Invalid query catalog: "+file);
    QVector<QueryPreset> out;QSet<QString> ids;
    for(const auto& item:doc.object().value("queries").toArray()){
        auto row=item.toObject();QueryPreset p;p.id=row.value("id").toString();p.label=row.value("label").toString();p.description=row.value("description").toString();p.category=row.value("category").toString();p.requiresFunctions=row.value("requiresFunctions").toBool();
        QString relative=row.value("file").toString();
        if(p.id.isEmpty()||p.label.isEmpty()||ids.contains(p.id)||relative.isEmpty()||QDir::isAbsolutePath(relative)||relative.split('/').contains(".."))return fail("Invalid or duplicate catalog entry");
        QFile query(QFileInfo(file).dir().filePath(relative));if(!query.open(QIODevice::ReadOnly))return fail("Cannot read query: "+query.fileName());p.query=QString::fromUtf8(query.readAll());
        if(!p.query.contains("{{GRAPH}}"))return fail("Query has no graph placeholder: "+relative);
        ids.insert(p.id);out.append(p);
    }
    return out;
}
QString QueryCatalog::forGraph(const QString& query,const QString& graph,QString* error)
{
    if(error)error->clear();QUrl iri(graph,QUrl::StrictMode);bool safe=!graph.isEmpty()&&iri.isValid()&&!iri.isRelative();
    for(QChar c:graph)if(c.unicode()<=0x20||QString("<>\"{}|^`\\").contains(c))safe=false;
    if(!safe){if(error)*error="Select a model with a valid absolute graph IRI first.";return {};}
    // Preserve RDF IRI identity, including percent escapes and Unicode; no URL re-encoding.
    QString out=query;return out.replace("{{GRAPH}}",graph);
}
