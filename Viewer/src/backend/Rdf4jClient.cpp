#include "backend/Rdf4jClient.h"

#include <QEventLoop>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QUrl>
#include <QDebug>
#include <QSet>
#include <QTimer>

Rdf4jClient::Rdf4jClient(const QString& url, QObject* parent)
: QObject(parent), mUrl(url), mNam(new QNetworkAccessManager(this))
{}

ParsedSparqlResult Rdf4jClient::parseSelectResponse(const QByteArray& bytes)
{
    ParsedSparqlResult parsed;QJsonParseError error;auto doc=QJsonDocument::fromJson(bytes,&error);
    if(error.error!=QJsonParseError::NoError||!doc.isObject()||!doc.object().value("head").toObject().value("vars").isArray()||!doc.object().value("results").toObject().value("bindings").isArray()){
        parsed.error="Expected a SPARQL SELECT JSON response";return parsed;
    }
    auto root=doc.object();QSet<QString> uriValues;
    for(auto v:root.value("head").toObject().value("vars").toArray())parsed.columns.append(v.toString());
    for(auto v:root.value("results").toObject().value("bindings").toArray()){
        SparqlRow row; QStringList bound, iris; auto binding = v.toObject();
        for(const auto& column:parsed.columns){auto term=binding.value(column).toObject();row[column]=term.value("value").toString();if(binding.contains(column))bound.append(column);if(term.value("type").toString()=="uri"){uriValues.insert(row[column]);iris.append(column);}}
        parsed.rows.append(row);parsed.boundColumns.append(bound);parsed.uriColumns.append(iris);
    }
    parsed.uriBindings=uriValues.values();parsed.uriBindings.sort();return parsed;
}
SparqlResult Rdf4jClient::query(const QString& sparql)
{
    mLastError.clear();mLastColumns.clear();mLastUriBindings.clear();mLastBoundColumns.clear();mLastUriColumns.clear();
    QByteArray body="query="+QUrl::toPercentEncoding(sparql);QNetworkRequest req{QUrl(mUrl)};
    req.setHeader(QNetworkRequest::ContentTypeHeader,"application/x-www-form-urlencoded");req.setRawHeader("Accept","application/sparql-results+json");
    QNetworkReply* reply=mNam->post(req,body);QEventLoop loop;QTimer deadline;deadline.setSingleShot(true);
    bool expired=false;QObject::connect(&deadline,&QTimer::timeout,&loop,[&]{expired=true;reply->abort();});
    QObject::connect(reply,&QNetworkReply::finished,&loop,&QEventLoop::quit);
    bool ok=false;int timeout=qEnvironmentVariableIntValue("CADVAL_QUERY_TIMEOUT_MS",&ok);if (ok && timeout > 0) deadline.start(timeout);
    // Do not allow model switches during this synchronous request.
    loop.exec(QEventLoop::ExcludeUserInputEvents);deadline.stop();
    auto bytes=reply->readAll();
    if(reply->error()!=QNetworkReply::NoError){mLastError=expired?"SPARQL request timed out":QString("HTTP %1: %2").arg(reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt()).arg(reply->errorString());if(!bytes.isEmpty())mLastError+="\n"+QString::fromUtf8(bytes.left(1000));qWarning()<<mLastError;reply->deleteLater();return {};}
    reply->deleteLater();auto parsed=parseSelectResponse(bytes);mLastError=parsed.error;mLastColumns=parsed.columns;mLastUriColumns=parsed.uriColumns;mLastUriBindings=parsed.uriBindings;mLastBoundColumns=parsed.boundColumns;return parsed.rows;
}

QStringList Rdf4jClient::namedGraphs()
{
    auto rows = query("SELECT DISTINCT ?g WHERE { GRAPH ?g { ?s ?p ?o } }");
    QStringList out;
    for (auto& row : rows) out << row["g"];
    return out;
}

QStringList Rdf4jClient::modelGraphs()
{
    auto rows = query(
        "PREFIX brep: <http://www.example.org/BrepPMIOnt/brep#>\n"
        "SELECT DISTINCT ?g WHERE { GRAPH ?g { VALUES ?t { brep:ClosedShell brep:OpenShell } "
        "?s a ?t } } ORDER BY ?g");
    QStringList out;
    for (auto& row : rows) {
        qDebug() << "Rdf4jClient::modelGraphs URI:" << row["g"];
        out << row["g"];
    }
    return out;
}
