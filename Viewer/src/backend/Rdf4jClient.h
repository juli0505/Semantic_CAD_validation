#pragma once

#include <QObject>
#include "backend/BrepQuerySource.h"
#include <QString>
#include <QVector>
#include <QMap>

using SparqlRow    = QMap<QString, QString>;
using SparqlResult = QVector<SparqlRow>;

struct ParsedSparqlResult {
    SparqlResult rows;
    QStringList columns,uriBindings;
    QVector<QStringList> boundColumns, uriColumns;
    QString error;
};

class QNetworkAccessManager;

class Rdf4jClient : public QObject, public BrepQuerySource
{
    Q_OBJECT
public:
    explicit Rdf4jClient(const QString& url, QObject* parent = nullptr);

    QString     url() const { return mUrl; }
    void        setUrl(const QString& url) { mUrl = url; }

    SparqlResult query(const QString& sparql) override;
    const QString& lastError() const { return mLastError; }
    QString lastQueryError() const override { return mLastError; }
    const QStringList& lastColumns() const { return mLastColumns; }
    const QStringList& lastUriBindings() const { return mLastUriBindings; }
    const QVector<QStringList>& lastBoundColumns() const { return mLastBoundColumns; }
    const QVector<QStringList>& lastUriColumns() const { return mLastUriColumns; }
    static ParsedSparqlResult parseSelectResponse(const QByteArray& json);
    QStringList  namedGraphs();
    QStringList  modelGraphs();

private:
    QString                mUrl;
    QNetworkAccessManager* mNam;
    QString mLastError;
    QStringList mLastColumns,mLastUriBindings;
    QVector<QStringList> mLastBoundColumns, mLastUriColumns;
};
