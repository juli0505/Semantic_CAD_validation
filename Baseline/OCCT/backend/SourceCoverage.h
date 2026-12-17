#pragma once
#include "BrepQuerySource.h"
#include <QJsonObject>
#include <QJsonArray>
#include <QSet>

// A source/reference and native-binding ledger, not a geometry certificate.
class SourceCoverage {
public:
    void capture(const SparqlResult& inventory, const SparqlResult& references);
    QJsonObject assess(const QSet<QString>& available, const QJsonArray& unavailable,
                       const QMap<QString,QStringList>& interpreted = {}) const;
private:
    struct Link { QString owner, relation, target; int occurrence = -1; };
    QMap<QString,QSet<QString>> types;
    QVector<Link> links;
    QSet<QString> referenced;
    QJsonArray structureIssues;
};
