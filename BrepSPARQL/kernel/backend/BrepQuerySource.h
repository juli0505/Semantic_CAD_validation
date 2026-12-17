#pragma once
#include <QString>
#include <QMap>
#include <QVector>
using SparqlRow=QMap<QString,QString>;
using SparqlResult=QVector<SparqlRow>;
// One construction algorithm; transports supply the same ontology query rows.
class BrepQuerySource {
public:
    virtual ~BrepQuerySource()=default;
    virtual SparqlResult query(const QString& sparql)=0;
    // Empty results and failed requests are distinct. Exception-based transports
    // may keep the default; error-returning transports must expose their last error.
    virtual QString lastQueryError() const { return {}; }
};
