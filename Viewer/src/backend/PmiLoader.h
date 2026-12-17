#pragma once

#include <QString>
#include <QStringList>
#include <QVector>
#include <limits>

class Rdf4jClient;

struct PmiEntry {
    enum class Kind { GDT, DimensionalSize, Datum };

    Kind        kind    = Kind::GDT;
    QString     uri;
    QString     symbol;     // GDT symbol ("⊕"), qualifier ("⌀"), or datum label ("A")
    double      value   = std::numeric_limits<double>::quiet_NaN();
    QStringList faceUris;   // brep:Face URIs (one annotation → 1..N faces)
};

using PmiEntryList = QVector<PmiEntry>;

class PmiLoader
{
public:
    PmiLoader() = default;

    void load(Rdf4jClient& store, const QString& graphUri);
    const PmiEntryList& entries() const { return _entries; }

private:
    QString encodeUri(const QString& raw) const;
    void loadGdt        (Rdf4jClient& store);
    void loadDimSizes   (Rdf4jClient& store);
    void loadDatums     (Rdf4jClient& store);

    QString      _graphUri;
    PmiEntryList _entries;
};
