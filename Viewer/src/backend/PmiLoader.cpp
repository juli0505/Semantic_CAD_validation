#include "backend/PmiLoader.h"
#include "backend/Rdf4jClient.h"

#include <QMap>
#include <QUrl>
#include <cmath>

static const QString NS_PMI  = "http://www.example.org/BrepPMIOnt/pmi#";
static const QString NS_BREP = "http://www.example.org/BrepPMIOnt/brep#";

static const QString PMI_PREFIX =
    "PREFIX pmi:  <" + NS_PMI  + ">\n"
    "PREFIX brep: <" + NS_BREP + ">\n";

// Resolve PMI target to actual brep:Face URIs via multi-hop path:
//   pmi:hasTarget → brep:Feature → brep:hasRelatedAspect → pmi:refersTo → brep:Face
// or directly if the target is already a brep:Face.
static const QString FACE_PATTERN =
    "{ ?ann pmi:hasTarget ?face . ?face a brep:Face . }\n"
    "UNION\n"
    "{ ?ann pmi:hasTarget/brep:hasRelatedAspect/pmi:refersTo ?face . }";

QString PmiLoader::encodeUri(const QString& raw) const
{
    return QString::fromLatin1(QUrl(raw, QUrl::TolerantMode).toEncoded());
}

void PmiLoader::load(Rdf4jClient& store, const QString& graphUri)
{
    _graphUri = graphUri;
    _entries.clear();
    loadGdt(store);
    loadDimSizes(store);
    loadDatums(store);
}

// ── GDT tolerances ────────────────────────────────────────────────────────────

void PmiLoader::loadGdt(Rdf4jClient& store)
{
    QString safe = encodeUri(_graphUri);
    QString sparql = PMI_PREFIX +
        "SELECT ?ann ?sym ?face ?val\n"
        "WHERE { GRAPH <" + safe + "> {\n"
        "  ?ann pmi:gdtSymbol ?sym .\n"
        + FACE_PATTERN +
        "  OPTIONAL {\n"
        "    ?ann pmi:hasToleranceMagnitude ?m .\n"
        "    ?m pmi:numericValue ?val .\n"
        "  }\n"
        "} }";

    // Accumulate per annotation URI so each PmiEntry covers all its faces
    QMap<QString, int> annIdx;   // annotation URI → index in _entries

    for (const auto& row : store.query(sparql)) {
        QString annUri  = row.value("ann");
        QString faceUri = row.value("face");
        QString symStr  = row.value("sym");
        QString valStr  = row.value("val");

        auto it = annIdx.find(annUri);
        if (it == annIdx.end()) {
            PmiEntry e;
            e.kind   = PmiEntry::Kind::GDT;
            e.uri    = annUri;
            e.symbol = symStr;
            if (!valStr.isEmpty()) e.value = valStr.toDouble();
            if (!faceUri.isEmpty()) e.faceUris.append(faceUri);
            annIdx[annUri] = _entries.size();
            _entries.append(e);
        } else {
            // Additional face for same annotation
            PmiEntry& e = _entries[it.value()];
            if (!faceUri.isEmpty() && !e.faceUris.contains(faceUri))
                e.faceUris.append(faceUri);
        }
    }
}

// ── Dimensional sizes ─────────────────────────────────────────────────────────

void PmiLoader::loadDimSizes(Rdf4jClient& store)
{
    QString safe = encodeUri(_graphUri);
    QString sparql = PMI_PREFIX +
        "SELECT ?ann ?face ?val ?qual\n"
        "WHERE { GRAPH <" + safe + "> {\n"
        "  ?ann a pmi:DimensionalSize ;\n"
        "       pmi:hasTarget ?target .\n"
        "  { BIND(?target AS ?face) . ?face a brep:Face . }\n"
        "  UNION\n"
        "  { ?target brep:hasRelatedAspect/pmi:refersTo ?face . }\n"
        "  OPTIONAL {\n"
        "    ?ann pmi:hasNominalValue ?m .\n"
        "    ?m pmi:numericValue ?val .\n"
        "  }\n"
        "  OPTIONAL { ?ann pmi:hasQualifier ?qual }\n"
        "} }";

    QMap<QString, int> annIdx;

    for (const auto& row : store.query(sparql)) {
        QString annUri  = row.value("ann");
        QString faceUri = row.value("face");
        QString valStr  = row.value("val");
        QString qual    = row.value("qual");

        auto it = annIdx.find(annUri);
        if (it == annIdx.end()) {
            PmiEntry e;
            e.kind  = PmiEntry::Kind::DimensionalSize;
            e.uri   = annUri;
            // Map qualifier string to Unicode prefix
            if (qual == "diameter" || qual == "DIAMETER")
                e.symbol = "\u2300";   // ⌀
            else if (qual == "radius" || qual == "RADIUS")
                e.symbol = "R";
            else
                e.symbol = qual.isEmpty() ? "\u25a1" : qual;
            if (!valStr.isEmpty()) e.value = valStr.toDouble();
            if (!faceUri.isEmpty()) e.faceUris.append(faceUri);
            annIdx[annUri] = _entries.size();
            _entries.append(e);
        } else {
            PmiEntry& e = _entries[it.value()];
            if (!faceUri.isEmpty() && !e.faceUris.contains(faceUri))
                e.faceUris.append(faceUri);
        }
    }
}

// ── Datum features ────────────────────────────────────────────────────────────

void PmiLoader::loadDatums(Rdf4jClient& store)
{
    QString safe = encodeUri(_graphUri);
    QString sparql = PMI_PREFIX +
        "SELECT ?ann ?label ?face\n"
        "WHERE { GRAPH <" + safe + "> {\n"
        "  ?ann a pmi:Datum ;\n"
        "       pmi:datumLabel ?label .\n"
        "  OPTIONAL {\n"
        "    { ?ann pmi:hasTarget ?face . ?face a brep:Face . }\n"
        "    UNION\n"
        "    { ?ann pmi:hasTarget/brep:hasRelatedAspect/pmi:refersTo ?face . }\n"
        "  }\n"
        "} }";

    QMap<QString, int> annIdx;

    for (const auto& row : store.query(sparql)) {
        QString annUri  = row.value("ann");
        QString label   = row.value("label");
        QString faceUri = row.value("face");

        auto it = annIdx.find(annUri);
        if (it == annIdx.end()) {
            PmiEntry e;
            e.kind   = PmiEntry::Kind::Datum;
            e.uri    = annUri;
            e.symbol = label;
            if (!faceUri.isEmpty()) e.faceUris.append(faceUri);
            annIdx[annUri] = _entries.size();
            _entries.append(e);
        } else {
            PmiEntry& e = _entries[it.value()];
            if (!faceUri.isEmpty() && !e.faceUris.contains(faceUri))
                e.faceUris.append(faceUri);
        }
    }
}
