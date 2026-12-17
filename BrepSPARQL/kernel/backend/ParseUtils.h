#pragma once

// Pure string-parsing helpers for SPARQL result values (mirror brep_utils.py).
// No Qt widgets, no OCC — safe to unit test in isolation.

#include <QString>
#include <QStringList>
#include <QVector>

namespace ParseUtils {

// "['a', 'b']" or "[1.0, 2.0]" -> {"a", "b"} / {"1.0", "2.0"}. Strips
// brackets, quotes, and whitespace around each element.
QStringList parseList(const QString& s);

QVector<double> parseDoubles(const QString& s);
QVector<int>    parseInts(const QString& s);

// Accepts SPARQL/XSD boolean spellings: "true", ".t.", "1", "yes"
// (case-insensitive). Anything else, including empty, is false.
bool parseBool(const QString& s);

// Namespace prefix of a URI up to and including the last '#'.
// Returns empty string if there's no '#'.
QString nsOf(const QString& uri);

} // namespace ParseUtils
