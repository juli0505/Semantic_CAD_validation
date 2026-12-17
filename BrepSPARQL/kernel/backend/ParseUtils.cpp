#include "backend/ParseUtils.h"

namespace ParseUtils {

QStringList parseList(const QString& s)
{
    if (s.isEmpty()) return {};
    QString t = s.trimmed();
    if (t.startsWith('[')) t = t.mid(1);
    if (t.endsWith(']'))   t.chop(1);
    QStringList items = t.split(',');
    QStringList result;
    for (auto& item : items) {
        QString tok = item.trimmed().remove('\'').remove('"');
        if (!tok.isEmpty()) result << tok;
    }
    return result;
}

QVector<double> parseDoubles(const QString& s)
{
    QVector<double> out;
    for (const QString& t : parseList(s))
        out.append(t.toDouble());
    return out;
}

QVector<int> parseInts(const QString& s)
{
    QVector<int> out;
    for (const QString& t : parseList(s))
        out.append(t.toInt());
    return out;
}

bool parseBool(const QString& s)
{
    QString lo = s.toLower();
    return lo == "true" || lo == ".t." || lo == "1" || lo == "yes";
}

QString nsOf(const QString& uri)
{
    int idx = uri.lastIndexOf('#');
    return idx >= 0 ? uri.left(idx + 1) : QString();
}

} // namespace ParseUtils
