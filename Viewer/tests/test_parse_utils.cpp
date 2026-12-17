#include <QtTest/QtTest>

#include "backend/ParseUtils.h"

using namespace ParseUtils;

class TestParseUtils : public QObject
{
    Q_OBJECT

private slots:
    // ── parseList ────────────────────────────────────────────────────────────
    void parseList_empty()
    {
        QCOMPARE(parseList(""), QStringList{});
    }

    void parseList_bracketedQuotedStrings()
    {
        QCOMPARE(parseList("['a', 'b', 'c']"), QStringList({"a", "b", "c"}));
    }

    void parseList_doubleQuotes()
    {
        QCOMPARE(parseList("[\"x\", \"y\"]"), QStringList({"x", "y"}));
    }

    void parseList_noBrackets()
    {
        QCOMPARE(parseList("1, 2, 3"), QStringList({"1", "2", "3"}));
    }

    void parseList_singleElement()
    {
        QCOMPARE(parseList("['only']"), QStringList({"only"}));
    }

    void parseList_extraWhitespace()
    {
        QCOMPARE(parseList("[ 'a' ,  'b' ]"), QStringList({"a", "b"}));
    }

    void parseList_emptyElementsDropped()
    {
        // A trailing comma or doubled comma must not produce an empty token.
        QCOMPARE(parseList("['a', , 'b',]"), QStringList({"a", "b"}));
    }

    // ── parseDoubles ─────────────────────────────────────────────────────────
    void parseDoubles_basic()
    {
        QVector<double> got = parseDoubles("[1.5, -2.25, 0.0]");
        QCOMPARE(got.size(), 3);
        QCOMPARE(got[0], 1.5);
        QCOMPARE(got[1], -2.25);
        QCOMPARE(got[2], 0.0);
    }

    void parseDoubles_scientificNotation()
    {
        // STEP/RDF4J commonly emits values like 7.5E-1.
        QVector<double> got = parseDoubles("[7.5E-1, 1.25E0]");
        QCOMPARE(got.size(), 2);
        QCOMPARE(got[0], 0.75);
        QCOMPARE(got[1], 1.25);
    }

    void parseDoubles_empty()
    {
        QCOMPARE(parseDoubles("").size(), 0);
    }

    // ── parseInts ────────────────────────────────────────────────────────────
    void parseInts_basic()
    {
        QVector<int> got = parseInts("[1, 2, 3]");
        QCOMPARE(got, QVector<int>({1, 2, 3}));
    }

    void parseInts_negative()
    {
        QVector<int> got = parseInts("[-5, 0, 5]");
        QCOMPARE(got, QVector<int>({-5, 0, 5}));
    }

    // ── parseBool ────────────────────────────────────────────────────────────
    void parseBool_trueVariants()
    {
        QVERIFY(parseBool("true"));
        QVERIFY(parseBool("TRUE"));
        QVERIFY(parseBool(".T."));
        QVERIFY(parseBool("1"));
        QVERIFY(parseBool("yes"));
        QVERIFY(parseBool("Yes"));
    }

    void parseBool_falseVariants()
    {
        QVERIFY(!parseBool("false"));
        QVERIFY(!parseBool(".F."));
        QVERIFY(!parseBool("0"));
        QVERIFY(!parseBool("no"));
        QVERIFY(!parseBool(""));
        QVERIFY(!parseBool("garbage"));
    }

    // ── nsOf ─────────────────────────────────────────────────────────────────
    void nsOf_withFragment()
    {
        QCOMPARE(nsOf("http://example.org/testdata/part21#Foo"),
                 QString("http://example.org/testdata/part21#"));
    }

    void nsOf_noFragment()
    {
        QCOMPARE(nsOf("http://example.org/testdata/part21"), QString());
    }

    void nsOf_multipleHashes_usesLast()
    {
        // Graph names can legitimately contain '#'-adjacent text; nsOf must
        // split at the LAST '#' so the local name never itself contains one.
        QCOMPARE(nsOf("http://example.org#a#b"), QString("http://example.org#a#"));
    }
};

QTEST_APPLESS_MAIN(TestParseUtils)
#include "test_parse_utils.moc"
