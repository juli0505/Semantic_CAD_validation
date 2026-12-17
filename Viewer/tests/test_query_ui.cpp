#include <QtTest>
#include <QTcpServer>
#include <QTcpSocket>
#include <QHostAddress>
#include <QSignalSpy>
#include <QComboBox>
#include <QPushButton>
#include <QTableWidget>
#include <QLabel>
#include <QPlainTextEdit>
#include "ui/QueryCatalog.h"
#include "ui/SparqlPanel.h"
#include "backend/BrepLoader.h"

class QueryUiTests:public QObject {
 Q_OBJECT
private slots:
 void geometryQueryFailureIsNotAnEmptyGraph(){
  QTcpServer server;QVERIFY(server.listen(QHostAddress::LocalHost));int request=0;
  connect(&server,&QTcpServer::newConnection,&server,[&]{auto* socket=server.nextPendingConnection();connect(socket,&QTcpSocket::readyRead,socket,[&,socket]{
   socket->readAll();const bool fail=request++>0;
   const QByteArray body=fail?QByteArray("injected unavailable repository"):QByteArray(R"({"head":{"vars":[]},"results":{"bindings":[]}})");
   socket->write("HTTP/1.1 "+QByteArray(fail?"503 Service Unavailable":"200 OK")+"\r\nContent-Type: application/sparql-results+json\r\nContent-Length: "+QByteArray::number(body.size())+"\r\nConnection: close\r\n\r\n"+body);socket->disconnectFromHost();
  });});
  Rdf4jClient client(QString("http://127.0.0.1:%1/query").arg(server.serverPort()));
  QVERIFY(client.query("SELECT ?x WHERE { FILTER(false) }").isEmpty());QVERIFY(client.lastQueryError().isEmpty());
  QTest::ignoreMessage(QtWarningMsg,QRegularExpression(".*HTTP 503:.*",QRegularExpression::DotMatchesEverythingOption));
  BrepLoader loader;bool rejected=false;
  try{loader.load(client,"http://example.org/failure#model");}catch(const std::exception& e){rejected=QString(e.what()).contains("GeometryQueryFailed:")&&QString(e.what()).contains("503");}
  QVERIFY(rejected);QCOMPARE(request,2);QCOMPARE(loader.builtFaceCount(),0);
 }
 void resetUsesCurrentGraph(){
  SparqlPanel panel;
  panel.setGraphUri("urn:test:part");
  auto* editor=panel.findChild<QPlainTextEdit*>("queryEditor");
  auto* reset=panel.findChild<QPushButton*>("resetQuery");
  QVERIFY(editor && reset);
  const auto original=editor->toPlainText();
  QVERIFY(original.contains("<urn:test:part>"));
  editor->setPlainText("SELECT ?x WHERE {}");
  reset->click();
  QCOMPARE(editor->toPlainText(), original);
 }
 void catalogAndGraphIdentity(){
  QString error;auto list=QueryCatalog::load(":/tube-queries/catalog.json",&error);QVERIFY2(error.isEmpty(),qPrintable(error));QCOMPARE(list.size(),4);
  QCOMPARE(list[0].id,QString("tubes"));QCOMPARE(list[1].id,QString("holes"));QCOMPARE(list[2].id,QString("violations"));QCOMPARE(list[3].id,QString("parallel"));
  QString graph="https://example.org/a%20b#Größe";
  for(auto p:list){auto rendered=QueryCatalog::forGraph(p.query,graph,&error);QVERIFY(error.isEmpty());QVERIFY(rendered.contains("<"+graph+">"));QVERIFY(!rendered.contains("{{GRAPH}}"));if (p.id == "parallel") { QVERIFY(rendered.contains("LIMIT 5")); QVERIFY(rendered.contains("FILTER(?gap <= 10)")); } else QVERIFY(!rendered.contains("LIMIT "));}
  QVERIFY(QueryCatalog::forGraph(list[0].query,"urn:test:bad> }",&error).isEmpty());QVERIFY(!error.isEmpty());
 }
 void typedAndSparseResults(){
  auto data=Rdf4jClient::parseSelectResponse(R"({"head":{"vars":["arbitrary","other","literal","empty","missing"]},"results":{"bindings":[{"arbitrary":{"type":"uri","value":"urn:face:1"},"literal":{"type":"literal","value":"urn:edge:2"},"empty":{"type":"literal","value":""}},{"other":{"type":"uri","value":"urn:edge:2"}}]}})");
  QVERIFY(data.error.isEmpty());QCOMPARE(data.columns.size(),5);QCOMPARE(data.rows.size(),2);QCOMPARE(data.uriBindings,QStringList({"urn:edge:2","urn:face:1"}));QVERIFY(data.boundColumns[0].contains("empty"));QVERIFY(!data.boundColumns[0].contains("missing"));QVERIFY(data.rows[0]["empty"].isEmpty());QVERIFY(!Rdf4jClient::parseSelectResponse("broken").error.isEmpty());
 }
 void allColumnsErrorAndEmptyClearing(){
  QTcpServer server;QVERIFY(server.listen(QHostAddress::LocalHost));int request=0;
  connect(&server,&QTcpServer::newConnection,&server,[&]{auto* socket=server.nextPendingConnection();connect(socket,&QTcpSocket::readyRead,socket,[&,socket]{socket->readAll();QByteArray body;QByteArray status="200 OK";
   if(request==0)body=R"({"head":{"vars":["arbitrary","edge","literal","unknown"]},"results":{"bindings":[{"arbitrary":{"type":"uri","value":"urn:face:1"},"literal":{"type":"literal","value":"urn:edge:2"}},{"edge":{"type":"uri","value":"urn:edge:2"}}]}})";
   else if(request==1)body=R"({"head":{"vars":["edge","unbound"]},"results":{"bindings":[]}})";
   else{status="400 Bad Request";body="SPARQL syntax error";}
   request++;socket->write("HTTP/1.1 "+status+"\r\nContent-Type: application/sparql-results+json\r\nContent-Length: "+QByteArray::number(body.size())+"\r\nConnection: close\r\n\r\n"+body);socket->disconnectFromHost();});});
  Rdf4jClient client(QString("http://127.0.0.1:%1/query").arg(server.serverPort()));SparqlPanel panel;panel.setClient(&client);panel.setGraphUri("urn:test:model");QSignalSpy marks(&panel,&SparqlPanel::entitiesHighlighted);auto* button=panel.findChild<QPushButton*>("runQuery");auto* table=panel.findChild<QTableWidget*>("queryResults");auto* label=panel.findChild<QLabel*>("queryStatus");QVERIFY(button&&table&&label);
  button->click();QCOMPARE(table->rowCount(),2);QCOMPARE(table->columnCount(),4);QCOMPARE(marks.last()[0].toStringList(),QStringList({"urn:edge:2","urn:face:1"}));QVERIFY(client.lastError().isEmpty());
  table->selectRow(0);
  QCOMPARE(marks.last()[0].toStringList(),QStringList({"urn:face:1"}));
  table->selectRow(1);
  QCOMPARE(marks.last()[0].toStringList(),QStringList({"urn:edge:2"}));
  button->click();QCOMPARE(table->rowCount(),0);QCOMPARE(table->columnCount(),2);QVERIFY(marks.last()[0].toStringList().isEmpty());QVERIFY(client.lastError().isEmpty());
  QTest::ignoreMessage(QtWarningMsg,QRegularExpression(".*HTTP 400:.*",QRegularExpression::DotMatchesEverythingOption));
  button->click();QVERIFY(label->text().contains("Query failed"));QVERIFY(label->text().contains("syntax error"));QVERIFY(marks.last()[0].toStringList().isEmpty());
  panel.setGraphUri("urn:test:another");QCOMPARE(table->rowCount(),0);QVERIFY(marks.last()[0].toStringList().isEmpty());
 }
};
QTEST_MAIN(QueryUiTests)
#include "test_query_ui.moc"
