#pragma once
#include <QWidget>
class QListWidget;
class QListWidgetItem;
class Rdf4jClient;

class ModelPanel : public QWidget
{
    Q_OBJECT
public:
    explicit ModelPanel(QWidget* parent = nullptr);
    void populate(Rdf4jClient* client);

signals:
    void graphSelected(const QString& graphUri);

private slots:
    void onItemClicked(QListWidgetItem* item);

private:
    QListWidget* myList = nullptr;
};
