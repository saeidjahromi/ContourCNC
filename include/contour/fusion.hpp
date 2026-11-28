#pragma once
#include <QObject>
#include <QLocalServer>
#include <QJsonObject>
#include <functional>

namespace contour::fusion {
QString endpoint(const QString &data);
QString gui_lock(const QString &data);
struct Job {
  QString id, file, hash, document, program, post, created;
  QJsonObject metadata;
};
// Small, local metadata only. G-code hashing/reading is done by the load worker.
Job read_job(const QString &data, const QString &id);
QStringList jobs(const QString &data);
class Receiver : public QObject {
  QLocalServer server_;
  int clients_{};
public:
  Receiver(const QString &data, std::function<QJsonObject(const QString &)> receive,
           QObject *parent = nullptr);
};
}
