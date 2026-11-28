#pragma once
#include <contour/ipc/client.hpp>
#include <QLocalServer>
#include <QLocalSocket>
#include <QProcess>
#include <QPointer>
#include <QTimer>
#include <functional>

namespace contour::companion {
using domain::Json;
// Small PC-side bridge. Only this object can translate the three public actions
// into existing IPC commands. The web process has no service token or SDK link.
class Host : public QObject {
  Q_OBJECT
public:
  Host(ipc::Client &, std::function<const Json &()> state,
       std::function<Json()> display, QObject *parent=nullptr);
  ~Host() override;
  void start(const QString &executable, const QString &resources,
             const QString &data, const QString &address, quint16 port=8768);
  void stop();
  bool enabled() const { return process_.state()!=QProcess::NotRunning; }
  QString link() const { return link_; }
  QString detail() const { return detail_; }
  void result(const Json &);
  // Also exercised directly by isolated tests; called only on the desktop thread.
  Json request(const Json &);
  Json projection();
signals:
  void changed();
private:
  ipc::Client &client_;
  std::function<const Json &()> state_;
  std::function<Json()> display_;
  std::string geometry_version_;
  QLocalServer server_;
  QPointer<QLocalSocket> socket_;
  QProcess process_;
  QTimer timer_;
  QByteArray pending_;
  QString token_, endpoint_, link_, detail_;
  bool authenticated_{};
  std::string browser_, ticket_;
  Json expected_=Json::object();
  std::int64_t ticket_expiry_{}, alive_at_{};
  std::uint64_t last_sequence_{}, active_command_{};
  std::shared_ptr<ipc::RemotePermit> permit_;
  Json last_request_, last_reply_, outcome_=Json::object();
  void receive();
  void send(const Json &);
  void tick();
  void revoke();
};
} // namespace contour::companion
