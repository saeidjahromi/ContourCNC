#pragma once
#include <contour/ipc/protocol.hpp>
#include <contour/service.hpp>
#include <contour/ipc/remote.hpp>
#include <QThread>
#include <QStringList>
#include <atomic>
#include <set>

namespace contour::ipc {
class Client : public QThread {
  Q_OBJECT
public:
  explicit Client(QObject *parent = nullptr);
  ~Client() override;
  void launch(const QString &service, const service::Options &options);
  std::uint64_t command(Json body, bool priority = false);
  std::uint64_t remote_command(Json body, const Json &expected,
                               std::shared_ptr<RemotePermit> permit);
  std::uint64_t remote_stop(); // one-way Stop; never dispatches Reset/Enable
  void finish();
  Json state() const;
signals:
  void received(const QByteArray &json);
  void connectionError(const QString &message);
  // Wakes the worker's event loop without touching its sockets from the UI.
  void outgoingReady();

protected:
  void run() override;

private:
  // Caller holds mutex_; result and telemetry channels share this watermark.
  bool adopt_session(const Json &);
  std::uint64_t command_locked(Json body, bool priority);
  void remote_watchdog_locked();
  bool remote_dispatch_locked(Envelope &);
  void cancel_remote_locked();
  struct RemoteOperation {
    std::shared_ptr<RemotePermit> permit;
    Envelope original;
    bool sent{}, activated{}, stop_sent{};
  };
  std::optional<RemoteOperation> remote_;
  std::map<std::uint64_t,Envelope> cancelled_remote_reservations_;
  std::int64_t telemetry_at_ms_{};
  mutable std::mutex mutex_;
  std::deque<std::pair<Envelope, bool>> outgoing_;
  Json state_ = Json::object();
  std::uint64_t next_command_{};
  std::uint64_t pending_operation_{}, pending_generation_{}, authoritative_operation_{},
      snapshot_revision_{};
  std::set<std::uint64_t> unreserved_operations_;
  std::atomic<bool> finish_{};
  QString executable_, endpoint_, token_;
  QStringList arguments_;
};
} // namespace contour::ipc
