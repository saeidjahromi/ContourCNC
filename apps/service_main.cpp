#include <contour/service.hpp>
#include <contour/build_options.hpp>
#include <contour/platform/processes.hpp>
#include <contour/platform/scheduling.hpp>
#include <contour/platform/wake.hpp>
#include <QCoreApplication>
#include <QCommandLineParser>
#include <QLocalServer>
#include <QLocalSocket>
#include <QTimer>
#include <QPointer>
#include <QFile>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <thread>
#include <iostream>
#include <optional>
using namespace contour;
namespace {
using Clock = std::chrono::steady_clock;
// The client may close before any pipe is authenticated. This signal belongs
// only to bootstrap: it is never a motion command or a hardware polling source.
class StartupCancellation {
  std::optional<platform::NamedSignal> signal_;
  bool already_cancelled_{};
public:
  explicit StartupCancellation(const QString &name) {
    if (name.isEmpty()) return; // Direct service test harnesses use parent/pipe lifetime.
    auto opened = platform::NamedSignal::Opened::failed;
    signal_.emplace(platform::NamedSignal::open(name, opened));
    if (opened != platform::NamedSignal::Opened::yes) {
      if (opened != platform::NamedSignal::Opened::missing)
        throw std::runtime_error("Cannot open the client startup cancellation signal");
      already_cancelled_ = true; // Client ended before this process opened it.
    }
  }
  bool requested() const {
    return already_cancelled_ || (signal_ && signal_->is_set());
  }
};
// This supervisor never enters the SDK. It enforces the shutdown/STOP budget
// after the owner has received the request; a forced exit remains unconfirmed.
class StopSupervisor {
  std::mutex mutex_;
  std::map<std::uint64_t, Clock::time_point> stops_;
  Clock::time_point closing_{};
  std::jthread thread_;

public:
  StopSupervisor()
      : thread_([this](std::stop_token quit) {
          while (!quit.stop_requested()) {
            bool expired = false;
            {
              std::lock_guard lock(mutex_);
              auto now = Clock::now();
              expired = closing_ != Clock::time_point{} && now - closing_ > std::chrono::seconds(2);
              for (auto &[id, start] : stops_)
                expired |= now - start > std::chrono::seconds(2);
            }
            if (expired) {
              platform::debug_output(L"ContourCNC service exceeded STOP/shutdown budget; STOP/OFF "
                                     L"remains unconfirmed.\n");
              platform::terminate_current_process(3);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
          }
        }) {}
  void stop(std::uint64_t id) {
    std::lock_guard lock(mutex_);
    stops_.try_emplace(id, Clock::now());
  }
  void terminal(std::uint64_t id) {
    std::lock_guard lock(mutex_);
    stops_.erase(id);
  }
  void closing() {
    std::lock_guard lock(mutex_);
    if (closing_ == Clock::time_point{})
      closing_ = Clock::now();
  }
};
} // namespace
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  QCoreApplication::setApplicationName("ContourCNC motion service");
  QCommandLineParser parser;
  parser.addHelpOption();
  for (auto name :
       {"endpoint", "token", "data", "engine", "dll", "legacy", "parent", "simulation-speed",
        "startup-cancel"})
    parser.addOption(
        QCommandLineOption(QStringList(name), QString("%1 argument").arg(name), "value"));
  parser.addOption(QCommandLineOption("simulation-only", "Forbid hardware providers"));
  parser.process(app);
  try {
    const auto endpoint = parser.value("endpoint"), token = parser.value("token");
    if (endpoint.size() < 16 || token.size() < 32)
      throw std::runtime_error("A unique endpoint and parent token are required");
    StartupCancellation startup_cancel(parser.value("startup-cancel"));
    if (startup_cancel.requested()) return 0;
    service::Options options;
    options.high_qos_requested = platform::request_high_qos_for_current_process();
    // High (never realtime) priority and a resident-memory floor keep other programs and
    // paging from starving the motion owner. Windows may refuse either; neither is fatal.
    options.high_priority_requested =
        platform::set_current_process_priority(platform::ProcessPriority::high);
    options.memory_floor_requested =
        platform::request_memory_floor(std::size_t(64) << 20, std::size_t(1024) << 20);
    options.data = parser.value("data").toStdWString();
    options.engine = parser.value("engine").toStdWString();
    options.dll = parser.value("dll").toStdWString();
    options.legacy = parser.value("legacy").toStdWString();
    options.parent_pid = parser.value("parent").toULongLong();
    // A simulation-only build behaves as if --simulation-only were always given.
    options.simulation_only = parser.isSet("simulation-only") || build::simulation_only;
    if (parser.isSet("simulation-speed"))
      options.simulation_speed = parser.value("simulation-speed").toDouble();
    switch (platform::inherited_kill_on_close_job()) {
    case platform::KillOnCloseJob::unverifiable:
      throw std::runtime_error("Cannot verify service process lifetime policy");
    case platform::KillOnCloseJob::present:
      options.inherited_kill_job = true;
      break;
    case platform::KillOnCloseJob::absent:
      break;
    }
    StopSupervisor supervisor;
    struct ResultOutput {
      std::mutex mutex;
      std::deque<ipc::Envelope> outgoing;
      std::atomic<bool> wake_queued{};
      // These two fields are read/written only on the Qt application thread.
      QPointer<QLocalSocket> socket;
      bool authenticated{};
    };
    auto result_output = std::make_shared<ResultOutput>();
    // Declared before Core: worker callbacks can safely queue until Core has
    // shut down. Destruction discards any remaining queued invocations.
    QObject result_flush_context;
    auto flush_results = [result_output] {
      const auto socket = result_output->socket;
      if (!socket || !result_output->authenticated || socket->bytesToWrite() >= 128 * 1024)
        return;
      std::lock_guard lock(result_output->mutex);
      int n = 0;
      while (!result_output->outgoing.empty() && n++ < 8) {
        socket->write(ipc::encode(result_output->outgoing.front()));
        result_output->outgoing.pop_front();
      }
    };
    auto queue_result_flush = [&result_flush_context, result_output, flush_results] {
      if (result_output->wake_queued.exchange(true)) return;
      QMetaObject::invokeMethod(&result_flush_context, [result_output, flush_results] {
        result_output->wake_queued = false;
        flush_results();
      }, Qt::QueuedConnection);
    };
    service::Core core(options, [&](const ipc::Envelope &e) {
      if (e.kind == ipc::Kind::Telemetry)
        return;
      const auto status = e.body.value("status", std::string{});
      if (status != "Accepted")
        supervisor.terminal(e.command);
      const auto action = e.body.value("action", std::string{});
      if (action == "shutdown" && status != "Accepted" && status != "Rejected")
        supervisor.closing();
      if (action == "feed" || action == "jog_intent" || action == "activate")
        return;
      {
        std::lock_guard lock(result_output->mutex);
        // The core bounds admission and retains every unacknowledged terminal.
        // Coalesce the same receipt only; never evict another command's result.
        auto &outgoing = result_output->outgoing;
        auto existing = std::find_if(outgoing.begin(), outgoing.end(),
                                     [&](const auto &value) { return value.command == e.command; });
        if (existing == outgoing.end())
          outgoing.push_back(e);
        else if (e.body.value("status", std::string{}) != "Accepted")
          *existing = e;
      }
      // Accepted must reach the client promptly so reservation activation is
      // not quantized to the telemetry timer. All socket I/O stays on Qt's
      // application thread; the existing timer remains the bounded fallback.
      queue_result_flush();
    });
    if (startup_cancel.requested()) return 0;
    auto client_lost = [&] {
      core.parent_lost();
      supervisor.closing();
    };
    auto last_heartbeat = Clock::now();
    std::array<QLocalServer, 3> servers;
    std::array<QPointer<QLocalSocket>, 3> sockets;
    std::array<bool, 3> authenticated{};
    domain::Json startup_events = domain::Json::array();
    bool heartbeat_seen = false;
    auto startup_event = [&](const char *event, int channel) {
      if (!qEnvironmentVariableIntValue("CONTOUR_IPC_DIAGNOSTICS") || startup_events.size() >= 16)
        return;
      startup_events.push_back({{"event", event},
                                {"channel", channel},
                                {"authenticated", authenticated},
                                {"pid", platform::current_process_id()},
                                {"at", domain::utc_now()}});
      QFile file(QString::fromStdWString((options.data / "ipc-startup.json").wstring()));
      if (file.open(QIODevice::WriteOnly))
        file.write(QByteArray::fromStdString(startup_events.dump(2)));
    };
    struct PipeCleanup {
      std::array<QLocalServer, 3> &servers;
      std::array<QPointer<QLocalSocket>, 3> &sockets;
      ~PipeCleanup() {
        for (auto &socket : sockets)
          if (socket) {
            QObject::disconnect(socket, nullptr, nullptr, nullptr);
            socket->abort();
            delete socket.data();
            socket = nullptr;
          }
        for (auto &server : servers) {
          QObject::disconnect(&server, nullptr, nullptr, nullptr);
          server.close();
        }
      }
    } pipe_cleanup{servers, sockets};
    for (int i = 0; i < 3; ++i) {
      servers[i].setSocketOptions(QLocalServer::UserAccessOption);
      QString name = endpoint + QStringList{"-normal", "-priority", "-telemetry"}[i];
      QObject::connect(&servers[i], &QLocalServer::newConnection, &app, [&, i] {
        auto *socket = servers[i].nextPendingConnection();
        if (sockets[i]) {
          socket->abort();
          socket->deleteLater();
          return;
        }
        sockets[i] = socket;
        if (i == 0) result_output->socket = socket;
        socket->setReadBufferSize(i == 1 ? 8192 : 512 * 1024);
        auto decoder = std::make_shared<ipc::Decoder>(i == 1);
        startup_event("connected", i);
        QObject::connect(socket, &QLocalSocket::disconnected, &app, [&, i, socket] {
          authenticated[i] = false;
          if (i == 0) {
            result_output->authenticated = false;
            result_output->socket = nullptr;
          }
          sockets[i] = nullptr;
          socket->deleteLater();
          // A closed authenticated status pipe is a lost operator session,
          // unlike delayed/coalesced rendering on a still-connected pipe.
          if (i == 1 || i == 2)
            client_lost();
          startup_event("disconnected", i);
        });
        auto read = [&, i, socket, decoder] {
          try {
            auto data = socket->readAll();
            for (auto &e : decoder->append(data)) {
              if (!authenticated[i]) {
                if (e.kind != ipc::Kind::Hello ||
                    e.body.value("token", std::string{}) != token.toStdString())
                  throw std::runtime_error("Service parent handshake failed");
                authenticated[i] = true;
                if (i == 0) result_output->authenticated = true;
                startup_event("hello", i);
                auto state = core.snapshot();
                socket->write(ipc::encode({ipc::Kind::Hello,
                                           core.boot(),
                                           state.value("generation", 0ull),
                                           state.value("operation", 0ull),
                                           0,
                                           {{"protocol", 1}, {"channel", i}}},
                                          i == 1));
                continue;
              }
              if (e.boot != core.boot())
                throw std::runtime_error("Wrong service boot identity");
              if (e.kind == ipc::Kind::Heartbeat) {
                if (i != 1)
                  throw std::runtime_error("Heartbeat requires priority channel");
                core.heartbeat();
                last_heartbeat = Clock::now();
                if (!heartbeat_seen) {
                  heartbeat_seen = true;
                  startup_event("heartbeat", i);
                }
                continue;
              }
              if (e.kind == ipc::Kind::Acknowledge) {
                core.acknowledge(e.command);
                continue;
              }
              if (e.kind != ipc::Kind::Command || i == 2 || e.command == 0)
                throw std::runtime_error("Invalid command channel");
              auto action = e.body.value("action", std::string{});
              if (i == 1 && action != "stop" && action != "shutdown" && action != "jog_release" &&
                  action != "spindle_off" && action != "activate" && action != "jog_intent" &&
                  action != "feed" && action != "pause" && action != "resume")
                throw std::runtime_error("Command is not a priority action");
              if (i != 1 && action == "activate")
                throw std::runtime_error("Operation activation requires the priority channel");
              const bool stop = action == "stop" || action == "shutdown";
              if (stop)
                supervisor.stop(e.command);
              if (!core.enqueue(e)) {
                if (stop)
                  supervisor.terminal(e.command);
                ipc::Envelope reply{
                    ipc::Kind::Result,
                    core.boot(),
                    e.generation,
                    e.operation,
                    e.command,
                    {{"status", "Rejected"},
                     {"action", action},
                     {"message",
                      "Queue or retention full, or command expired; motion was not replayed"},
                     {"session", ipc::session_identity(core.snapshot())}}};
                socket->write(ipc::encode(reply));
              }
            }
          } catch (const std::exception &error) {
            std::cerr << error.what() << '\n';
            socket->abort();
            client_lost();
          }
        };
        QObject::connect(socket, &QLocalSocket::readyRead, socket, read);
        // Hello may already be buffered when nextPendingConnection()
        // returns. No later packet is required on the telemetry pipe.
        if (socket->bytesAvailable())
          QMetaObject::invokeMethod(socket, read, Qt::QueuedConnection);
      });
      // A local peer can connect synchronously while listen() prepares
      // the first Windows pipe instance. Attach acceptance beforehand.
      if (!servers[i].listen(name))
        throw std::runtime_error("Cannot open private local service pipe");
    }
    std::optional<platform::ProcessWatch> parent;
    if (options.parent_pid)
      parent.emplace(options.parent_pid, platform::ProcessWatch::Access::exit_only);
    if (options.parent_pid && !parent->valid())
      throw std::runtime_error("Parent process is unavailable");
    Clock::time_point finished_at{};
    std::uint64_t last_sent_snapshot{};
    Clock::time_point last_snapshot_sent_at{};
    QTimer timer;
    timer.setInterval(20);
    QObject::connect(&timer, &QTimer::timeout, &app, [&] {
      if ((parent && parent->wait(std::chrono::milliseconds(0)) ==
                         platform::ProcessWatch::Wait::exited) ||
          (!heartbeat_seen && startup_cancel.requested()) ||
          Clock::now() - last_heartbeat > std::chrono::seconds(3))
        client_lost();
      if (sockets[2] && authenticated[2] && sockets[2]->bytesToWrite() < 65536) {
        auto state = core.snapshot();
        const auto revision = state.value("snapshot_revision", 0ull);
        // Motion publishes at its own cadence. Do not resend identical cached
        // snapshots at twice that rate, or queue stale telemetry behind a slow UI.
        if (revision != last_sent_snapshot || Clock::now() - last_snapshot_sent_at >= std::chrono::milliseconds(500)) {
          sockets[2]->write(
            ipc::encode({ipc::Kind::Telemetry, core.boot(), state.value("generation", 0ull),
                         state.value("operation", 0ull), 0, state}));
          last_sent_snapshot = revision;
          last_snapshot_sent_at = Clock::now();
        }
      }
      flush_results();
      if (core.finished()) {
        if (finished_at == Clock::time_point{})
          finished_at = Clock::now();
        std::lock_guard lock(result_output->mutex);
        const bool flushed = result_output->outgoing.empty() && (!sockets[0] || sockets[0]->bytesToWrite() == 0);
        if (flushed || Clock::now() - finished_at > std::chrono::milliseconds(200))
          app.quit();
      }
    });
    core.start();
    timer.start();
    auto code = app.exec();
    supervisor.closing();
    core.shutdown();
    return code;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
