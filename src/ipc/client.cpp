#include <contour/ipc/client.hpp>
#include <contour/platform/child_process.hpp>
#include <contour/platform/processes.hpp>
#include <contour/platform/wake.hpp>
#include <QCoreApplication>
#include <QLocalSocket>
#include <QProcess>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QTimer>
#include <QDir>
#include <chrono>

namespace contour::ipc {
namespace {
std::string service_exit_message(const platform::ProcessWatch &process) {
  const auto code = process.exit_code();
  const auto detail = code ? "code " + std::to_string(*code)
                           : std::string("exit code unavailable");
  return "Motion service exited unexpectedly (" + detail +
         "); operation completion is unconfirmed";
}
} // namespace
Client::Client(QObject *parent) : QThread(parent) {}
Client::~Client() {
  finish();
  wait(2500);
  if (isRunning()) {
    requestInterruption();
    // Cancellation is checked during pipe startup as well as normal operation.
    // Never destroy a live QThread, even if the host is heavily descheduled.
    wait();
  }
}
void Client::launch(const QString &service, const service::Options &o) {
  executable_ = service;
  endpoint_ = "ContourNative-" + QString::fromStdString(domain::unique_id());
  token_ = QString::fromStdString(domain::unique_id());
  arguments_ = {"--endpoint",
                endpoint_,
                "--token",
                token_,
                "--data",
                QString::fromStdWString(o.data.wstring()),
                "--engine",
                QString::fromStdWString(o.engine.wstring()),
                "--dll",
                QString::fromStdWString(o.dll.wstring()),
                "--parent",
                QString::number(QCoreApplication::applicationPid()),
                "--simulation-speed",
                QString::number(o.simulation_speed)};
  if (o.simulation_only)
    arguments_ << "--simulation-only";
  if (!o.legacy.empty())
    arguments_ << "--legacy" << QString::fromStdWString(o.legacy.wstring());
  start();
}
Json Client::state() const {
  std::lock_guard l(mutex_);
  return state_;
}
bool Client::adopt_session(const Json &snapshot) {
  const auto session = session_identity(snapshot);
  if (state_.contains("boot") && session.at("boot") != state_.at("boot"))
    return false;
  const auto revision = session.at("snapshot_revision").get<std::uint64_t>();
  if (revision < snapshot_revision_)
    return false;
  snapshot_revision_ = revision;
  authoritative_operation_ = session.at("operation").get<std::uint64_t>();
  const auto generation = session.at("generation").get<std::uint64_t>();
  if (pending_operation_ &&
      (generation != pending_generation_ || authoritative_operation_ == pending_operation_))
    pending_operation_ = 0;
  state_["boot"] = session.at("boot");
  state_["generation"] = generation;
  state_["operation"] = pending_operation_ ? pending_operation_ : authoritative_operation_;
  state_["snapshot_revision"] = revision;
  return true;
}
std::uint64_t Client::command(Json body, bool priority) {
  std::lock_guard l(mutex_);
  const auto action=body.value("action",std::string{});
  if (action=="stop" || action=="shutdown") cancel_remote_locked();
  else if(remote_ && action!="spindle_off" && action!="jog_release" && action!="pause")
    throw std::runtime_error("An iPad step or probe is active; wait for completion or press Stop");
  return command_locked(std::move(body), priority);
}
std::uint64_t Client::command_locked(Json body, bool priority) {
  if (state_.contains("connection_error"))
    throw std::runtime_error(state_.at("connection_error").get<std::string>());
  if (state_.empty() || !state_.contains("boot"))
    throw std::runtime_error("Motion service is still starting");
  if (outgoing_.size() >= 128 && !priority)
    throw std::runtime_error("Command queue is full");
  auto a = body.value("action", std::string{});
  bool starts = a == "run" || a == "mdi" || a == "jog" || a == "go_zero" || a == "probe" ||
                a == "toolchange_park" || a == "toolchange_return_xy" || a == "toolchange_return_z";
  auto generation = state_.value("generation", 0ull);
  auto operation = pending_operation_ && pending_generation_ == generation
                       ? pending_operation_
                       : authoritative_operation_;
  if (starts && pending_operation_)
    throw std::runtime_error("A motion request is already awaiting service activation");
  if (a == "stop" || a == "shutdown" || a == "jog_release" || a == "spindle_off") {
    priority = true;
    for (const auto &queued : outgoing_)
      if (queued.first.operation == operation && queued.first.generation == generation &&
          queued.first.body.value("action", std::string{}) == a && !body.value("companion_reset",false))
        return queued.first.command;
  }
  auto id = ++next_command_;
  body["client_monotonic_us"] =
      std::uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count());
  Envelope e{Kind::Command,
             state_.at("boot").get<std::string>(),
             generation,
             starts ? authoritative_operation_ : operation,
             id,
             std::move(body)};
  // The initiating command owns its operation identity before the first pulse.
  if (starts) {
    pending_operation_ = id;
    pending_generation_ = generation;
    unreserved_operations_.insert(id);
    state_["operation"] = id;
  }
  if (a == "jog_intent" || a == "feed") {
    for (auto it = outgoing_.begin(); it != outgoing_.end(); ++it)
      if (it->first.body.value("action", std::string{}) == a) {
        *it = {std::move(e), priority};
        emit outgoingReady();
        return id;
      }
  }
  if ((a == "stop" || a == "shutdown") && outgoing_.size() < 148)
    outgoing_.push_front({std::move(e), true});
  else if (priority && outgoing_.size() >= 144) {
    if ((a == "stop" || a == "shutdown" || a == "jog_release" || a == "spindle_off") &&
        outgoing_.size() < 148)
      outgoing_.push_front({std::move(e), true});
    else
      throw std::runtime_error("Priority transition queue is full");
  } else
    outgoing_.push_back({std::move(e), priority});
  emit outgoingReady();
  return id;
}
std::uint64_t Client::remote_command(Json body, const Json &expected,
                                     std::shared_ptr<RemotePermit> permit) {
  std::lock_guard l(mutex_);
  const auto action=body.value("action",std::string{});
  if((action!="jog" && action!="probe") || !permit || !permit->valid())
    throw std::runtime_error("Remote request expired or is not permitted");
  if(remote_ || pending_operation_ || !outgoing_.empty())
    throw std::runtime_error("Wait for the current PC command to finish");
  for(const auto *key:{"boot","generation","operation","revision","counts"})
    if(!expected.contains(key) || !state_.contains(key) || expected.at(key)!=state_.at(key))
      throw std::runtime_error("Machine state changed; review the current position and try again");
  if(RemotePermit::now()-telemetry_at_ms_>1000 || !state_.value("connected",false) ||
      !state_.value("armed",false) || state_.value("phase",std::string{})!="Ready" ||
      state_.value("spindle_rpm",0.)!=0.)
    throw std::runtime_error("Enable an idle machine with spindle OFF on the PC first");
  if(action=="jog" && !body.contains("step"))
    throw std::runtime_error("Only bounded remote steps are permitted");
  body["companion_guard"]={{"revision",expected.at("revision")},{"counts",expected.at("counts")}};
  auto id=command_locked(std::move(body),false);
  remote_=RemoteOperation{std::move(permit),outgoing_.back().first};
  return id;
}
void Client::cancel_remote_locked() {
  if(remote_) {
    remote_->permit->abort_after_activation=true;
    remote_->permit->cancelled=true;
  }
}
std::uint64_t Client::remote_stop() {
  std::lock_guard l(mutex_);
  cancel_remote_locked();
  // Fence earlier ordinary commands at service admission as well as cancelling
  // reserved motion. A Stop overtaking an old Enable must not re-arm afterward.
  return command_locked({{"action","stop"},{"companion_reset",true}},true);
}
void Client::remote_watchdog_locked() {
  if(!remote_ || remote_->stop_sent) return;
  auto &r=*remote_;
  if(r.permit->valid() || (r.activated && !r.permit->probe && !r.permit->abort_after_activation))return;
  r.permit->cancelled=true; // a late heartbeat must not revive expired permission
  if(!r.sent) return; // the dispatch gate rejects it without contacting the service
  if(unreserved_operations_.contains(r.original.command)) return; // wait for reservation receipt
  outgoing_.push_front({{Kind::Command,r.original.boot,r.original.generation,
      r.original.command,++next_command_,{{"action","stop"}}},true});
  r.stop_sent=true;
}
bool Client::remote_dispatch_locked(Envelope &e) {
  const auto action=e.body.value("action",std::string{});
  if(action=="stop" || action=="shutdown") {
    if(auto old=cancelled_remote_reservations_.find(e.operation);
        old!=cancelled_remote_reservations_.end() && old->second.boot==e.boot &&
        old->second.generation==e.generation) {
      // The pending operation never reached the service. Stop its still-current
      // base instead; otherwise the service correctly rejects the unknown ID.
      e.operation=old->second.operation;
    }
  }
  if(!remote_)return true;
  auto &r=*remote_;
  const bool original=e.command==r.original.command;
  const bool activation=e.operation==r.original.command && e.body.value("action",std::string{})=="activate";
  if(!original && !activation)return true;
  const bool same_session=state_.value("boot",std::string{})==r.original.boot &&
      state_.value("generation",0ull)==r.original.generation;
  if(!r.permit->valid() || !same_session) {
    r.permit->cancelled=true;
    if(original && !r.sent) {
      cancelled_remote_reservations_[e.command]=e;
      while(cancelled_remote_reservations_.size()>64)cancelled_remote_reservations_.erase(cancelled_remote_reservations_.begin());
      unreserved_operations_.erase(e.command);
      pending_operation_=0;state_["operation"]=authoritative_operation_;
      emit received(QByteArray::fromStdString(Json{{"kind","result"},{"command",e.command},
          {"body",{{"action",e.body.at("action")},{"status","Rejected"},
                   {"message","Remote request expired before dispatch"}}}}.dump()));
      remote_.reset();
    } else remote_watchdog_locked();
    return false;
  }
  if(original)r.sent=true;
  if(activation)r.activated=true;
  return true;
}
void Client::finish() {
  // The worker sends shutdown once authentication supplies the boot identity.
  // A close request arriving before Hello must not lose its shutdown command.
  finish_ = true;
  emit outgoingReady();
}
void Client::run() {
  if (finish_ || isInterruptionRequested())
    return;
  // Escape a containing development-host job when Windows explicitly permits
  // it. The child checks inherited kill-on-close policy before hardware use.
  const bool breakaway = platform::may_break_away_from_job();
  qint64 pid{};
  const auto cancel_name = "Local\\" + endpoint_ + "-startup-cancel";
  auto startup_cancel = platform::NamedSignal::create(cancel_name);
  if (!startup_cancel.valid()) {
    emit connectionError("Cannot create the service startup cancellation signal");
    return;
  }
  QProcess launcher;
  launcher.setProgram(executable_);
  launcher.setArguments(arguments_ + QStringList{"--startup-cancel", cancel_name});
  platform::ChildProcessPolicy child;
  child.breakaway_from_job = breakaway;
  child.hide_startup_window = true;
  platform::start_without_console_window(launcher, child);
  if (qEnvironmentVariableIntValue("CONTOUR_IPC_DIAGNOSTICS")) {
    QDir directory(arguments_.at(arguments_.indexOf("--data") + 1));
    directory.mkpath(".");
    launcher.setStandardErrorFile(directory.filePath("ipc-stderr.log"), QIODevice::Append);
  }
  if (finish_ || isInterruptionRequested())
    return;
  if (!launcher.startDetached(&pid)) {
    emit connectionError("Cannot start the native motion service");
    return;
  }
  const platform::ProcessWatch process(std::uint64_t(pid),
                                       platform::ProcessWatch::Access::exit_and_code);
  using ServiceWait = platform::ProcessWatch::Wait;
  auto cancel_startup = [&] {
    if (!finish_ && !isInterruptionRequested())
      return false;
    // No command has been dispatched during pipe setup. Ask the child to
    // abandon bootstrap and release the profile before a new window opens.
    startup_cancel.set();
    if (process.valid() && process.wait(std::chrono::milliseconds(2000)) == ServiceWait::running)
      emit connectionError("Cancelled service startup is still closing; wait before reopening");
    return true;
  };
  try {
    std::array<QLocalSocket, 3> sockets;
    std::array<Decoder, 3> decoders{Decoder(false), Decoder(true), Decoder(false)};
    std::array<bool, 3> hello{};
    QElapsedTimer startup;
    startup.start();
    for (int i = 0; i < 3; ++i) {
      auto name = endpoint_ + QStringList{"-normal", "-priority", "-telemetry"}[i];
      while (startup.elapsed() < 10000) {
        if (cancel_startup())
          return;
        if (process.valid() && process.wait(std::chrono::milliseconds(0)) == ServiceWait::exited)
          throw std::runtime_error(service_exit_message(process));
        sockets[i].connectToServer(name);
        if (sockets[i].waitForConnected(100))
          break;
        sockets[i].abort();
        QThread::msleep(20);
      }
      if (cancel_startup())
        return;
      if (sockets[i].state() != QLocalSocket::ConnectedState)
        throw std::runtime_error("Native service did not open its local pipes");
      sockets[i].setReadBufferSize(512 * 1024);
      sockets[i].write(
          encode({Kind::Hello, "", 0, 0, 0, {{"token", token_.toStdString()}}}, i == 1));
      sockets[i].flush();
    }
    QElapsedTimer clock;
    clock.start();
    qint64 last_heartbeat = -50, finishing = -1;
    bool shutdown_requested = false;
    // Named-pipe events and fresh UI commands wake this worker immediately.
    // Sequential 1 ms blocking reads used to delay every reservation/activation
    // and could each round up to a Windows scheduler tick. The timer here is
    // only a heartbeat/process-health fallback, never a motion-start debounce.
    QEventLoop incoming;
    QTimer health_tick;
    health_tick.setSingleShot(true);
    health_tick.setTimerType(Qt::PreciseTimer);
    QObject::connect(&health_tick, &QTimer::timeout, &incoming, &QEventLoop::quit);
    QObject::connect(this, &Client::outgoingReady, &incoming, &QEventLoop::quit,
                     Qt::QueuedConnection);
    for (auto &socket : sockets) {
      QObject::connect(&socket, &QLocalSocket::readyRead, &incoming, &QEventLoop::quit);
      QObject::connect(&socket, &QLocalSocket::disconnected, &incoming, &QEventLoop::quit);
    }
    while (!isInterruptionRequested()) {
      for (int i = 0; i < 3; ++i) {
        if (sockets[i].bytesAvailable()) {
          for (auto &e : decoders[i].append(sockets[i].readAll())) {
            if (e.kind == Kind::Hello) {
              hello[i] = true;
              std::lock_guard l(mutex_);
              if (!state_.contains("phase") && !snapshot_revision_) {
                state_["boot"] = e.boot;
                state_["generation"] = e.generation;
                if (!pending_operation_)
                  state_["operation"] = authoritative_operation_ = e.operation;
              }
            } else if (e.kind == Kind::Telemetry) {
              std::lock_guard l(mutex_);
              if (!adopt_session(e.body))
                continue;
              state_ = e.body;
              telemetry_at_ms_=RemotePermit::now();
              if (pending_operation_)
                state_["operation"] = pending_operation_;
              emit received(
                  QByteArray::fromStdString(Json{{"kind", "telemetry"}, {"body", state_}}.dump()));
            } else if (e.kind == Kind::Result) {
              auto terminal = e.body.value("status", std::string{}) != "Accepted";
              if (terminal && e.body.value("action", std::string{}) == "shutdown" &&
                  e.body.value("status", std::string{}) != "Rejected") {
                finish_ = true;
                shutdown_requested = true;
              }
              {
                std::lock_guard l(mutex_);
                if (terminal && e.body.contains("session"))
                  adopt_session(e.body.at("session"));
                if (unreserved_operations_.erase(e.command) && !terminal) {
                  if(remote_ && e.command==remote_->original.command && !remote_->permit->valid()) {
                    remote_watchdog_locked();
                  } else {
                  Envelope activate{Kind::Command, e.boot,          e.generation,
                                    e.command,     ++next_command_, {{"action", "activate"}}};
                  outgoing_.push_back({std::move(activate), true});
                  }
                }
                if(terminal && remote_ && e.command==remote_->original.command)remote_.reset();
                if (terminal && e.command == pending_operation_) {
                  pending_operation_ = 0;
                  state_["operation"] = authoritative_operation_;
                }
              }
              emit received(QByteArray::fromStdString(Json{
                  {"kind", "result"},
                  {"boot", e.boot},
                  {"generation", e.generation},
                  {"operation", e.operation},
                  {"command", e.command},
                  {"body", e.body}}.dump()));
              if (terminal)
                sockets[0].write(encode({Kind::Acknowledge, e.boot, e.generation, e.operation,
                                         e.command, Json::object()}));
            }
          }
        }
      }
      auto now = clock.elapsed();
      if (hello[1] && now - last_heartbeat >= 50) {
        auto s = state();
        sockets[1].write(
            encode({Kind::Heartbeat, s.value("boot", std::string{}), s.value("generation", 0ull),
                    s.value("operation", 0ull), 0, Json::object()},
                   true));
        last_heartbeat = now;
      }
      if (hello[0] && hello[1]) {
        if (finish_ && !shutdown_requested) {
          command({{"action", "shutdown"}}, true);
          shutdown_requested = true;
        }
        std::deque<std::pair<Envelope, bool>> local;
        {
          std::lock_guard l(mutex_);
          remote_watchdog_locked();
          local.swap(outgoing_);
        }
        for (auto &[e, p] : local) {
          {
            std::lock_guard lock(mutex_);
            if (p && unreserved_operations_.contains(e.operation)) {
              outgoing_.push_back({std::move(e), p});
              continue;
            }
            if(!remote_dispatch_locked(e))continue;
            auto i = p ? 1 : 0;
            if (sockets[i].bytesToWrite() > 256 * 1024)
              throw std::runtime_error("Service pipe stopped accepting commands");
            sockets[i].write(encode(e,p));
          }
        }
        sockets[0].flush();
        sockets[1].flush();
      }
      if (finish_ && finishing < 0)
        finishing = now;
      if (process.valid() && process.wait(std::chrono::milliseconds(0)) == ServiceWait::exited) {
        if (!finish_) {
          throw std::runtime_error(service_exit_message(process));
        }
        break;
      }
      if (finishing >= 0 && now - finishing > 2000) {
        emit connectionError(
            "Service shutdown is unconfirmed; controller watchdog remains independent");
        break;
      }
      if (!finish_ && sockets[2].state() != QLocalSocket::ConnectedState)
        throw std::runtime_error("Motion service telemetry connection lost; session shutdown requested. Restart the app before reconnecting; no commands will be replayed");
      if (!finish_ && (sockets[0].state() != QLocalSocket::ConnectedState ||
                       sockets[1].state() != QLocalSocket::ConnectedState))
        throw std::runtime_error("Motion service connection lost; no commands will be replayed");
      health_tick.start(20);
      incoming.exec();
      health_tick.stop();
    }
  } catch (const std::exception &e) {
    {
      std::lock_guard lock(mutex_);
      state_["connection_error"]=e.what();
      outgoing_.clear();
      unreserved_operations_.clear();
      pending_operation_=0;
      if(remote_)remote_->permit->cancelled=true;
      remote_.reset();
    }
    emit connectionError(QString::fromUtf8(e.what()));
  }
}
} // namespace contour::ipc
