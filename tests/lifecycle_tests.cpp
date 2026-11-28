#include <contour/ipc/protocol.hpp>
#include <contour/persistence.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QLocalSocket>
#include <QProcess>
#include <QThread>
#include <windows.h>
#include <tlhelp32.h>
#include <functional>
#include <iostream>

using namespace contour;
using Clock = std::chrono::steady_clock;
static int checks;
static std::string context;
static void check(bool ok, const char *text) {
  ++checks;
  if (!ok)
    throw std::runtime_error(text);
}
static DWORD child_engine(DWORD parent) {
  HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
  if (snapshot == INVALID_HANDLE_VALUE)
    throw std::runtime_error("Process snapshot failed");
  PROCESSENTRY32W entry{};
  entry.dwSize = sizeof entry;
  DWORD result = 0;
  if (Process32FirstW(snapshot, &entry))
    do {
      if (entry.th32ParentProcessID == parent &&
          _wcsicmp(entry.szExeFile, L"contour-engine.exe") == 0) {
        result = entry.th32ProcessID;
        break;
      }
    } while (Process32NextW(snapshot, &entry));
  CloseHandle(snapshot);
  return result;
}
static bool exited(DWORD pid, int timeout) {
  HANDLE process = OpenProcess(SYNCHRONIZE, FALSE, pid);
  if (!process)
    return true;
  bool result = WaitForSingleObject(process, DWORD(timeout)) == WAIT_OBJECT_0;
  CloseHandle(process);
  return result;
}
static void kill_fixture(DWORD pid) {
  HANDLE process = OpenProcess(PROCESS_TERMINATE | SYNCHRONIZE, FALSE, pid);
  if (!process)
    throw std::runtime_error("Cannot open test-owned process");
  bool ok = TerminateProcess(process, 77) != FALSE;
  if (ok)
    WaitForSingleObject(process, 2000);
  CloseHandle(process);
  if (!ok)
    throw std::runtime_error("Cannot terminate test-owned process");
}
struct Harness {
  std::filesystem::path root;
  QProcess process;
  std::array<QLocalSocket, 3> sockets;
  std::array<ipc::Decoder, 3> decoders{ipc::Decoder{}, ipc::Decoder{true}, ipc::Decoder{}};
  domain::Json state = domain::Json::object();
  std::map<std::uint64_t, domain::Json> results;
  std::array<bool, 3> hello{};
  std::uint64_t next{}, snapshot_revision{};
  bool heartbeats = true, telemetry = true;
  Clock::time_point heartbeat_at{};
  Harness(const QString &service, const QString &engine, std::filesystem::path data)
      : root(std::move(data)) {
    persistence::Store store(root);
    domain::MachineConfig config;
    config.steps_per_mm.fill(160);
    config.max_feed.fill(4000);
    config.acceleration.fill(150);
    store.save_config(config);
    auto endpoint = "ContourLifecycle-" + QString::fromStdString(domain::unique_id());
    auto token = QString::fromStdString(domain::unique_id());
    process.setProgram(service);
    process.setArguments({"--endpoint", endpoint, "--token", token, "--data",
                          QString::fromStdWString(root.wstring()), "--engine", engine, "--parent",
                          QString::number(QCoreApplication::applicationPid()),
                          "--simulation-only"});
    process.setCreateProcessArgumentsModifier(
        [](QProcess::CreateProcessArguments *args) { args->flags |= CREATE_NO_WINDOW; });
    process.start();
    if (!process.waitForStarted(5000))
      throw std::runtime_error("Lifecycle service did not start");
    for (int i = 0; i < 3; ++i) {
      QElapsedTimer timer;
      timer.start();
      while (timer.elapsed() < 5000) {
        sockets[i].connectToServer(endpoint + QStringList{"-normal", "-priority", "-telemetry"}[i]);
        if (sockets[i].waitForConnected(50))
          break;
        sockets[i].abort();
        QThread::msleep(10);
      }
      if (sockets[i].state() != QLocalSocket::ConnectedState)
        throw std::runtime_error("Lifecycle pipe did not open");
      sockets[i].setReadBufferSize(i == 2 ? 1024 : 512 * 1024);
      sockets[i].write(
          ipc::encode({ipc::Kind::Hello, "", 0, 0, 0, {{"token", token.toStdString()}}}, i == 1));
      sockets[i].flush();
    }
    wait([&] { return hello[0] && hello[1] && hello[2] && state.contains("phase"); });
  }
  ~Harness() {
    if (process.state() != QProcess::NotRunning) {
      try {
        command({{"action", "shutdown"}}, true);
        wait([&] { return process.state() == QProcess::NotRunning; }, 2500);
      } catch (...) {
      }
      if (process.state() != QProcess::NotRunning) {
        process.kill();
        process.waitForFinished(2000);
      }
    }
  }
  void pump() {
    QCoreApplication::processEvents();
    for (int i = 0; i < 3; ++i) {
      if (i == 2 && !telemetry)
        continue;
      if (sockets[i].bytesAvailable())
        for (auto &e : decoders[i].append(sockets[i].readAll())) {
          if (e.kind == ipc::Kind::Hello) {
            hello[i] = true;
            if (state.empty()) {
              state["boot"] = e.boot;
              state["generation"] = e.generation;
              state["operation"] = e.operation;
            }
          }
          if (e.kind == ipc::Kind::Telemetry) {
            auto rev = e.body.value("snapshot_revision", 0ull);
            if (rev >= snapshot_revision) {
              state = e.body;
              snapshot_revision = rev;
            }
          }
          if (e.kind == ipc::Kind::Result) {
            if (e.body.value("status", std::string{}) == "Accepted") {
              auto action = e.body.value("action", std::string{});
              if (action == "mdi" || action == "run" || action == "jog")
                sockets[1].write(ipc::encode({ipc::Kind::Command,
                                              e.boot,
                                              e.generation,
                                              e.command,
                                              ++next,
                                              {{"action", "activate"}}},
                                             true));
            } else {
              results[e.command] = e.body;
              sockets[0].write(ipc::encode({ipc::Kind::Acknowledge, e.boot, e.generation,
                                            e.operation, e.command, domain::Json::object()}));
            }
          }
        }
    }
    if (heartbeats && hello[1] && Clock::now() - heartbeat_at >= std::chrono::milliseconds(40)) {
      sockets[1].write(ipc::encode({ipc::Kind::Heartbeat, state.value("boot", std::string{}),
                                    state.value("generation", 0ull), state.value("operation", 0ull),
                                    0, domain::Json::object()},
                                   true));
      heartbeat_at = Clock::now();
    }
    sockets[0].flush();
    sockets[1].flush();
    QThread::msleep(1);
  }
  void wait(const std::function<bool()> &condition, int timeout = 10000) {
    QElapsedTimer timer;
    timer.start();
    while (!condition() && timer.elapsed() < timeout)
      pump();
    if (!condition())
      throw std::runtime_error("Wait expired: " + state.dump() +
                               " stderr=" + process.readAllStandardError().toStdString());
  }
  std::uint64_t command(domain::Json body, bool priority = false) {
    auto id = ++next;
    sockets[priority ? 1 : 0].write(ipc::encode(
        {ipc::Kind::Command, state.at("boot").get<std::string>(), state.value("generation", 0ull),
         state.value("operation", 0ull), id, std::move(body)},
        priority));
    sockets[priority ? 1 : 0].flush();
    return id;
  }
  domain::Json applied(domain::Json body, bool priority = false) {
    auto id = command(std::move(body), priority);
    wait([&] { return results.contains(id); });
    check(results.at(id).value("status", std::string{}) == "Applied",
          results.at(id).dump().c_str());
    return results.at(id);
  }
  void start() {
    applied({{"action", "connect"}, {"provider", "simulation"}});
    wait([&] { return state.value("connected", false); });
    applied({{"action", "prepare"}});
    applied({{"action", "home"}, {"position", {0., 0., 0.}}});
    applied({{"action", "reset"}});
    command({{"action", "mdi"}, {"source", "G21G90G94\nG1X300F300\nM2"}});
    wait([&] {
      return state.value("phase", std::string{}) == "Running" &&
             state.at("machine")[0].get<double>() > .2;
    });
  }
};
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    if (argc < 4)
      throw std::runtime_error("Expected service, engine and scratch");
    auto root = std::filesystem::absolute(domain::path_from_utf8(argv[3])) / domain::unique_id();
    const QString service = QString::fromUtf8(argv[1]), engine = QString::fromUtf8(argv[2]);
    if (argc == 5 && std::string(argv[4]) == "--parent-fixture") {
      Harness h(service, engine, root);
      h.start();
      std::cout << domain::Json{{"service_pid", h.process.processId()},
                                {"root", domain::path_to_utf8(root)}}
                       .dump()
                << std::endl;
      while (true)
        h.pump();
    }
    context = "blocked telemetry does not block priority Stop";
    {
      Harness h(service, engine, root / "telemetry");
      h.start();
      h.telemetry = false;
      auto until = Clock::now() + std::chrono::seconds(2);
      while (Clock::now() < until)
        h.pump();
      auto stop = h.command({{"action", "stop"}}, true);
      h.wait([&] { return h.results.contains(stop); });
      check(h.results.at(stop).at("status") == "Applied", "Blocked telemetry prevented Stop");
      auto saved = persistence::read_json(h.root / "simulation" / "reference.json");
      check(saved.at("record").at("valid") == true &&
                saved.at("record").at("raw_counts").at(0).get<std::int64_t>() > 0 &&
                saved.at("record").at("uncertainty").get<std::string>().empty() &&
                saved.at("record").at("clean")==true,
            "Verified operator Stop failed to retain clean counters and Home");
    }
    context = "clean telemetry pipe loss stops despite continuing priority heartbeats";
    {
      Harness h(service, engine, root / "telemetry-disconnect");
      h.start();
      h.sockets[2].disconnectFromServer();
      h.telemetry=false;
      h.wait([&] { return h.process.state() == QProcess::NotRunning; }, 2500);
      auto record = persistence::Store(h.root / "simulation").recovery();
      check(record.at("outcome") == "Stopped", "Telemetry disconnect did not stop the session");
      check(record.at("machine")[0].get<double>() < 20., "Telemetry disconnect continued the job");
    }
    context = "client heartbeat loss";
    {
      Harness h(service, engine, root / "heartbeat");
      h.start();
      h.heartbeats = false;
      h.wait([&] { return h.process.state() == QProcess::NotRunning; }, 6000);
      auto record = persistence::Store(h.root / "simulation").recovery();
      check(record.at("outcome") == "Stopped", "Lease expiry was not stopped");
      check(record.at("machine")[0].get<double>() < 50., "Lease expiry continued the complete job");
    }
    context = "planner death";
    {
      Harness h(service, engine, root / "planner");
      h.start();
      auto pid = child_engine(DWORD(h.process.processId()));
      check(pid != 0, "Live planner process missing");
      kill_fixture(pid);
      h.wait([&] {
        return !h.state.value("armed", true) && !h.state.value("fault", std::string{}).empty();
      });
      auto stopped = h.state.at("counts");
      auto until = Clock::now() + std::chrono::milliseconds(300);
      while (Clock::now() < until)
        h.pump();
      check(h.state.at("counts") == stopped, "Planner exit caused replay or continuing motion");
      check(h.process.state() != QProcess::NotRunning,
            "Planner failure killed the diagnostic service");
    }
    context = "service death preserves dirty state and ends worker";
    {
      Harness h(service, engine, root / "service");
      h.start();
      auto worker = child_engine(DWORD(h.process.processId()));
      check(worker != 0, "Live planner missing before service death");
      h.process.kill();
      h.process.waitForFinished(3000);
      check(std::filesystem::exists(h.root / "simulation" / "dirty.json"),
            "Forced service death claimed clean completion");
      check(exited(worker, 3000), "Planner survived its dead service");
    }
    context = "parent process death";
    {
      QProcess parent;
      parent.setProgram(QCoreApplication::applicationFilePath());
      parent.setArguments({service, engine, QString::fromStdWString((root / "parent").wstring()),
                           "--parent-fixture"});
      parent.setCreateProcessArgumentsModifier(
          [](QProcess::CreateProcessArguments *args) { args->flags |= CREATE_NO_WINDOW; });
      parent.start();
      check(parent.waitForStarted(5000), "Parent fixture failed to start");
      QByteArray output;
      QElapsedTimer timer;
      timer.start();
      while (!output.contains('\n') && timer.elapsed() < 10000) {
        parent.waitForReadyRead(100);
        output += parent.readAllStandardOutput();
      }
      check(output.contains('\n'), "Parent fixture did not report active service");
      auto row = domain::Json::parse(output.left(output.indexOf('\n')).toStdString());
      auto service_pid = row.at("service_pid").get<DWORD>();
      parent.kill();
      parent.waitForFinished(2000);
      check(exited(service_pid, 3500), "Parent death did not stop and close service");
      auto record = persistence::Store(domain::path_from_utf8(row.at("root").get<std::string>()) /
                                       "simulation")
                        .recovery();
      check(record.at("outcome") == "Stopped", "Parent death lost stationary stop record");
    }
    std::cout << checks
              << " lifecycle checks passed; process/lease failures and blocked telemetry; "
                 "simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << context << ": " << error.what() << '\n';
    return 1;
  }
}
