#include <contour/service.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QLibrary>
#include <QThread>
#include <functional>
#include <iostream>
#include <map>
#include <mutex>
#include <atomic>

using namespace contour;

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  unsigned checks = 0;
  try {
    if (argc < 4)
      throw std::runtime_error("Expected Mock DLL directory, engine and scratch paths");
    auto mock_root = std::filesystem::absolute(domain::path_from_utf8(argv[1]));
    QLibrary mock(QString::fromStdWString((mock_root / "PoKeysMock.dll").wstring()));
    if (!mock.load())
      throw std::runtime_error(mock.errorString().toStdString());
#define GET(type, name)                                                                            \
  auto name = reinterpret_cast<type>(mock.resolve(#name));                                         \
  if (!name)                                                                                       \
  throw std::runtime_error("Missing mock " #name)
    GET(void (*)(), pkm_reset);
    GET(void (*)(int), pkm_fail_status);
    GET(int (*)(), pkm_writes);
    GET(int (*)(), pkm_submits);
    GET(void (*)(int), pkm_axes);
    GET(void (*)(int, int), pkm_axisconfig_at);
#undef GET
    pkm_reset(); // Before the owner exists; all subsequent injection is on its thread.
    auto root = domain::path_from_utf8(argv[3]) / domain::unique_id();
    persistence::Store store(root);
    domain::MachineConfig config;
    config.device_serial = 12345;
    store.save_config(config);
    service::Options options;
    options.data = root;
    options.engine = domain::path_from_utf8(argv[2]);
    options.dll = mock_root / "ContourPoKeysMock.dll";
    options.parent_pid = QCoreApplication::applicationPid();
    std::mutex mutex;
    std::map<std::uint64_t, domain::Json> results;
    unsigned injected = 0, restored = 0;
    std::atomic<int> live_slots{8};
    std::atomic<bool> internal_modes{false};
    service::Core core(options, [&](const ipc::Envelope &value) {
      if (value.kind == ipc::Kind::Result && value.body.at("status") != "Accepted") {
        if (value.body.at("action") == "connect" && value.body.at("status") == "Applied") {
          pkm_axes(8); // External generator, with only XYZ configured as motors.
          pkm_axes(live_slots.load());
          for (int axis = 3; axis < 8; ++axis) pkm_axisconfig_at(axis, 0);
          if (internal_modes.load()) {
            pkm_axisconfig_at(0, 5);
            pkm_axisconfig_at(1, 7);
          }
        }
        if (value.body.at("action") == "home" && value.body.at("status") == "Applied") {
          pkm_fail_status(1);
          ++injected;
        }
        std::lock_guard lock(mutex);
        results[value.command] = value.body;
      } else if (value.kind == ipc::Kind::Telemetry && injected > restored &&
                 !value.body.value("connected", true) && value.body.value("generation", 0ull) > 1) {
        pkm_fail_status(0);
        restored = injected;
      }
    });
    auto require = [&](bool condition, const std::string &reason) {
      if (!condition)
        throw std::runtime_error(reason);
      ++checks;
    };
    auto wait = [&](const std::function<bool()> &condition) {
      QElapsedTimer timer;
      timer.start();
      while (!condition() && timer.elapsed() < 8000) {
        core.heartbeat();
        app.processEvents();
        QThread::msleep(2);
      }
      require(condition(), "Wait expired: " + core.snapshot().dump());
    };
    std::uint64_t next = 0;
    auto send = [&](domain::Json body, const std::string &expected = "Applied") {
      const auto snapshot = core.snapshot();
      ipc::Envelope command{ipc::Kind::Command,
                            core.boot(),
                            snapshot.at("generation").get<std::uint64_t>(),
                            snapshot.at("operation").get<std::uint64_t>(),
                            ++next,
                            std::move(body)};
      require(core.enqueue(command), "Command admission failed");
      wait([&] {
        std::lock_guard lock(mutex);
        return results.contains(command.command);
      });
      domain::Json result;
      {
        std::lock_guard lock(mutex);
        result = results.at(command.command);
      }
      require(result.at("status") == expected, result.dump());
      core.acknowledge(command.command);
      return result;
    };
    const domain::Json connect{{"action", "connect"},
                               {"provider", "pokeys"},
                               {"device", {{"ip", "192.168.1.2"}, {"serial", 12345}}}};
    core.start();
    send(connect);
    for (unsigned cycle = 0; cycle < 4; ++cycle) {
      auto old_generation = core.snapshot().at("generation").get<std::uint64_t>();
      send({{"action", "home"}, {"position", {10., 20., -30.}}});
      wait([&] {
        auto snapshot = core.snapshot();
        return !snapshot.at("connected").get<bool>() &&
               snapshot.at("generation").get<std::uint64_t>() > old_generation;
      });
      auto failed = core.snapshot();
      require(failed.at("reference_trust") == unsigned(domain::ReferenceTrust::ReviewRequired),
              "Link loss did not preserve uncertain Home");
      send(connect); // The first attempt must retire its own old serial lease.
      auto reconnected = core.snapshot();
      require(reconnected.at("connected") == true, "First reconnect did not establish a session");
      require(reconnected.at("prepared") == false && reconnected.at("armed") == false,
              "Reconnect implicitly prepared or armed the controller");
      require(reconnected.at("reference_trust") == unsigned(domain::ReferenceTrust::ReviewRequired),
              "Reconnect silently confirmed an uncertain Home");
      require(reconnected.at("reference") == failed.at("reference") &&
                  reconnected.at("machine") == failed.at("machine"),
              "Reconnect changed the retained mapping or position");
    }
    require(pkm_writes() == 0 && pkm_submits() == 0,
            "Read-only reconnect sent outputs or motion to the Mock DLL");
    const auto snapshot = send({{"action", "configuration"}}).at("details").at("configuration");
    config.hardware = {{"serial", 12345},
                       {"fingerprint", snapshot.at("fingerprint")},
                       {"axes", snapshot.at("axes")},
                       {"controlled_axes_mask", 7},
                       {"slot_us", 1000},
                       {"max_pulses_per_slot", 125},
                       {"physical_estop_verified", true},
                       {"direction_and_scale_verified", true},
                       {"fault_inputs_reviewed", true},
                       {"pwm_channel", -1},
                       {"enable_pe_output", -1},
                       {"pwm_pin_number", 0},
                       {"enable_pin", 0},
                       {"direction_pin", 0},
                       {"enable_active_high", true},
                       {"cw_level", 1},
                       {"spindle_verified", false},
                       {"pe_output_failsafe_verified", false},
                       {"pwm_frequency_hz", 20000},
                       {"spindle_max_rpm", 18000}};
    send({{"action", "settings"},
          {"config", config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    const auto before_counts = core.snapshot().at("counts");
    send({{"action", "reset"}});
    require(core.snapshot().at("prepared") == true && core.snapshot().at("armed") == true,
            "One Reset did not prepare and arm the mock PoKeys");
    require(core.snapshot().at("counts") == before_counts && pkm_submits() == 0,
            "Reset changed counters or submitted movement");
    send({{"action", "reset"}});
    require(core.snapshot().at("armed") == false, "Second Reset did not disable motion");
    send({{"action", "reset"}});
    require(core.snapshot().at("armed") == true, "Ordinary Reset required reconnect/preparation");
    send({{"action", "disconnect"}});
    send({{"action", "connect"},
          {"provider", "pokeys"}}); // Resolve saved serial without a fixed IP.
    send({{"action", "reset"}});
    require(core.snapshot().at("armed") == true, "Reconnect plus Reset did not become ready");
    send({{"action", "reset"}});
    config = domain::MachineConfig::from_json(core.snapshot().at("config"));
    const auto retained_approval = config.hardware.at("approval_snapshot");
    for (const int slot_count : {6, 8, 6}) {
      send({{"action", "disconnect"}});
      live_slots.store(slot_count);
      internal_modes.store(true);
      send(connect);
      const auto home_before = core.snapshot().at("reference");
      const auto trust_before = core.snapshot().at("reference_trust");
      send({{"action", "reset"}});
      const auto ready = core.snapshot();
      require(ready.at("armed") == true && ready.at("prepared") == true,
              "One Reset failed to prepare reconnected six/eight-slot XYZ");
      require(ready.at("capabilities").at("axes") == slot_count,
              "Service did not publish the live buffer packet width");
      require(ready.at("reference") == home_before && ready.at("reference_trust") == trust_before &&
                  ready.at("counts") == before_counts,
              "Slot/mode normalization altered Home or confirmed an uncertain position");
      require(ready.at("config").at("hardware").at("approval_snapshot") == retained_approval &&
                  pkm_submits() == 0,
              "Reconnect churned the saved approval or submitted motion");
      send({{"action", "reset"}});
    }
    config = domain::MachineConfig::from_json(core.snapshot().at("config"));
    config.hardware["fingerprint"] = 1u;
    send({{"action", "settings"},
          {"config", config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    const auto writes_before_rejection = pkm_writes();
    send({{"action", "reset"}}, "Rejected");
    require(core.snapshot().at("armed") == false && core.snapshot().at("prepared") == false &&
                pkm_writes() == writes_before_rejection,
            "Failed setup review wrote outputs or enabled the mock controller");
    require(pkm_submits() == 0, "Startup/Reset workflow submitted motion");
    core.shutdown();
    wait([&] { return core.finished(); });
    std::cout << checks
              << " reconnect and one-click Reset checks passed; Mock DLL only, no motion\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
