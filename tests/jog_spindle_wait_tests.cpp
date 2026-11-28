#include <contour/service.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QLibrary>
#include <QThread>
#include <atomic>
#include <functional>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>

using namespace contour;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    if (argc < 4)
      throw std::runtime_error("Expected mock DLL directory, engine and scratch paths");
    const auto mock_root = std::filesystem::absolute(domain::path_from_utf8(argv[1]));
    QLibrary mock(QString::fromStdWString((mock_root / "PoKeysMock.dll").wstring()));
    if (!mock.load())
      throw std::runtime_error(mock.errorString().toStdString());
#define GET(type, name)                                                                            \
  auto name = reinterpret_cast<type>(mock.resolve(#name));                                         \
  if (!name)                                                                                       \
  throw std::runtime_error("Missing mock " #name)
    GET(void (*)(), pkm_reset);
    GET(void (*)(int), pkm_buffered_mode);
    GET(void (*)(int), pkm_axes);
    GET(int (*)(), pkm_submits);
    GET(int (*)(), pkm_writes);
    GET(void (*)(int, int, int, int, int), pkm_probe_setup);
    GET(void (*)(int), pkm_probe_level);
    GET(int (*)(), pkm_relay);
    GET(std::uint32_t (*)(int), pkm_pwm_value);
#undef GET
    pkm_reset();
    auto root = domain::path_from_utf8(argv[3]) / domain::unique_id();
    persistence::Store store(root);
    domain::MachineConfig config;
    config.device_serial = 12345;
    config.steps_per_mm = {160, 160, 160};
    config.max_feed = {4000, 4000, 4000};
    config.acceleration = {150, 150, 150};
    config.tool_length_mode = "touch_off";
    config.soft_limits_enabled = false;
    store.save_config(config);
    service::Options options;
    options.data = root;
    options.engine = domain::path_from_utf8(argv[2]);
    options.dll = mock_root / "ContourPoKeysMock.dll";
    // A live operator GUI may be left untouched while this fixed Mock DLL runs.
    // This excludes only that GUI from the conflict check; never loads a real SDK.
    options.parent_pid = argc > 4 ? std::stoll(argv[4]) : QCoreApplication::applicationPid();
    std::mutex mutex;
    std::map<std::uint64_t, domain::Json> results;
    std::atomic<int> submits{};
    std::atomic<bool> spindle_on{};
    std::atomic<int> writes{};
    int input_reads = 0;
    service::Core core(options, [&](const ipc::Envelope &value) {
      if (value.kind == ipc::Kind::Result && value.body.at("status") != "Accepted") {
        if (value.body.at("action") == "connect" && value.body.at("status") == "Applied") {
          pkm_axes(6);
          pkm_buffered_mode(128); // Owner thread only; no real sockets in this DLL.
          pkm_probe_setup(19, 1, 100, 0, 0);
        }
        if (value.body.at("action") == "probe_input" && value.body.at("status") == "Applied") {
          ++input_reads;
          pkm_probe_level(input_reads == 1 ? 0 : 1);
        }
        writes = pkm_writes();
        std::lock_guard lock(mutex);
        results[value.command] = value.body;
      } else if (value.kind == ipc::Kind::Telemetry) {
        submits = pkm_submits();
        spindle_on = pkm_relay() != 0 || pkm_pwm_value(5) != 0;
      }
    });
    auto require = [](bool ok, const std::string &why) {
      if (!ok)
        throw std::runtime_error(why);
    };
    auto wait = [&](const std::function<bool()> &condition, int ms = 3000,
                    const std::function<void()> &tick = {}) {
      QElapsedTimer timer;
      timer.start();
      while (!condition() && timer.elapsed() < ms) {
        core.heartbeat();
        if (tick)
          tick();
        app.processEvents();
        QThread::msleep(1);
      }
      require(condition(), "Wait expired: " + core.snapshot().dump());
    };
    std::uint64_t next = 0;
    auto envelope = [&](domain::Json body) {
      auto s = core.snapshot();
      body["client_monotonic_us"] =
          std::uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count());
      return ipc::Envelope{ipc::Kind::Command, core.boot(), s.at("generation"),
                           s.at("operation"),  ++next,      std::move(body)};
    };
    auto enqueue = [&](ipc::Envelope e) {
      require(core.enqueue(e), "Command admission failed");
      return e.command;
    };
    auto terminal = [&](std::uint64_t id) {
      wait([&] {
        std::lock_guard lock(mutex);
        return results.contains(id);
      });
      std::lock_guard lock(mutex);
      return results.at(id);
    };
    auto send = [&](domain::Json body) {
      auto id = enqueue(envelope(std::move(body)));
      auto r = terminal(id);
      require(r.at("status") == "Applied", r.dump());
      core.acknowledge(id);
      return r;
    };
    auto activate = [&](domain::Json body) {
      auto request = envelope(std::move(body));
      enqueue(request);
      auto activation = envelope({{"action", "activate"}});
      activation.operation = request.command;
      enqueue(activation);
      return request.command;
    };
    core.start();
    send({{"action", "connect"}, {"provider", "pokeys"}});
    const domain::Json input_command = {{"action", "probe_input"},
                                        {"settings", {{"pin_number", 19}, {"active_low", true}}}};
    for (bool expected : {false, true, false}) {
      const auto input = send(input_command).at("details").at("input");
      require(input.at("active") == expected && input.at("pin") == 19,
              "Read-only probe did not track open/contact/release on pin 19");
    }
    require(writes == 0 && submits == 0 && !spindle_on && core.snapshot().at("prepared") == false &&
                core.snapshot().at("armed") == false,
            "Probe contact monitor wrote outputs, prepared, armed or moved");
    auto reject = [&](domain::Json command, const std::string &message) {
      auto id = enqueue(envelope(std::move(command)));
      const auto r = terminal(id);
      require(r.at("status") == "Rejected" &&
                  r.value("message", std::string{}).find(message) != std::string::npos,
              "Expected rejection: " + message + ": " + r.dump());
      core.acknowledge(id);
    };
    auto soft_limits = [&](bool enabled) {
      return domain::Json{{"action", "soft_limits"},
                          {"enabled", enabled},
                          {"expected_revision", core.snapshot().at("revision")}};
    };
    reject(soft_limits(true), "Home");
    auto snapshot = send({{"action", "configuration"}}).at("details").at("configuration");
    config.hardware = {{"serial", 12345},
                       {"fingerprint", snapshot.at("fingerprint")},
                       {"axes", snapshot.at("axes")},
                       {"controlled_axes_mask", 7},
                       {"slot_us", 1000},
                       {"max_pulses_per_slot", 125},
                       {"physical_estop_verified", true},
                       {"direction_and_scale_verified", true},
                       {"fault_inputs_reviewed", true},
                       {"pwm_channel", 5},
                       {"enable_pe_output", 2},
                       {"pwm_pin_number", 17},
                       {"enable_pin", 0},
                       {"direction_pin", 0},
                       {"enable_active_high", true},
                       {"cw_level", 1},
                       {"spindle_verified", true},
                       {"pe_output_failsafe_verified", true},
                       {"pwm_frequency_hz", 20000},
                       {"spindle_max_rpm", 18000},
                       {"spindle_stop_delay", 0.}};
    send({{"action", "settings"},
          {"config", config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    // Exercise the actual physical-controller service path, with the fixed mock
    // DLL and no Home. Only the manual contact check runs; STOP cancels it.
    send({{"action", "reset"}});
    const auto before_unhomed_probe = core.snapshot();
    const auto unhomed_offset = store.load_config().get_work_offset();
    require(before_unhomed_probe.at("homed") == domain::Json({false, false, false}),
            "No-Home probe fixture was unexpectedly homed");
    const auto unhomed_probe = activate(
        {{"action", "probe"},
         {"settings", {{"pin_number", 19}, {"active_low", true}, {"plate_thickness", 5.}}},
         {"expected_revision", core.snapshot().at("revision")}});
    wait([&] {
      return core.snapshot().value("message", std::string{}) ==
             "Touch the plate to the tool by hand";
    });
    send({{"action", "stop"}});
    require(terminal(unhomed_probe).at("message") == "Operation stopped",
            "No-Home contact check did not stop");
    const auto after_unhomed_probe = core.snapshot();
    require(after_unhomed_probe.at("homed") == before_unhomed_probe.at("homed") &&
                after_unhomed_probe.at("reference_trust") ==
                    before_unhomed_probe.at("reference_trust") &&
                after_unhomed_probe.at("reference") == before_unhomed_probe.at("reference") &&
                after_unhomed_probe.at("counts") == before_unhomed_probe.at("counts") &&
                after_unhomed_probe.at("armed") == false &&
                after_unhomed_probe.at("stop_confirmed") == true &&
                after_unhomed_probe.at("fault") == "" && submits == 0 && !spindle_on &&
                store.load_config().get_work_offset() == unhomed_offset &&
                !std::filesystem::exists(root / "dirty.json"),
            "No-Home probe check moved, changed Home/work zero, or failed to stop");
    core.acknowledge(unhomed_probe);
    reject(soft_limits(true), "Home");
    config = store.load_config();
    config.hardware["spindle_stop_delay"] = 15.;
    send({{"action", "settings"},
          {"config", config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    send({{"action", "home"}, {"position", {0., 0., 0.}}});
    send({{"action", "reset"}});
    require(core.snapshot().at("armed") == true, "Reset did not arm");
    const auto writes_before_limits = writes.load();
    const auto counts_before_limits = core.snapshot().at("counts");
    send(soft_limits(true));
    require(core.snapshot().at("soft_limits") == true && core.snapshot().at("armed") == true &&
                writes == writes_before_limits &&
                core.snapshot().at("counts") == counts_before_limits,
            "Soft limits could not enable while armed and idle, or wrote controller state");
    send(soft_limits(false));
    auto stale = soft_limits(true);
    stale["expected_revision"] = 0;
    reject(stale, "Settings changed");
    send({{"action", "home"}, {"position", {600., 0., 0.}}});
    reject(soft_limits(true), "machine X");
    require(core.snapshot().at("soft_limits") == false && core.snapshot().at("armed") == true,
            "Rejected limit enable changed the armed state or limits");
    send({{"action", "home"}, {"position", {0., 0., 0.}}});
    reject(input_command, "Disable motion");
    QElapsedTimer startup;
    startup.start();
    const auto jog = activate(
        {{"action", "jog"}, {"vector", {1., 1., -1.}}, {"feed", 600.}, {"input_generation", 1u}});
    qint64 renewed = -50;
    wait([&] { return submits.load() > 0; }, 1000,
         [&] {
           if (startup.elapsed() - renewed >= 50) {
             auto intent = envelope(
                 {{"action", "jog_intent"}, {"vector", {1., 1., -1.}}, {"input_generation", 1u}});
             intent.operation = jog;
             enqueue(intent);
             renewed = startup.elapsed();
           }
         });
    const auto startup_ms = startup.elapsed();
    send({{"action", "jog_release"}, {"input_generation", 1u}});
    require(terminal(jog).at("status") == "Applied", "Jog release failed");
    require(!spindle_on && core.snapshot().at("fault") == "", "Jog enabled spindle or faulted");
    for (int delay : {0, 60, 120, 250}) {
      send({{"action", "home"}, {"position", {20., 20., -20.}}});
      domain::Vec3 intent{1.,0.,0.};
      const auto diagonal = activate({{"action","jog"},{"vector",intent},{"feed",4000.},{"input_generation",2u}});
      QElapsedTimer held; held.start(); qint64 last=-50;
      auto renew=[&] {
        if(held.elapsed()-last<30)return;
        auto request=envelope({{"action","jog_intent"},{"vector",intent},{"input_generation",2u}});
        request.operation=diagonal;enqueue(request);last=held.elapsed();
      };
      wait([&]{return held.elapsed()>=delay;},1000,renew);
      intent={1.,1.,0.};last=-50;
      wait([&]{return core.snapshot().at("machine")[1].get<double>()>20.3;},3000,renew);
      intent={0.,1.,0.};last=-50;
      const auto y=core.snapshot().at("machine")[1].get<double>();
      wait([&]{return core.snapshot().at("machine")[1].get<double>()>y+5.;},3000,renew);
      send({{"action","jog_release"},{"input_generation",2u}});
      require(terminal(diagonal).at("status")=="Applied", "Combined native jog failed");
      require(core.snapshot().at("armed")==true && !spindle_on, "Combined jog disabled or started spindle");
    }
    const auto stopped_at = core.snapshot().at("machine");
    const int submitted_before_cycle = submits;
    // The same 15s coast-down window still gates program execution after jogging.
    const auto cycle = activate({{"action", "mdi"}, {"source", "G21G91G1X1F600\nM2\n"}});
    wait([&] {
      return core.snapshot().value("message", std::string{}).find("Spindle OFF wait") !=
             std::string::npos;
    });
    require(submits == submitted_before_cycle, "Jog erased program spindle-stop barrier");
    send({{"action", "stop"}});
    require(terminal(cycle).at("message") == "Operation stopped",
            "Stopped cycle reported complete");
    require(core.snapshot().at("machine") == stopped_at && !spindle_on,
            "Cycle moved or enabled spindle while waiting");
    const auto trace_path = root / "timing" / (core.boot() + "-" + std::to_string(jog) + ".json");
    wait([&] { return std::filesystem::exists(trace_path); });
    const auto trace = domain::Json::parse(std::ifstream(trace_path));
    require(trace.at("first_submit_us").get<std::uint64_t>() >
                    trace.at("service_accept_us").get<std::uint64_t>() &&
                trace.at("client_to_service_us").get<std::uint64_t>() < 1000000 &&
                trace.at("jog_release_us").get<std::uint64_t>() > 0 &&
                trace.at("events").size() <= 512 &&
                trace.at("max_submit_us").get<std::uint64_t>() > 0,
            "Timing log missed first submission, release, IPC timing or bounded event history");
    // A wrong contact polarity is rejected before motion. It must not make a
    // previously confirmed Home uncertain or leave a spurious recovery marker.
    auto probe_config = store.load_config();
    probe_config.hardware["spindle_stop_delay"] = 0.;
    send({{"action", "settings"},
          {"config", probe_config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    send({{"action", "home"}, {"position", {10., 10., -30.}}});
    send({{"action", "reset"}});
    const auto before_probe = core.snapshot();
    const auto offset_before_probe = store.load_config().get_work_offset();
    const auto submits_before_probe = submits.load();
    auto probe_settings = domain::Json{{"pin_number", 19},
                                       {"active_low", false},
                                       {"plate_thickness", 5.},
                                       {"input_verified", false}};
    auto failed_probe = activate({{"action", "probe"},
                                  {"settings", probe_settings},
                                  {"expected_revision", core.snapshot().at("revision")}});
    const auto failed_result = terminal(failed_probe);
    require(failed_result.at("status") == "Rejected" &&
                failed_result.at("message").get<std::string>().find("already active") !=
                    std::string::npos,
            "Wrong probe polarity was not rejected before motion: " + failed_result.dump());
    auto require_unchanged_probe = [&] {
      const auto after = core.snapshot();
      require(
          after.at("reference_trust") == 1 && after.at("fault") == "" &&
              after.at("armed") == false && after.at("stop_confirmed") == true &&
              after.at("machine") == before_probe.at("machine") &&
              after.at("counts") == before_probe.at("counts") && submits == submits_before_probe &&
              !spindle_on && store.load_config().get_work_offset() == offset_before_probe &&
              !std::filesystem::exists(root / "dirty.json"),
          "No-motion probe failure invalidated Home, moved, or changed work Z: " + after.dump());
    };
    require_unchanged_probe();
    core.acknowledge(failed_probe);
    send({{"action", "reset"}});
    probe_settings["active_low"] = true;
    const auto cancelled_probe = activate({{"action", "probe"},
                                           {"settings", probe_settings},
                                           {"expected_revision", core.snapshot().at("revision")}});
    wait([&] {
      return core.snapshot().value("message", std::string{}) ==
             "Touch the plate to the tool by hand";
    });
    send({{"action", "stop"}});
    require(terminal(cancelled_probe).at("message") == "Operation stopped",
            "Contact-check cancellation did not stop");
    require_unchanged_probe();
    core.acknowledge(cancelled_probe);
    // Air run's acknowledged OFF starts the existing coast-down deadline.
    // Waiting it out (and asking OFF again) must not start another full delay
    // when the next program begins. All outputs here belong to the mock DLL.
    auto air_config = store.load_config();
    air_config.hardware["spindle_stop_delay"] = 2.;
    send({{"action", "settings"}, {"config", air_config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    send({{"action", "reset"}});
    send({{"action", "air_run"}, {"enabled", false}});
    send({{"action", "spindle"}, {"rpm", 9000.}, {"direction", 1}});
    require(core.snapshot().at("spindle_rpm") == 9000., "Mock spindle did not start");
    send({{"action", "air_run"}, {"enabled", true}});
    QElapsedTimer coast; coast.start();
    wait([&] { return coast.elapsed() >= 2300; }, 4000);
    send({{"action", "air_run"}, {"enabled", true}});
    require(!spindle_on && core.snapshot().at("spindle_rpm") == 0.,
            "Air run did not acknowledge spindle OFF");
    const auto air_cycle = activate({{"action", "mdi"},
                                     {"source", "G21G91G1X0.1F600\nM2\n"}});
    wait([&] { std::lock_guard lock(mutex); return results.contains(air_cycle); }, 1500);
    require(terminal(air_cycle).at("status") == "Applied" && !spindle_on,
            "Air-run cycle repeated an expired coast-down delay or enabled the spindle");
    core.acknowledge(air_cycle);
    {
      // 1.12.0: a jog leaves a running spindle alone. A tap, a held jog and a jog that ends
      // on a soft limit never switch it off, never change its speed and start no OFF wait.
      // A 1 s spin-up for this block, so a kept spindle that was just started is seen waiting.
      if (core.snapshot().at("armed") == true)
        send({{"action", "reset"}});
      auto spin_config = store.load_config();
      spin_config.hardware["spindle_start_delay"] = 1.;
      send({{"action", "settings"}, {"config", spin_config.to_json()},
            {"expected_revision", core.snapshot().at("revision")}});
      send({{"action", "air_run"}, {"enabled", false}});
      if (core.snapshot().at("armed") != true)
        send({{"action", "reset"}});
      send({{"action", "spindle"}, {"rpm", 9000.}, {"direction", 1}});
      wait([&] { return spindle_on.load(); });
      {
        // A kept spindle started a moment ago still finishes its spin-up wait
        // before the first move; it is never switched off for it.
        bool dropped = false, seen_wait = false;
        const double x0 = core.snapshot().at("machine")[0].get<double>();
        const auto quick = activate({{"action", "mdi"}, {"source", "G21G91M3S9000\nG1X-0.5F600\nM2\n"}});
        wait([&] { return std::abs(core.snapshot().at("machine")[0].get<double>() - x0) > .05; }, 4000,
             [&] {
               if (std::abs(core.snapshot().at("machine")[0].get<double>() - x0) > .05) return;
               dropped = dropped || !spindle_on.load();
               seen_wait = seen_wait || core.snapshot().value("message", std::string{}).find(
                                            "Spindle speed wait") != std::string::npos;
             });
        require(seen_wait && !dropped,
                "A just-started kept spindle moved without its spin-up wait, or was switched off");
        require(terminal(quick).at("status") == "Applied", "Spin-up cycle failed");
        core.acknowledge(quick);
      }
      // Its M2 switched the spindle off: start it again and let it reach speed (1 s here).
      send({{"action", "spindle"}, {"rpm", 9000.}, {"direction", 1}});
      wait([&] { return spindle_on.load(); });
      QElapsedTimer spun;
      spun.start();
      std::uint32_t generation = 10;
      auto jog_with_spindle = [&](domain::Vec3 vector, int hold_ms, const char *what) {
        const auto g = ++generation;
        bool dropped = false, off_wait = false;
        auto sample = [&] {
          dropped = dropped || !spindle_on.load();
          off_wait = off_wait || core.snapshot().value("message", std::string{}).find(
                                     "Spindle OFF wait") != std::string::npos;
        };
        const auto id = activate({{"action", "jog"}, {"vector", vector}, {"feed", 600.},
                                  {"input_generation", g}});
        QElapsedTimer held;
        held.start();
        qint64 last = -50;
        wait([&] { return held.elapsed() >= hold_ms; }, hold_ms + 1000, [&] {
          sample();
          if (held.elapsed() - last < 30) return;
          auto intent = envelope({{"action", "jog_intent"}, {"vector", vector},
                                  {"input_generation", g}});
          intent.operation = id;
          enqueue(intent);
          last = held.elapsed();
        });
        // A jog that stops at a soft limit can end before its release arrives; then the
        // release is refused as expired, which is fine.
        const auto release = enqueue(envelope({{"action", "jog_release"}, {"input_generation", g}}));
        const auto released = terminal(release);
        core.acknowledge(release);
        require(released.at("status") == "Applied" ||
                    released.value("message", std::string{}).find("Expired") != std::string::npos,
                std::string(what) + " jog release failed: " + released.dump());
        require(terminal(id).at("status") == "Applied", std::string(what) + " jog failed");
        core.acknowledge(id);
        sample();
        require(!dropped && !off_wait && spindle_on.load() &&
                    core.snapshot().at("spindle_rpm") == 9000.,
                std::string(what) + " jog switched the spindle off or waited: " +
                    core.snapshot().dump());
      };
      jog_with_spindle({1., 0., 0.}, 300, "Held");
      jog_with_spindle({-1., 0., 0.}, 0, "Tap");
      send({{"action", "home"}, {"position", {565., 10., -30.}}});
      send(soft_limits(true));
      jog_with_spindle({1., 0., 0.}, 400, "Soft-limit");
      require(core.snapshot().at("machine")[0].get<double>() <= 566. + 1e-9,
              "Soft-limit jog passed the limit");
      send(soft_limits(false));
      // cycle start keeps matching spindle: the spindle already runs at 9000 CW, the program
      // asks for exactly that, so there is no OFF, no OFF wait and no speed wait before moving.
      auto run_with_spindle = [&](const std::string &source, bool &dropped, bool &waited) {
        const double x0 = core.snapshot().at("machine")[0].get<double>();
        const auto id = activate({{"action", "mdi"}, {"source", source}});
        wait([&] { return std::abs(core.snapshot().at("machine")[0].get<double>() - x0) > .05; }, 4000,
             [&] {
               if (std::abs(core.snapshot().at("machine")[0].get<double>() - x0) > .05) return;
               dropped = dropped || !spindle_on.load();
               const auto m = core.snapshot().value("message", std::string{});
               waited = waited || m.find("Spindle OFF wait") != std::string::npos ||
                        m.find("Spindle speed wait") != std::string::npos;
             });
        return id;
      };
      wait([&] { return spun.elapsed() >= 1100; }, 3000);
      bool dropped = false, waited = false;
      const auto same = run_with_spindle("G21G91M3S9000\nG1X-1F600\nM2\n", dropped, waited);
      require(!dropped && !waited, "A program asking for the running speed switched the spindle off or waited");
      require(terminal(same).at("status") == "Applied", "Matching-spindle cycle failed");
      core.acknowledge(same);
      // A program pause before the first move still gets the program's spindle state: M5 then
      // M0 must stop a kept spindle before the pause (never pause with the spindle running).
      if (!spindle_on.load())
        send({{"action", "spindle"}, {"rpm", 9000.}, {"direction", 1}});
      const auto paused_cycle =
          activate({{"action", "mdi"}, {"source", "G21G91M5\nM0\nM3S9000\nG1X-1F600\nM2\n"}});
      wait([&] {
        const auto m = core.snapshot().value("message", std::string{});
        return m.find("Program pause") != std::string::npos;
      }, 6000);
      require(core.snapshot().value("message", std::string{}).find("Program pause") !=
                      std::string::npos &&
                  !spindle_on.load() && core.snapshot().at("spindle_rpm") == 0.,
              "A program paused with a kept spindle still running: " + core.snapshot().dump());
      send({{"action", "stop"}});
      terminal(paused_cycle);
      core.acknowledge(paused_cycle);
      if (core.snapshot().at("armed") != true)
        send({{"action", "reset"}});
      // Review minor, re-graded: an M0 before anything else (no M5 first) must also stop a
      // kept spindle before the pause.
      if (!spindle_on.load())
        send({{"action", "spindle"}, {"rpm", 9000.}, {"direction", 1}});
      wait([&] { return spindle_on.load(); });
      const auto first_pause =
          activate({{"action", "mdi"}, {"source", "G21G91M0\nM3S9000\nG1X-1F600\nM2\n"}});
      wait([&] {
        return core.snapshot().value("message", std::string{}).find("Program pause") !=
               std::string::npos;
      }, 6000);
      require(!spindle_on.load() && core.snapshot().at("spindle_rpm") == 0.,
              "An M0 before the first move paused with a kept spindle running: " +
                  core.snapshot().dump());
      send({{"action", "stop"}});
      terminal(first_pause);
      core.acknowledge(first_pause);
      if (core.snapshot().at("armed") != true)
        send({{"action", "reset"}});
      // cycle start with different speed: not kept, today's handling (here a speed change,
      // which waits for the new speed before moving).
      if (!spindle_on.load())
        send({{"action", "spindle"}, {"rpm", 9000.}, {"direction", 1}});
      const auto other = activate({{"action", "mdi"}, {"source", "G21G91M3S12000\nG1X-1F600\nM2\n"}});
      wait([&] {
        const auto m = core.snapshot().value("message", std::string{});
        return m.find("Spindle speed wait") != std::string::npos ||
               m.find("Spindle OFF wait") != std::string::npos;
      }, 4000);
      send({{"action", "stop"}});
      terminal(other);
      core.acknowledge(other);
      if (core.snapshot().at("armed") != true)
        send({{"action", "reset"}});
      send({{"action", "spindle_off"}});
      QElapsedTimer coast_off;
      coast_off.start();
      wait([&] { return coast_off.elapsed() >= 2300; }, 4000);
      send({{"action", "air_run"}, {"enabled", true}});
    }
    // Exercise the physical provider's guarded hold/resume path using only the
    // fixed mock DLL. OFF during spin-up must keep axes held and reject resume.
    send({{"action", "stop"}});
    auto resume_config = store.load_config();
    resume_config.hardware["spindle_stop_delay"] = 0.;
    resume_config.hardware["spindle_start_delay"] = .3;
    send({{"action", "settings"}, {"config", resume_config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    send({{"action", "reset"}});
    send({{"action", "air_run"}, {"enabled", false}});
    const auto guarded_cycle = activate({{"action", "mdi"},
        {"source", "G21G91M3S9000\nG1X10F60\nM5\nM2\n"}});
    wait([&] { return core.snapshot().value("phase", std::string{}) == "Running" && spindle_on; });
    send({{"action", "pause"}});
    wait([&] { return core.snapshot().value("phase", std::string{}) == "Paused"; });
    send({{"action", "spindle_off"}});
    reject({{"action", "resume"}}, "review spindle");
    reject({{"action", "resume"}, {"spindle_guard", "confirm_running"}}, "commanded OFF");
    const auto held = core.snapshot().at("counts");
    const auto submitted_at_hold = submits.load();
    auto cancelled_resume = enqueue(envelope({{"action", "resume"}, {"spindle_guard", "start_spindle"}}));
    wait([&] { return spindle_on.load(); });
    require(core.snapshot().at("counts") == held && submits == submitted_at_hold,
            "Spindle spin-up released held axis motion");
    send({{"action", "spindle_off"}});
    require(terminal(cancelled_resume).at("status") == "Rejected" && !spindle_on &&
                core.snapshot().at("counts") == held && submits == submitted_at_hold,
            "Spindle OFF during guarded spin-up resumed movement");
    core.acknowledge(cancelled_resume);
    send({{"action", "resume"}, {"spindle_guard", "start_spindle"}});
    wait([&] { return core.snapshot().value("phase", std::string{}) == "Running" && submits > submitted_at_hold; });
    require(spindle_on, "Guarded resume moved before commanded spindle start");
    send({{"action", "stop"}});
    require(terminal(guarded_cycle).at("message") == "Operation stopped" && !spindle_on &&
                core.snapshot().at("reference_trust") == int(domain::ReferenceTrust::Confirmed),
            "Guarded cycle Stop failed to preserve a verified Home or switch spindle OFF");
    core.acknowledge(guarded_cycle);
    core.shutdown();
    wait([&] { return core.finished(); });
    std::cout
        << "Mock PoKeys: read-only probe open/contact/release; no writes or preparation; "
           "soft limits toggle while armed/idle, reject missing Home/outside range/stale revision; "
           "first XYZ jog submission in "
        << startup_ms
        << " ms; release stopped; spindle stayed OFF; program coast-down wait retained; "
           "no-Home probe contact check works with limits OFF and STOP preserves reference; "
           "rejected/cancelled contact checks retain Home and work zero without motion; "
           "Air run retains elapsed spindle coast-down time\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
