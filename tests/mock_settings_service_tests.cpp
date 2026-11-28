#include <contour/controllers/pokeys_configuration.hpp>
#include <contour/service.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QLibrary>
#include <QThread>
#include <functional>
#include <iostream>
#include <map>
#include <mutex>

using namespace contour;
using namespace contour::domain;

// Real service owner, planner and durable store; explicitly linked mock hardware
// only. Every post-start mock mutation and counter read runs in the owner's sink.
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  unsigned checks = 0;
  try {
    if (argc != 4)
      throw std::runtime_error("Expected mock DLL directory, engine and isolated scratch paths");
    const auto mock_root = std::filesystem::absolute(path_from_utf8(argv[1]));
    QLibrary mock(QString::fromStdWString((mock_root / "PoKeysMock.dll").wstring()));
    if (!mock.load()) throw std::runtime_error(mock.errorString().toStdString());
#define GET(T, n) auto n = reinterpret_cast<T>(mock.resolve(#n)); \
    if (!n) throw std::runtime_error("Missing mock " #n)
    GET(void (*)(), pkm_reset);
    GET(void (*)(), pkm_settings_fixture);
    GET(void (*)(int), pkm_settings_mismatch);
    GET(void (*)(), pkm_foreign_host_settings);
    GET(void (*)(int), pkm_state);
    GET(void (*)(int, int), pkm_submit_delay_at);
    GET(void (*)(int), pkm_probe_pin_function);
    GET(void (*)(int, int, int, int, int), pkm_probe_setup);
    GET(void (*)(int), pkm_buffered_mode);
    GET(int (*)(), pkm_max_silence_us);
    GET(void (*)(), pkm_reset_silence);
    GET(void (*)(int), pkm_fail_status_once);
    GET(int (*)(), pkm_writes);
    GET(int (*)(), pkm_submits);
    GET(void (*)(int,int,int,int), pkm_backlash);
#undef GET
    pkm_reset(); // There is no owner or mock handle yet.
    const auto scratch = std::filesystem::absolute(path_from_utf8(argv[3])) / unique_id();
    persistence::Store store(scratch);
    MachineConfig config;
    config.device_serial = 12345;
    store.save_config(config);
    service::Options options;
    options.data = scratch;
    options.engine = std::filesystem::absolute(path_from_utf8(argv[2]));
    options.dll = mock_root / "ContourPoKeysMock.dll";
    options.parent_pid = QCoreApplication::applicationPid();
    std::mutex mutex;
    std::map<std::uint64_t, Json> results, observations;
    std::map<std::uint64_t, std::function<void()>> injections;
    service::Core core(options, [&](const ipc::Envelope &event) {
      if (event.kind != ipc::Kind::Result || event.body.value("status", "") == "Accepted")
        return;
      std::function<void()> injection;
      {
        std::lock_guard lock(mutex);
        if (auto found = injections.find(event.command); found != injections.end()) {
          injection = std::move(found->second);
          injections.erase(found);
        }
      }
      // A rejected connect has no mock handle. Do not inject fixture state
      // before reporting an admission/conflicting-process failure.
      if (injection && event.body.value("status", "") == "Applied") injection();
      const Json observed{{"writes", pkm_writes()}, {"submits", pkm_submits()}};
      std::lock_guard lock(mutex);
      observations[event.command] = observed;
      results[event.command] = event.body;
    });
    auto require = [&](bool ok, const std::string &why) {
      if (!ok) throw std::runtime_error(why);
      ++checks;
    };
    auto wait = [&](const std::function<bool()> &condition) {
      QElapsedTimer timer;
      timer.start();
      while (!condition() && timer.elapsed() < 20000) {
        core.heartbeat();
        app.processEvents();
        QThread::msleep(1);
      }
      require(condition(), "Wait expired: " + core.snapshot().dump());
    };
    std::uint64_t id = 0, last_command = 0;
    auto send = [&](Json body, const std::string &expected = "Applied", bool motion = false,
                    std::function<void()> after = {}) {
      const auto snapshot = core.snapshot();
      ipc::Envelope command{ipc::Kind::Command, core.boot(),
          snapshot.at("generation").get<std::uint64_t>(),
          snapshot.at("operation").get<std::uint64_t>(), ++id, std::move(body)};
      if (after) {
        std::lock_guard lock(mutex);
        injections.emplace(command.command, std::move(after));
      }
      require(core.enqueue(command), "Command admission failed");
      if (motion) {
        auto activate = command;
        activate.command = ++id;
        activate.operation = command.command;
        activate.body = {{"action", "activate"}};
        require(core.enqueue(activate), "Motion activation admission failed");
      }
      wait([&] {
        std::lock_guard lock(mutex);
        return results.contains(command.command);
      });
      Json result;
      {
        std::lock_guard lock(mutex);
        result = results.at(command.command);
      }
      require(result.at("status") == expected, result.dump());
      last_command = command.command;
      core.acknowledge(command.command);
      return result;
    };
    auto observed = [&] {
      std::lock_guard lock(mutex);
      return observations.at(last_command);
    };
    const Json connect{{"action", "connect"}, {"provider", "pokeys"},
                       {"device", {{"ip", "192.168.1.2"}, {"serial", 12345}}}};
    auto fixture = [&] {
      pkm_settings_fixture();
      pkm_probe_setup(19, 1, 0, 0, 10);
      pkm_buffered_mode(128);
    };
    core.start();
    send(connect, "Applied", false, fixture);
    require(observed().at("writes") == 0 && observed().at("submits") == 0,
            "Mock connection wrote settings or movement");

    // A device edit after the captured read must reject before backup or writes.
    auto before = send({{"action", "controller_settings_read"}}, "Applied", false,
                       [&] { pkm_probe_pin_function(130); }).at("details").at("snapshot");
    auto after = before;
    after["configuration"]["core"]["pin_function"][9] = 2;
    const auto stale_counts = observed();
    auto rejected = send({{"action", "controller_settings_apply"},
        {"expected_revision", core.snapshot().at("revision")},
        {"document", {{"before", before}, {"after", after}}}}, "Rejected");
    require(rejected.at("message").get<std::string>().find("changed") != std::string::npos,
            "Stale device read rejected for the wrong reason");
    require(observed() == stale_counts, "Stale snapshot performed a settings write or motion");
    require(!std::filesystem::exists(scratch / "controller-backups"),
            "Stale snapshot crossed the durable settings transaction boundary");

    // Read-only firmware compensation registers may change without changing
    // the settings being applied. They must not create a false stale review.
    before = send({{"action", "controller_settings_read"}}, "Applied", false,
                  [&] { pkm_backlash(0,0,4,0); }).at("details").at("snapshot");
    const auto beforeInventoryApply = observed();
    send({{"action", "controller_settings_apply"},
          {"expected_revision", core.snapshot().at("revision")},
          {"document", {{"before", before}, {"after", before}}}});
    require(observed()==beforeInventoryApply,"Read-only backlash refresh caused a device write");

    // A probe-only read must not make older full GPIO data look freshly sampled.
    auto scan = send({{"action", "diagnostics_read"}}).at("details").at("inputs");
    require(scan.contains("pins"), "Explicit idle scan lacks GPIO readings");
    send({{"action", "probe_input"},
          {"settings", {{"pin_number", 19}, {"active_low", true}, {"input_verified", false}}}});
    wait([&] { return core.snapshot().at("diagnostics").at("inputs").contains("probe"); });
    const auto inputs = core.snapshot().at("diagnostics").at("inputs");
    require(inputs.size() == 1 && !inputs.contains("pins"),
            "Probe read freshened a stale full GPIO snapshot");

    // Commission only the link-only fixture and complete one short real plan.
    const auto configuration = send({{"action", "configuration"}}).at("details").at("configuration");
    config.hardware = {{"serial", 12345}, {"fingerprint", configuration.at("fingerprint")},
        {"axes", configuration.at("axes")}, {"controlled_axes_mask", 7}, {"slot_us", 1000},
        {"max_pulses_per_slot", 125}, {"physical_estop_verified", true},
        {"direction_and_scale_verified", true}, {"fault_inputs_reviewed", true},
        {"pwm_channel", 5}, {"enable_pe_output", 2}, {"pwm_pin_number", 17},
        {"enable_pin", 0}, {"direction_pin", 0}, {"enable_active_high", true}, {"cw_level", 1},
        {"spindle_verified", true}, {"pe_output_failsafe_verified", true},
        {"pwm_frequency_hz", 20000}, {"spindle_max_rpm", 18000}, {"spindle_stop_delay", 0.},
        {"spindle_start_delay", 0.}};
    send({{"action", "settings"}, {"config", config.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    send({{"action", "home"}, {"position", {10., 20., -30.}}});
    send({{"action", "reset"}});
    require(core.snapshot().at("prepared") == true && core.snapshot().at("armed") == true,
            "Fixture did not prepare and arm for offline plan");
    const std::string source = "G21G90G94\nG1X10.1Y20Z-30F600\nG1X10Y20Z-30\nM2\n";
    const auto file = scratch / "completed-before-idle-fault.nc";
    persistence::durable_bytes(file, source);
    config = MachineConfig::from_json(core.snapshot().at("config"));
    // A slow disk or virus scan can hold up each planner-engine launch for longer than the
    // controller's 300 ms communication watchdog. The motion owner must keep servicing the
    // controller through that, so this run has to complete instead of tripping the mock's
    // failsafe ("PoKeys reported a fault or left RUNNING").
    _putenv_s("CONTOUR_ENGINE_LAUNCH_DELAY_MS", "450");
    pkm_reset_silence();
    send({{"action", "run"}, {"path", path_to_utf8(file)}, {"source_hash", sha256(source)},
          {"config_signature", planner::config_signature(config)},
          {"preview_start", core.snapshot().at("machine")}}, "Applied", true);
    _putenv_s("CONTOUR_ENGINE_LAUNCH_DELAY_MS", "");
    require(core.snapshot().at("latency").at("longest_pause_session_ms").get<double>() < 300.,
            "Motion owner stopped servicing the controller during a slow engine launch");
    // Measured at the simulated controller itself: through the slow planner start, the program and
    // the planner's shutdown, it never went 100 ms without a message (its watchdog trips at 300).
    require(pkm_max_silence_us() < 100000,
            "The controller went " + std::to_string(pkm_max_silence_us() / 1000) +
                " ms without a message during a program with a slow planner start");
    {
      // home survives controller power cycle (1.12.0). The mock creates a fresh device on
      // every connect, so its step counters restart at 0 exactly as the PoKeys does after
      // power-off. Machine and work numbers must come back identical, trusted, no warning.
      const std::string move = "G21G90G94\nG1X15F600\nM2\n";
      const auto move_file = scratch / "before-power-cycle.nc";
      persistence::durable_bytes(move_file, move);
      send({{"action", "run"}, {"path", path_to_utf8(move_file)}, {"source_hash", sha256(move)},
            {"config_signature", planner::config_signature(config)},
            {"preview_start", core.snapshot().at("machine")}}, "Applied", true);
      wait([&] { return core.snapshot().at("phase") == "Ready"; });
      send({{"action", "work_zero"}, {"axis", 0}});
      const auto kept = core.snapshot();
      require(kept.at("reference_trust") == 1, "Home was not trusted before the power cycle");
      auto reconnect_after_power_cycle = [&] {
        send({{"action", "disconnect"}});
        send(connect, "Applied", false, [&] {
          fixture();
          pkm_probe_pin_function(130);
          pkm_backlash(0, 0, 4, 0);
        });
        return core.snapshot();
      };
      const auto back = reconnect_after_power_cycle();
      for (int i = 0; i < 3; ++i)
        require(std::abs(back.at("machine")[i].get<double>() - kept.at("machine")[i].get<double>()) < 1e-9 &&
                    std::abs(back.at("work")[i].get<double>() - kept.at("work")[i].get<double>()) < 1e-9,
                "Power cycle changed the numbers: " + kept.dump() + " -> " + back.dump());
      require(back.at("reference_trust") == 1 &&
                  back.at("reference_reason") == persistence::kHomeKeptPowerCycle,
              "Power cycle after a clean stop asked for review: " + back.dump());
      // A second reconnect without motion: the kept mapping was saved on connect.
      const auto again = reconnect_after_power_cycle();
      require(std::abs(again.at("machine")[0].get<double>() - kept.at("machine")[0].get<double>()) < 1e-9 &&
                  again.at("reference_trust") == 1 &&
                  again.at("reference_reason") != persistence::kHomeKeptPowerCycle,
              "Second reconnect changed the numbers: " + again.dump());
      {
        // Connecting and closing again without moving keeps a warning's own
        // reason; it is not replaced by a generic one.
        send({{"action", "disconnect"}});
        auto record = persistence::Store(scratch).load_reference();
        record["clean"] = false;
        record["clean_shutdown"] = false;
        record["uncertainty"] = "Lost link during the last job";
        persistence::durable_json(scratch / "reference.json",
            {{"schema", 2}, {"record", record}, {"checksum", sha256(record.dump())}});
        auto warned = reconnect_after_power_cycle();
        require(warned.at("reference_trust") == 2 &&
                    warned.at("reference_reason") == "Lost link during the last job",
                "Unclean record did not restore with its reason: " + warned.dump());
        warned = reconnect_after_power_cycle();
        require(warned.at("reference_trust") == 2 &&
                    warned.at("reference_reason") == "Lost link during the last job",
                "A close without moving replaced the warning's reason: " + warned.dump());
        send({{"action", "confirm_home"}});
        require(core.snapshot().at("reference_trust") == 1, "Confirm did not clear the warning");
      }
      send({{"action", "reset"}});
      require(core.snapshot().at("armed") == true, "Reset after the power cycle did not arm");
      // Put G54 back to 0 (work = machine) for the later checks, then return to X10.
      send({{"action", "work_set"}, {"axis", 0}, {"value", core.snapshot().at("machine")[0]}});
      config = MachineConfig::from_json(core.snapshot().at("config"));
      // Return to X10 so the later program checks start where they always did.
      const std::string back_to_start = "G21G90G94\nG1X10F600\nM2\n";
      const auto back_file = scratch / "after-power-cycle.nc";
      persistence::durable_bytes(back_file, back_to_start);
      send({{"action", "run"}, {"path", path_to_utf8(back_file)}, {"source_hash", sha256(back_to_start)},
            {"config_signature", planner::config_signature(config)},
            {"preview_start", core.snapshot().at("machine")}}, "Applied", true);
      wait([&] { return core.snapshot().at("phase") == "Ready"; });
      require(std::abs(core.snapshot().at("machine")[0].get<double>() - 10.) < 1e-9,
              "Kept Home did not move back to machine X10");
      {
        // restart keeps a running spindle (1.12.0): the operator started the spindle at the
        // program's speed, then restarts from a line. The approach runs with it on: no OFF,
        // no OFF wait, no 15 s speed wait.
        send({{"action", "air_run"}, {"enabled", false}});
        send({{"action", "spindle"}, {"rpm", 1000.}, {"direction", 1}});
        const std::string job = "G21G90G94\nG0Z-25\nM3S1000\nG1X12F600\nG1X14\nG1X16\nM5\nM2\n";
        const auto job_file = scratch / "restart-running-spindle.nc";
        persistence::durable_bytes(job_file, job);
        const auto start = core.snapshot().at("machine");
        bool waited = false;
        std::string seen;
        QElapsedTimer watch;
        watch.start();
        const auto restart_cmd = Json{{"action", "run"}, {"path", path_to_utf8(job_file)},
            {"source_hash", sha256(job)}, {"config_signature", planner::config_signature(config)},
            {"original_start", start}, {"from_line", 5}, {"approach_from", start}};
        const auto snapshot = core.snapshot();
        ipc::Envelope command{ipc::Kind::Command, core.boot(),
            snapshot.at("generation").get<std::uint64_t>(),
            snapshot.at("operation").get<std::uint64_t>(), ++id, restart_cmd};
        require(core.enqueue(command), "Restart admission failed");
        auto activate_cmd = command;
        activate_cmd.command = ++id;
        activate_cmd.operation = command.command;
        activate_cmd.body = {{"action", "activate"}};
        require(core.enqueue(activate_cmd), "Restart activation failed");
        while (watch.elapsed() < 12000) {
          {
            std::lock_guard lock(mutex);
            if (results.contains(command.command)) break;
          }
          const auto m = core.snapshot().value("message", std::string{});
          if (m.find("Spindle OFF wait") != std::string::npos ||
              m.find("Spindle speed wait") != std::string::npos) {
            waited = true;
            seen = m;
          }
          core.heartbeat();
          app.processEvents();
          QThread::msleep(1);
        }
        Json done;
        {
          std::lock_guard lock(mutex);
          require(results.contains(command.command), "Restart did not finish: " + core.snapshot().dump());
          done = results.at(command.command);
        }
        core.acknowledge(command.command);
        require(done.at("status") == "Applied", "Restart failed: " + done.dump());
        // The program's own M5 at its end may wait; nothing before the approach may.
        require(!waited || seen.find("Spindle OFF wait") != std::string::npos && watch.elapsed() < 6000,
                "Restart with the spindle already at speed waited for it: " + seen);
        require(watch.elapsed() < 6000, "Restart with the spindle running took the 15 s speed wait");
        send({{"action", "spindle_off"}});
        send({{"action", "air_run"}, {"enabled", true}});
        const std::string home_again = "G21G90G94\nG1X10Z-30F600\nM2\n";
        const auto home_file = scratch / "after-restart.nc";
        persistence::durable_bytes(home_file, home_again);
        send({{"action", "run"}, {"path", path_to_utf8(home_file)}, {"source_hash", sha256(home_again)},
              {"config_signature", planner::config_signature(config)},
              {"preview_start", core.snapshot().at("machine")}}, "Applied", true);
        wait([&] { return core.snapshot().at("phase") == "Ready"; });
      }
      {
        // Undo of a work-zero change (1.12.0): work_restore puts the previous offset back
        // exactly, and refuses (writing nothing) if the offset changed since the console saw it.
        auto g54 = [&] { return MachineConfig::from_json(core.snapshot().at("config")).get_work_offset("G54"); };
        const auto before = g54();
        send({{"action", "work_set"}, {"axis", 1}, {"value", 3.}});
        const auto after = g54();
        require(after != before, "work_set did not change G54");
        const auto stale = send({{"action", "work_restore"}, {"fixture", "G54"}, {"offset", before},
                                 {"expected_offset", before}}, "Rejected");
        require(g54() == after && stale.at("message").get<std::string>().find("changed") != std::string::npos,
                "A stale Undo changed the work zero: " + stale.dump());
        send({{"action", "work_restore"}, {"fixture", "G54"}, {"offset", before}, {"expected_offset", after}});
        require(g54() == before, "Undo did not restore the previous work zero exactly");
        config = MachineConfig::from_json(core.snapshot().at("config"));
      }
    }
    {
      // A reply arriving 150 ms late mid-program: the controller's queue runs empty, the machine
      // pauses, and the program still completes at its exact end (Mach3's way), instead of
      // the job stopping with "Insufficient motion buffer time".
      const std::string longer = "G21G90G94\nG1X40F3000\nG1X10\nM2\n";
      const auto longer_file = scratch / "late-reply.nc";
      persistence::durable_bytes(longer_file, longer);
      const auto here = core.snapshot().at("machine");
      pkm_submit_delay_at(6, 150);
      send({{"action", "run"}, {"path", path_to_utf8(longer_file)}, {"source_hash", sha256(longer)},
            {"config_signature", planner::config_signature(config)}, {"preview_start", here}},
           "Applied", true);
      require(store.recovery().at("outcome") == "Complete" && core.snapshot().at("machine") == here,
              "A late reply mid-program stopped the job or ended in the wrong place");
    }
    {
      // 1.11.2 jogging through the whole service with the simulated controller's real queue and
      // 300 ms watchdog: a tap released at once still moves; a held jog and a direction change
      // move and stop; the controller is never left without a message for 100 ms.
      auto pause_ms = [&](int ms) {
        QElapsedTimer timer;
        timer.start();
        wait([&] { return timer.elapsed() >= ms; });
      };
      auto start_jog = [&](Json body) {
        const auto snapshot = core.snapshot();
        ipc::Envelope command{ipc::Kind::Command, core.boot(),
            snapshot.at("generation").get<std::uint64_t>(),
            snapshot.at("operation").get<std::uint64_t>(), ++id, std::move(body)};
        require(core.enqueue(command), "Jog admission failed");
        auto activate = command;
        activate.command = ++id;
        activate.operation = command.command;
        activate.body = {{"action", "activate"}};
        require(core.enqueue(activate), "Jog activation admission failed");
        return command.command;
      };
      auto control = [&](std::uint64_t operation, Json body) {
        ipc::Envelope command{ipc::Kind::Command, core.boot(),
            core.snapshot().at("generation").get<std::uint64_t>(), operation, ++id, std::move(body)};
        require(core.enqueue(command), "Jog control admission failed");
        return command.command;
      };
      auto finished = [&](std::uint64_t command) {
        wait([&] {
          std::lock_guard lock(mutex);
          return results.contains(command);
        });
        std::lock_guard lock(mutex);
        core.acknowledge(command);
        return results.at(command);
      };
      auto machine = [&] { return core.snapshot().at("machine").get<std::array<double, 3>>(); };
      std::uint64_t generation = 100;
      pkm_reset_silence();
      // A tap: the release follows the jog immediately.
      auto before = machine();
      auto jog = start_jog({{"action", "jog"}, {"vector", {1., 0., 0.}}, {"feed", 600.},
                            {"input_generation", ++generation}});
      auto release = control(jog, {{"action", "jog_release"}, {"input_generation", generation}});
      require(finished(release).at("status") == "Applied", "Tap release was not applied");
      require(finished(jog).at("status") == "Applied", "Tap jog failed: " + core.snapshot().dump());
      wait([&] { return core.snapshot().at("phase") == "Ready"; });
      auto after = machine();
      require(after[0] - before[0] >= .099 && after[0] - before[0] <= .14 && after[1] == before[1] &&
                  after[2] == before[2],
              "A tap released at once did not make its short move");
      // Held for 0.4 s with lease renewals, then released.
      before = after;
      jog = start_jog({{"action", "jog"}, {"vector", {-1., 0., 0.}}, {"feed", 600.},
                       {"input_generation", ++generation}});
      for (int n = 0; n < 4; ++n) {
        pause_ms(100);
        control(jog, {{"action", "jog_intent"}, {"vector", {-1., 0., 0.}},
                      {"input_generation", generation}});
      }
      release = control(jog, {{"action", "jog_release"}, {"input_generation", generation}});
      require(finished(jog).at("status") == "Applied", "Held jog failed: " + core.snapshot().dump());
      finished(release);
      wait([&] { return core.snapshot().at("phase") == "Ready"; });
      after = machine();
      require(before[0] - after[0] > .5, "A held jog did not move");
      // Direction change while held: X, then Y.
      before = after;
      jog = start_jog({{"action", "jog"}, {"vector", {1., 0., 0.}}, {"feed", 600.},
                       {"input_generation", ++generation}});
      pause_ms(150);
      control(jog, {{"action", "jog_intent"}, {"vector", {0., 1., 0.}}, {"input_generation", generation}});
      // X keeps its queued motion (about 130 ms) and stops first; keep Y held well past that.
      for (int n = 0; n < 8; ++n) {
        pause_ms(100);
        control(jog, {{"action", "jog_intent"}, {"vector", {0., 1., 0.}},
                      {"input_generation", generation}});
      }
      release = control(jog, {{"action", "jog_release"}, {"input_generation", generation}});
      require(finished(jog).at("status") == "Applied", "Direction change failed: " + core.snapshot().dump());
      finished(release);
      wait([&] { return core.snapshot().at("phase") == "Ready"; });
      after = machine();
      require(after[0] > before[0] + .05 && after[1] > before[1] + .05, "Direction change did not move X then Y: " + Json(before).dump() + " -> " + Json(after).dump() + " " + core.snapshot().value("message", std::string{}));
      // A one-step jog moves exactly its step.
      before = after;
      jog = start_jog({{"action", "jog"}, {"vector", {0., -1., 0.}}, {"feed", 600.}, {"step", 1.},
                       {"input_generation", ++generation}});
      require(finished(jog).at("status") == "Applied", "Step jog failed");
      wait([&] { return core.snapshot().at("phase") == "Ready"; });
      after = machine();
      require(std::abs(before[1] - after[1] - 1.) < 1e-6, "A 1 mm step did not move exactly 1 mm");
      require(pkm_max_silence_us() < 100000,
              "The controller went " + std::to_string(pkm_max_silence_us() / 1000) +
                  " ms without a message while jogging");

      // The controller's watchdog (or any reported stop) puts it in state 101 while motion is
      // enabled. The connection stays; Reset clears it without Disconnect and Connect.
      const auto link_generation = core.snapshot().at("generation");
      pkm_state(101);
      wait([&] { return !core.snapshot().value("fault", std::string{}).empty(); });
      require(core.snapshot().at("connected") == true && core.snapshot().at("armed") == false &&
                  core.snapshot().at("generation") == link_generation,
              "A controller stop dropped the connection: " + core.snapshot().dump());
      send({{"action", "reset"}});
      require(core.snapshot().at("armed") == true && core.snapshot().value("fault", std::string{}).empty() &&
                  core.snapshot().at("generation") == link_generation,
              "Reset did not clear the controller stop on the same connection");
      // The same during a held jog: the jog ends with the fault, Reset then enables motion again.
      jog = start_jog({{"action", "jog"}, {"vector", {1., 0., 0.}}, {"feed", 600.},
                       {"input_generation", ++generation}});
      pause_ms(120);
      pkm_state(101);
      require(finished(jog).at("status") != "Applied", "A jog survived a controller stop");
      wait([&] { return !core.snapshot().value("fault", std::string{}).empty() &&
                        core.snapshot().at("phase") != "Running"; });
      require(core.snapshot().at("connected") == true, "A stop during a jog dropped the connection");
      send({{"action", "reset"}});
      require(core.snapshot().at("armed") == true, "Reset after a stop during a jog failed");
      jog = start_jog({{"action", "jog"}, {"vector", {1., 0., 0.}}, {"feed", 600.}, {"step", .5},
                       {"input_generation", ++generation}});
      require(finished(jog).at("status") == "Applied", "Jogging after Reset failed");
      wait([&] { return core.snapshot().at("phase") == "Ready"; });
      // Settings changed on the controller after the stop: Reset refuses and writes nothing (they
      // are reviewed after Disconnect and Connect, never silently rewritten).
      pkm_state(101);
      wait([&] { return !core.snapshot().value("fault", std::string{}).empty(); });
      const auto writes_before = pkm_writes();
      pkm_probe_pin_function(2);
      const auto changed = send({{"action", "reset"}}, "Rejected");
      require(changed.at("message").get<std::string>().find("changed after the stop") != std::string::npos &&
                  pkm_writes() == writes_before && core.snapshot().at("connected") == true &&
                  core.snapshot().at("armed") == false,
              "Reset rewrote or accepted settings changed after the stop: " + changed.dump());
      pkm_probe_pin_function(130); // back to the approved value: Reset works again
      send({{"action", "reset"}});
      require(core.snapshot().at("armed") == true, "Reset after the settings came back failed");
      // A lost reply on a stopped connection puts the link in doubt: the old rule applies again,
      // the connection is dropped and Disconnect/Connect is needed.
      pkm_state(101);
      wait([&] { return !core.snapshot().value("fault", std::string{}).empty(); });
      pkm_fail_status_once(1);
      wait([&] { return core.snapshot().at("connected") == false; });
      // The simulated controller starts from factory defaults on every connect: load the same
      // fixture and the approved probe pin back, as the real controller simply keeps them.
      send(connect, "Applied", false, [&] { fixture(); pkm_probe_pin_function(130); });
      send({{"action", "reset"}});
      require(core.snapshot().at("armed") == true, "Reset after reconnecting failed");
    }
    {
      // Leave the record the next steps expect: run the short program again.
      send({{"action", "run"}, {"path", path_to_utf8(file)}, {"source_hash", sha256(source)},
            {"config_signature", planner::config_signature(config)},
            {"preview_start", core.snapshot().at("machine")}}, "Applied", true);
    }
    const auto completed = store.recovery();
    require(completed.at("outcome") == "Complete", "Short mock G-code did not durably complete");
    send({{"action", "reset"}});
    require(core.snapshot().at("prepared") == true && core.snapshot().at("armed") == false,
            "Reset did not retain prepared but disabled fixture");

    // Another host program (Mach3's PoKeys plugin) rewrote switch, enable-polarity and speed
    // values, and its disconnect left the firmware in a stop state. Reset is refused for
    // review; the restore draft puts the approved values back through the normal verified
    // apply, and Reset then works without a new approval.
    send({{"action", "controller_settings_read"}}, "Applied", false,
         [&] { pkm_foreign_host_settings(); pkm_state(100); });
    const auto refused_reset = send({{"action", "prepare"}}, "Rejected");
    require(refused_reset.at("message").get<std::string>().find(
                "Controller settings need review:") != std::string::npos,
            "Foreign controller settings were not sent to review");
    const auto approved_config = core.snapshot().at("config");
    const auto foreign = send({{"action", "controller_settings_read"}}).at("details").at("snapshot");
    auto restore_mapping = approved_config.at("hardware");
    restore_mapping["probe_pin"] =
        approved_config.value("probe_setup", Json::object()).value("pin_number", 19u);
    const auto restored = controllers::pokeys_restore_approved_settings(foreign, restore_mapping);
    require(!controllers::pokeys_settings_diff(foreign, restored).empty() &&
                !controllers::pokeys_coordinate_mapping_changed(foreign, restored),
            "Restore draft is empty or changes the coordinate mapping");
    const auto restore_home = core.snapshot().at("reference_trust");
    // A limit stop is refused before any write. That is a plain refusal: no fault, no
    // reconnect and no Home review, because the controller is exactly as it was.
    const auto limit_counts = observed();
    const auto limited = send({{"action", "controller_settings_apply"},
          {"expected_revision", core.snapshot().at("revision")},
          {"document", {{"before", foreign}, {"after", restored}}}}, "Rejected");
    require(limited.at("message").get<std::string>().find("limit switch") != std::string::npos &&
                observed() == limit_counts && core.snapshot().at("phase") != "Fault" &&
                core.snapshot().at("connected") == true &&
                core.snapshot().at("reference_trust") == restore_home,
            "Refused settings write was treated as an uncertain outcome");
    // The watchdog emergency (101) a disconnecting host leaves behind would deadlock: Reset
    // needs the settings restored and the write needs STOPPED. The write clears it first.
    send({{"action", "controller_settings_read"}}, "Applied", false, [&] { pkm_state(101); });
    send({{"action", "controller_settings_apply"},
          {"expected_revision", core.snapshot().at("revision")},
          {"document", {{"before", foreign}, {"after", restored}}}});
    send({{"action", "reset"}});
    require(core.snapshot().at("prepared") == true && core.snapshot().at("armed") == true &&
                core.snapshot().at("config").at("hardware") == approved_config.at("hardware") &&
                core.snapshot().at("reference_trust") == restore_home,
            "Restored controller did not Reset on the unchanged approval with Home kept");
    send({{"action", "reset"}});
    require(core.snapshot().at("prepared") == true && core.snapshot().at("armed") == false,
            "Reset after restore did not disable motion");

    // A partial write is Indeterminate, durable and unprepared. Direction changes
    // invalidate saved Home before applying, including a failed/readback mismatch.
    before = send({{"action", "controller_settings_read"}}, "Applied", false,
                  [&] { pkm_settings_mismatch(1); }).at("details").at("snapshot");
    after = before;
    after["configuration"]["core"]["pin_function"][9] = 2;
    after["configuration"]["core"]["axis_config"][0] =
        before.at("configuration").at("core").at("axis_config")[0].get<unsigned>() ^ 2u;
    const auto partial_before = observed();
    const auto failed = send({{"action", "controller_settings_apply"},
        {"expected_revision", core.snapshot().at("revision")},
        {"document", {{"before", before}, {"after", after}}}}, "Indeterminate");
    require(failed.at("details").at("readback_required") == true &&
            !failed.at("details").at("error").get<std::string>().empty(),
            "Partial settings result lacks a readback requirement and cause");
    const auto backup = path_from_utf8(failed.at("details").at("backup").get<std::string>());
    require(std::filesystem::exists(backup) && persistence::read_json(backup) == before,
            "Partial write has no exact durable before snapshot");
    const auto marker = scratch / "reference-mapping-invalid.json";
    require(std::filesystem::exists(marker) && !persistence::read_json(marker).empty(),
            "Coordinate mapping uncertainty did not persist");
    const auto fault = core.snapshot();
    require(fault.at("prepared") == false && fault.at("armed") == false && fault.at("phase") == "Fault",
            "Partial write left old preparation or motion authorization active");
    require(fault.at("reference_trust") == unsigned(ReferenceTrust::Missing),
            "Partial coordinate mapping write preserved trusted Home");
    require(observed().at("writes").get<int>() > partial_before.at("writes").get<int>() &&
            observed().at("submits") == partial_before.at("submits"),
            "Partial settings fixture did not write, or submitted movement");

    // A latched uncertain-write fault requires reconnect before readback. This
    // differs from a newly connected controller's known firmware-stopped state.
    const auto partial_after = observed();
    const auto blocked = send({{"action", "controller_settings_read"}}, "Rejected");
    require(blocked.at("message").get<std::string>().find("fault") != std::string::npos,
            "Latched write fault failed to require explicit reconnect");
    require(observed() == partial_after,
            "Rejected fault readback retried settings or submitted motion");
    // The idle status poll retires a faulted transport asynchronously. Wait for
    // its generation change before addressing the explicit reconnect sequence.
    const auto fault_generation = fault.at("generation").get<std::uint64_t>();
    wait([&] {
      const auto status = core.snapshot();
      return !status.at("connected").get<bool>() &&
             status.at("generation").get<std::uint64_t>() > fault_generation;
    });
    send({{"action", "disconnect"}});
    send(connect, "Applied", false, [&] { pkm_settings_mismatch(0); fixture(); });
    const auto reconnect_counts = observed();
    const auto actual = send({{"action", "controller_settings_read"}}).at("details").at("snapshot");
    require(actual != after, "Failed write was presented as successful configuration after reconnect");
    require(observed() == reconnect_counts, "Reconnect readback retried settings or submitted motion");
    const auto reconnected = core.snapshot();
    require(reconnected.at("reference_trust") == unsigned(ReferenceTrust::Missing) &&
            reconnected.at("prepared") == false && reconnected.at("armed") == false,
            "Reconnect revived old Home or preparation after uncertain mapping write");
    require(std::filesystem::exists(marker), "Reconnect retired the Home invalidation marker");
    require(store.recovery() == completed,
            "Later idle settings failure relabeled the completed program recovery record");
    core.shutdown();
    wait([&] { return core.finished(); });
    require(store.recovery() == completed, "Shutdown overwrote the completed program recovery record");
    std::cout << checks << " service/settings checks passed; explicit mock DLL only, no hardware\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "After " << checks << " checks: " << error.what() << '\n';
    return 1;
  }
}
