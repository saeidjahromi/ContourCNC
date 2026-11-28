#include <contour/ipc/client.hpp>
#include <contour/persistence.hpp>
#include <contour/planner/plan.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <iostream>
#include <functional>

using namespace contour;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  unsigned checks = 0;
  std::string context = "startup";
  try {
    if (argc < 4)
      throw std::runtime_error("Expected service, engine and scratch arguments");
    auto root = domain::path_from_utf8(argv[3]) / domain::unique_id();
    persistence::Store store(root);
    domain::MachineConfig config;
    config.steps_per_mm.fill(160);
    config.max_feed.fill(4000);
    config.acceleration.fill(150);
    store.save_config(config);
    ipc::Client client;
    service::Options options;
    options.data = root;
    options.engine = domain::path_from_utf8(argv[2]);
    options.simulation_only = true;
    std::map<std::uint64_t, domain::Json> results;
    std::vector<std::uint64_t> order;
    std::string error;
    QObject::connect(&client, &ipc::Client::received, &app, [&](const QByteArray &bytes) {
      auto value = domain::Json::parse(bytes.toStdString());
      if (value.at("kind") == "result" &&
          value.at("body").value("status", std::string{}) != "Accepted") {
        auto id = value.at("command").get<std::uint64_t>();
        results[id] = value.at("body");
        order.push_back(id);
      }
    });
    QObject::connect(&client, &ipc::Client::connectionError, &app,
                     [&](const QString &value) { error = value.toStdString(); });
    auto require = [&](bool condition, const char *message) {
      if (!condition)
        throw std::runtime_error(message);
      ++checks;
    };
    auto wait = [&](const std::function<bool()> &condition, int timeout = 12000) {
      QElapsedTimer clock;
      clock.start();
      while (!condition() && clock.elapsed() < timeout) {
        app.processEvents();
        QThread::msleep(2);
        if (!error.empty())
          throw std::runtime_error(error);
      }
      if (!condition())
        throw std::runtime_error("Timed out: " + client.state().dump());
    };
    auto terminal = [&](std::uint64_t id, int timeout = 12000) {
      wait([&] { return results.contains(id); }, timeout);
      return results.at(id);
    };
    auto applied = [&](std::uint64_t id, int timeout = 12000) {
      auto value = terminal(id, timeout);
      require(value.value("status", std::string{}) == "Applied", value.dump().c_str());
      return value;
    };
    auto send = [&](domain::Json body, bool priority = false) {
      return applied(client.command(std::move(body), priority));
    };
    client.launch(QString::fromUtf8(argv[1]), options);
    wait([&] { return client.state().contains("phase"); });
    context = "disconnected settings revision";
    send({{"action", "settings"},
          {"config", config.to_json()},
          {"expected_revision", client.state().at("revision")}});
    require(terminal(client.command({{"action", "settings"},
                                     {"config", config.to_json()},
                                     {"expected_revision", 0u}}))
                    .at("status") == "Rejected",
            "Stale settings replaced newer values");
    require(terminal(client.command({{"action", "settings"}, {"config", config.to_json()}}))
                    .at("status") == "Rejected",
            "Settings without a reviewed revision were accepted");
    send({{"action", "connect"}, {"provider", "simulation"}});
    wait([&] { return client.state().value("connected", false); });
    send({{"action", "prepare"}});
    send({{"action", "home"}, {"position", {0., 0., 0.}}});
    send({{"action", "reset"}});
    context = "immediate Start/Stop";
    for (int trial = 0; trial < 12; ++trial) {
      auto move = client.command({{"action", "mdi"}, {"source", "G21G90G1X40F4000\nM2"}});
      auto stop = client.command({{"action", "stop"}}, true);
      auto stopped = applied(stop);
      applied(move);
      require(stopped.at("details").at("dispatch_timing").at("includes_sdk_acknowledgement") ==
                  false,
              "Stop dispatch measurement included SDK acknowledgement latency");
      wait([&] { return !client.state().value("armed", true); });
      require(client.state().at("machine") == domain::Json::array({0., 0., 0.}),
              "Immediate Stop allowed a pulse before activation");
      send({{"action", "confirm_home"}});
      send({{"action", "reset"}});
    }
    context = "ordered early Pause/Resume";
    auto move = client.command({{"action", "mdi"}, {"source", "G21G90G1X2F120\nM2"}});
    auto pause = client.command({{"action", "pause"}}, true),
         resume = client.command({{"action", "resume"}}, true);
    applied(move);
    applied(pause);
    applied(resume);
    require(std::find(order.begin(), order.end(), pause) <
                std::find(order.begin(), order.end(), resume),
            "Resume receipt preceded verified Hold");
    wait([&] { return client.state().at("machine").at(0) == 2.; });
    context = "step jog release does not cancel step";
    auto step = client.command({{"action", "jog"},
                                {"vector", {1., 0., 0.}},
                                {"step", .5},
                                {"feed", 60.},
                                {"input_generation", 1}});
    auto release = client.command({{"action", "jog_release"}}, true);
    applied(step);
    applied(release);
    wait([&] { return client.state().at("machine").at(0) == 2.5; });
    require(true, "Step jog was truncated by held-jog lease");
    context = "held jog loses its lease";
    auto jog = client.command(
        {{"action", "jog"}, {"vector", {1., 0., 0.}}, {"feed", 120.}, {"input_generation", 2}});
    applied(jog);
    auto jog_end = client.state().at("machine").at(0).get<double>();
    require(jog_end >= 2.5 && jog_end < 3.5, "Expired jog lease continued movement");
    context = "trusted positioning uses machine coordinates";
    send({{"action", "work_set"}, {"axis", 0}, {"value", -1.}});
    // Command acknowledgement precedes the next telemetry sample. Wait for the
    // requested work coordinate before taking its corresponding machine target.
    wait([&] { return std::abs(client.state().at("work").at(0).get<double>() + 1.) < .004; });
    auto target = client.state().at("config").at("work_offset").at(0).get<double>();
    send({{"action", "go_zero"}, {"space", "work"}, {"axes", "XY"}, {"feed", 600.}});
    wait(
        [&] { return std::abs(client.state().at("machine").at(0).get<double>() - target) < .004; });
    require(true, "Work zero was not planned in machine coordinates");
    context = "immutable program checks";
    const std::string source = "G91G1X1F600\nM2";
    auto file = root / domain::path_from_utf8("gcode-\xC3\xA7-\xE6\xB5\x8B\xE8\xAF\x95.nc");
    persistence::durable_bytes(file, source);
    auto before = client.state().at("machine");
    auto cfg = domain::MachineConfig::from_json(client.state().at("config"));
    auto bad = client.command({{"action", "run"},
                               {"path", domain::path_to_utf8(file)},
                               {"source_hash", domain::sha256(source)},
                               {"config_signature", "stale"},
                               {"preview_start", before}});
    require(terminal(bad).at("status") == "Rejected", "Stale preview signature was accepted");
    require(client.state().at("machine") == before, "Rejected run moved the controller");
    auto good = client.command({{"action", "run"},
                                {"path", domain::path_to_utf8(file)},
                                {"source_hash", domain::sha256(source)},
                                {"config_signature", planner::config_signature(cfg)},
                                {"preview_start", before}});
    applied(good);
    wait([&] {
      return std::abs(client.state().at("machine").at(0).get<double>() -
                      before.at(0).get<double>() - 1) < .004;
    });
    require(true, "Unicode program path or incremental execution failed");
    auto saved = persistence::Store(root / "simulation").recovery();
    require(saved.at("original_start") == before,
            "Recovery lost the immutable start for an incremental program");
    require(saved.at("config_signature") == planner::config_signature(cfg) &&
                saved.at("engine_hash").get<std::string>().size() == 64,
            "Recovery lost its configuration or engine identity");
    require(saved.contains("accepted_planner_counts") && saved.contains("observed_raw_counts") &&
                saved.at("reference") == client.state().at("reference"),
            "Recovery conflates accepted/observed progress or lost Home identity");
    require(client.state().at("buffer").at("queue_occupancy_known") == false &&
                client.state().at("buffer").at("queue_occupancy").is_null(),
            "Estimated horizon was mislabeled as device occupancy");
    context = "periodic and paused program recovery";
    send({{"action", "air_run"}, {"enabled", true}});
    std::string long_source = "G21G91\nM3S9000\n";
    for (int line = 0; line < 20; ++line) long_source += "G1X1F120\n";
    long_source += "M5\nM2";
    persistence::durable_bytes(file, long_source);
    before = client.state().at("machine");
    auto retained = client.command({{"action", "run"}, {"path", domain::path_to_utf8(file)},
        {"source_hash", domain::sha256(long_source)},
        {"config_signature", planner::config_signature(cfg)}, {"preview_start", before},
        {"air_run", true}});
    // Read the recovery file every 25 ms, not every 1 ms: each read holds it open while the
    // service may be replacing it. The pause must name the program's own operation.
    QElapsedTimer poll;
    poll.start();
    bool periodic_seen = false;
    wait([&] {
      if (periodic_seen || poll.elapsed() < 25) return periodic_seen;
      poll.restart();
      const auto record = persistence::Store(root / "simulation").recovery();
      periodic_seen = record.value("source_hash", std::string{}) == domain::sha256(long_source) &&
             record.value("outcome", std::string{}) == "Running" &&
             record.value("progress", domain::Json::object()).value("accepted_intervals", 0) > 500;
      return periodic_seen;
    });
    wait([&] { return client.state().value("operation", 0ull) == retained; });
    require(persistence::Store(root / "simulation").recovery().at("progress")
                .at("last_submitted_line").get<unsigned>() > 2,
            "Periodic recovery did not retain source progress while running");
    send({{"action", "pause"}}, true);
    wait([&] { return client.state().value("phase", std::string{}) == "Paused"; });
    saved = persistence::Store(root / "simulation").recovery();
    require(saved.at("outcome") == "Paused" &&
                saved.at("progress").at("checkpoint_kind") == "drained_counts",
            "Verified Pause was not durably checkpointed");
    const auto held_machine = client.state().at("machine");
    const auto held_seconds = client.state().at("run_timing").at("elapsed_seconds").get<double>();
    QElapsedTimer pause_clock; pause_clock.start();
    wait([&] { return pause_clock.elapsed() > 180; });
    require(std::abs(client.state().at("run_timing").at("elapsed_seconds").get<double>() -
                         held_seconds) < .05 && client.state().at("machine") == held_machine,
            "Pause advanced elapsed run time or position");
    require(terminal(client.command({{"action", "resume"}, {"spindle_guard", "start_spindle"}}, true))
                .at("status") == "Rejected",
            "An air run accepted a spindle-start resume");
    send({{"action", "resume"}, {"spindle_guard", "air_run"}}, true);
    require(client.state().value("spindle_rpm", 1.) == 0.,
            "Air-run resume enabled the spindle");
    send({{"action", "stop"}}, true);
    applied(retained);
    saved = persistence::Store(root / "simulation").recovery();
    require(saved.at("outcome") == "Stopped" &&
                saved.at("progress").at("suggested_restart_line").get<unsigned>() > 1,
            "Cycle Stop lost the retained reviewed-restart point");
    require(client.state().at("reference_trust") == int(domain::ReferenceTrust::Confirmed),
            "File Cycle Stop needlessly invalidated Home");
    send({{"action", "reset"}});
    context = "priority spindle off holds and prohibits silent restart";
    send({{"action", "air_run"}, {"enabled", false}});
    auto cutting = client.command({{"action", "mdi"}, {"source", "G21G90M3S9000\nG1X40F600\nM2"}});
    // Wait until the program's M3 has actually started the spindle; "Running" alone can come
    // before it, and an OFF then is (correctly) not a spindle the resume may restart.
    wait([&] { return client.state().value("phase", std::string{}) == "Running" &&
                      client.state().value("spindle_rpm", 0.) == 9000.; });
    send({{"action", "spindle_off"}}, true);
    wait([&] { return client.state().value("phase", std::string{}) == "Paused"; });
    require(client.state().value("spindle_rpm", 1.) == 0.,
            "Priority spindle OFF left the command active");
    auto refused = terminal(client.command({{"action", "resume"}}, true));
    require(refused.at("status") == "Rejected", "Resume silently restored spindle operation");
    require(terminal(client.command({{"action", "resume"}, {"spindle_guard", "confirm_running"}}, true))
                .at("status") == "Rejected", "An OFF spindle accepted already-running confirmation");
    send({{"action", "resume"}, {"spindle_guard", "start_spindle"}}, true);
    // Terminal receipts contain session identity, not a synchronous full
    // telemetry snapshot. Wait for the fresh state rather than reading the
    // previous Paused/0 rpm sample from the independent telemetry pipe.
    wait([&] { return client.state().value("phase",std::string{})=="Running" &&
                     client.state().value("spindle_rpm",0.)==9000.; });
    require(client.state().value("spindle_rpm", 0.) == 9000.,
            "Explicit spindle-start resume did not restore the programmed speed");
    send({{"action", "stop"}}, true);
    applied(cutting);
    context = "normal confirmed Stop retains Home";
    require(client.state().at("reference_trust") == int(domain::ReferenceTrust::Confirmed),
            "Normal Stop unnecessarily invalidated the machine Home");
    send({{"action", "home"},
          {"axes", {true, false, false}},
          {"position", client.state().at("machine")}});
    send({{"action", "reset"}});
    auto partial = terminal(client.command({{"action", "mdi"}, {"source", "G91G1X1F600"}}));
    require(partial.at("status") == "Applied",
            "A normal Stop/Reset required another Home confirmation");
    context = "integrated simulated touch off";
    send({{"action", "mdi"}, {"source", "G21G90G1Z-20F1200\nM2"}});
    auto probe = client.command(
        {{"action", "probe"},
         {"settings", {{"pin_number", 19}, {"active_low", true}, {"plate_thickness", 10.}}}});
    auto touched = applied(probe, 40000);
    require(touched.at("details").at("work_offset_z") == -42.,
            "Probe committed the wrong work offset");
    wait([&] {
      return !client.state().value("armed", true) &&
             client.state().at("config").at("work_offset").at(2) == -42.;
    });
    require(persistence::read_json(root / "simulation" / "recovery.json").at("kind") == "probe",
            "Probe observation was mislabeled as a G-code job");
    require(persistence::Store(root / "simulation").recovery().at("source_hash") == saved.at("source_hash"),
            "Probing hid the last file job's recovery record");
    context = "terminal shutdown receipt";
    auto closing = client.command({{"action", "shutdown"}}, true);
    applied(closing);
    client.finish();
    wait([&] { return !client.isRunning(); });
    require(persistence::read_json(root / "simulation" / "recovery.json").at("kind") == "probe" &&
                persistence::Store(root / "simulation").recovery().at("source_hash") == saved.at("source_hash"),
            "Idle shutdown overwrote the probe observation or retained file job");
    std::cout << checks << " service control regression checks passed; simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << context << ": " << error.what() << '\n';
    return 1;
  }
}
