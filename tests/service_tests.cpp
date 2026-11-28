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
  int checks = 0;
  try {
    auto root = std::filesystem::path(argv[3]) / domain::unique_id();
    persistence::Store store(root);
    domain::MachineConfig cfg;
    cfg.steps_per_mm = {160, 160, 160};
    cfg.max_feed = {4000, 4000, 4000};
    cfg.acceleration = {150, 150, 150};
    cfg.hardware["direction_invert_mask"] = 4u;
    store.save_config(cfg);
    ipc::Client client;
    service::Options opts;
    opts.data = root;
    opts.engine = argv[2];
    opts.simulation_only = true;
    opts.simulation_speed = 1.;
    std::map<std::uint64_t, domain::Json> results;
    std::string error;
    QObject::connect(&client, &ipc::Client::received, &app, [&](const QByteArray &bytes) {
      auto j = domain::Json::parse(bytes.toStdString());
      if (j.at("kind") == "result" && j.at("body").value("status", std::string{}) != "Accepted")
        results[j.at("command").get<std::uint64_t>()] = j.at("body");
    });
    QObject::connect(&client, &ipc::Client::connectionError, &app,
                     [&](const QString &s) { error = s.toStdString(); });
    client.launch(QString::fromLocal8Bit(argv[1]), opts);
    auto wait = [&](std::function<bool()> condition, int timeout = 10000) {
      QElapsedTimer clock;
      clock.start();
      while (!condition() && clock.elapsed() < timeout) {
        app.processEvents();
        QThread::msleep(2);
        if (!error.empty())
          throw std::runtime_error(error);
      }
      if (!condition())
        throw std::runtime_error("Timed out at check " + std::to_string(checks));
      ++checks;
    };
    wait([&] { return client.state().contains("phase"); });
    auto send = [&](domain::Json body, bool priority = false) {
      auto id = client.command(std::move(body), priority);
      wait([&] { return results.contains(id); });
      auto r = results.at(id);
      if (r.value("status", std::string{}) != "Applied")
        throw std::runtime_error(r.dump());
      return r;
    };
    send({{"action", "connect"}, {"provider", "simulation"}});
    wait([&] { return client.state().value("connected", false); });
    send({{"action", "home"}, {"position", {0., 0., 0.}}});
    send({{"action", "reset"}});
    wait([&] { return client.state().value("armed", false); });
    send({{"action", "jog"}, {"vector", {0., 0., -1.}}, {"step", .1}, {"feed", 300.},
          {"input_generation", 1u}});
    wait([&] {
      return client.state().at("counts").at(2) == 16 &&
             std::abs(client.state().at("machine").at(2).get<double>() + .1) < 1e-9;
    });
    send({{"action", "jog"}, {"vector", {0., 0., 1.}}, {"step", .1}, {"feed", 300.},
          {"input_generation", 2u}});
    wait([&] { return client.state().at("counts").at(2) == 0; });
    auto job = root / "roundtrip.nc";
    persistence::durable_bytes(job, "G21G90G94\nG1X10Y10Z-10F1200\nG1X0Y0Z0\nM2\n");
    auto text = std::string("G21G90G94\nG1X10Y10Z-10F1200\nG1X0Y0Z0\nM2\n");
    auto id = client.command({{"action", "run"},
                              {"path", job.string()},
                              {"source_hash", domain::sha256(text)},
                              {"config_signature", planner::config_signature(cfg)},
                              {"preview_start", {0., 0., 0.}}});
    wait([&] { return client.state().value("phase", std::string{}) == "Running"; });
    wait([&] { return client.state().at("machine").at(2).get<double>() < -.2; });
    auto pause = client.command({{"action", "pause"}}, true);
    wait([&] { return client.state().value("phase", std::string{}) == "Paused"; });
    auto held = client.state().at("machine");
    if (client.state().at("counts").at(2).get<std::int64_t>() <= 0)
      throw std::runtime_error("Reversed Z G-code did not produce positive raw counters");
    QThread::msleep(150);
    app.processEvents();
    if (client.state().at("machine") != held)
      throw std::runtime_error("Held coordinates changed");
    ++checks;
    client.command({{"action", "feed"}, {"percent", 150}}, true);
    send({{"action", "resume"}}, true);
    wait([&] { return results.contains(id); });
    if (results.at(id).value("status", std::string{}) != "Applied")
      throw std::runtime_error(results.at(id).dump());
    // Results and telemetry travel in separate pipes; completion can arrive
    // before the final coordinate snapshot without any endpoint error.
    wait([&] {
      return client.state().value("phase", std::string{}) == "Ready" &&
             client.state().at("machine") == domain::Json::array({0., 0., 0.});
    });
    if (client.state().at("machine") != domain::Json::array({0., 0., 0.}))
      throw std::runtime_error("Final endpoint mismatch");
    ++checks;
    auto next = client.command({{"action", "run"},
                                {"path", job.string()},
                                {"source_hash", domain::sha256(text)},
                                {"config_signature", planner::config_signature(cfg)},
                                {"preview_start", {0., 0., 0.}}});
    wait([&] { return client.state().value("phase", std::string{}) == "Running"; });
    send({{"action", "stop"}}, true);
    wait([&] { return !client.state().value("armed", true); });
    client.finish();
    wait([&] { return !client.isRunning(); });
    std::cout << checks << " service process checks passed; simulation only\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
