#include <contour/ipc/client.hpp>
#include <contour/persistence.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <functional>
#include <iostream>
#include <map>

using namespace contour;

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  std::string context = "startup";
  unsigned checks = 0;
  try {
    if (argc < 4)
      throw std::runtime_error("Expected service, engine and scratch arguments");
    const double jog_feed = argc > 4 ? std::stod(argv[4]) : 600.;
    const auto root = domain::path_from_utf8(argv[3]) / domain::unique_id();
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
    std::string error;
    QObject receiver;
    QObject::connect(&client, &ipc::Client::received, &receiver, [&](const QByteArray &bytes) {
      const auto value = domain::Json::parse(bytes.toStdString());
      if (value.at("kind") == "result" &&
          value.at("body").value("status", std::string{}) != "Accepted")
        results[value.at("command").get<std::uint64_t>()] = value.at("body");
    });
    QObject::connect(&client, &ipc::Client::connectionError, &receiver,
                     [&](const QString &value) { error = value.toStdString(); });
    auto require = [&](bool condition, const std::string &message) {
      if (!condition)
        throw std::runtime_error(message);
      ++checks;
    };
    auto wait = [&](const std::function<bool()> &condition, int timeout = 10000,
                    const std::function<void()> &tick = {}) {
      QElapsedTimer timer;
      timer.start();
      while (!condition() && timer.elapsed() < timeout) {
        app.processEvents();
        if (!error.empty())
          throw std::runtime_error(error);
        if (tick)
          tick();
        QThread::msleep(2);
      }
      if (!condition())
        throw std::runtime_error("Timed out: " + client.state().dump());
    };
    auto terminal = [&](std::uint64_t id) {
      wait([&] { return results.contains(id); });
      auto result = results.at(id);
      require(result.value("status", std::string{}) == "Applied", result.dump());
      return result;
    };
    auto send = [&](domain::Json body, bool priority = false) {
      return terminal(client.command(std::move(body), priority));
    };
    client.launch(QString::fromUtf8(argv[1]), options);
    wait([&] { return client.state().contains("phase"); });
    send({{"action", "connect"}, {"provider", "simulation"}});
    wait([&] { return client.state().value("connected", false); });
    send({{"action", "prepare"}});
    send({{"action", "home"}, {"position", {20., 20., -20.}}});
    send({{"action", "reset"}});

    auto position = [&] {
      return domain::as_vec3(client.state().at("machine"), "Machine position");
    };
    domain::Vec3 intent{1., 0., 0.};
    constexpr std::uint64_t input_generation = 17;
    auto jog = client.command({{"action", "jog"},
                               {"vector", intent},
                               {"feed", jog_feed},
                               {"input_generation", input_generation}});
    QElapsedTimer renewal;
    renewal.start();
    auto renew = [&] {
      if (results.contains(jog))
        throw std::runtime_error("Jog ended while intent lease was renewed: " +
                                 results.at(jog).dump() + " State: " + client.state().dump());
      if (renewal.elapsed() >= 30) {
        client.command(
            {{"action", "jog_intent"}, {"vector", intent}, {"input_generation", input_generation}},
            true);
        renewal.restart();
      }
    };
    auto change = [&](domain::Vec3 vector) {
      intent = vector;
      client.command(
          {{"action", "jog_intent"}, {"vector", intent}, {"input_generation", input_generation}},
          true);
      renewal.restart();
    };
    auto continued = [&](const std::function<bool()> &condition) {
      wait(condition, 5000, renew);
      require(!results.contains(jog), "A direction change completed the held-jog operation");
    };
    auto single_axis = [&](unsigned moving_axis, unsigned stopped_axis) {
      // Travel in the new direction alone does not prove the previous diagonal
      // segment drained. Observe a fixed axis while the other actually advances.
      auto candidate = position();
      continued([&] {
        auto current = position();
        if (std::abs(current[stopped_axis] - candidate[stopped_axis]) > .0125)
          candidate = current;
        return current[moving_axis] >= candidate[moving_axis] + 1.;
      });
      const auto settled = position();
      continued([&] { return position()[moving_axis] >= settled[moving_axis] + 1.; });
      require(std::abs(position()[stopped_axis] - settled[stopped_axis]) <= .0125,
              "A stopped axis moved after verified single-axis motion began");
    };
    context = "initial X-only jog";
    continued([&] { return position()[0] >= 21.; });
    require(std::abs(position()[1] - 20.) <= .00625, "X-only jog moved Y");
    std::cout << "X-only position: " << domain::Json(position()).dump() << std::endl;

    for (unsigned cycle = 0; cycle < 4; ++cycle) {
      context = "X to XY transition " + std::to_string(cycle);
      auto before = position();
      change({1., 1., 0.});
      continued([&] { return position()[0] >= before[0] + .5 && position()[1] >= before[1] + .5; });
      std::cout << "XY position: " << domain::Json(position()).dump() << std::endl;

      context = "XY to Y transition " + std::to_string(cycle);
      change({0., 1., 0.});
      single_axis(1, 0);

      context = "Y to X transition " + std::to_string(cycle);
      change({1., 0., 0.});
      single_axis(0, 1);
    }

    for (unsigned cycle = 0; cycle < 4; ++cycle) {
      context = "latest original X intent wins " + std::to_string(cycle);
      change({1., 1., 0.});
      QElapsedTimer draining;
      draining.start();
      continued([&] { return draining.elapsed() >= 50; });
      change({1., 0., 0.});
      single_axis(0, 1);
    }

    context = "final release";
    auto release = client.command({{"action", "jog_release"}}, true);
    change({1., 1., 0.});
    terminal(release);
    auto completed = terminal(jog);
    auto stopped = domain::as_vec3(completed.at("details").at("end"), "Drained jog endpoint");
    // Results and telemetry use separate pipes; await the matching position.
    wait([&] { return position() == stopped; });
    QElapsedTimer stationary;
    stationary.start();
    wait([&] { return stationary.elapsed() >= 400; });
    require(position() == stopped, "Jog release did not retain the drained position");
    require(client.state().value("fault", std::string{}).empty(), "Jog transition faulted");

    for (int delay : {0, 20, 60, 110, 180, 300}) {
      context = "rapid X/XY press at " + std::to_string(delay) + " ms";
      send({{"action", "home"}, {"position", {20., 20., -20.}}});
      intent = {1., 0., 0.};
      jog = client.command({{"action", "jog"}, {"vector", intent}, {"feed", 4000.},
                            {"input_generation", input_generation}});
      renewal.restart();
      QElapsedTimer gap; gap.start();
      continued([&] { return gap.elapsed() >= delay; });
      change({1., 1., 0.});
      continued([&] { return position()[0] > 20.2 && position()[1] > 20.2; });
      // Release X first: the still-held Y must continue, without another Reset.
      change({0., 1., 0.});
      single_axis(1, 0);
      terminal(client.command({{"action", "jog_release"}}, true));
      terminal(jog);
      require(client.state().value("armed", false), "Diagonal release disabled the controller");
    }

    context = "blocked direction after verified drain keeps Home";
    send({{"action", "home"}, {"position", {80., 80., 0.}}});
    intent = {0., 1., 0.};
    jog = client.command({{"action", "jog"},
                          {"vector", intent},
                          {"feed", jog_feed},
                          {"input_generation", input_generation}});
    renewal.restart();
    continued([&] { return position()[1] > 80.5; });
    change({0., 1., 1.}); // Z+ is forbidden at machine Z0.
    wait([&] { return results.contains(jog); }, 5000,
         [&] {
           if (!results.contains(jog))
             renew();
         });
    require(results.at(jog).at("status") == "Rejected", "Soft-limit direction was accepted");
    require(results.at(jog).at("message").get<std::string>().find("soft limit") !=
                std::string::npos,
            "Blocked jog did not explain the limit");
    wait([&] { return client.state().value("phase", std::string{}) == "Ready"; });
    require(client.state().value("armed", false) &&
                client.state().value("fault", std::string{}).empty(),
            "Rejected target disabled or faulted a stationary controller");
    require(client.state().at("reference_trust") == unsigned(domain::ReferenceTrust::Confirmed),
            "Rejected next direction invalidated verified Home");
    require(!std::filesystem::exists(root / "simulation" / "dirty.json"),
            "Rejected next direction left a dirty marker");
    require(persistence::Store(root / "simulation").load_reference().value("clean", false),
            "Verified stopped point was not saved clean");
    require(position()[2] == 0., "Blocked Z jog moved beyond its limit");
    send({{"action", "jog"},
          {"vector", {0., 0., -1.}},
          {"step", .1},
          {"feed", jog_feed},
          {"input_generation", input_generation + 1}});
    stopped = position();

    context = "Stop during a vector change";
    intent = {1., 0., 0.};
    jog = client.command({{"action", "jog"},
                          {"vector", intent},
                          {"feed", jog_feed},
                          {"input_generation", input_generation}});
    renewal.restart();
    continued([&] { return position()[0] >= stopped[0] + 1.; });
    change({1., 1., 0.});
    auto stop = client.command({{"action", "stop"}}, true);
    change({1., 0., 0.});
    terminal(stop);
    terminal(jog);
    wait([&] { return !client.state().value("armed", true); });
    stopped = position();
    stationary.restart();
    wait([&] { return stationary.elapsed() >= 400; });
    require(position() == stopped, "New jog intent undid Stop");
    context = "shutdown";
    send({{"action", "shutdown"}}, true);
    client.finish();
    wait([&] { return !client.isRunning(); });
    std::cout << checks << " jog transition checks passed; 20 direction changes; simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << context << ": " << error.what() << '\n';
    return 1;
  }
}
