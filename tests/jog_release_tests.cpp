// Whole motion service, simulation controller. Since 1.11.2 a jog's motion is generated in the
// service (no planner process), so it starts at once, and a key released before or right after
// the start still makes a short move ("tap") instead of nothing.
//   tap  : jog then an immediate release -> moves about 0.1 mm, ends Ready, no fault
//   held : jog held by lease renewals for 0.5 s, then released -> moves further and stops
#include <contour/ipc/client.hpp>
#include <QCoreApplication>
#include <QDirIterator>
#include <QElapsedTimer>
#include <QFile>
#include <QThread>
#include <iostream>
#include <map>

using namespace contour;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    if (argc < 4)
      throw std::runtime_error("Expected service, engine and scratch paths");
    auto root = std::filesystem::absolute(argv[3]) / domain::unique_id();
    std::filesystem::create_directories(root);
    const bool held = argc > 4 && std::string(argv[4]) == "held";
    service::Options options;
    options.data = root;
    options.engine = std::filesystem::absolute(argv[2]);
    options.simulation_only = true;
    ipc::Client client;
    QObject receiver;
    std::map<std::uint64_t, domain::Json> results;
    std::string error;
    QObject::connect(&client, &ipc::Client::received, &receiver, [&](const QByteArray &bytes) {
      auto value = domain::Json::parse(bytes.toStdString());
      if (value.at("kind") == "result" && value.at("body").at("status") != "Accepted")
        results[value.at("command").get<std::uint64_t>()] = value.at("body");
    });
    QObject::connect(&client, &ipc::Client::connectionError, &receiver,
                     [&](const QString &text) { error = text.toStdString(); });
    auto wait = [&](auto condition, int ms = 8000) {
      QElapsedTimer timeout;
      timeout.start();
      while (!condition() && timeout.elapsed() < ms) {
        app.processEvents();
        QThread::msleep(1);
        if (!error.empty())
          throw std::runtime_error(error);
      }
      if (!condition())
        throw std::runtime_error("Timed out: " + client.state().dump());
    };
    auto terminal = [&](std::uint64_t id) {
      wait([&] { return results.contains(id); });
      if (results.at(id).at("status") != "Applied")
        throw std::runtime_error(results.at(id).dump());
    };
    auto send = [&](domain::Json body) { terminal(client.command(std::move(body))); };
    client.launch(QString::fromLocal8Bit(argv[1]), options);
    wait([&] { return client.state().contains("phase"); });
    send({{"action", "connect"}, {"provider", "simulation"}});
    send({{"action", "prepare"}});
    send({{"action", "home"}, {"position", {0., 0., 0.}}});
    send({{"action", "reset"}});
    const auto steps = client.state().at("config").at("steps_per_mm")[0].get<double>();
    auto jog = client.command(
        {{"action", "jog"}, {"vector", {1., 0., 0.}}, {"feed", 600.}, {"input_generation", 1}});
    if (held) {
      // Renew the lease like the console does while a key is held.
      QElapsedTimer holding;
      holding.start();
      while (holding.elapsed() < 500) {
        client.command({{"action", "jog_intent"}, {"vector", {1., 0., 0.}}, {"input_generation", 1}},
                       true);
        QElapsedTimer pause;
        pause.start();
        while (pause.elapsed() < 50) {
          app.processEvents();
          QThread::msleep(1);
        }
      }
    }
    auto release = client.command({{"action", "jog_release"}, {"input_generation", 1}}, true);
    terminal(release);
    terminal(jog);
    wait([&] { return client.state().value("phase", std::string{}) == "Ready"; });
    const auto state = client.state();
    if (!state.value("fault", std::string{}).empty())
      throw std::runtime_error("Jog ended with a fault: " + state.dump());
    const double moved = double(state.at("counts")[0].get<std::int64_t>()) / steps;
    if (state.at("counts")[1] != 0 || state.at("counts")[2] != 0)
      throw std::runtime_error("A jog moved another axis: " + state.dump());
    if (!held && (moved < .099 || moved > .14))
      throw std::runtime_error("A tap did not make its short move: " + std::to_string(moved) + " mm");
    if (held && moved < .5)
      throw std::runtime_error("A held jog moved too little: " + std::to_string(moved) + " mm");
    // The jog started at once: the service's own timing record of this jog.
    // The service writes this record in the background; give it up to 3 s to appear.
    double start_ms = -1;
    QElapsedTimer record_wait;
    record_wait.start();
    while (start_ms < 0 && record_wait.elapsed() < 3000) {
      QDirIterator files(QString::fromStdWString((root / "timing").wstring()), {"*.json"});
      while (files.hasNext()) {
        QFile file(files.next());
        if (!file.open(QIODevice::ReadOnly))
          continue;
        const auto record = domain::Json::parse(file.readAll().toStdString(), nullptr, false);
        if (record.is_object() && record.value("kind", std::string{}) == "jog" &&
            record.value("first_submit_us", std::uint64_t{}) != 0)
          start_ms = double(record.at("first_submit_us").get<std::uint64_t>() -
                            record.at("operation_start_us").get<std::uint64_t>()) / 1000.;
      }
      if (start_ms < 0) {
        app.processEvents();
        QThread::msleep(20);
      }
    }
    if (start_ms < 0 || start_ms > 30)
      throw std::runtime_error("Jog did not start promptly: first motion after " +
                               std::to_string(start_ms) + " ms");
    send({{"action", "shutdown"}});
    client.finish();
    wait([&] { return !client.isRunning(); });
    std::cout << (held ? "Held jog: " : "Tap released at once: ") << moved << " mm, first motion "
              << start_ms << " ms after the jog started; simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
