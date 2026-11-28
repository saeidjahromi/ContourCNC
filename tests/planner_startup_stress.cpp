#include <contour/ipc/client.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <iostream>

using namespace contour;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  unsigned completed = 0;
  try {
    if (argc < 4)
      throw std::runtime_error("Expected service, engine, scratch, optional iteration count");
    const unsigned iterations = argc > 4 ? std::stoul(argv[4]) : 64;
    auto root = domain::path_from_utf8(argv[3]) / domain::unique_id();
    for (unsigned iteration = 0; iteration < iterations; ++iteration) {
      ipc::Client client;
      service::Options options;
      options.data = root / std::to_string(iteration);
      options.engine = domain::path_from_utf8(argv[2]);
      options.simulation_only = true;
      std::string error;
      std::map<std::uint64_t, domain::Json> results;
      QObject receiver;
      QObject::connect(&client, &ipc::Client::received, &receiver, [&](const QByteArray &bytes) {
        auto j = domain::Json::parse(bytes.toStdString());
        if (j.at("kind") == "result" && j.at("body").value("status", std::string{}) != "Accepted")
          results[j.at("command").get<std::uint64_t>()] = j.at("body");
      });
      QObject::connect(&client, &ipc::Client::connectionError, &receiver,
                       [&](const QString &value) { error = value.toStdString(); });
      auto wait = [&](auto predicate) {
        QElapsedTimer time;
        time.start();
        while (!predicate() && time.elapsed() < 5000) {
          app.processEvents();
          QThread::msleep(1);
          if (!error.empty())
            throw std::runtime_error(error);
        }
        if (!predicate())
          throw std::runtime_error("Startup/result timed out: " + client.state().dump());
      };
      client.launch(QString::fromUtf8(argv[1]), options);
      wait([&] { return client.state().contains("phase"); });
      auto connect = client.command({{"action", "connect"}, {"provider", "simulation"}});
      wait([&] { return results.contains(connect); });
      if (results.at(connect).at("status") != "Applied")
        throw std::runtime_error(results.at(connect).dump());
      wait([&] { return client.state().value("connected", false); });
      auto close = client.command({{"action", "shutdown"}}, true);
      wait([&] { return results.contains(close); });
      if (results.at(close).at("status") != "Applied")
        throw std::runtime_error(results.at(close).dump());
      client.finish();
      wait([&] { return !client.isRunning(); });
      ++completed;
    }
    std::cout
        << completed
        << " repeated service startup/connect/terminal-shutdown cycles passed; simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "After " << completed << " cycles: " << error.what() << '\n';
    return 1;
  }
}
