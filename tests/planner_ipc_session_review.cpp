#include <contour/ipc/client.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QLocalServer>
#include <QLocalSocket>
#include <QThread>
#include <QTimer>
#include <algorithm>
#include <array>
#include <functional>
#include <iostream>
#include <map>
#include <optional>

using namespace contour;
using domain::Json;

// A protocol peer with deliberately reordered observations, never a controller.
int scripted_service(QCoreApplication &app) {
  auto arguments = app.arguments();
  auto argument = [&](const QString &key) { return arguments.at(arguments.indexOf(key) + 1); };
  const auto endpoint = argument("--endpoint");
  const auto token = argument("--token").toStdString();
  const std::string boot = "scripted-session-review";
  std::uint64_t generation = 4, operation = 100, revision = 1;
  std::array<QLocalServer, 3> servers;
  std::array<QLocalSocket *, 3> sockets{};
  std::array<ipc::Decoder, 3> decoders{ipc::Decoder(false), ipc::Decoder(true),
                                       ipc::Decoder(false)};
  std::array<bool, 3> authenticated{};
  std::optional<ipc::Envelope> pending, old_terminal;
  bool initialized = false;
  auto session = [&] {
    return Json{{"boot", boot},
                {"generation", generation},
                {"operation", operation},
                {"snapshot_revision", revision}};
  };
  auto write = [&](int channel, ipc::Envelope value) {
    sockets[channel]->write(ipc::encode(value));
    sockets[channel]->flush();
  };
  auto telemetry = [&](Json identity, const std::string &marker) {
    identity["phase"] = "Ready";
    identity["marker"] = marker;
    write(2, {ipc::Kind::Telemetry, boot, identity.at("generation").get<std::uint64_t>(),
              identity.at("operation").get<std::uint64_t>(), 0, std::move(identity)});
  };
  auto result = [&](const ipc::Envelope &command, const std::string &status, bool starts = false) {
    Json body{{"action", command.body.at("action")}, {"status", status}, {"session", session()}};
    ipc::Envelope reply{ipc::Kind::Result,  boot,
                        command.generation, starts ? command.command : command.operation,
                        command.command,    std::move(body)};
    write(0, reply);
    return reply;
  };
  for (int channel = 0; channel < 3; ++channel) {
    QObject::connect(&servers[channel], &QLocalServer::newConnection, &app, [&, channel] {
      auto *socket = servers[channel].nextPendingConnection();
      sockets[channel] = socket;
      auto read = [&, channel, socket] {
        try {
          for (const auto &command : decoders[channel].append(socket->readAll())) {
            if (!authenticated[channel]) {
              if (command.kind != ipc::Kind::Hello || command.body.at("token") != token)
                throw std::runtime_error("Invalid scripted peer authentication");
              authenticated[channel] = true;
              write(channel, {ipc::Kind::Hello, boot, generation, operation, 0, Json::object()});
              if (!initialized && std::all_of(authenticated.begin(), authenticated.end(),
                                              [](bool v) { return v; })) {
                initialized = true;
                telemetry(session(), "initial");
              }
              continue;
            }
            if (command.kind == ipc::Kind::Heartbeat || command.kind == ipc::Kind::Acknowledge)
              continue;
            const auto action = command.body.at("action").get<std::string>();
            if (action == "activate") {
              if (!pending || command.operation != pending->command)
                throw std::runtime_error("Activation lost its pending target");
              operation = pending->command;
              revision += 2;
              auto reply = result(*pending, "Rejected", true);
              if (!old_terminal)
                old_terminal = reply;
              pending.reset();
              continue;
            }
            if (command.generation != generation || command.operation != operation)
              throw std::runtime_error("Client sent an expired session after a terminal receipt");
            if (action == "mdi") {
              pending = command;
              write(0, {ipc::Kind::Result,
                        boot,
                        command.generation,
                        command.command,
                        command.command,
                        {{"action", action}, {"status", "Accepted"}}});
              if (old_terminal)
                write(0, *old_terminal); // A replay cannot cancel a newer reservation.
            } else if (action == "advance_session") {
              ++generation;
              operation = 900;
              revision += 2;
              result(command, "Rejected"); // Original envelope, newer authoritative body.
            } else if (action == "stale_delivery") {
              telemetry({{"boot", boot},
                         {"generation", 4ull},
                         {"operation", 100ull},
                         {"snapshot_revision", 2ull}},
                        "stale");
              write(0, *old_terminal);
              QTimer::singleShot(80, &app, [&, command] { result(command, "Applied"); });
            } else if (action == "fresh_telemetry") {
              ++revision;
              telemetry(session(), "fresh");
              result(command, "Applied");
            } else if (action == "jog") {
              result(command, "Rejected"); // Admission rejected before reservation.
            } else if (action == "shutdown") {
              result(command, "Applied");
              QTimer::singleShot(100, &app, &QCoreApplication::quit);
            } else {
              result(command, "Applied");
            }
          }
        } catch (const std::exception &error) {
          std::cerr << error.what() << std::endl;
          app.exit(2);
        }
      };
      QObject::connect(socket, &QLocalSocket::readyRead, socket, read);
      if (socket->bytesAvailable())
        QMetaObject::invokeMethod(socket, read, Qt::QueuedConnection);
    });
    if (!servers[channel].listen(endpoint +
                                 QStringList{"-normal", "-priority", "-telemetry"}[channel]))
      throw std::runtime_error("Cannot open scripted peer pipe");
  }
  QTimer::singleShot(25000, &app, [&] { app.exit(3); });
  const auto code = app.exec();
  for (auto *&socket : sockets)
    if (socket) {
      QObject::disconnect(socket, nullptr, nullptr, nullptr);
      delete socket;
      socket = nullptr;
    }
  return code;
}

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  if (app.arguments().contains("--endpoint"))
    return scripted_service(app);
  std::string context = "startup";
  unsigned checks = 0;
  try {
    ipc::Client client;
    service::Options options;
    options.simulation_only = true;
    options.data = (argc > 1 ? domain::path_from_utf8(argv[1])
                             : std::filesystem::current_path() / "session-peer-data") /
                   domain::unique_id();
    std::map<std::uint64_t, Json> results;
    std::string error;
    QObject receiver;
    QObject::connect(&client, &ipc::Client::received, &receiver, [&](const QByteArray &bytes) {
      auto value = Json::parse(bytes.toStdString());
      if (value.at("kind") == "result" && value.at("body").at("status") != "Accepted")
        results[value.at("command").get<std::uint64_t>()] = value;
    });
    QObject::connect(&client, &ipc::Client::connectionError, &receiver,
                     [&](const QString &value) { error = value.toStdString(); });
    auto require = [&](bool condition, const std::string &message) {
      if (!condition)
        throw std::runtime_error(message);
      ++checks;
    };
    auto wait = [&](const std::function<bool()> &predicate) {
      QElapsedTimer timer;
      timer.start();
      while (!predicate() && timer.elapsed() < 5000) {
        app.processEvents();
        if (!error.empty())
          throw std::runtime_error(error);
        QThread::msleep(1);
      }
      require(predicate(), "Timed out: " + client.state().dump());
    };
    auto send = [&](const std::string &action, const std::string &expected = "Applied") {
      auto id = client.command({{"action", action}});
      wait([&] { return results.contains(id); });
      require(results.at(id).at("body").at("status") == expected, "Unexpected terminal status");
      return id;
    };
    client.launch(QCoreApplication::applicationFilePath(), options);
    wait([&] { return client.state().contains("phase"); });
    context = "rejection before telemetry";
    auto move = send("mdi", "Rejected");
    require(client.state().at("operation") == move, "Terminal receipt restored an older operation");
    require(results.at(move).at("operation") == move, "Starting receipt lost its target operation");
    send("confirm_home");

    context = "new session on an expired target receipt";
    auto expired = send("advance_session", "Rejected");
    require(results.at(expired).at("generation") == 4 &&
                results.at(expired).at("operation") == move,
            "Result envelope was rewritten to the current session");
    require(client.state().at("generation") == 5 && client.state().at("operation") == 900,
            "Authoritative session was not applied before the next command");
    send("confirm_home");
    context = "stale telemetry and terminal replay";
    send("stale_delivery");
    require(client.state().at("generation") == 5 && client.state().at("operation") == 900,
            "An old observation rewound the current session");
    send("fresh_telemetry");
    wait([&] { return client.state().value("marker", std::string{}) == "fresh"; });
    auto revision = client.state().at("snapshot_revision");
    send("stale_delivery");
    require(client.state().at("snapshot_revision") == revision &&
                client.state().at("marker") == "fresh",
            "Old receipts or telemetry replaced a newer full snapshot");
    context = "old receipt while new operation is reserved";
    move = send("mdi", "Rejected");
    require(client.state().at("operation") == move,
            "Replay cleared or retargeted a new reservation");
    send("confirm_home");
    context = "rejected admission";
    send("jog", "Rejected");
    require(client.state().at("operation") == move,
            "Rejected admission invented a new active operation");
    send("confirm_home");
    context = "shutdown";
    send("shutdown");
    client.finish();
    wait([&] { return !client.isRunning(); });
    std::cout << checks << " deterministic reordered-session checks passed; no controller used\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << context << ": " << error.what() << '\n';
    return 1;
  }
}
