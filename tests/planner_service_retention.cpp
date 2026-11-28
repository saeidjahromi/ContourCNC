#include <contour/service.hpp>
#include <QCoreApplication>
#include <QThread>
#include <iostream>
#include <mutex>
#include <functional>

using namespace contour;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  unsigned checks = 0;
  try {
    if (argc < 3)
      throw std::runtime_error("Expected engine and scratch paths");
    auto root = domain::path_from_utf8(argv[2]) / domain::unique_id();
    persistence::Store store(root);
    store.save_config(domain::MachineConfig{});
    service::Options options;
    options.data = root;
    options.engine = domain::path_from_utf8(argv[1]);
    options.simulation_only = true;
    std::mutex mutex;
    std::map<std::uint64_t, domain::Json> results;
    std::vector<ipc::Envelope> observations;
    service::Core core(options, [&](const ipc::Envelope &e) {
      if (e.kind == ipc::Kind::Result) {
        std::lock_guard lock(mutex);
        observations.push_back(e);
        if (e.body.value("status", std::string{}) != "Accepted")
          results[e.command] = e.body;
      }
    });
    auto require = [&](bool condition, const char *why) {
      if (!condition)
        throw std::runtime_error(why);
      ++checks;
    };
    auto wait = [&](const std::function<bool()> &condition) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(8);
      while (!condition() && std::chrono::steady_clock::now() < end) {
        core.heartbeat();
        app.processEvents();
        QThread::msleep(2);
      }
      if (!condition())
        throw std::runtime_error("Wait expired: " + core.snapshot().dump());
    };
    std::uint64_t next = 0;
    auto envelope = [&](domain::Json body) {
      auto state = core.snapshot();
      return ipc::Envelope{ipc::Kind::Command,
                           core.boot(),
                           state.at("generation").get<std::uint64_t>(),
                           state.at("operation").get<std::uint64_t>(),
                           ++next,
                           std::move(body)};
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
      auto command = envelope(std::move(body));
      require(core.enqueue(command), "Command admission failed");
      auto result = terminal(command.command);
      require(result.at("status") == "Applied", result.dump().c_str());
      core.acknowledge(command.command);
      return command;
    };
    auto connection = envelope({{"action", "connect"}, {"provider", "simulation"}});
    auto premature = envelope({{"action", "mdi"}, {"source", "G1X1F600"}});
    require(core.enqueue(connection) && core.enqueue(premature),
            "Queued session fixture admission failed");
    core.start();
    require(terminal(connection.command).at("status") == "Applied", "Queued connect failed");
    require(terminal(premature.command).at("status") == "Rejected",
            "An obsolete reservation survived session replacement");
    core.acknowledge(connection.command);
    core.acknowledge(premature.command);
    send({{"action", "prepare"}});
    send({{"action", "home"}, {"position", {0., 0., 0.}}});
    send({{"action", "reset"}});
    const auto generation = core.snapshot().at("generation").get<std::uint64_t>();
    auto move = envelope({{"action", "mdi"}, {"source", "G21G90G1X1F600\nM2"}});
    require(core.enqueue(move), "Motion reservation failed");
    auto stale = envelope({{"action", "stop"}});
    stale.generation = generation - 1;
    stale.operation = move.command;
    require(core.enqueue(stale), "Stale control did not receive a terminal rejection");
    require(terminal(stale.command).at("status") == "Rejected",
            "Stale generation Stop reached the controller");
    auto activate = envelope({{"action", "activate"}});
    activate.operation = move.command;
    require(core.enqueue(activate), "Activation admission failed");
    require(terminal(move.command).at("status") == "Applied",
            "Stale Stop cancelled a new session operation");
    require(core.snapshot().at("machine").at(0) == 1., "Motion endpoint differs");
    const auto duplicate_count = [&] {
      std::lock_guard lock(mutex);
      return observations.size();
    }();
    require(core.enqueue(move), "Duplicate result was not retained");
    wait([&] {
      std::lock_guard lock(mutex);
      return observations.size() > duplicate_count;
    });
    require(core.snapshot().at("machine").at(0) == 1., "Duplicate motion ID replayed movement");
    auto stale_operation = envelope({{"action", "stop"}});
    stale_operation.operation = 0;
    require(core.enqueue(stale_operation), "Stale operation control admission failed");
    require(terminal(stale_operation.command).at("status") == "Rejected",
            "Stale operation Stop affected the current session");
    require(core.snapshot().at("armed") == true, "Stale control disabled a current session");
    std::vector<std::uint64_t> retained{move.command, stale.command, stale_operation.command};
    unsigned admitted = 0;
    ipc::Envelope rejected;
    for (unsigned i = 0; i < 300; ++i) {
      auto command = envelope({{"action", "unsupported-retention-fixture"}});
      if (!core.enqueue(command)) {
        rejected = command;
        break;
      }
      require(terminal(command.command).at("status") == "Rejected",
              "Invalid request unexpectedly applied");
      retained.push_back(command.command);
      ++admitted;
    }
    require(admitted >= 240 && admitted <= 256,
            "Unacknowledged terminal ledger is not bounded at its declared capacity");
    auto stop = envelope({{"action", "stop"}});
    require(core.enqueue(stop), "Saturated ordinary ledger displaced Stop");
    require(terminal(stop.command).at("status") == "Applied", "Reserved Stop did not complete");
    require(core.snapshot().at("armed") == false && core.snapshot().at("stop_confirmed") == true,
            "Stop certainty was lost under saturation");
    retained.push_back(stop.command);
    for (auto id : retained)
      core.acknowledge(id);
    // Acknowledgement can arrive before the storage worker commits; records
    // remain in memory until that commit, then admission opens again.
    ipc::Envelope next_command;
    bool accepted = false;
    wait([&] {
      if (accepted)
        return true;
      next_command = envelope({{"action", "configuration"}});
      accepted = core.enqueue(next_command);
      return accepted;
    });
    require(terminal(next_command.command).at("status") == "Applied",
            "Acknowledged results did not release admission capacity");
    require(!core.enqueue(rejected),
            "A rejected ID became executable after retention space reopened");
    wait([&] { return !store.receipt(core.boot(), stop.command).is_null(); });
    require(store.receipt(core.boot(), stop.command).at("status") == "Applied",
            "Terminal result was not durably retained");
    core.shutdown();
    wait([&] { return core.finished(); });
    std::cout << checks << " stale-identity/retention checks passed; simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
