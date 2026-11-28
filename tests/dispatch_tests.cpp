#include <contour/service.hpp>
#include <QCoreApplication>
#include <QThread>
#include <QSysInfo>
#include <algorithm>
#include <atomic>
#include <iostream>
#include <mutex>
#include <thread>

using namespace contour;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  domain::Json report = {
      {"hardware_accessed", false},
      {"scope", "Service mailbox receipt to owner dispatch; simulation, no SDK call"}};
  try {
    if (argc < 4)
      throw std::runtime_error("Expected engine, scratch and report paths");
    auto root = std::filesystem::absolute(domain::path_from_utf8(argv[2])) / domain::unique_id();
    persistence::Store(root).save_config(domain::MachineConfig{});
    service::Options options;
    options.data = root;
    options.engine = domain::path_from_utf8(argv[1]);
    options.simulation_only = true;
    std::mutex mutex;
    std::map<std::uint64_t, domain::Json> results;
    service::Core core(options, [&](const ipc::Envelope &e) {
      if (e.kind == ipc::Kind::Result && e.body.value("status", std::string{}) != "Accepted") {
        std::lock_guard lock(mutex);
        results[e.command] = e.body;
      }
    });
    core.start();
    std::uint64_t next = 0;
    auto send = [&](domain::Json body) {
      auto state = core.snapshot();
      auto id = ++next;
      ipc::Envelope request{ipc::Kind::Command,
                            core.boot(),
                            state.at("generation").get<std::uint64_t>(),
                            state.at("operation").get<std::uint64_t>(),
                            id,
                            std::move(body)};
      if (!core.enqueue(request))
        throw std::runtime_error("Dispatch fixture admission failed");
      auto end = std::chrono::steady_clock::now() + std::chrono::seconds(6);
      domain::Json result;
      while (std::chrono::steady_clock::now() < end) {
        core.heartbeat();
        app.processEvents();
        {
          std::lock_guard lock(mutex);
          if (results.contains(id)) {
            result = results.at(id);
            break;
          }
        }
        QThread::usleep(200);
      }
      if (result.is_null() || result.value("status", std::string{}) != "Applied")
        throw std::runtime_error("Dispatch command failed: " + result.dump());
      core.acknowledge(id);
      return result;
    };
    send({{"action", "connect"}, {"provider", "simulation"}});
    send({{"action", "prepare"}});
    send({{"action", "home"}, {"position", {0., 0., 0.}}});
    send({{"action","reset"}});
    send({{"action","air_run"},{"enabled",false}});
    auto state=core.snapshot();
    auto delayedId=++next;
    ipc::Envelope delayed{ipc::Kind::Command,core.boot(),state.at("generation").get<std::uint64_t>(),
      state.at("operation").get<std::uint64_t>(),delayedId,{{"action","spindle"},{"rpm",9000.},{"direction",1}}};
    send({{"action","spindle_off"}});
    if(!core.enqueue(delayed))throw std::runtime_error("Delayed spindle fixture not admitted");
    for(int i=0;i<1000;++i){
      core.heartbeat();app.processEvents();
      {std::lock_guard lock(mutex);if(results.contains(delayedId))break;}
      QThread::msleep(2);
    }
    {std::lock_guard lock(mutex);
      if(!results.contains(delayedId)||results.at(delayedId).value("status",std::string{})!="Rejected")
        throw std::runtime_error("Priority spindle OFF did not cancel older start");}
    core.acknowledge(delayedId);
    if(core.snapshot().value("spindle_rpm",1.)!=0.)throw std::runtime_error("Cancelled spindle started");
    delayed.command=++next;
    delayed.body["require_running"]=true;
    if(!core.enqueue(delayed))throw std::runtime_error("Apply speed fixture not admitted");
    for(int i=0;i<1000;++i){
      core.heartbeat();app.processEvents();
      {std::lock_guard lock(mutex);if(results.contains(delayed.command))break;}
      QThread::msleep(2);
    }
    {std::lock_guard lock(mutex);
      if(!results.contains(delayed.command)||results.at(delayed.command).value("status",std::string{})!="Rejected")
        throw std::runtime_error("Apply speed restarted an OFF spindle");}
    core.acknowledge(delayed.command);
    send({{"action","spindle"},{"rpm",9000.},{"direction",1}});
    send({{"action","spindle_off"}});
    report["spindle_off_cancels_older_start"]=true;
    std::atomic<bool> done{};
    std::atomic<std::uint64_t> checksum{};
    std::vector<std::thread> load;
    for (int i = 0; i < 2; ++i)
      load.emplace_back([&] {
        std::uint64_t v = 1;
        while (!done) {
          for (int j = 0; j < 100000; ++j)
            v = v * 6364136223846793005ull + 1;
          checksum.fetch_add(v & 1023);
          std::this_thread::yield();
        }
      });
    struct Join {
      std::atomic<bool> &done;
      std::vector<std::thread> &threads;
      ~Join() {
        done = true;
        for (auto &t : threads)
          t.join();
      }
    } join{done, load};
    std::vector<std::uint64_t> delays;
    for (int i = 0; i < 300; ++i) {
      auto result = send({{"action", "stop"}});
      const auto &t = result.at("details").at("dispatch_timing");
      if (t.at("includes_sdk_acknowledgement").get<bool>())
        throw std::runtime_error("Dispatch measurement conflates SDK acknowledgement");
      delays.push_back(t.at("accepted_to_dispatch_us").get<std::uint64_t>());
    }
    std::sort(delays.begin(), delays.end());
    auto p = [&](double q) {
      return delays[std::min(delays.size() - 1, std::size_t(q * delays.size()))];
    };
    report.update({{"samples", delays.size()},
                   {"p50_us", p(.5)},
                   {"p95_us", p(.95)},
                   {"p99_us", p(.99)},
                   {"max_us", delays.back()},
                   {"cpu_pressure_threads", 2},
                   {"os", QSysInfo::prettyProductName().toStdString()},
                   {"logical_threads", std::thread::hardware_concurrency()},
                   {"engine_sha256", domain::file_sha256(domain::path_to_utf8(options.engine))},
                   {"passed", p(.99) <= 5000}});
    core.shutdown();
  } catch (const std::exception &e) {
    report["passed"] = false;
    report["error"] = e.what();
  }
  std::cout << report.dump(2) << '\n';
  if (argc >= 4)
    persistence::durable_json(domain::path_from_utf8(argv[3]), report);
  return report.value("passed", false) ? 0 : 1;
}
