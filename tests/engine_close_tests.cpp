// Closing a live planner right after it starts (a jog released before its first motion, a Stop
// during a program start) must never leave the owner thread without servicing its controller
// for longer than a few tens of milliseconds: the PoKeys stops itself after 300 ms of silence.
// This measures the longest unserviced span across construct, first pull and close.
#include <contour/planner/engine_client.hpp>
#include <QCoreApplication>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <windows.h>

using namespace contour;
using Clock = std::chrono::steady_clock;

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  // Measure what the motion service sees: it runs at High priority (apps/service_main.cpp).
  SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
  SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
  try {
    if (argc < 3)
      throw std::runtime_error("Expected engine and scratch paths");
    const auto engine = std::filesystem::absolute(argv[1]);
    const auto scratch = std::filesystem::absolute(argv[2]) / domain::unique_id();
    std::filesystem::create_directories(scratch);
    domain::MachineConfig config;
    config.minimum = {-100, -100, -100};
    config.maximum = {200, 200, 200};
    const unsigned rounds = argc > 3 ? unsigned(std::stoul(argv[3])) : 20;
    double worst_ms = 0, worst_close_ms = 0;
    std::string worst_phase;
    for (unsigned round = 0; round < rounds; ++round) {
      auto last = Clock::now();
      double gap_ms = 0;
      const char *phase = "construct";
      auto service = [&] {
        const auto now = Clock::now();
        const auto gap = std::chrono::duration<double, std::milli>(now - last).count();
        if (gap > gap_ms) {
          gap_ms = gap;
          if (gap > worst_ms)
            worst_phase = phase;
        }
        last = now;
      };
      Clock::time_point close_start;
      {
        planner::EngineClient client(engine, "G21G90\nG1X50F600\nM2\n", config, {}, {}, 100, {}, {},
                                     service, scratch);
        phase = "after construct";
        service();
        phase = "first pull";
        if (round % 2) {
          // Half the rounds close after a first batch, the other half before the handshake.
          planner::PullRequest request;
          request.frames = 64;
          request.on_wait = service;
          request.service_interval = std::chrono::milliseconds(10);
          client.pull(request);
          service();
        }
        phase = "close";
        close_start = Clock::now();
        client.close(service);
        phase = "after close";
        service();
        phase = "destructor";
      } // destructor: must not block either
      service();
      worst_close_ms = std::max(
          worst_close_ms,
          std::chrono::duration<double, std::milli>(Clock::now() - close_start).count());
      worst_ms = std::max(worst_ms, gap_ms);
    }
    std::cout << domain::Json({{"rounds", rounds},
                               {"worst_unserviced_ms", worst_ms},
                               {"worst_close_ms", worst_close_ms},
                               {"worst_phase", worst_phase},
                               {"hardware_accessed", false}})
                     .dump(2)
              << '\n';
    // 60 ms leaves the controller's 300 ms watchdog a wide margin on a busy PC.
    if (worst_ms > 60)
      throw std::runtime_error("Planner start/close left the owner unserviced for " +
                               std::to_string(worst_ms) + " ms");
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
