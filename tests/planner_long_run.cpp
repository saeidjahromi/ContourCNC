#include "contour/planner/engine_client.hpp"
#include <QCoreApplication>
#include <QProcess>
#include <chrono>
#include <iostream>

int main(int argc, char **argv) {
  QCoreApplication application(argc, argv);
  if (argc < 3) {
    std::cerr
        << "Usage: planner-long-run engine.exe scratch-directory [short-cap-test-engine.exe]\n";
    return 2;
  }
  using namespace contour;
  using namespace contour::planner;
  try {
    const auto started = std::chrono::steady_clock::now();
    const auto worker = std::filesystem::absolute(argv[1]);
    PlanOptions options;
    options.engine_path = worker;
    options.cache_directory = std::filesystem::absolute(argv[2]);
    options.timeout = std::chrono::minutes(5);
    auto cfg = domain::MachineConfig{};
    cfg.steps_per_mm.fill(1);
    cfg.max_feed.fill(100);
    cfg.acceleration.fill(1);
    cfg.minimum.fill(-100);
    cfg.maximum.fill(5000);
    const bool scaled = argc > 3;
    // Stay above grblHAL's minimum feed after override; very small F values
    // are intentionally clamped by the established core.
    const std::string source = scaled ? "G1X1F60" : "G1X4000F10";
    if (scaled) {
      options.engine_path = std::filesystem::absolute(argv[3]);
      cfg.acceleration.fill(100);
    }
    auto preview = plan(source, cfg, {}, {}, options);
    const std::uint64_t cap = scaled ? 2000 : maximum_preview_frames;
    if (preview->frame_count >= cap)
      throw PlanError("Fixture preflight must fit below the offline cap");
    std::cout << "Preflight frames=" << preview->frame_count << " duration=" << preview->duration()
              << '\n'
              << std::flush;
    EngineClient live(options.engine_path, source, cfg, {}, {});
    LiveBatch end;
    const unsigned feed = scaled ? 10 : 50;
    std::uint64_t next_report = 5'000'000;
    for (;;) {
      PullRequest request;
      request.frames = 64;
      request.feed = feed;
      end = live.pull(request);
      if (end.emitted_frames >= next_report) {
        std::cout << "Live frames=" << end.emitted_frames << '\n' << std::flush;
        next_report += 5'000'000;
      }
      if (end.flags & Done)
        break;
    }
    if (end.emitted_frames <= cap || end.position != preview->end_counts)
      throw PlanError("Live slowed trajectory did not pass cap with exact endpoint");
    if (scaled) {
      bool rejected = false;
      try {
        plan("G4P3", cfg, {}, {}, options);
      } catch (const PlanError &e) {
        rejected = std::string(e.what()).find("offline planning limit") != std::string::npos;
      }
      if (!rejected)
        throw PlanError("Offline size policy was not retained");
      QProcess process;
      process.start(QString::fromStdWString(options.engine_path.wstring()), {"--test-async-delay"});
      if (!process.waitForFinished(5000) || process.exitCode() != 2 ||
          !process.readAllStandardError().contains("Asynchronous HAL delay callbacks"))
        throw PlanError("Asynchronous callback fence failed");
    }
    const auto elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    std::cout << domain::Json{{"passed", true},
                              {"accelerated", true},
                              {"hardware_contact", false},
                              {"scaled_policy", scaled},
                              {"offline_frames", preview->frame_count},
                              {"live_frames", end.emitted_frames},
                              {"live_simulated_hours", end.emitted_frames / 3'600'000.},
                              {"endpoint_counts", end.position},
                              {"wall_seconds", elapsed}}
                     .dump()
              << '\n';
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
