#include <contour/planner/plan.hpp>
#include <contour/planner/jog_stream.hpp>
#include <cmath>
#include <optional>
#include <QCoreApplication>
#include <chrono>
#include <iostream>
#include <limits>

using namespace contour;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  unsigned checks = 0;
  try {
    if (argc < 3)
      throw std::runtime_error("Expected engine and scratch paths");
    planner::PlanOptions options;
    options.engine_path = std::filesystem::absolute(argv[1]);
    options.cache_directory = std::filesystem::absolute(argv[2]) / domain::unique_id();
    auto check = [&](bool condition, const char *why) {
      ++checks;
      if (!condition)
        throw std::runtime_error(why);
    };
    auto rejects = [&](auto action) {
      bool rejected = false;
      try {
        action();
      } catch (const std::exception &) {
        rejected = true;
      }
      check(rejected, "Invalid jog was accepted");
    };
    domain::MachineConfig base;
    base.minimum = {-100., -100., -170.};
    base.maximum = {100., 100., 0.};
    base.max_feed.fill(600.);
    base.acceleration.fill(150.);
    const std::array<bool, 3> homed{true, true, true};
    for (auto scale : {domain::Vec3{160, 160, 160}, domain::Vec3{80.125, 160.5, 200.25},
                       domain::Vec3{2000, 1000, 4000}}) {
      for (auto vector : {domain::Vec3{1, 0, 0}, domain::Vec3{-1, 0, 0}, domain::Vec3{0, 1, -1},
                          domain::Vec3{1, 1, 1}}) {
        for (auto initial : {domain::Vec3{0, 0, -10}, domain::Vec3{12.345, -8.251, -3.101}}) {
          auto c = base;
          c.steps_per_mm = scale;
          auto generated = planner::jog_plan(c, initial, homed, vector, 500., .12345);
          auto full = planner::plan(generated->source, c, generated->start, {}, options);
          check(generated->end_counts == full->end_counts,
                "Generated endpoint differs from grblHAL preview");
          check(generated->initial_counts == full->initial_counts,
                "Generated start differs from grblHAL");
          check(generated->path.empty() && !generated->frame_count,
                "Jog unexpectedly generated a full frame file");
          for (int i = 0; i < 3; ++i) {
            check(generated->end[i] >= c.minimum[i] && generated->end[i] <= c.maximum[i],
                  "Jog exceeded travel");
            if (!vector[i])
              check(generated->end_counts[i] == generated->initial_counts[i],
                    "Inactive jog axis changed");
          }
        }
      }
    }
    auto c = base;
    c.steps_per_mm = {160, 160, 160};
    c.maximum[0] = .103;
    auto boundary = planner::jog_plan(c, {0, 0, -10}, homed, {1, 0, 0}, 300);
    check(boundary->end_counts[0] == 16, "Non-grid soft limit did not round inward");
    c.minimum[0] = -.103;
    boundary = planner::jog_plan(c, {0, 0, -10}, homed, {-1, 0, 0}, 300);
    check(boundary->end_counts[0] == -16, "Negative soft limit did not round inward");
    rejects([&] { planner::jog_plan(c, {0, 0, -10}, homed, {0, 0, 0}, 300); });
    rejects([&] { planner::jog_plan(c, {0, 0, -10}, homed, {2, 0, 0}, 300); });
    rejects([&] { planner::jog_plan(c, {0, 0, -10}, homed, {1, 0, 0}, 300, -.1); });
    rejects([&] {
      planner::jog_plan(c, {0, 0, -10}, homed, {1, 0, 0}, std::numeric_limits<double>::infinity());
    });
    c.enabled_axes[0] = false;
    rejects([&] { planner::jog_plan(c, {0, 0, -10}, homed, {1, 0, 0}, 300); });

    // Compare the removed whole-travel preflight with bounded target creation.
    c = base;
    c.steps_per_mm.fill(160);
    c.minimum = {0, 0, -170};
    c.maximum = {566, 800, 0};
    auto start = std::chrono::steady_clock::now();
    auto long_jog = planner::jog_plan(c, {0, 0, -10}, homed, {0, 1, 0}, 300);
    auto fast_us = std::chrono::duration_cast<std::chrono::microseconds>(
                       std::chrono::steady_clock::now() - start)
                       .count();
    start = std::chrono::steady_clock::now();
    auto full = planner::plan(long_jog->source, c, long_jog->start, {}, options);
    auto full_us = std::chrono::duration_cast<std::chrono::microseconds>(
                       std::chrono::steady_clock::now() - start)
                       .count();
    check(long_jog->end_counts == full->end_counts, "Full-travel jog endpoint mismatch");

    // 1.11.2: jog motion is generated in the service (JogStream), no engine process. It must move
    // the way grblHAL plans the same line: same end, same duration and top speed, the same
    // acceleration limit, never more than 120 pulses per slot; a hold stops at that acceleration;
    // a tap released at once still moves about 0.1 mm.
    struct Run {
      std::vector<planner::Frame> frames;
      planner::LiveBatch last;
      std::size_t hold_index{};
    };
    auto stream_run = [&](const planner::PlanArtifact &artifact, const domain::MachineConfig &cfg,
                          std::optional<std::size_t> hold_at) {
      planner::JogStream stream(artifact, cfg);
      Run run;
      bool held = false;
      for (unsigned guard = 0; guard < 200000; ++guard) {
        planner::PullRequest request;
        request.frames = 64;
        if (hold_at && !held && run.frames.size() >= *hold_at) {
          request.action = planner::Action::Hold;
          held = true;
          run.hold_index = run.frames.size();
        }
        run.last = stream.pull(request);
        check(run.last.frames.size() <= 64, "Jog stream exceeded the requested quota");
        run.frames.insert(run.frames.end(), run.last.frames.begin(), run.last.frames.end());
        if (run.last.flags & (planner::Held | planner::Done))
          return run;
      }
      throw std::runtime_error("Jog stream did not finish");
    };
    auto counts_after = [](const planner::PlanArtifact &artifact, const std::vector<planner::Frame> &frames) {
      auto counts = artifact.initial_counts;
      for (const auto &frame : frames)
        for (int i = 0; i < 3; ++i)
          counts[i] += frame.delta[i];
      return counts;
    };
    for (auto scale : {domain::Vec3{160, 160, 160}, domain::Vec3{80.125, 160.5, 200.25}}) {
      for (auto vector : {domain::Vec3{1, 0, 0}, domain::Vec3{0, -1, 0}, domain::Vec3{1, 1, -1}}) {
        for (double step : {.05, 2., 25.}) {
          auto cfg = base;
          cfg.steps_per_mm = scale;
          auto jog = planner::jog_plan(cfg, {0, 0, -60}, homed, vector, 500., step);
          auto run = stream_run(*jog, cfg, {});
          check(run.last.flags == planner::Done, "Step jog did not end Done");
          check(counts_after(*jog, run.frames) == jog->end_counts &&
                    run.last.position == jog->end_counts,
                "Generated jog did not end on its planned counts");
          auto engine_plan = planner::plan(jog->source, cfg, jog->start, {}, options);
          auto reader = engine_plan->frames();
          std::vector<planner::Frame> engine_frames;
          for (planner::Frame frame; reader.next(frame);)
            engine_frames.push_back(frame);
          std::size_t engine_moving = 0, ours_moving = 0;
          for (const auto &f : engine_frames) engine_moving += f.moving();
          for (const auto &f : run.frames) ours_moving += f.moving();
          // Same profile: duration within 4 ms (or 3 %), top per-slot speed within 2 pulses.
          const double allowed = std::max(4., .03 * double(engine_moving));
          check(std::abs(double(engine_moving) - double(ours_moving)) <= allowed,
                "Generated jog duration differs from grblHAL's");
          for (int i = 0; i < 3; ++i) {
            int engine_peak = 0, ours_peak = 0;
            for (const auto &f : engine_frames) engine_peak = std::max(engine_peak, std::abs(f.delta[i]));
            for (const auto &f : run.frames) ours_peak = std::max(ours_peak, std::abs(f.delta[i]));
            check(std::abs(engine_peak - ours_peak) <= 2, "Generated jog top speed differs from grblHAL's");
          }
          for (std::size_t k = 0; k < run.frames.size(); ++k)
            for (int i = 0; i < 3; ++i) {
              check(std::abs(run.frames[k].delta[i]) <= 120, "Generated jog exceeds 120 pulses per slot");
              // Acceleration limit: speed changes by at most the axis acceleration per slot,
              // plus whole-pulse rounding on each side.
              const int before = k ? run.frames[k - 1].delta[i] : 0;
              check(std::abs(run.frames[k].delta[i] - before) <=
                        cfg.acceleration[i] * 1e-6 * cfg.steps_per_mm[i] + 2.0001,
                    "Generated jog exceeds the axis acceleration");
            }
        }
      }
    }
    {
      auto cfg = base;
      cfg.steps_per_mm.fill(160);
      // Continuous jog released after 300 ms: decelerates at the axis acceleration and stops.
      auto jog = planner::jog_plan(cfg, {0, 0, -60}, homed, {1, 0, 0}, 600.);
      auto run = stream_run(*jog, cfg, std::size_t{300});
      check(run.last.flags == planner::Held, "Released jog did not end Held");
      const auto moved = double(counts_after(*jog, run.frames)[0] - jog->initial_counts[0]) / 160.;
      // 600 mm/min = 10 mm/s, reached after 1/15 s at 150 mm/s^2 (0.333 mm). Released at time t
      // (the next pull after 300 frames), it is at 10 t - 0.333 mm and stops 0.333 mm later.
      const double released = double(run.hold_index) / 1000.;
      check(run.hold_index >= 300 && std::abs(moved - 10. * released) < .02,
            "Released jog stopped at the wrong distance");
      const auto stopping = run.frames.size() - run.hold_index;
      // Stops in v/a, then the 24 empty slots the driver needs before it confirms a hold.
      check(stopping >= 66 + 24 && stopping <= 69 + 24, "Released jog did not stop in v/a");
      for (std::size_t k = run.frames.size() - 24; k < run.frames.size(); ++k)
        check(!run.frames[k].moving(), "Held jog did not end in empty slots");
      check(counts_after(*jog, run.frames) == run.last.position, "Held position differs from frames");
      // A tap: released before the first frame. It still moves about 0.1 mm, then stops.
      auto tap = stream_run(*jog, cfg, std::size_t{0});
      check(tap.last.flags == planner::Held, "Tap did not end Held");
      const auto tapped = double(counts_after(*jog, tap.frames)[0] - jog->initial_counts[0]) / 160.;
      check(tapped >= .0999 && tapped <= .13, "A tap did not make its short move");
      check(tap.frames.size() <= 60 + 24, "A tap took too long");
      // A diagonal tap measures its 0.1 mm along the jog direction.
      auto diagonal = planner::jog_plan(cfg, {0, 0, -60}, homed, {1, 1, 0}, 600.);
      auto dtap = stream_run(*diagonal, cfg, std::size_t{0});
      const auto end = counts_after(*diagonal, dtap.frames);
      const double dx = double(end[0] - diagonal->initial_counts[0]) / 160.,
                   dy = double(end[1] - diagonal->initial_counts[1]) / 160.;
      check(std::hypot(dx, dy) >= .095 && std::hypot(dx, dy) <= .14, "Diagonal tap distance wrong");
      // A step shorter than the tap distance just completes.
      auto tiny = planner::jog_plan(cfg, {0, 0, -60}, homed, {1, 0, 0}, 600., .05);
      auto tiny_run = stream_run(*tiny, cfg, std::size_t{0});
      check(tiny_run.last.flags == planner::Done &&
                counts_after(*tiny, tiny_run.frames) == tiny->end_counts,
            "A short step with an early release did not complete");
      // After Held or Done, the stream refuses further pulls (never replays motion).
      planner::JogStream once(*tiny, cfg);
      planner::PullRequest request;
      request.frames = 64;
      while (!(once.pull(request).flags & planner::Done)) {}
      rejects([&] { once.pull(request); });
      // The soft-limit end of a held jog is reached exactly, at the planned counts.
      auto edge_cfg = cfg;
      edge_cfg.maximum[0] = 1.;
      auto edge = planner::jog_plan(edge_cfg, {0, 0, -60}, homed, {1, 0, 0}, 600.);
      auto edge_run = stream_run(*edge, edge_cfg, {});
      check(edge_run.last.flags == planner::Done && edge_run.last.position == edge->end_counts &&
                edge->end_counts[0] == 160,
            "Held jog did not stop exactly at the soft limit");
    }
    std::cout << domain::Json({{"checks", checks},
                               {"hardware_accessed", false},
                               {"whole_travel_preflight_us", full_us},
                               {"bounded_target_us", fast_us},
                               {"avoided_preflight_frames", full->frame_count}})
                     .dump(2)
              << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << checks << " checks: " << error.what() << '\n';
    return 1;
  }
}
