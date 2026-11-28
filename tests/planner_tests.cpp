#include "contour/planner/engine_client.hpp"
#include "contour/programs/restart.hpp"
#include "planner_reference_fixture.hpp"

#include <QCoreApplication>
#include <QByteArray>
#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <set>
#include <sstream>

using namespace contour;
using namespace contour::planner;
namespace {
int passed = 0, failed = 0;
std::filesystem::path engine, cache, fixture, comparison;
void check(bool condition, const std::string &message) {
  if (!condition)
    throw std::runtime_error(message);
}
void near(double actual, double expected, double tolerance = 1e-5) {
  check(std::abs(actual - expected) <= tolerance,
        "Numeric mismatch " + std::to_string(actual) + " versus " + std::to_string(expected));
}
template <class F> void rejects(F &&operation, std::string_view message = {}) {
  bool thrown = false;
  try {
    operation();
  } catch (const std::exception &e) {
    thrown = true;
    if (!message.empty())
      check(std::string_view(e.what()).find(message) != std::string_view::npos,
            std::string("Unexpected error: ") + e.what());
  }
  check(thrown, "Expected operation to be rejected");
}
void test(const char *name, const std::function<void()> &run) {
  try {
    run();
    ++passed;
    std::cout << "PASS " << name << '\n';
  } catch (const std::exception &e) {
    ++failed;
    std::cerr << "FAIL " << name << ": " << e.what() << '\n';
  }
}
MachineConfig machine() {
  MachineConfig config;
  config.minimum = {-100, -100, -100};
  config.maximum = {200, 200, 200};
  return config;
}
PlanOptions options() {
  PlanOptions o;
  o.engine_path = engine;
  o.cache_directory = cache;
  return o;
}
std::shared_ptr<PlanArtifact> preview(std::string_view source, MachineConfig config = machine(),
                                      Vec3 initial = {}, Vec3 offset = {}) {
  return plan(source, config, initial, offset, options());
}
std::vector<Frame> all_frames(const PlanArtifact &artifact) {
  std::vector<Frame> frames;
  auto reader = artifact.frames();
  Frame frame;
  while (reader.next(frame))
    frames.push_back(frame);
  return frames;
}
std::pair<LiveBatch, std::vector<Frame>> finish(EngineClient &client, unsigned feed = 100,
                                                unsigned quota = 28) {
  std::vector<Frame> frames;
  for (unsigned n = 0; n < 100'000; ++n) {
    PullRequest request;
    request.feed = feed;
    request.frames = quota;
    auto batch = client.pull(request);
    frames.insert(frames.end(), batch.frames.begin(), batch.frames.end());
    if (batch.flags & Done)
      return {batch, frames};
    if (batch.flags & Held)
      throw std::runtime_error("Unexpected held program");
  }
  throw std::runtime_error("Native program did not finish within fixture quota");
}
std::pair<LiveBatch, std::vector<Frame>> hold(EngineClient &client, unsigned quota = 28) {
  PullRequest request;
  request.action = Action::Hold;
  request.frames = quota;
  std::vector<Frame> frames;
  for (unsigned i = 0; i < 5000; ++i) {
    auto batch = client.pull(request);
    frames.insert(frames.end(), batch.frames.begin(), batch.frames.end());
    if (batch.flags & Held)
      return {batch, frames};
    request.action = Action::Pull;
  }
  throw std::runtime_error("Feed hold did not reach rest");
}
std::vector<std::array<std::int32_t, 3>> motion(const std::vector<Frame> &frames) {
  std::vector<std::array<std::int32_t, 3>> result;
  for (const auto &frame : frames)
    if (frame.moving())
      result.push_back(frame.delta);
  return result;
}
} // namespace

int main(int argc, char **argv) {
  QCoreApplication application(argc, argv);
  if (argc < 3) {
    std::cerr << "Usage: planner-tests engine.exe scratch-directory [protocol-fixture.exe] "
                 "[comparison-engine.exe]\n";
    return 2;
  }
  engine = std::filesystem::absolute(argv[1]);
  cache = std::filesystem::absolute(argv[2]);
  if (argc > 3)
    fixture = std::filesystem::absolute(argv[3]);
  if (argc > 4)
    comparison = std::filesystem::absolute(argv[4]);
  std::filesystem::create_directories(cache);
  test("54 frozen Python normalization and prefix fixtures match", [] {
    for (const char *row : planner_reference_fixtures) {
      const auto reference = domain::Json::parse(row);
      const auto source = reference["source"].get<std::string>();
      const auto normalized = programs::normalize(source);
      const auto prepared = programs::program_input(source, {3, 4, -5}, {}, {{"2", 5.}});
      check(normalized.code == reference["normalized"].get<std::string>() &&
                normalized.source_lines == reference["mapping"].get<std::vector<std::uint32_t>>() &&
                prepared.code == reference["prepared"].get<std::string>(),
            "Pure baseline normalization/preparation differs");
    }
  });
  test("normalization preserves source lines and removes user N words", [] {
    auto p = programs::normalize(
        "%\r\n(note)\n\nn100 g21 G90\n G1 X1 F300 ; rough pass (note\nM5 ; )\n");
    check(p.code == "G21G90\nG1X1F300\nM5\n", "Unexpected normalized source");
    check(p.source_lines == std::vector<std::uint32_t>{4, 5, 6}, "Wrong editor mapping");
    check(programs::normalize("G1X1 (note; semicolon) F300 ; (").code == "G1X1F300\n",
          "Comment semantics changed");
  });
  test("unsupported language and malformed comments reject before worker", [] {
    for (const auto *source : {"M6", "M8", "G38.2Z-1F50", "G92X0", "G53G0X1", "G59.1X1", "G1Xnan",
                               "G1X1#2", "G1A1F100", "G1X1 (nested(a))", "G1X1)", "(open",
                               "M3S24001", "T33M6", "T1M6\nT2M6", "G1X1F100\nT1M6"})
      rejects([&] { programs::normalize(source); });
  });
  test("unsupported pulse ceiling rejects preview and live startup before worker", [] {
    auto config = machine();
    config.steps_per_mm = {200, 200, 200};
    config.max_feed = {600, 600, 600};
    config.hardware["max_pulses_per_slot"] = 1;
    const std::string source = "G21G90\nG1X1F60\nG1X10F600\nM30\n";
    // Deliberately absent paths: configuration rejection must precede worker
    // startup or artifact creation, even for the previously accepted program.
    PlanOptions unavailable;
    unsigned serviced = 0;
    unavailable.service = [&] { ++serviced; };
    rejects([&] { plan(source, config, {}, {}, unavailable); }, "Unsupported pulse ceiling");
    rejects([&] {
      EngineClient client({}, source, config, {}, {}, 100, {}, {}, [&] { ++serviced; });
    }, "Unsupported pulse ceiling");
    check(serviced == 0, "Unsupported profile reached worker startup servicing");
    config.hardware["max_pulses_per_slot"] = 125;
    auto p = preview(source, config);
    check(p->end_counts == Counts3{2000, 0, 0}, "Supported ceiling changed the program endpoint");
    const auto frames = all_frames(*p);
    check(std::any_of(frames.begin(), frames.end(), [](const Frame &frame) {
      return frame.delta[0] > 1;
    }), "Pulse ceiling regression program no longer exceeds one pulse per slot");
  });
  test("program end truncates executable mapping and restart at M2 or M30", [] {
    for (const auto *end : {"M2", "M30", "M02", "M30.0"}) {
      const std::string source = std::string("%\n(M30 in a comment)\nN100G21G90\nG1X1F60\nN900") +
                                 end + "\nG1X2\nM3S9000\nT2M6\n%\n";
      const auto normalized = programs::normalize(source);
      check(normalized.source_lines == std::vector<std::uint32_t>{3, 4, 5},
            "Program tail remains executable after program end");
      auto p = preview(source);
      check(p->end_counts == Counts3{200, 0, 0} && p->source == source,
            "End point or original source identity changed");
      rejects([&] { programs::restart_point(*p, 6, machine(), {}); }, "before program end");
      check(programs::restart_point(*p, 5, machine(), {}).line == 5,
            "Restart at terminal block is unavailable");
      EngineClient client(engine, source, machine(), {}, {});
      const auto [done, frames] = finish(client, 100, 7);
      check(done.position == Counts3{200, 0, 0}, "Live stream executed tail motion");
      check(std::none_of(frames.begin(), frames.end(), [](auto f) { return f.spindle & 1; }),
            "Live stream executed tail spindle command");
    }
    auto sameBlock = preview("G21G90\nG1X1F60M30\nG1X2");
    check(sameBlock->end_counts == Counts3{200, 0, 0}, "End block motion was discarded");
    rejects([] { programs::normalize("M30G999\n"); }, "not supported");
  });
  test("source bounds are enforced", [] {
    rejects([] { programs::normalize(std::string(programs::maximum_block_bytes + 1, ' ')); },
            "16 KiB");
    rejects([] { programs::normalize(std::string(programs::maximum_source_bytes + 1, ' ')); },
            "32 MiB");
  });
  test("generated fixture prefix and editor mapping", [] {
    auto p = programs::program_input("(note)\nN100G1X1F100", {4, 5, -6});
    check(p.code.starts_with("N0G21G90G17G94\nN0G10L2P1X4.000000000Y5.000000000Z-6.000000000\n"),
          "Fixture prefix differs");
    check(p.prefix_lines == 8 && p.code.ends_with("N0G54\nN2G1X1F100\nN0M5\n"),
          "Prefix length/source mapping differs");
    rejects([] { programs::program_input("G1X1F100", {}, {}, {}, {}, "G59.1"); });
  });
  test("Python ties-to-even initial count conversion", [] {
    for (auto pair :
         {std::pair{.5, 0LL}, {1.5, 2LL}, {2.5, 2LL}, {-.5, 0LL}, {-1.5, -2LL}, {-2.5, -2LL}})
      check(programs::round_ties_even(pair.first) == pair.second, "Wrong tie rounding");
    rejects([] { programs::round_ties_even(std::numeric_limits<double>::infinity()); });
  });
  test("linear endpoint timing source span and complete frame counts", [] {
    auto p = preview("G21G90\nG1X10F600\n");
    check(p->end == Vec3{10, 0, 0} && p->end_counts == Counts3{2000, 0, 0},
          "Wrong linear endpoint");
    check(p->duration() >= 1 && p->duration() < 1.6, "Wrong feed timing");
    auto frames = all_frames(*p);
    check(frames.size() == p->frame_count, "Incomplete frame artifact");
    check(std::all_of(frames.begin(), frames.end(),
                      [](auto f) { return !f.delta[1] && !f.delta[2]; }),
          "Unexpected axis motion");
    check(p->source_mapping == std::vector<std::uint32_t>{1, 2} && !p->source_spans.empty(),
          "Missing line metadata");
  });
  test("offset incremental and inch modes", [] {
    auto p = preview("G21G90\nG1X1Y2Z-1F300\nG91X2\nG20X0.1\n", machine(), {}, {10, 20, 0});
    near(p->end[0], 15.54, .006);
    near(p->end[1], 22);
    near(p->end[2], -1);
  });
  test("arcs helices and complete bounds", [] {
    auto p = preview("G21G90G17\nG0X10\nG3X0Y10I-10J0F300\n");
    check(p->end == Vec3{0, 10, 0}, "Wrong arc endpoint");
    check(p->minimum == Vec3{} && p->maximum == Vec3{10, 10, 0}, "Wrong complete arc bounds");
    auto helix = preview("G1X10Y10Z10F600\nG3X20Y20Z5I10J0F300");
    check(helix->end == Vec3{20, 20, 5}, "Wrong helix endpoint");
    rejects([] { preview("G2X10Y0I0J1F300"); }, "grblHAL");
  });
  test("spindle dwell and ordered barriers", [] {
    auto p = preview("M3S9000\nG1X2F300\nM5\nG1X4\nM4S7000\nG1X6\nM5\n");
    check(p->output_events.size() == 4 && p->spindle_ccw && p->spindle_peak_rpm == 9000,
          "Missing output metadata");
    const std::array<std::int64_t, 4> counts{0, 400, 800, 1200};
    for (unsigned i = 0; i < 4; ++i)
      check(p->output_events[i].position_before[0] == counts[i],
            "Spindle crossed an axis boundary");
    auto dwell = preview("M3S8000\nG4P1\nM5\n");
    auto frames = all_frames(*dwell);
    check(std::count_if(frames.begin(), frames.end(),
                        [](auto frame) { return (frame.spindle & 1) && frame.rpm == 8000; }) >=
              1000,
          "Dwell not represented in complete frame file");
  });
  test("dwell advances exactly once in preview and live stream", [] {
    std::size_t offlineBase = 0, liveBase = 0;
    for (const auto ms : {0, 50, 250, 1000, 10000}) {
      const auto source = std::string("M3S8000\nG4P") + std::to_string(ms / 1000.) + "\nM5\n";
      const auto frames = all_frames(*preview(source));
      EngineClient client(engine, source, machine(), {}, {});
      const auto [done, live] = finish(client, 200, 13);
      auto on = [](const auto &rows) {
        return std::size_t(std::count_if(rows.begin(), rows.end(), [](auto f) { return f.spindle & 1; }));
      };
      if (!ms) { offlineBase = on(frames); liveBase = on(live); }
      check(on(frames) == offlineBase + ms && on(live) == liveBase + ms,
            "Dwell double-counted realtime polling or changed with feed override");
      check(done.position == Counts3{}, "Dwell moved an axis");
    }
  });
  test("offline M0 auto-resume does not change later dwell duration", [] {
    auto on = [](const auto &rows) {
      return std::count_if(rows.begin(), rows.end(), [](auto f) { return f.spindle & 1; });
    };
    const auto base=on(all_frames(*preview("M0\nM3S8000\nG4P0\nM5")));
    for(const auto seconds : {1,10}) {
      const auto source="M0\nM3S8000\nG4P" + std::to_string(seconds) + "\nM5";
      check(on(all_frames(*preview(source)))==base+seconds*1000,
            "Offline pause left dwell clock running twice");
    }
  });
  test("hold during dwell resumes and preserves subsequent movement", [] {
    EngineClient client(engine,"M3S8000\nG4P1\nG1X1F60\nM30",machine(),{},{});
    const auto before=client.pull();
    const auto [stopped, tail]=hold(client, 7);
    check(stopped.position==Counts3{} && stopped.flags&Held,"Dwell hold did not stay stationary");
    for(unsigned i=0;i<3;++i) {
      const auto b=client.pull();
      check(b.frames.empty() && (b.flags&Held),"Dwell advanced while held");
    }
    PullRequest resume; resume.action=Action::Resume;
    const auto resumed=client.pull(resume);
    const auto [done, frames]=finish(client,100,13);
    check(done.position==Counts3{200,0,0},"Dwell resume lost later motion");
    check(!frames.empty() && !(frames.back().spindle&1),"Program end left spindle on after dwell resume");
  });
  test("display decimation retains short excursions and exact bounds", [] {
    auto p = preview("G4P1000\nG1Y.005F500\nG1Y0\n");
    double top = 0;
    for (const auto &point : p->points)
      top = std::max(top, point[1]);
    check(top == p->maximum[1] && top == .005, "Decimation erased a one-step excursion");
    check(std::is_sorted(p->point_frames.begin(), p->point_frames.end()),
          "Decimation reordered samples");
    check(p->points.size() <= 210'010, "Display sampling exceeded its bucket bound");
  });
  test("every frame obeys disabled-axis and soft-limit checks", [] {
    auto cfg = machine();
    cfg.maximum[0] = 1;
    rejects([&] { preview("G1X2F300", cfg); }, "soft limit");
    auto o = options();
    o.allow_limit_preview = true;
    auto p = plan("G1X2F300", cfg, {}, {}, o);
    check(!p->limits_checked && !p->limit_violations.empty(),
          "Unsafe preview incorrectly signed off");
    cfg.enabled_axes[0] = false;
    rejects([&] { preview("G1X1F300", cfg); }, "disabled motor");
  });
  test("native source errors map through generated fixtures",
       [] { rejects([] { preview("(comment)\nG21\n\nG55G1X1\n"); }, "Source line 4:"); });
  test("fixture selection and explicit switching", [] {
    auto cfg = machine();
    cfg.set_work_offset({10, 20, -30}, "G54");
    cfg.set_work_offset({40, 50, -60}, "G55");
    cfg.set_work_offset({-20, -30, -40}, "G59");
    cfg.active_fixture = "G55";
    auto p = preview("G90G1X1Y2Z3F600\nG54X4Y5Z6\nG59X7Y8Z9\n", cfg, {}, {41, 51, -61});
    check(p->end == Vec3{-13, -22, -31}, "Fixture switch changed endpoint");
    check(cfg.get_work_offset() == Vec3{40, 50, -60}, "Temporary offset mutated saved config");
    for (const auto &s : p->parser_states)
      if (s["line"] == 1)
        check(s["fixture"] == "G55" && s["position"] == domain::Json(Vec3{42, 53, -58}),
              "Fixture parser metadata wrong");
    for (const auto *name : domain::Fixtures) {
      cfg.set_work_offset({4, 5, -6}, name);
      auto q = preview(std::string(name) + "G90G1X1Y2Z3F600", cfg, {}, cfg.get_work_offset());
      check(q->end == Vec3{5, 7, -3}, "Fixture not loaded");
    }
  });
  test("tool preparation and native length compensation", [] {
    auto cfg = machine();
    const std::string source = "T20M6\nG43H20\nG0Z20\nM3S12000\nG1Z-5F100\nM5\n";
    rejects([&] { preview(source, cfg, {}, {0, 0, -30}); }, "Tool 20");
    cfg.tool_lengths = {{"20", 5.}};
    auto p = preview(source, cfg, {}, {0, 0, -30});
    check(p->end == Vec3{0, 0, -30} && p->tool_numbers == std::vector<unsigned>{20},
          "Tool length incorrect");
    // A tool word in the same block is still refused; a plain "G43 H Z" is split.
    rejects([&] { preview("T20M6\nT20G0G43Z20H20", cfg, {}, {0, 0, -30}); }, "separate line");
    auto joined = preview("T20M6\nG0G43Z20H20\nM3S12000\nG1Z-5F100\nM5\n", cfg, {}, {0, 0, -30});
    check(joined->end_counts == p->end_counts && joined->frame_count == p->frame_count &&
              joined->ignored_codes.size() == 1,
          "G43 written with its move did not plan like the separate-line form");
    const auto untouched = programs::program_input("G43H1Z5", {}, {}, {}, {}, "G54");
    const auto split = programs::program_input("G43H1Z5", {}, {}, {{"1", 5.}}, {}, "G54");
    check(untouched.normalized.blocks == std::vector<std::string>{"G43H1Z5"} &&
              untouched.normalized.ignored.empty() &&
              split.normalized.blocks == std::vector<std::string>{"G43H1", "Z5"},
          "G43 split must apply only when tool lengths are in use");
    cfg.tool_length_mode = "touch_off";
    auto touch = preview(source, cfg, {}, {0, 0, -30});
    check(touch->end == Vec3{0, 0, -35}, "Touch-off applied tool length twice");
  });
  test("direct live client retains tool preflight requirements", [] {
    rejects([] { EngineClient client(engine, "T20M6\nG43H20\nG1Z1F100", machine(), {}, {}); },
            "Tool 20");
    auto cfg = machine();
    cfg.tool_lengths = {{"2", 5.}};
    rejects([&] { EngineClient client(engine, "T2M6\nT2G43H2G1Z1F100", cfg, {}, {}); },
            "separate line");
  });
  test("offline override changes time and preserves endpoint", [] {
    auto normal = preview("G1X20F600");
    auto o = options();
    o.feed_percent = 50;
    auto slower = plan("G1X20F600", machine(), {}, {}, o);
    check(normal->end == slower->end && slower->duration() > normal->duration() * 1.7,
          "Offline override changed path");
  });
  test("live path matches offline signed pulse slots", [] {
    const std::string source = "G21G90\nG1X10F600\nG3X0Y10I-10J0\nG1Z-2\n";
    auto p = preview(source);
    EngineClient client(engine, source, machine(), {}, {});
    auto [end, rows] = finish(client);
    check(motion(rows) == motion(all_frames(*p)), "Live pulses differ from preflight");
    check(end.position == Counts3{0, 2000, -400}, "Live endpoint mismatch");
    std::set<unsigned> lines;
    for (auto frame : rows)
      if (frame.moving())
        lines.insert(frame.line);
    check(lines == std::set<unsigned>{2, 3, 4}, "Wrong executing source lines");
  });
  test("feed hold decelerates to twenty zero slots and resumes arc", [] {
    EngineClient client(engine, "G1X20F600\nG3X0Y20I-20J0\nG1Z-2\n", machine(), {}, {});
    LiveBatch before;
    for (unsigned i = 0; i < 90; ++i)
      before = client.pull();
    auto [paused, tail] = hold(client, 1);
    check(paused.position != before.position && tail.size() >= 20, "Hold did not decelerate");
    check(std::all_of(tail.end() - 20, tail.end(), [](auto frame) { return !frame.moving(); }),
          "Hold lacks twenty zero slots");
    for (unsigned feed : {10, 200, 50, 100}) {
      PullRequest r;
      r.feed = feed;
      r.frames = 64;
      auto b = client.pull(r);
      check(b.frames.empty() && b.position == paused.position && (b.flags & Held),
            "Held state moved");
    }
    PullRequest resume;
    resume.action = Action::Resume;
    resume.feed = 50;
    client.pull(resume);
    check(finish(client, 50).first.position == Counts3{0, 4000, -400},
          "Resumed arc endpoint differs");
  });
  test("live FRO changes timing without endpoint drift", [] {
    std::vector<std::uint64_t> times;
    for (unsigned feed : {50, 100, 150}) {
      EngineClient client(engine, "G1X30F600", machine(), {}, {});
      for (unsigned i = 0; i < 15; ++i)
        client.pull();
      auto end = finish(client, feed).first;
      check(end.position == Counts3{6000, 0, 0}, "FRO drift");
      times.push_back(end.emitted_frames);
    }
    check(times[0] > times[1] * 1.7 && times[2] < times[1] * .8,
          "Native realtime override not applied");
  });
  test("program pause needs explicit resume", [] {
    const std::string source = "G1X1F300\nM0\nG1X2\n";
    check(preview(source)->end == Vec3{2, 0, 0}, "Offline pause not simulated");
    EngineClient client(engine, source, machine(), {}, {});
    LiveBatch paused;
    for (unsigned i = 0; i < 100; ++i) {
      paused = client.pull();
      if (paused.flags & Held)
        break;
    }
    check((paused.flags & (Held | ProgramPause)) == (Held | ProgramPause) &&
              paused.position == Counts3{200, 0, 0},
          "Program pause not held");
    PullRequest request;
    request.action = Action::Resume;
    client.pull(request);
    check(finish(client).first.position == Counts3{400, 0, 0}, "Program pause resume failed");
  });
  test("shifted start and varying pull quotas account exactly", [] {
    auto cfg = machine();
    cfg.steps_per_mm = {160, 160, 160};
    EngineClient client(engine, "G90G1X3Y4Z-1F600\nG91X1Y-1\n", cfg, {1.003125, -2.003125, -.00625},
                        {10, 20, -3});
    Counts3 position = client.initial_position();
    std::uint64_t count = 0;
    LiveBatch end;
    for (unsigned i = 0; i < 10000; ++i) {
      PullRequest r;
      r.frames = std::array<unsigned, 4>{1, 7, 28, 64}[i % 4];
      end = client.pull(r);
      for (auto frame : end.frames)
        for (unsigned a = 0; a < 3; ++a)
          position[a] += frame.delta[a];
      count += end.frames.size();
      check(end.position == position && end.emitted_frames == count, "Reply accounting differs");
      if (end.flags & Done)
        break;
    }
    check((end.flags & Done) && end.position == Counts3{2240, 3680, -640},
          "Shifted endpoint incorrect");
  });
  test("cancel retires planner without restart or replay", [] {
    EngineClient client(engine, "G1X30F600", machine(), {}, {});
    PullRequest request;
    request.cancelled = [] { return true; };
    rejects([&] { client.pull(request); }, "Stopped");
    rejects([&] { client.pull(); }, "closed");
    auto o = options();
    o.cancelled = [] { return true; };
    rejects([&] { plan("G1X1F300", machine(), {}, {}, o); }, "Planning stopped");
  });
  test("restart restores inch incremental fixture feed and spindle modes", [] {
    const std::string source = "G21G90G1X10F600\nG20G91\nX0.1\nY0.2\nG21G90X0Y0\n";
    auto p = preview(source, machine(), {}, {3, 4, 0});
    auto [resumed, point] = programs::restart_plan(*p, 4, machine(), {3, 4, 0}, options());
    near(point.position[0], 15.54, .006);
    check(resumed->end == p->end, "Restart modal endpoint mismatch");
    programs::require_restart_position(point, point.position, machine());
    rejects([&] { programs::require_restart_position(point, {}, machine()); }, "Position");
    EngineClient client(engine, resumed->execution_source, machine(), resumed->start,
                        resumed->offset, 100, resumed->restore, resumed->prepared_code);
    check(finish(client).first.position == p->end_counts, "Restart live/preview mismatch");
  });
  test("spindle at first motion", [] {
    auto s = spindle_at_first_motion(*preview("G21G90G94\nM3S9000\nG1X1F600\n"));
    check(s && (s->first & 1) && std::abs(s->second - 9000) < .5, "M3 before the first move not seen");
    s = spindle_at_first_motion(*preview("G21G90G94\nG1X1F600\nM3S9000\nG1X2\n"));
    check(s && !(s->first & 1), "Spindle OFF at the first move not seen");
    check(!spindle_at_first_motion(*preview("M5\n")), "A plan without motion reported a spindle state");
  });
  test("restart keeps a running spindle that matches", [] {
    const std::string source = "G21G90G94\nG0Z5\nM3S1000\nG0X10Y0\nG1Z-2F150\nG1X20F600\n"
                               "G1Y5\nG1X10\nG0Z5\nM5\nM30\n";
    const Vec3 offset{3, 4, -10}, stopped{18, 4, -12};
    auto p = preview(source, machine(), {}, offset);
    auto [normal, a] = programs::restart_plan(*p, 7, machine(), offset, options(), stopped);
    auto [kept, b] = programs::restart_plan(*p, 7, machine(), offset, options(), stopped,
                                            std::pair<std::uint32_t, double>{1, 1000.});
    check(normal->restore.find("M5") != std::string::npos &&
              kept->restore.find("M5") == std::string::npos,
          "A matching running spindle was still switched off for the approach");
    std::vector<std::array<std::int32_t, 3>> normal_moves, kept_moves;
    for (const auto &frame : all_frames(*normal))
      if (frame.moving()) normal_moves.push_back({frame.delta[0], frame.delta[1], frame.delta[2]});
    bool off = false;
    for (const auto &frame : all_frames(*kept))
      if (frame.moving()) {
        kept_moves.push_back({frame.delta[0], frame.delta[1], frame.delta[2]});
        off = off || !(frame.spindle & 1);
      }
    // Same path: the same corners (points where the direction of travel changes) and the same
    // end. Per-frame timing may differ by a step where the exact stop replaces the spindle start.
    auto corners = [](const std::vector<std::array<std::int32_t, 3>> &moves) {
      std::vector<std::array<std::int64_t, 3>> points;
      std::array<std::int64_t, 3> at{};
      std::array<int, 3> heading{2, 2, 2};
      for (const auto &d : moves) {
        const std::array<int, 3> sign{(d[0] > 0) - (d[0] < 0), (d[1] > 0) - (d[1] < 0), (d[2] > 0) - (d[2] < 0)};
        if (sign != heading) points.push_back(at);
        heading = sign;
        for (int a = 0; a < 3; ++a) at[a] += d[a];
      }
      points.push_back(at);
      return points;
    };
    check(corners(kept_moves) == corners(normal_moves), "Keeping the spindle changed the approach path");
    // The program's own M5 at line 10 comes after its last move.
    check(!off, "Spindle went off during a move of the kept approach");
    check(spindle_at_first_motion(*kept)->first == 1, "Approach does not start with the spindle on");
    auto [different, c] = programs::restart_plan(*p, 7, machine(), offset, options(), stopped,
                                                 std::pair<std::uint32_t, double>{1, 1200.});
    check(different->restore == normal->restore, "A different running speed changed the approach");
  });
  test("restart approaches its start point by itself", [] {
    // A surfacing-like program; the run stopped part-way along line 6 at cutting depth.
    const std::string source = "G21G90G94\nG0Z5\nM3S1000\nG0X10Y0\nG1Z-2F150\nG1X20F600\n"
                               "G1Y5\nG1X10\nG0Z5\nM5\nM30\n";
    // A work offset, so a mix-up of machine and work coordinates would show. The safe height is
    // the highest Z the job reached before line 7, its machine start (Z 0) included.
    const Vec3 offset{3, 4, -10};
    auto p = preview(source, machine(), {}, offset);
    const Vec3 stopped{18, 4, -12};
    const auto point = programs::restart_point(*p, 7, machine(), offset);
    near(point.position[0], 23, 1e-9);
    near(point.position[1], 4, 1e-9);
    near(point.position[2], -12, 1e-9);
    const auto approach = programs::restart_approach(*p, point, stopped, machine());
    check(approach.needed && approach.safe_z == 0 && approach.plunge_feed == 150 &&
              approach.description.find("lift to machine Z 0.000") != std::string::npos &&
              approach.description.find("start the spindle at 1000 rpm") != std::string::npos &&
              approach.description.find("lower to Z -12.000 at 150 mm/min") != std::string::npos,
          "Approach height, plunge feed or description is wrong");
    check(programs::restart_approach(*p, point, stopped, machine(), true).description.find(
              "spindle stays off (air run)") != std::string::npos,
          "Air run approach still says it starts the spindle");
    auto [resumed, same] = programs::restart_plan(*p, 7, machine(), offset, options(), stopped);
    check(resumed->start == stopped && resumed->end == p->end, "Approach plan does not start here or end there");
    // Walk the frames: Z rises first with X still, then X/Y move at the safe height with the
    // spindle still off, the spindle comes on, Z lowers to the restart depth, then the program.
    const auto steps = machine().steps_per_mm;
    std::array<std::int64_t, 3> at{};
    for (unsigned axis = 0; axis < 3; ++axis) at[axis] = std::llround(stopped[axis] * steps[axis]);
    const auto counts = [&](double x, double y, double z) {
      return std::array<std::int64_t, 3>{std::llround(x * steps[0]), std::llround(y * steps[1]),
                                         std::llround(z * steps[2])};
    };
    int phase = 0; // 0 lift, 1 travel, 2 lower, 3 program
    // Lowering at 150 mm/min moves at most 150/60000 mm per 1 ms frame (plus one step of rounding).
    const auto lower_steps = std::int64_t(std::ceil(150. / 60000. * steps[2])) + 1;
    for (const auto &frame : all_frames(*resumed)) {
      for (unsigned axis = 0; axis < 3; ++axis) at[axis] += frame.delta[axis];
      if (!frame.moving()) continue;
      if (phase == 0) {
        check(frame.delta[0] == 0 && frame.delta[1] == 0 && frame.delta[2] > 0 && frame.spindle == 0,
              "The approach moved sideways or ran the spindle before lifting");
        if (at == counts(18, 4, 0)) phase = 1;
      } else if (phase == 1) {
        check(frame.delta[2] == 0 && at[2] == counts(0, 0, 0)[2] && frame.spindle == 0,
              "The approach travelled below the safe height or with the spindle on");
        if (at == counts(23, 4, 0)) phase = 2;
      } else if (phase == 2) {
        check(frame.delta[0] == 0 && frame.delta[1] == 0 && frame.delta[2] < 0 && frame.spindle != 0,
              "The approach lowered with the spindle off or moved sideways while lowering");
        check(-frame.delta[2] <= lower_steps, "The approach lowered faster than its plunge feed");
        if (at == counts(23, 4, -12)) phase = 3;
      }
    }
    check(phase == 3, "The approach never reached the restart point");
    check(at == counts(p->end[0], p->end[1], p->end[2]), "The resumed program does not end where the original does");
    EngineClient client(engine, resumed->execution_source, machine(), resumed->start, resumed->offset,
                        100, resumed->restore, resumed->prepared_code);
    check(finish(client).first.position == resumed->end_counts, "Approach live/preview mismatch");
    // Already at the point: no approach, same as before.
    auto [direct, point2] = programs::restart_plan(*p, 7, machine(), offset, options(), point.position);
    check(direct->start == point.position && direct->restore == point2.restore,
          "An unneeded approach was added");
    check(!programs::restart_approach(*p, point, point.position, machine()).needed,
          "Approach reported as needed at the restart point");
  });
  test("modal arc restart preserves nonmotion blocks", [] {
    auto p = preview("G0X10\nG3X0Y10I-10J0F300\nF200\nM0\nX-10Y0I0J-10\n");
    auto [resumed, point] = programs::restart_plan(*p, 3, machine(), {}, options());
    check(resumed->end == p->end && resumed->minimum == Vec3{-10, 0, 0},
          "Arc restart altered path");
    auto cfg = machine();
    cfg.steps_per_mm[0] = 160;
    rejects([&] { programs::restart_point(*p, 3, cfg, {}); }, "settings changed");
  });
  test("restart keeps pending tool distinct from installed tool", [] {
    auto cfg = machine();
    cfg.tool_lengths = {{"2", 5.}};
    auto p = preview("T2\nG21\nM6\nG43\nG1Z10F300\nZ20\n", cfg);
    for (unsigned line : {2, 3, 4}) {
      auto [resumed, point] = programs::restart_plan(*p, line, cfg, {}, options());
      check(resumed->end == p->end && p->end == Vec3{0, 0, 25}, "Pending tool restart mismatch");
      if (line < 4)
        check(point.restore.find("T2\n") != std::string::npos &&
                  point.restore.find("T2M6") == std::string::npos,
              "Pending tool installed early");
    }
    auto q = preview("T2\nG43\nG1Z10F300\n", cfg);
    auto [resumed, point] = programs::restart_plan(*q, 2, cfg, {}, options());
    check(point.restore.find("M6") == std::string::npos && resumed->end == Vec3{0, 0, 10},
          "Unchanged tool incorrectly installed");
  });
  test("restart preserves modal S while spindle off", [] {
    auto p = preview("S12000\nM5\nM3\nG1X1F300\nM5\n");
    auto [resumed, point] = programs::restart_plan(*p, 3, machine(), {}, options());
    check(resumed->spindle_peak_rpm == p->spindle_peak_rpm && p->spindle_peak_rpm == 12000,
          "Modal S lost");
  });
  test("fractional-step restart rejects float32 nonroundtrips", [] {
    for (double steps : {10., 200., 10000., 333.3})
      for (double fraction : {.3, -.3, .5, -.5}) {
        auto cfg = machine();
        cfg.steps_per_mm.fill(steps);
        cfg.max_feed.fill(100);
        const auto delta = fraction / steps;
        std::ostringstream source;
        source << std::fixed << std::setprecision(12) << "G91G1X" << delta << "F100\nX" << delta
               << '\n';
        auto p = preview(source.str(), cfg);
        rejects([&] { programs::restart_plan(*p, 2, cfg, {}, options()); },
                "fractional-step parser position");
        auto [replay, point] = programs::restart_plan(*p, 1, cfg, {}, options());
        check(point.position == Vec3{} && replay->end == p->end, "Exact initial restart rejected");
      }
  });
  test("absolute-mode restart starts on the nearest motor step", [] {
    auto cfg = machine();
    cfg.steps_per_mm.fill(160);
    auto p = preview("G90G1X12.345Y3.333F600\nX20.003Y5\nG3X10.003Y15I-10J0\nG1X0Y0\n", cfg);
    for (unsigned line : {2u, 3u, 4u}) {
      auto [replay, point] = programs::restart_plan(*p, line, cfg, {}, options());
      check(replay->end_counts == p->end_counts, "Nearest-step restart changed the endpoint");
      check(point.description.find("nearest motor step") != std::string::npos,
            "Nearest-step restart was not described to the operator");
    }
    auto [replay, point] = programs::restart_plan(*p, 2, cfg, {}, options());
    check(point.position == Vec3{1975. / 160., 533. / 160., 0},
          "Restart did not use the motor step the original run reached");
  });
  test("M0 is always a program stop, also before the first move", [] {
    // A Fusion post writes a manual-tool-change M0 before the spindle starts. The operator
    // wants that pause kept; the loader must not remove it.
    const auto program = programs::normalize(
        "(2D CONTOUR)\nG90 G94 G17\nG21\nM0\n(MANUAL TOOL CHANGE)\nS18000 M3\nG0 X1 Y1\nM30\n");
    check(program.blocks == std::vector<std::string>{"G90G94G17", "G21", "M0", "S18000M3",
                                                     "G0X1Y1", "M30"} &&
              program.ignored.empty(),
          "A leading M0 must be kept as a program stop");
  });
  test("harmless unsupported words are dropped and reported", [] {
    const auto plain = programs::normalize("G21G90\nG1X1F100\nM5\nM30\n");
    const auto noisy =
        programs::normalize("O1001\nG21G90G64P0.01Q0.01\nG1X1F100M9\nM1\nM5M09\nM30\n");
    check(noisy.blocks == plain.blocks && plain.ignored.empty(),
          "Ignored words changed the executable program");
    check(noisy.ignored.size() == 4 && noisy.ignored.at("M9 coolant off") == 2,
          "Ignored words were not reported");
    for (const auto *source : {"M8", "M7", "G53G0Z0", "G28", "G4P1Q2", "G1X1O5"})
      rejects([&] { programs::normalize(source); });
    check(programs::normalize("G4P0.5\n").blocks == std::vector<std::string>{"G4P0.5"},
          "Dwell time was dropped");
  });
  test("on-grid restart accepts exact float32 roundtrips", [] {
    for (double steps : {10., 200., 10000., 333.3})
      for (int count : {1, 17, -17, 200001}) {
        auto cfg = machine();
        cfg.steps_per_mm.fill(steps);
        cfg.max_feed.fill(100);
        cfg.minimum.fill(-30000);
        cfg.maximum.fill(30000);
        auto p = preview("G91G1X0F100\nX0\n", cfg, {count / steps, 0, 0});
        auto [resumed, point] = programs::restart_plan(*p, 2, cfg, {}, options());
        check(point.position == p->start && resumed->end == p->end,
              "Grid checkpoint failed roundtrip");
      }
  });
  test("repeated restart retains original tool units and start", [] {
    auto cfg = machine();
    cfg.tool_lengths = {{"2", 5.}};
    auto p = preview("T2M6\nG20G43H2\nG1Z1F5\nZ2\n", cfg, {3, 4, -5});
    for (unsigned line : {1, 2, 3, 4}) {
      auto [first, a] = programs::restart_plan(*p, line, cfg, {}, options());
      auto [second, b] = programs::restart_plan(*first, line, cfg, {}, options());
      check(first->end == p->end && second->end == p->end && a.restore == b.restore &&
                a.position == b.position,
            "Repeated restart changed modal state");
      check(second->source_start == p->source_start &&
                second->source_parser_states == p->parser_states,
            "Original checkpoints lost");
    }
  });
  test("restart handles all arc planes", [] {
    for (const auto *source : {"G17G0X10\nG3X0Y10I-10J0F300\nX-10Y0I0J-10\n",
                               "G18G0X10\nG2X0Z10I-10K0F300\nX-10Z0I0K-10\n",
                               "G19G0Y10\nG3Y0Z10J-10K0F300\nY-10Z0J0K-10\n"}) {
      auto p = preview(source);
      auto [first, a] = programs::restart_plan(*p, 3, machine(), {}, options());
      auto [second, b] = programs::restart_plan(*first, 3, machine(), {}, options());
      check(first->end == p->end && second->end == p->end && a.restore == b.restore,
            "Arc plane restart drift");
    }
  });
  test("disposable artifact stays alive with readers and is removed afterward", [] {
    auto artifact = preview("G1X1F300");
    auto path = artifact->path;
    {
      auto reader = artifact->frames();
      artifact.reset();
      check(std::filesystem::exists(path), "Reader lost its artifact lease");
      Frame frame;
      check(reader.next(frame), "Leased reader cannot read");
    }
    check(!std::filesystem::exists(path), "Completed artifact leaked its frame file");
  });
  test("orphan cleanup preserves active artifact leases", [] {
    auto artifact = preview("G1X1F300");
    auto path = artifact->path;
    auto old = std::filesystem::file_time_type::clock::now() - std::chrono::hours(2);
    std::filesystem::last_write_time(path, old);
    auto orphan = cache / "plan-orphan.ctplan";
    {
      std::ofstream output(orphan);
      output << "CTPLAN01";
    }
    std::filesystem::last_write_time(orphan, old);
    prune_plan_cache(cache);
    check(std::filesystem::exists(path) && !std::filesystem::exists(orphan),
          "Orphan pruning deleted a live plan or retained a dead plan");
  });
  test("truncated on-disk frame file is controlled error", [] {
    const auto path = cache / "truncated.ctplan";
    {
      std::ofstream file(path, std::ios::binary);
      file << "CTPLAN01" << "short";
    }
    rejects(
        [&] {
          FrameReader reader(path);
          Frame frame;
          reader.next(frame);
        },
        "Truncated");
  });
  if (!fixture.empty()) {
    test("fragmented stream reply is reassembled exactly", [] {
      qputenv("CONTOUR_PLANNER_FIXTURE", "fragmented");
      EngineClient client(fixture, "G1X1F300", machine(), {}, {});
      auto batch = client.pull();
      check(batch.frames.size() == 1 && batch.position == Counts3{1, 0, 0} && (batch.flags & Done),
            "Fragmented reply corrupted");
    });
    test("malformed truncated wrong-count dead and stalled workers retire", [] {
      for (const auto *mode : {"magic", "quota", "counter", "truncated", "exit", "stall"}) {
        qputenv("CONTOUR_PLANNER_FIXTURE", mode);
        EngineClient client(fixture, "G1X1F300", machine(), {}, {});
        PullRequest r;
        r.timeout = std::chrono::milliseconds(250);
        rejects([&] { client.pull(r); });
        rejects([&] { client.pull(); }, "closed");
      }
      qunsetenv("CONTOUR_PLANNER_FIXTURE");
    });
  }
  if (!comparison.empty()) {
    test("unchanged engine exact file and checkpoint corpus parity", [] {
      for (const auto *source :
           {"G1X10F600\nG3X0Y10I-10J0\nG1Z-2", "M3S9000\nG1X3F400\nM5", "G20G91G1X.1Y.2F10\nZ-.1",
            "G18G0X10\nG2X0Z10I-10K0F300", "G1X1F200\nM0\nG1Y2"}) {
        auto current = preview(source);
        auto o = options();
        o.engine_path = comparison;
        auto previous = plan(source, machine(), {}, {}, o);
        check(current->frame_hash == previous->frame_hash &&
                  current->parser_states == previous->parser_states &&
                  current->end_counts == previous->end_counts &&
                  current->source_mapping == previous->source_mapping,
              "Native engine parity differs from frozen 0.7.3");
      }
    });
  }
  std::cout
      << domain::Json{{"passed", passed}, {"failed", failed}, {"hardware_contact", false}}.dump()
      << '\n';
  return failed ? 1 : 0;
}
