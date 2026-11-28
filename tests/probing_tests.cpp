#include "contour/service/probing.hpp"
#include <QCoreApplication>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

using namespace contour;
using namespace contour::domain;
using namespace contour::controllers;
using namespace contour::service;
namespace {
void require(bool condition, const char *reason) {
  if (!condition)
    throw std::runtime_error(reason);
}
struct FakeController : Controller {
  Status value;
  int stops{}, arms{}, starts{}, reads{}, spindle_commands{}, moves{}, pending{};
  bool active{}, fail_stop{}, position_verified{true}, trigger{true}, drift_unused{},
      wrong_stopped_xy{};
  double second_difference{}, contact_z{-32};
  bool hit{};
  MachineConfig config;
  Vec3 reference;
  std::vector<std::int64_t> latched, stopped;
  FakeController(const MachineConfig &c, Vec3 initial, Vec3 origin) : config(c), reference(origin) {
    value.connected = value.armed = true;
    value.axes = 6;
    for (unsigned i = 0; i < 3; ++i)
      value.counts[i] = round_ties_even(config.direction_sign(i) * (initial[i] + reference[i]) *
                                        config.steps_per_mm[i]);
    value.all_counts[3] = 17;
    value.all_counts[4] = -31;
    value.all_counts[5] = 99;
    sync();
  }
  void sync() {
    for (unsigned i = 0; i < 3; ++i)
      value.all_counts[i] = static_cast<std::int32_t>(value.counts[i]);
    value.details["engine_state"] = value.armed ? 3 : 0;
  }
  Capabilities capabilities() const override {
    Capabilities c;
    c.hybrid_probe = true;
    c.axes = 6;
    return c;
  }
  Json discover() override { throw std::runtime_error("Unexpected discovery"); }
  Status connect(const Json &) override { throw std::runtime_error("Unexpected connect"); }
  void disconnect() override { throw std::runtime_error("Unexpected disconnect"); }
  Json configuration() override { return Json::object(); }
  Json prepare(const MachineConfig &) override { throw std::runtime_error("Unexpected prepare"); }
  void arm() override {
    ++arms;
    value.armed = true;
    sync();
  }
  Status status() override {
    sync();
    return value;
  }
  Diagnostics diagnostics() override {
    Diagnostics d;
    d.stop_confirmed = !fail_stop;
    return d;
  }
  std::size_t submit(std::span<const planner::Frame>) override {
    throw std::runtime_error("Probe bypassed run_move");
  }
  bool finish_step() override { return true; }
  void hold_start(const Counts3 &) override {}
  bool hold_step() override { return true; }
  void resume() override {}
  void stop() override {
    ++stops;
    value.armed = false;
    sync();
    if (fail_stop)
      throw std::runtime_error("Stop acknowledgement uncertain");
  }
  void spindle(double rpm, int direction) override {
    require(rpm == 0 && direction == 0, "Probe attempted spindle ON");
    ++spindle_commands;
  }
  Json probe_input(const Json &) override {
    ++reads;
    return {{"active", active}};
  }
  void probe_start(const Json &mapping, std::span<const planner::Frame> frames,
                   unsigned budget) override {
    require(mapping.at("input_verified") == true, "Input not verified");
    require(budget <= 3200 && !frames.empty(), "Invalid budget");
    require(mapping.at("raw_z_direction") == -config.direction_sign(2),
            "Probe direction differs from Z calibration");
    for (const auto &frame : frames)
      require(frame.delta[0] == 0 && frame.delta[1] == 0 &&
                  config.direction_sign(2) * frame.delta[2] <= 0,
              "Probe pulses are not downward in machine coordinates");
    ++starts;
    pending = 2;
    double contact = contact_z + (starts == 2 ? second_difference : 0);
    latched.assign(value.all_counts.begin(), value.all_counts.end());
    std::int64_t end = latched[2];
    for (const auto &frame : frames)
      end += frame.delta[2];
    const auto contact_count = round_ties_even(config.direction_sign(2) * (contact + reference[2]) *
                                               config.steps_per_mm[2]);
    // Downward in machine coordinates lowers direction_sign * count.
    hit = trigger && config.direction_sign(2) * contact_count >= config.direction_sign(2) * end;
    latched[2] = hit ? contact_count : end;
    stopped = latched;
    if (hit)
      stopped[2] -= config.direction_sign(2) * 2;
    if (wrong_stopped_xy)
      ++stopped[0];
  }
  Json probe_step() override {
    if (--pending > 0)
      return {{"pending", true}};
    active = hit;
    value.armed = false;
    for (unsigned i = 0; i < 3; ++i)
      value.counts[i] = stopped[i];
    sync();
    return {{"pending", false},       {"triggered", hit},
            {"stop_confirmed", true}, {"positions_verified", position_verified},
            {"latched", latched},     {"stopped", stopped}};
  }
  void move(std::shared_ptr<planner::PlanArtifact> plan) {
    ++moves;
    auto reader = plan->frames();
    planner::Frame frame;
    while (reader.next(frame))
      for (unsigned i = 0; i < 3; ++i)
        value.counts[i] += config.direction_sign(i) * frame.delta[i];
    sync();
  }
};
struct Fixture {
  MachineConfig config;
  Vec3 initial{10, 10, -20}, reference{1, 2, 30};
  std::unique_ptr<FakeController> controller;
  Json settings{{"pin_number", 19}, {"active_low", true}, {"plate_thickness", 10}};
  ProbeCallbacks callbacks;
  planner::PlanOptions planning;
  std::vector<ProbeUpdate> updates;
  bool cancelled{}, current{true}, automatic_input{true};
  std::chrono::steady_clock::time_point time{};
  Fixture(const std::filesystem::path &engine, const std::filesystem::path &scratch) {
    config.steps_per_mm.fill(160);
    config.hardware["spindle_stop_delay"] = 0;
    config.set_work_offset({5, 5, -30});
    controller = std::make_unique<FakeController>(config, initial, reference);
    planning.engine_path = engine;
    planning.cache_directory = scratch;
    callbacks.check_stop = [&] {
      if (cancelled)
        throw std::runtime_error("Probe cancelled");
    };
    callbacks.still_current = [&] { return current; };
    callbacks.now = [&] { return time; };
    callbacks.wait = [&](std::chrono::milliseconds duration) { time += duration; };
    callbacks.run_move = [&](auto plan) { controller->move(plan); };
    callbacks.update = [&](const ProbeUpdate &value) {
      updates.push_back(value);
      if (automatic_input && value.message.starts_with("Touch the plate"))
        controller->active = true;
      if (automatic_input && value.message.starts_with("Release the plate"))
        controller->active = false;
      if (value.phase == "Retract" || value.phase == "Clearance")
        controller->active = false;
    };
  }
  ProbeResult run(bool simulation = false) {
    return run_touch_off(config, initial, reference, settings, *controller, simulation, callbacks,
                         planning);
  }
};
template <class F> void rejected(F &&operation, std::string_view match) {
  bool failed = false;
  try {
    operation();
  } catch (const std::exception &e) {
    failed = true;
    if (std::string_view(e.what()).find(match) == std::string_view::npos)
      throw std::runtime_error(std::string("Unexpected failure: ") + e.what());
  }
  require(failed, "Expected rejection");
}
} // namespace

int main(int argc, char **argv) {
  QCoreApplication application(argc, argv);
  if (argc < 3) {
    std::cerr << "Usage: probing-tests engine.exe scratch-directory\n";
    return 2;
  }
  const auto engine = std::filesystem::absolute(argv[1]),
             scratch = std::filesystem::absolute(argv[2]);
  unsigned pass = 0, fail = 0;
  auto test = [&](const char *name, auto run) {
    try {
      run();
      ++pass;
      std::cout << "PASS " << name << '\n';
    } catch (const std::exception &e) {
      ++fail;
      std::cerr << "FAIL " << name << ": " << e.what() << '\n';
    }
  };
  test("simulation completes two touches and clearance without saving offsets", [&] {
    Fixture f(engine, scratch);
    const auto original = f.config.to_json();
    auto result = f.run(true);
    require(result.first_contact == Vec3{10, 10, -32} &&
                result.second_contact == result.first_contact,
            "Wrong simulated contacts");
    require(result.final_position == Vec3{10, 10, -22} && result.work_offset_z == -42 &&
                result.simulation,
            "Wrong proposed offset");
    require(f.config.to_json() == original && f.controller->starts == 0 &&
                f.controller->reads == 0 && f.controller->stops == 1,
            "Simulation altered config or used probe hardware");
  });
  test("latched contacts remain distinct from stopped positions", [&] {
    Fixture f(engine, scratch);
    const auto original = f.config.to_json();
    auto result = f.run();
    require(result.first_contact == Vec3{10, 10, -32} &&
                result.second_contact == result.first_contact,
            "Used stopped counters instead of latch");
    require(result.work_offset_z == -42 && result.final_position == Vec3{10, 10, -22},
            "Latched offset calculation differs");
    require(result.json().at("captures").size() == 2 &&
                result.captures[0].at("latched")[2] != result.captures[0].at("stopped")[2],
            "Probe receipt lost the two separate latch/stop observations");
    require(f.controller->starts == 2 && f.controller->arms == 2 && f.controller->stops == 1 &&
                !f.controller->value.armed,
            "Wrong probe lifecycle");
    require(f.config.to_json() == original,
            "Workflow committed settings before caller transaction");
  });
  test("tool length applied exactly once", [&] {
    Fixture f(engine, scratch);
    f.settings["tool_length"] = 5;
    require(f.run().work_offset_z == -47, "Tool length applied incorrectly");
  });
  test("reversed Z retains logical downward search, latch and work offset", [&] {
    Fixture f(engine, scratch);
    f.config.hardware["direction_invert_mask"] = 4;
    f.controller = std::make_unique<FakeController>(f.config, f.initial, f.reference);
    const auto result = f.run();
    require(result.first_contact == Vec3{10, 10, -32} &&
                result.second_contact == result.first_contact &&
                result.final_position == Vec3{10, 10, -22} && result.work_offset_z == -42,
            "Reversed Z changed logical probe positions or work zero");
  });
  test("missing plate thickness and invalid settings prevent motion", [&] {
    Fixture f(engine, scratch);
    f.settings.erase("plate_thickness");
    rejected([&] { f.run(); }, "thickness");
    require(f.controller->moves == 0 && f.controller->starts == 0 && f.controller->reads == 0,
            "Validation caused motion");
    Fixture g(engine, scratch);
    g.settings["first_travel"] = 0;
    rejected([&] { g.run(); }, "travel");
    Fixture h(engine, scratch);
    h.settings["active_low"] = 1;
    rejected([&] { h.run(); }, "polarity");
  });
  test("dirty-motion barrier is reached only after input verification", [&] {
    Fixture f(engine, scratch);
    unsigned barriers = 0;
    f.callbacks.before_motion = [&] {
      ++barriers;
      require(f.controller->reads > 0, "Motion barrier preceded input verification");
      require(f.controller->starts == 0 && f.controller->moves == 0,
              "Motion began before its durability barrier");
      throw std::runtime_error("Dirty record could not be saved");
    };
    rejected([&] { f.run(); }, "Dirty record");
    require(barriers == 1 && f.controller->starts == 0 && f.controller->moves == 0,
            "Failed durability barrier sent motion");
    Fixture g(engine, scratch);
    g.controller->active = true;
    g.callbacks.before_motion = [&] { ++barriers; };
    rejected([&] { g.run(); }, "already active");
    require(barriers == 1, "Rejected input check marked possible motion");
  });
  test("single pass skips manual loop test but verifies input, latch and final stop", [&] {
    Fixture f(engine, scratch);
    f.settings["passes"] = 1;
    f.settings["require_contact_test"] = false;
    f.settings["start_delay_s"] = 2.25;
    f.settings["first_feed"] = 80.;
    f.automatic_input = false;
    auto result = f.run();
    require(f.controller->starts == 1 && f.controller->moves == 1 && f.controller->arms == 1 &&
            f.controller->stops == 1 && f.controller->reads > 0, "Wrong single-pass lifecycle");
    require(result.work_offset_z == -42. && result.final_position == Vec3{10, 10, -22} &&
            result.json().at("second_contact").is_null() && result.json().at("difference").is_null(),
            "Single pass invented a second comparison or wrong offset");
    require(f.time.time_since_epoch() >= std::chrono::milliseconds(2250), "Configured delay skipped");
    Fixture active(engine, scratch);
    active.settings = f.settings;
    active.controller->active = true;
    rejected([&] { active.run(); }, "already active");
    require(active.controller->starts == 0, "Disabling hand test bypassed active-input guard");
  });
  test("custom feeds and comparison tolerance are honored", [&] {
    Fixture f(engine, scratch);
    f.settings["first_feed"] = 80.; f.settings["second_feed"] = 15.;
    f.settings["agreement"] = .2; f.settings["start_delay_s"] = 0;
    f.controller->second_difference = -.1;
    auto result = f.run();
    require(result.passes == 2 && std::abs(result.difference - .1) < .0001,
            "Configured two-pass tolerance ignored");
  });
  test("invalid customizable fields and physical pulse rate reject before motion", [&] {
    Fixture f(engine, scratch); f.settings["passes"] = 3;
    rejected([&] { f.run(); }, "one or two");
    Fixture g(engine, scratch); g.settings["first_feed"] = 500.;
    rejected([&] { g.run(); }, "bounded probe rate");
    require(g.controller->starts == 0 && g.controller->reads == 0, "Rate validation too late");
    Fixture h(engine, scratch); h.settings["require_contact_test"] = 0;
    rejected([&] { h.run(); }, "true or false");
  });
  test("Stop during configurable countdown prevents approach", [&] {
    Fixture f(engine, scratch);
    f.settings["require_contact_test"] = false;
    f.settings["start_delay_s"] = 12;
    auto prior = f.callbacks.update;
    f.callbacks.update = [&](const ProbeUpdate &u) { prior(u); if (u.phase == "Ready") f.cancelled = true; };
    rejected([&] { f.run(); }, "cancelled");
    require(f.controller->starts == 0 && f.controller->stops == 1, "Countdown sent motion after Stop");
  });
  test("entire search and clearance envelope checked first", [&] {
    Fixture f(engine, scratch);
    f.initial[2] = 0;
    f.planning.enforce_limits = false; // Machine setting remains authoritative.
    rejected([&] { f.run(); }, "soft limit");
    require(f.controller->starts == 0 && f.controller->spindle_commands == 0,
            "Envelope failure started outputs");
  });
  test("soft limits off permits bounded touch-off outside the unreferenced envelope", [&] {
    Fixture f(engine, scratch);
    f.config.soft_limits_enabled = false;
    f.config.minimum = {100, 100, -100};
    f.config.maximum = {200, 200, -50};
    f.planning.enforce_limits = true; // Do not inherit a stale planner default.
    const auto original = f.config.to_json();
    const auto result = f.run();
    require(result.first_contact == Vec3{10, 10, -32} &&
                result.second_contact == result.first_contact &&
                result.final_position == Vec3{10, 10, -22} && result.work_offset_z == -42,
            "Relative touch-off changed travel, latch or offset calculation");
    require(f.controller->starts == 2 && f.controller->moves == 2 &&
                f.controller->stops == 1 && !f.controller->value.armed &&
                f.config.to_json() == original,
            "Relative touch-off changed configuration or skipped the two-touch lifecycle");
  });
  test("a search longer than one bounded step continues until contact", [&] {
    Fixture f(engine, scratch);
    f.settings["first_travel"] = 40.;
    f.controller->contact_z = -45.; // 25 mm below the start, beyond the first 20 mm step
    auto result = f.run();
    require(f.controller->starts == 3 && f.controller->arms == 3,
            "Long search did not run as two bounded steps plus the second touch");
    require(std::abs(result.first_contact[2] + 45.) < .01 &&
                std::abs(result.second_contact[2] + 45.) < .01,
            "Long search found the wrong contact height");
    require(std::any_of(f.updates.begin(), f.updates.end(), [](const ProbeUpdate &u) {
              return u.message.starts_with("No contact yet") && u.active == false;
            }),
            "Operator was not told the search is continuing");
  });
  test("a long search without contact stops at its full distance", [&] {
    Fixture f(engine, scratch);
    f.settings["first_travel"] = 40.;
    f.controller->trigger = false;
    rejected([&] { f.run(); }, "No probe contact within 40.0 mm");
    require(f.controller->starts == 2 && f.controller->arms == 1 && f.controller->stops == 1,
            "No-contact long search did not cover exactly two bounded steps");
  });
  test("more than 3200 pulses of search is split, not refused", [&] {
    Fixture f(engine, scratch);
    f.config.steps_per_mm.fill(200); // 20 mm is 4000 pulses: one 16 mm step reaches -32
    f.controller = std::make_unique<FakeController>(f.config, f.initial, f.reference);
    auto result = f.run();
    require(std::abs(result.first_contact[2] + 32.) < .01, "Split search missed the plate");
  });
  test("spindle coast-down wait is only owed for a recently running spindle", [&] {
    auto waits = [](const Fixture &f) {
      return std::count_if(f.updates.begin(), f.updates.end(), [](const ProbeUpdate &u) {
        return u.message.starts_with("Waiting for spindle stop");
      });
    };
    Fixture full(engine, scratch);
    full.config.hardware["spindle_stop_delay"] = 15;
    full.run();
    require(waits(full) == 15 && full.controller->spindle_commands == 1,
            "Unknown spindle history must wait the full reviewed delay");
    Fixture off(engine, scratch);
    off.config.hardware["spindle_stop_delay"] = 15;
    off.callbacks.spindle_stop_remaining = [] { return 0.; };
    off.run();
    require(waits(off) == 0 && off.controller->spindle_commands == 1,
            "A spindle known to be off must still be commanded OFF, without a wait");
    Fixture part(engine, scratch);
    part.config.hardware["spindle_stop_delay"] = 15;
    part.callbacks.spindle_stop_remaining = [] { return 99.; };
    part.run();
    require(waits(part) == 15, "The owed wait must never exceed the reviewed delay");
  });
  test("contact changes are published live during the hand check", [&] {
    Fixture f(engine, scratch);
    f.settings["require_contact_test"] = true;
    f.run();
    bool touched = false, released = false;
    for (const auto &u : f.updates) {
      touched |= u.message.starts_with("Touch the plate") && u.active == true;
      released |= touched && u.message.starts_with("Release the plate") && u.active == false;
    }
    require(touched && released, "Contact lamp state was not published as it changed");
  });
  test("stale starting counters rejected before input or output", [&] {
    Fixture f(engine, scratch);
    ++f.controller->value.counts[2];
    rejected([&] { f.run(); }, "counters differ");
    require(f.controller->starts == 0 && f.controller->reads == 0 &&
                f.controller->spindle_commands == 0,
            "Stale reference used");
  });
  test("already active and no-contact input tests cannot move", [&] {
    Fixture f(engine, scratch);
    f.controller->active = true;
    rejected([&] { f.run(); }, "already active");
    require(f.controller->starts == 0, "Moved with active probe");
    Fixture g(engine, scratch);
    g.automatic_input = false;
    rejected([&] { g.run(); }, "timed out");
    require(g.controller->starts == 0, "Moved before hand test");
  });
  test("unused counter drift blocks approach", [&] {
    Fixture f(engine, scratch);
    auto prior = f.callbacks.update;
    f.callbacks.update = [&](const ProbeUpdate &value) {
      prior(value);
      if (value.message.starts_with("Touch the plate"))
        ++f.controller->value.all_counts[5];
    };
    rejected([&] { f.run(); }, "Unused controller counters");
    require(f.controller->starts == 0, "Unused drift ignored");
  });
  test("cancellation during retract returns no offset", [&] {
    Fixture f(engine, scratch);
    auto prior = f.callbacks.update;
    f.callbacks.update = [&](const ProbeUpdate &value) {
      prior(value);
      if (value.phase == "Retract")
        f.cancelled = true;
    };
    rejected([&] { f.run(); }, "cancelled");
    require(f.controller->starts == 1 && f.controller->stops == 1,
            "Cancellation repeated movement/stop");
  });
  test("obsolete transaction cannot stop replacement session", [&] {
    Fixture f(engine, scratch);
    auto prior = f.callbacks.update;
    f.callbacks.update = [&](const ProbeUpdate &value) {
      prior(value);
      if (value.phase == "Check input")
        f.current = false;
    };
    rejected([&] { f.run(); }, "session changed");
    require(f.controller->starts == 0 && f.controller->stops == 0 && f.controller->value.armed,
            "Obsolete cleanup stopped replacement");
  });
  test("uncertain probe stop cannot rearm or publish offset", [&] {
    Fixture f(engine, scratch);
    f.controller->position_verified = false;
    rejected([&] { f.run(); }, "not confirmed");
    require(f.controller->arms == 0, "Unverified position rearmed");
  });
  test("unexpected XY stop counts reject rearm", [&] {
    Fixture f(engine, scratch);
    f.controller->wrong_stopped_xy = true;
    rejected([&] { f.run(); }, "unexpected XY");
    require(f.controller->arms == 0, "Unexpected XY rearmed");
  });
  test("missed contact returns no proposed offset", [&] {
    Fixture f(engine, scratch);
    f.controller->trigger = false;
    rejected([&] { f.run(); }, "No probe contact");
    require(f.controller->arms == 0, "No-contact search rearmed after its full distance");
    Fixture g(engine, scratch);
    g.settings["simulation_contact"] = -70;
    rejected([&] { g.run(true); }, "No simulated probe contact");
  });
  test("touch disagreement prevents clearance and offset commit", [&] {
    Fixture f(engine, scratch);
    f.controller->second_difference = -.1;
    rejected([&] { f.run(); }, "Touches differ");
    rejected([&] { Fixture h(engine, scratch); h.controller->second_difference = -.1; h.run(); },
             "raise Max difference in Settings > Probe");
    require(f.controller->moves == 1, "Disagreement performed final clearance");
  });
  test("uncertain final stop attempted exactly once", [&] {
    Fixture f(engine, scratch);
    auto prior = f.callbacks.update;
    f.callbacks.update = [&](const ProbeUpdate &value) {
      prior(value);
      if (value.phase == "Clearance")
        f.controller->fail_stop = true;
    };
    rejected([&] { f.run(); }, "acknowledgement uncertain");
    require(f.controller->stops == 1, "Retried uncertain final STOP");
    require(std::none_of(f.updates.begin(), f.updates.end(),
                         [](const auto &update) { return update.phase == "Complete"; }),
            "Published completion after uncertain STOP");
  });
  std::cout << Json{{"passed", pass}, {"failed", fail}, {"hardware_contact", false}}.dump() << '\n';
  return fail ? 1 : 0;
}
