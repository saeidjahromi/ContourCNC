#include <contour/domain/types.hpp>
#include <contour/domain/state.hpp>
#include <QCoreApplication>
#include <iostream>
#include <stdexcept>
#include <limits>
using namespace contour::domain;
static int checks = 0;
void check(bool v) {
  ++checks;
  if (!v)
    throw std::runtime_error("check " + std::to_string(checks));
}
template <class F> void rejects(F f) {
  try {
    f();
  } catch (const std::exception &) {
    ++checks;
    return;
  }
  throw std::runtime_error("Expected rejection");
}
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    check(round_ties_even(2.5) == 2);
    check(round_ties_even(3.5) == 4);
    check(round_ties_even(-2.5) == -2);
    check(round_ties_even(-3.5) == -4);
    rejects([] { round_ties_even(std::numeric_limits<double>::infinity()); });
    rejects([] { round_ties_even(9223372036854775808.); });
    MachineConfig c;
    c.validate();
    check(MachineConfig::from_json(c.to_json()).to_json() == c.to_json());
    {
      auto profile = c.to_json();
      for (const auto &ceiling : Json::array({1, 124, 0, -1, 126, 125.0, 1.5,
                                             true, "125", nullptr, Json::object(),
                                             Json::array(), std::numeric_limits<std::uint64_t>::max()})) {
        auto unsupported = c;
        unsupported.hardware["max_pulses_per_slot"] = ceiling;
        rejects([&] { unsupported.validate(); });
        check(unsupported.hardware.at("max_pulses_per_slot") == ceiling);
        profile["hardware"] = unsupported.hardware;
        rejects([&] { MachineConfig::from_json(profile); });
      }
      for (const auto &ceiling : Json::array({125, 125u})) {
        auto supported = c;
        supported.hardware["max_pulses_per_slot"] = ceiling;
        supported.validate();
        check(MachineConfig::from_json(supported.to_json()).to_json() == supported.to_json());
      }
      check(!c.hardware.contains("max_pulses_per_slot"));
    }
    auto j = c.to_json();
    j["max_feed"][0] = true;
    rejects([&] { MachineConfig::from_json(j); });
    j = c.to_json();
    j["device_serial"] = -1;
    rejects([&] { MachineConfig::from_json(j); });
    c.set_work_offset({1, 2, 3});
    check(c.get_work_offset() == Vec3({1, 2, 3}));
    check(c.get_work_offset("G55") == Vec3{});
    c.tool_length_mode = "touch_off";
    check(c.effective_tool_lengths().size() == 32);
    Coordinates q;
    q.observe({200, 400, -600}, c);
    q.establish({0, 0, 0}, c);
    check(q.machine == Vec3{});
    check(q.reference == Vec3({1, 2, -3}));
    q.observe({400, 600, -800}, c);
    check(q.machine == Vec3({1, 1, -1}));
    check(q.work() == Vec3({0, -1, -4}));
    MachineState s;
    check(!s.blocker(c, true).empty());
    s.connected = s.prepared = s.armed = true;
    s.coordinates = q;
    check(s.blocker(c, true).empty());
    // A retained Home that may have changed is a console warning; it never blocks a run.
    s.coordinates.trust = ReferenceTrust::ReviewRequired;
    check(s.blocker(c, true).empty());
    s.reference_review_ack = true;
    check(s.blocker(c, true).empty());
    // No Home at all still blocks while soft limits are on: there is nothing to limit against.
    s.coordinates.trust = ReferenceTrust::Missing;
    check(!s.blocker(c, true).empty());
    s.coordinates.trust = ReferenceTrust::ReviewRequired;
    s.coordinates.homed[1] = false;
    check(!s.blocker(c, true).empty());
    c.enabled_axes[1] = false;
    check(s.blocker(c, true).empty());
    c.enabled_axes[1] = true;
    q.trust = ReferenceTrust::ReviewRequired;
    q.reason = "Previous stop unconfirmed";
    q.establish({0, 0, 0}, c, {true, false, false});
    check(q.trust == ReferenceTrust::ReviewRequired);
    check(!q.reason.empty());
    q.establish({0, 0, 0}, c);
    check(q.trust == ReferenceTrust::Confirmed);
    rejects([&] { q.establish({0, 0, 0}, c, {false, false, false}); });
    std::cout << checks << " checks passed\n";
    auto reversed = c;
    reversed.steps_per_mm = {160., 160., 160.};
    reversed.hardware["direction_invert_mask"] = 4u;
    reversed.validate();
    Coordinates corrected;
    corrected.reference = {3.69375, -166.9875, 50.};
    corrected.observe({40296, -23436, 116}, reversed);
    check(std::abs(corrected.machine[2] + 50.725) < 1e-9);
    corrected.observe({40296, -23436, -8000}, reversed);
    check(std::abs(corrected.machine[2]) < 1e-9);
    corrected.establish({0, 0, 0}, reversed, {false, false, true});
    check(corrected.reference[2] == 50.);
    reversed.hardware["direction_invert_mask"] = 8u;
    rejects([&] { reversed.validate(); });
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
