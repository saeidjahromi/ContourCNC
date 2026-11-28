#pragma once

#include "contour/controllers/controller.hpp"
#include <optional>

namespace contour::service {

// Speed for the lift after a touch (retract between touches, clearance at the end), mm/min.
inline constexpr double probe_lift_feed = 500.;

struct ProbeSettings {
  unsigned pin_number{};
  bool active_low{true};
  std::optional<double> plate_thickness;
  double tool_length{}, first_travel{20}, first_feed{100}, retract{2};
  double second_travel{5}, second_feed{20}, clearance{10}, agreement{.05};
  double start_delay_s{5.};
  bool require_contact_test{true};
  unsigned passes{2};
  static ProbeSettings from_json(const domain::Json &);
  void validate(bool physical) const;
};

struct ProbeUpdate {
  std::string phase, message;
  domain::Vec3 position{};
  std::optional<bool> active;
  domain::Json json() const;
};

struct ProbeResult {
  domain::Vec3 first_contact{}, second_contact{}, final_position{};
  double work_offset_z{}, difference{};
  bool simulation{};
  domain::Json captures = domain::Json::array();
  unsigned passes{2};
  domain::Json json() const;
};

struct ProbeCallbacks {
  // Every callback and Controller call runs on the same hardware-owner thread.
  // check_stop also validates the operation/session identity. still_current is
  // consulted separately before cleanup, so an obsolete job cannot stop a new
  // session. A callback must not replace the referenced Controller object.
  std::function<void()> check_stop;
  std::function<bool()> still_current;
  std::function<void()> refresh;
  std::function<void(const ProbeUpdate &)> update;
  // Called before the first possible motion write, after contact verification.
  // The service durably marks the operation dirty here, not while reading input.
  std::function<void()> before_motion;
  std::function<void(std::shared_ptr<planner::PlanArtifact>)> run_move;
  std::function<void(std::chrono::milliseconds)> wait;
  // Optional service-owned rearm hook. The PoKeys adapter verifies the saved
  // commissioning configuration in arm(); no discovery/reconnect is performed.
  std::function<void()> rearm;
  // Seconds of spindle coast-down still owed before the plate may be touched. The service
  // knows when the spindle was last commanded off; unset means the full reviewed delay.
  std::function<double()> spindle_stop_remaining;
  // Offline fixtures may replace time without claiming wall-clock timing.
  std::function<std::chrono::steady_clock::time_point()> now;
};

// Returns a proposed offset only after the configured latched contacts, checked
// retract/clearance and final confirmed STOP. Caller commits it transactionally.
// Never writes configuration, resets raw counters or commits an offset itself.
ProbeResult run_touch_off(const domain::MachineConfig &config, const domain::Vec3 &initial,
                          const domain::Vec3 &reference, const domain::Json &settings,
                          controllers::Controller &controller, bool simulation,
                          const ProbeCallbacks &callbacks, const planner::PlanOptions &planning);

} // namespace contour::service
