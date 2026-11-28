#include <cmath>
#include <contour/domain/state.hpp>
#include <stdexcept>

namespace contour::domain {
Json Capabilities::json() const {
  return Json{{"execution_model",
               model == ExecutionModel::HostTrajectory ? "host_trajectory" : "device_program"},
              {"provider", provider},
              {"axes", axes},
              {"period_us", period_us},
              {"max_pulses", max_pulses_per_interval},
              {"jog", continuous_jog},
              {"hold", feed_hold},
              {"override", feed_override},
              {"spindle", spindle},
              {"reverse", reverse_spindle},
              {"probe", hybrid_probe},
              {"homing", switch_homing},
              {"firmware", firmware},
              {"position_evidence", position_evidence},
              {"restart", line_restart},
              {"tool_table", tool_table},
              {"manual_coordinates", manual_coordinates},
              {"mdi", mdi},
              {"dialect", dialect},
              {"reference_contract", reference_contract}};
}
Capabilities Capabilities::from_json(const Json &j) {
  Capabilities c;
  c.model = j.value("execution_model", std::string{}) == "device_program"
                ? ExecutionModel::DeviceProgram
                : ExecutionModel::HostTrajectory;
  c.provider = j.value("provider", std::string{});
  c.axes = j.value("axes", 0u);
  c.period_us = j.value("period_us", 0u);
  c.max_pulses_per_interval = j.value("max_pulses", 0u);
  c.firmware = j.value("firmware", std::string{});
  c.dialect = j.value("dialect", std::string{});
  c.reference_contract = j.value("reference_contract", std::string{});
  c.position_evidence = j.value("position_evidence", std::string("Unknown"));
  c.continuous_jog = j.value("jog", false);
  c.feed_hold = j.value("hold", false);
  c.feed_override = j.value("override", false);
  c.spindle = j.value("spindle", false);
  c.reverse_spindle = j.value("reverse", false);
  c.hybrid_probe = j.value("probe", false);
  c.switch_homing = j.value("homing", false);
  c.line_restart = j.value("restart", false);
  c.tool_table = j.value("tool_table", false);
  c.manual_coordinates = j.value("manual_coordinates", false);
  c.mdi = j.value("mdi", false);
  return c;
}
std::string capability_blocker(const Capabilities &c, std::string_view action) {
  if (action == "stop" || action == "spindle_off" || action == "shutdown")
    return {};
  if (c.provider.empty())
    return "Connect a controller to see supported controls";
  if (action == "host_frames")
    return c.model == ExecutionModel::HostTrajectory
               ? ""
               : "This controller interprets programs onboard; host pulse "
                 "streaming is unavailable";
  if (action == "device_program")
    return c.model == ExecutionModel::DeviceProgram
               ? ""
               : "This controller requires a host-planned trajectory, not an "
                 "uploaded program";
  if (action == "run")
    return c.dialect.empty() ? "The controller has not declared a supported G-code dialect" : "";
  bool supported = false;
  if (action == "jog")
    supported = c.continuous_jog;
  else if (action == "pause" || action == "resume")
    supported = c.feed_hold;
  else if (action == "feed")
    supported = c.feed_override;
  else if (action == "spindle")
    supported = c.spindle;
  else if (action == "probe")
    supported = c.hybrid_probe;
  else if (action == "restart")
    supported = c.line_restart;
  else if (action == "tool_table")
    supported = c.tool_table;
  else if (action == "switch_home")
    supported = c.switch_homing;
  else if (action == "home" || action == "confirm_home" || action == "go_zero" ||
           action == "work_zero" || action == "work_set" || action == "work_restore" ||
           action == "fixture")
    supported = c.manual_coordinates;
  else if (action == "mdi")
    supported = c.mdi;
  else if (action == "toolchange_park" || action == "toolchange_return_xy" ||
           action == "toolchange_return_z")
    supported = c.model == ExecutionModel::HostTrajectory && c.manual_coordinates;
  else
    return "Unknown controller capability request";
  return supported ? "" : "The selected controller does not support " + std::string(action);
}
void require_execution_model(const Capabilities &c, ExecutionModel selected) {
  const auto reason = capability_blocker(
      c, selected == ExecutionModel::HostTrajectory ? "host_frames" : "device_program");
  if (!reason.empty())
    throw std::invalid_argument(reason);
}
Vec3 Coordinates::work() const {
  Vec3 w{};
  for (int i = 0; i < 3; ++i)
    w[i] = machine[i] - offset[i];
  return w;
}
void Coordinates::observe(const Counts3 &c, const MachineConfig &config) {
  counts = c;
  for (int i = 0; i < 3; ++i)
    machine[i] = config.direction_sign(i) * double(c[i]) / config.steps_per_mm[i] - reference[i];
  offset = config.get_work_offset();
}
void Coordinates::establish(const Vec3 &target, const MachineConfig &config,
                            std::array<bool, 3> axes) {
  bool all_referenced = true, any = false;
  for (int i = 0; i < 3; ++i) {
    if (config.enabled_axes[i] && !axes[i])
      all_referenced = false;
    if (axes[i]) {
      if (!std::isfinite(target[i]))
        throw std::invalid_argument("Home coordinate must be finite");
      any = true;
    }
  }
  if (!any)
    throw std::invalid_argument("Choose an axis to establish Home");
  const bool retain_review = trust == ReferenceTrust::ReviewRequired && !all_referenced;
  for (int i = 0; i < 3; ++i)
    if (axes[i]) {
      reference[i] =
          config.direction_sign(i) * double(counts[i]) / config.steps_per_mm[i] - target[i];
      homed[i] = true;
    }
  if (!retain_review) {
    trust = ReferenceTrust::Confirmed;
    reason.clear();
  }
  observe(counts, config);
}
bool moving(Phase p) {
  return p == Phase::Running || p == Phase::Holding || p == Phase::Draining || p == Phase::Planning;
}
std::string phase_name(Phase p) {
  switch (p) {
  case Phase::Disconnected:
    return "Disconnected";
  case Phase::Connected:
    return "Connected";
  case Phase::Prepared:
    return "Prepared";
  case Phase::Idle:
    return "Ready";
  case Phase::Planning:
    return "Planning";
  case Phase::Running:
    return "Running";
  case Phase::Holding:
    return "Pausing";
  case Phase::Held:
    return "Paused";
  case Phase::Draining:
    return "Finishing";
  case Phase::Stopped:
    return "Stopped";
  case Phase::Fault:
    return "Fault";
  }
  return "Unknown";
}
std::string MachineState::blocker(const MachineConfig &c, bool ready) const {
  if (!connected)
    return "Connect a controller or select Simulation";
  if (!fault.empty())
    return fault;
  if (moving(phase))
    return "An operation is active";
  if (!prepared)
    return "Press Reset to initialize and enable motion";
  if (!armed)
    return "Press Reset to enable motion";
  if (!ready)
    return "Load G-code and generate its toolpath";
  if (c.soft_limits_enabled && coordinates.trust == ReferenceTrust::Missing)
    return "Soft limits need a machine Home mapping. Set Home at a known "
           "machine point";
  if (c.soft_limits_enabled)
    for (int i = 0; i < 3; ++i)
      if (c.enabled_axes[i] && !coordinates.homed[i])
        return std::string(1, "XYZ"[i]) +
               " has no machine Home mapping. Set or restore this axis at a "
               "known position";
  // A retained Home that may have changed is a warning the console shows; it never blocks.
  return {};
}
Json MachineState::json(const MachineConfig &c) const {
  return Json{{"phase", phase_name(phase)},
              {"connected", connected},
              {"prepared", prepared},
              {"armed", armed},
              {"air_run", air_run},
              {"generation", generation},
              {"revision", revision},
              {"operation", operation},
              {"boot", boot},
              {"message", message},
              {"fault", fault},
              {"machine", coordinates.machine},
              {"work", coordinates.work()},
              {"reference", coordinates.reference},
              {"counts", coordinates.counts},
              {"homed", coordinates.homed},
              {"reference_trust", int(coordinates.trust)},
              {"reference_review_ack", reference_review_ack},
              {"reference_reason", coordinates.reason},
              {"stop_confirmed", stop_confirmed},
              {"feed_programmed", feed_programmed},
              {"feed_effective", feed_effective},
              {"feed_override", feed_override},
              {"spindle_rpm", spindle_rpm},
              {"line", line},
              {"fixture", c.active_fixture},
              {"soft_limits", c.soft_limits_enabled}};
}
} // namespace contour::domain
