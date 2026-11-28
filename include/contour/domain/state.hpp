#pragma once
#include <contour/domain/types.hpp>
#include <optional>

namespace contour::domain {
enum class ExecutionModel { HostTrajectory, DeviceProgram };
enum class Phase {
  Disconnected,
  Connected,
  Prepared,
  Idle,
  Planning,
  Running,
  Holding,
  Held,
  Draining,
  Stopped,
  Fault
};
enum class ReferenceTrust { Missing, Confirmed, ReviewRequired };
struct Capabilities {
  ExecutionModel model{ExecutionModel::HostTrajectory};
  bool continuous_jog{true}, feed_hold{true}, feed_override{true}, spindle{true},
      reverse_spindle{false}, hybrid_probe{false}, switch_homing{false};
  bool line_restart{true}, tool_table{true}, manual_coordinates{true}, mdi{true};
  std::uint32_t axes{3}, period_us{1000}, max_pulses_per_interval{125};
  std::string provider, firmware, position_evidence{"Commanded pulse counters"};
  std::string dialect{"grblHAL restricted XYZ"},
      reference_contract{"host_mapping_from_commanded_counters"};
  Json json() const;
  static Capabilities from_json(const Json &);
};
std::string capability_blocker(const Capabilities &, std::string_view action);
void require_execution_model(const Capabilities &, ExecutionModel);
struct Coordinates {
  Vec3 machine{}, reference{}, offset{};
  Counts3 counts{};
  ReferenceTrust trust{ReferenceTrust::Missing};
  std::array<bool, 3> homed{};
  std::string reason;
  Vec3 work() const;
  void observe(const Counts3 &, const MachineConfig &);
  void establish(const Vec3 &, const MachineConfig &,
                 std::array<bool, 3> axes = {true, true, true});
};
bool moving(Phase);
std::string phase_name(Phase);
struct MachineState {
  Phase phase{Phase::Disconnected};
  bool connected{}, prepared{}, armed{}, air_run{true}, reference_review_ack{},
      stop_confirmed{true};
  std::uint64_t generation{}, revision{}, operation{};
  std::string boot{unique_id()}, message, fault;
  Coordinates coordinates;
  double feed_programmed{}, feed_effective{}, feed_override{100.}, spindle_rpm{};
  std::uint32_t line{};
  std::string blocker(const MachineConfig &, bool plan_ready) const;
  Json json(const MachineConfig &) const;
};
} // namespace contour::domain
