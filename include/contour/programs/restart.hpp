#pragma once

#include "contour/planner/plan.hpp"

#include <optional>

namespace contour::programs {

struct RestartPoint {
  std::uint32_t line{};
  domain::Vec3 position{};
  std::string restore, description;
  domain::Json state;
};

// How the machine gets from where it stands to a restart point by itself: straight up to the
// program's own highest Z before that line (or stay higher), across to the point, spindle
// restored there, then down to the point's Z at the program's slowest feed so far.
struct RestartApproach {
  bool needed{};
  double safe_z{}, plunge_feed{};
  std::string gcode;       // Internal machine-coordinate (G53) blocks, without the spindle line.
  std::string description; // Plain words for the Start cycle question.
};

domain::Vec3 checkpoint_position(const domain::Json &state, const domain::MachineConfig &config);
RestartPoint restart_point(const planner::PlanArtifact &original, std::uint32_t line,
                           const domain::MachineConfig &config, const domain::Vec3 &offset);
// Lowering to the restart depth never runs faster than this, whatever the program's feeds.
inline constexpr double restart_plunge_feed_cap = 300.;
RestartApproach restart_approach(const planner::PlanArtifact &original, const RestartPoint &point,
                                 const domain::Vec3 &from, const domain::MachineConfig &config,
                                 bool air_run = false);
// With `from`, the plan starts where the machine stands and approaches the restart point itself.
// Without it, the machine must already be at the point (require_restart_position).
// `running_spindle` (output flags, rpm) is the spindle already running. When it matches the
// spindle state restored at the point, the approach keeps it running (no M5, no restart wait).
std::pair<std::shared_ptr<planner::PlanArtifact>, RestartPoint>
restart_plan(const planner::PlanArtifact &original, std::uint32_t line,
             const domain::MachineConfig &config, const domain::Vec3 &offset,
             const planner::PlanOptions &options,
             const std::optional<domain::Vec3> &from = std::nullopt,
             const std::optional<std::pair<std::uint32_t, double>> &running_spindle = std::nullopt);
void require_restart_position(const RestartPoint &point, const domain::Vec3 &current,
                              const domain::MachineConfig &config);

} // namespace contour::programs
