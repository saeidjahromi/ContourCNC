#pragma once
#include "contour/planner/engine_client.hpp"

namespace contour::planner {

// Live motion for one straight jog, generated in the motion service itself. Before 1.11.2 every
// jog started a grblHAL engine process; on a busy PC that took 100 to 600 ms before the first
// motion, a quick tap released before then never moved, and twice the owner thread stalled past
// the controller's 300 ms watchdog while such a process started. A jog is a single straight line,
// so its motion is the same trapezoid grblHAL plans for it: accelerate at the axis-limited rate,
// cruise at the feed, decelerate to stop exactly at the end. Hold (key released, lease expired or
// direction change) decelerates at the same rate from wherever the jog is.
//
// A tap always moves: a Hold is applied only once stopping from there would travel at least
// `minimum_travel` (or the whole jog, if shorter), so a key released before or right after the
// start still makes a short move and stops.
//
// Frames are 1 ms slots of whole pulses, exactly like the engine's. Counters are computed from the
// continuous position, so the jog ends exactly on its planned end counts.
class JogStream {
public:
  static constexpr double default_minimum_travel = 0.1; // mm along the jog direction
  JogStream(const PlanArtifact &plan, const MachineConfig &config,
            double minimum_travel = default_minimum_travel);
  // Same contract as EngineClient::pull: up to `request.frames` frames; Holding while a hold
  // decelerates, Held once stopped by a hold, Done once the jog reached its end.
  LiveBatch pull(const PullRequest &request);
  bool complete() const noexcept { return finished_; }
  // Profile facts for tests and diagnostics.
  double length() const noexcept { return length_; }
  double acceleration() const noexcept { return acceleration_; }
  double peak_speed() const noexcept { return peak_; }
  double nominal_seconds() const noexcept { return total_; }

private:
  double nominal_position(double t) const noexcept;
  double nominal_speed(double t) const noexcept;
  double position(double t) const noexcept;
  Counts3 counts_at(double s) const noexcept;

  Counts3 initial_{}, end_{}, position_{};
  std::array<double, 3> delta_counts_{};
  double length_{}, acceleration_{}, peak_{}, accelerate_{}, cruise_{}, total_{};
  double minimum_travel_{};
  bool hold_requested_{}, hold_applied_{}, stopped_{}, finished_{};
  unsigned tail_{};
  double hold_time_{}, hold_position_{}, hold_speed_{}, stop_time_{};
  std::uint64_t frame_{};
  std::uint32_t line_{3};
};

} // namespace contour::planner
