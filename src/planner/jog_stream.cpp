#include "contour/planner/jog_stream.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace contour::planner {
namespace {
constexpr double slot_seconds = 1e-3;
// At most 119 pulses of continuous travel per 1 ms slot on any axis, so whole-pulse rounding of the
// counters can never exceed 120, well under the controller's 125 per slot.
constexpr double slot_pulse_budget = 119.;
// After a hold stops, the controller's queue must end in at least 20 empty slots before the
// driver confirms the hold (as grblHAL's own hold output does). Send a few more.
constexpr unsigned hold_tail_slots = 24;
} // namespace

JogStream::JogStream(const PlanArtifact &plan, const MachineConfig &config, double minimum_travel) {
  config.validate();
  initial_ = plan.initial_counts;
  end_ = plan.end_counts;
  position_ = initial_;
  if (plan.parser_states.empty())
    throw PlanError("Jog plan has no feed");
  double feed = plan.parser_states.front().value("feed", 0.);
  line_ = plan.parser_states.front().value("line", 3u);
  if (!std::isfinite(feed) || feed < 1)
    throw PlanError("Jog feed must be positive and finite");
  double squared = 0;
  std::array<double, 3> millimetres{};
  for (int i = 0; i < 3; ++i) {
    delta_counts_[i] = double(end_[i] - initial_[i]);
    millimetres[i] = delta_counts_[i] / config.steps_per_mm[i];
    squared += millimetres[i] * millimetres[i];
  }
  length_ = std::sqrt(squared);
  if (!(length_ > 0) || !std::isfinite(length_))
    throw PlanError("Jog has no travel");
  double speed = feed / 60.;
  acceleration_ = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 3; ++i) {
    if (!delta_counts_[i])
      continue;
    if (!config.enabled_axes[i])
      throw PlanError("Selected jog axis is disabled");
    // grblHAL's limit for a straight move: the axis whose share of the move reaches its own
    // acceleration or speed limit first sets the limit for the whole line.
    const double share = std::abs(millimetres[i]) / length_;
    acceleration_ = std::min(acceleration_, config.acceleration[i] / share);
    speed = std::min(speed, config.max_feed[i] / 60. / share);
    speed = std::min(speed, slot_pulse_budget / slot_seconds / config.steps_per_mm[i] / share);
  }
  if (!(acceleration_ > 0) || !std::isfinite(acceleration_) || !(speed > 0) || !std::isfinite(speed))
    throw PlanError("Jog acceleration or speed is invalid");
  // Accelerating to `speed` and decelerating from it covers speed^2/acceleration.
  if (speed * speed / acceleration_ >= length_) {
    peak_ = std::sqrt(acceleration_ * length_); // too short to reach the feed: a triangle
    cruise_ = 0;
  } else {
    peak_ = speed;
    cruise_ = (length_ - speed * speed / acceleration_) / speed;
  }
  accelerate_ = peak_ / acceleration_;
  total_ = 2 * accelerate_ + cruise_;
  minimum_travel_ = std::min(std::max(minimum_travel, 0.), length_);
}

double JogStream::nominal_position(double t) const noexcept {
  if (t <= 0)
    return 0;
  if (t < accelerate_)
    return .5 * acceleration_ * t * t;
  if (t < accelerate_ + cruise_)
    return .5 * peak_ * accelerate_ + peak_ * (t - accelerate_);
  if (t < total_) {
    const double remaining = total_ - t;
    return std::max(0., length_ - .5 * acceleration_ * remaining * remaining);
  }
  return length_;
}

double JogStream::nominal_speed(double t) const noexcept {
  if (t <= 0)
    return 0;
  if (t < accelerate_)
    return acceleration_ * t;
  if (t < accelerate_ + cruise_)
    return peak_;
  if (t < total_)
    return acceleration_ * (total_ - t);
  return 0;
}

double JogStream::position(double t) const noexcept {
  if (!hold_applied_)
    return nominal_position(t);
  const double since = std::min(std::max(t - hold_time_, 0.), stop_time_ - hold_time_);
  return std::min(length_, hold_position_ + hold_speed_ * since -
                               .5 * acceleration_ * since * since);
}

Counts3 JogStream::counts_at(double s) const noexcept {
  Counts3 counts = initial_;
  const double fraction = std::min(std::max(s / length_, 0.), 1.);
  for (int i = 0; i < 3; ++i)
    counts[i] = fraction >= 1. ? end_[i] : initial_[i] + std::llround(delta_counts_[i] * fraction);
  return counts;
}

LiveBatch JogStream::pull(const PullRequest &request) {
  if (finished_)
    throw PlanError("Planner session is closed or complete");
  if (request.frames < 1 || request.frames > 64 || request.feed < 10 || request.feed > 200 ||
      static_cast<unsigned>(request.action) > 3)
    throw PlanError("Invalid live planner request");
  if (request.action == Action::Abort) {
    finished_ = true;
    throw PlanError("Planner operation aborted");
  }
  if (request.action == Action::Hold)
    hold_requested_ = true;
  LiveBatch batch;
  batch.frames.reserve(request.frames);
  for (unsigned n = 0; n < request.frames && !finished_; ++n) {
    if (stopped_) {
      Frame idle;
      idle.line = line_;
      batch.frames.push_back(idle);
      ++frame_;
      if (++tail_ >= hold_tail_slots)
        finished_ = true;
      continue;
    }
    const double now = double(frame_) * slot_seconds;
    // A hold during the final deceleration changes nothing: it already stops at the same rate.
    if (hold_requested_ && !hold_applied_ && now < accelerate_ + cruise_) {
      const double s = nominal_position(now), v = nominal_speed(now);
      if (s + v * v / (2 * acceleration_) >= minimum_travel_ - 1e-12) {
        hold_applied_ = true;
        hold_time_ = now;
        hold_position_ = s;
        hold_speed_ = v;
        stop_time_ = now + v / acceleration_;
      }
    }
    ++frame_;
    const double next = double(frame_) * slot_seconds;
    const double end_time = hold_applied_ ? stop_time_ : total_;
    const bool last = next >= end_time - 1e-12;
    const auto counts = counts_at(last ? position(end_time) : position(next));
    Frame frame;
    for (int i = 0; i < 3; ++i)
      frame.delta[i] = static_cast<std::int32_t>(counts[i] - position_[i]);
    frame.line = line_;
    position_ = counts;
    batch.frames.push_back(frame);
    if (last) {
      if (hold_applied_)
        stopped_ = true; // then the empty tail
      else
        finished_ = true;
    }
  }
  batch.flags = finished_ ? (hold_applied_ ? Held : Done) : (hold_applied_ ? Holding : 0u);
  batch.position = position_;
  batch.line = line_;
  batch.feed = request.feed;
  batch.emitted_frames = frame_;
  return batch;
}

} // namespace contour::planner
