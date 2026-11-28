#pragma once
#include <contour/planner/plan.hpp>
#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace contour::service {
// Bounded bookkeeping only: no device requests, allocation, or file writes in
// accept(). An acknowledged ordered stream can have at most capacity queued
// intervals plus one currently executing interval. Older intervals are a
// conservative consumed-pulse checkpoint, never encoder/physical evidence.
class RunProgress {
  using Clock = std::chrono::steady_clock;
  struct Point { std::uint32_t line{}; domain::Counts3 counts{}; };
  std::array<Point, 512> pending_{};
  std::shared_ptr<const planner::PlanArtifact> plan_;
  std::uint64_t accepted_{}, consumed_{};
  unsigned lag_{};
  bool bounded_{}, active_{}, paused_{}, complete_{};
  Point checkpoint_{};
  std::uint32_t submitted_line_{}, complete_line_{};
  std::size_t span_{};
  double nominal_frame_{}, elapsed_{}, scale_{1.};
  Clock::time_point resumed_{};
  void consume_one() noexcept {
    const auto &p = pending_[consumed_++ % pending_.size()];
    if (p.line > checkpoint_.line)
      complete_line_ = std::max(complete_line_, p.line - 1);
    checkpoint_ = p;
  }
public:
  void begin(std::shared_ptr<const planner::PlanArtifact> plan, unsigned capacity, double scale = 1.,
             Clock::time_point now = Clock::now()) {
    plan_ = std::move(plan);
    accepted_ = consumed_ = 0;
    lag_ = capacity + 1;
    bounded_ = capacity > 0 && lag_ < pending_.size();
    active_ = true; paused_ = complete_ = false;
    submitted_line_ = 0;
    complete_line_ = plan_->start_line > 1 ? plan_->start_line - 1 : 0;
    checkpoint_ = {plan_->start_line, plan_->initial_counts};
    span_ = 0; nominal_frame_ = elapsed_ = 0.;
    scale_ = std::isfinite(scale) && scale > 0. ? scale : 1.;
    resumed_ = now;
  }
  bool valid() const noexcept { return plan_ != nullptr; }
  bool active() const noexcept { return active_; }
  void pause(bool value, Clock::time_point now = Clock::now()) noexcept {
    if (!active_ || paused_ == value) return;
    if (value) elapsed_ += std::chrono::duration<double>(now - resumed_).count();
    else resumed_ = now;
    paused_ = value;
  }
  void finish(bool complete, Clock::time_point now = Clock::now()) noexcept {
    if (!active_) return;
    pause(true, now);
    active_ = false;
    complete_ = complete;
    if (complete && plan_) {
      complete_line_ = plan_->source_mapping.empty() ? submitted_line_ : plan_->source_mapping.back();
      nominal_frame_ = double(plan_->frame_count);
    }
  }
  void accept(const planner::Frame &frame, const domain::Counts3 &position, double feed) noexcept {
    if (!active_ || !plan_) return;
    pending_[accepted_++ % pending_.size()] = {frame.line, position};
    submitted_line_ = frame.line;
    if (bounded_ && accepted_ - consumed_ > lag_) consume_one();
    const auto &spans = plan_->source_spans;
    while (span_ + 1 < spans.size() && spans[span_].source_line < frame.line) ++span_;
    if (span_ < spans.size() && spans[span_].source_line == frame.line) {
      const auto &s = spans[span_];
      nominal_frame_ = std::clamp(std::max(nominal_frame_, double(s.first_frame)) +
                                    feed / std::max(1, plan_->feed_percent),
                                double(s.first_frame), double(s.last_frame + 1));
    }
  }
  // Called only after verified empty buffer and matching controller counters.
  void drained() noexcept {
    if (accepted_ - consumed_ > pending_.size()) return;
    while (consumed_ < accepted_) consume_one();
  }
  double elapsed(Clock::time_point now = Clock::now()) const noexcept {
    return elapsed_ + (active_ && !paused_ ? std::chrono::duration<double>(now - resumed_).count() : 0.);
  }
  domain::Json timing(double feed, double auxiliary_wait = 0.,
                      Clock::time_point now = Clock::now()) const {
    if (!plan_) return domain::Json::object();
    const auto spent = elapsed(now);
    const double remaining = complete_ ? 0. :
        std::max(active_ ? 1. : 0., (double(plan_->frame_count) - nominal_frame_) / 1000. *
                          plan_->feed_percent / std::max(10., feed) / scale_) + auxiliary_wait;
    return {{"elapsed_seconds", spent}, {"remaining_seconds", remaining},
            {"total_seconds", spent + remaining}, {"paused", paused_ && active_},
            {"active", active_}, {"complete", complete_}, {"estimate", true},
            {"note", "Approximate: feed/acceleration and future manual pauses can change the finish time"}};
  }
  domain::Json progress(const domain::MachineConfig &config, bool drained_checkpoint = false) const {
    if (!plan_) return domain::Json::object();
    domain::Vec3 machine{};
    for (int axis = 0; axis < 3; ++axis)
      machine[axis] = double(checkpoint_.counts[axis]) / config.steps_per_mm[axis];
    return {{"last_submitted_line", submitted_line_}, {"confirmed_complete_line", complete_line_},
            {"checkpoint_line", checkpoint_.line}, {"checkpoint_machine", machine},
            {"checkpoint_kind", drained_checkpoint ? "drained_counts" :
                                 bounded_ ? "ordered_buffer_lower_bound" : "start_only"},
            {"suggested_restart_line", std::max(plan_->start_line, checkpoint_.line)},
            {"accepted_intervals", accepted_}, {"consumed_intervals_lower_bound", consumed_},
            {"position_evidence", "Commanded pulses, not measured tool position"},
            {"uncertainty", "The checkpoint may be within a source line; review its start and spindle before restarting"}};
  }
};
} // namespace contour::service
