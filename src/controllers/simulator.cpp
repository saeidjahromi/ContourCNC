#include <contour/controllers/controller.hpp>
#include <deque>
#include <cmath>
#include <limits>
#include <algorithm>

namespace contour::controllers {
class Simulator final : public Controller {
  Status s_;
  Diagnostics d_;
  std::deque<std::array<std::int32_t, 3>> queue_;
  bool prepared_{}, draining_{};
  Counts3 target_{};
  double speed_, rpm_{};
  std::chrono::steady_clock::time_point clock_;
  std::thread::id owner_ = std::this_thread::get_id();
  void owned() const {
    if (owner_ != std::this_thread::get_id())
      throw std::runtime_error("Controller called from a second I/O thread");
  }
  void pump() {
    owned();
    auto now = std::chrono::steady_clock::now();
    auto n = std::chrono::duration<double, std::milli>(now - clock_).count() * speed_;
    auto count = std::uint64_t(n);
    if (!queue_.empty()) {
      auto take = std::min<std::uint64_t>(count, queue_.size());
      for (std::uint64_t k = 0; k < take; ++k) {
        for (int i = 0; i < 3; ++i)
          s_.counts[i] += queue_.front()[i];
        queue_.pop_front();
      }
      clock_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double, std::milli>(double(take) / speed_));
    }
    if (queue_.empty())
      clock_ = now;
    for (int i = 0; i < 3; ++i)
      s_.all_counts[i] = std::int32_t(s_.counts[i]);
    s_.pending = !queue_.empty();
    d_.horizon_us = queue_.size() * 1000;
  }

public:
  explicit Simulator(double speed) : speed_(speed) {
    if (!std::isfinite(speed) || speed <= 0)
      throw std::invalid_argument("Invalid simulation speed");
    clock_ = std::chrono::steady_clock::now();
  }
  Capabilities capabilities() const override {
    Capabilities c;
    c.provider = "Deterministic simulator";
    c.firmware = "Native simulation 1";
    c.hybrid_probe = true;
    return c;
  }
  Json discover() override {
    owned();
    return Json::array({{{"serial", 0}, {"name", "Simulation"}}});
  }
  Status connect(const Json &j) override {
    owned();
    s_ = Status{};
    s_.connected = true;
    if (j.contains("counts"))
      s_.counts = j.at("counts").get<Counts3>();
    queue_.clear();
    clock_ = std::chrono::steady_clock::now();
    return status();
  }
  void disconnect() override {
    stop();
    s_.connected = false;
    prepared_ = false;
  }
  Json configuration() override {
    owned();
    return {{"simulation", true}, {"axes", 3}, {"fingerprint", 0}};
  }
  Json prepare(const MachineConfig &c) override {
    owned();
    prepared_ = false;
    if (!s_.connected)
      throw std::runtime_error("Connect first");
    c.validate();
    stop();
    prepared_ = true;
    return configuration();
  }
  void arm() override {
    owned();
    if (!prepared_ || !s_.connected)
      throw std::runtime_error("Prepare first");
    s_.armed = true;
    s_.fault = false;
  }
  Status status() override {
    pump();
    return s_;
  }
  Diagnostics diagnostics() override {
    pump();
    return d_;
  }
  std::size_t submit(std::span<const planner::Frame> frames) override {
    pump();
    if (!s_.armed || s_.held)
      throw std::runtime_error("Simulator is not armed for streaming");
    auto n = std::min<std::size_t>({frames.size(), s_.max_batch, 128 - queue_.size()});
    for (std::size_t k = 0; k < n; ++k) {
      for (auto v : frames[k].delta)
        if (std::abs(std::int64_t(v)) > 125)
          throw std::runtime_error("Pulse rate exceeds 125 per interval");
      queue_.push_back(frames[k].delta);
    }
    s_.streaming |= n > 0;
    d_.accepted_slots += n;
    ++d_.submitted_batches;
    return n;
  }
  bool finish_step() override {
    pump();
    if (!queue_.empty())
      return false;
    s_.streaming = false;
    draining_ = false;
    return true;
  }
  void hold_start(const Counts3 &target) override {
    pump();
    target_ = target;
    draining_ = true;
  }
  bool hold_step() override {
    pump();
    if (!queue_.empty())
      return false;
    if (s_.counts != target_)
      throw std::runtime_error("Hold endpoint mismatch");
    s_.held = true;
    s_.streaming = false;
    draining_ = false;
    return true;
  }
  void resume() override {
    pump();
    if (!s_.held || !queue_.empty())
      throw std::runtime_error("No drained hold");
    s_.held = false;
  }
  void stop() override {
    pump();
    queue_.clear();
    s_.armed = s_.pending = s_.streaming = s_.held = false;
    rpm_ = 0;
    d_.horizon_us = 0;
    s_.stop_confirmed = true;
  }
  void spindle(double rpm, int dir) override {
    owned();
    if (rpm > 0 && (!s_.armed || dir == 0))
      throw std::runtime_error("Enable spindle first");
    if (!std::isfinite(rpm) || rpm < 0 || rpm > 100000)
      throw std::runtime_error("Invalid spindle speed");
    rpm_ = rpm;
  }
};
std::unique_ptr<Controller> make_simulator(double speed) {
  return std::make_unique<Simulator>(speed);
}
class FakeProgram final : public DeviceProgramExecutor {
  ProgramProgress progress_;
  std::uint32_t lines_{};

public:
  Capabilities capabilities() const override {
    Capabilities c;
    c.model = ExecutionModel::DeviceProgram;
    c.provider = "Contract-only onboard interpreter";
    c.period_us = c.max_pulses_per_interval = 0;
    c.hybrid_probe = c.continuous_jog = c.feed_override = c.spindle = c.line_restart =
        c.tool_table = c.manual_coordinates = c.mdi = false;
    c.dialect = "Contract fixture only; not a hardware dialect";
    c.reference_contract = "Device-reported reference, unknown in fixture";
    c.position_evidence = "No physical position evidence";
    return c;
  }
  void load(std::string_view s) override {
    if (progress_.phase == "Running" || progress_.phase == "Held")
      throw std::runtime_error("Program active");
    if (s.empty())
      throw std::runtime_error("Empty program");
    lines_ = 1 + std::uint32_t(std::count(s.begin(), s.end(), '\n'));
    progress_ = {"Loaded", 0, 0, false, {}};
  }
  void start() override {
    if (progress_.phase != "Loaded" && progress_.phase != "Held")
      throw std::runtime_error("Load or hold a device program first");
    progress_.phase = "Running";
    progress_.accepted_lines = lines_;
  }
  void hold() override {
    if (progress_.phase != "Running")
      throw std::runtime_error("No device program");
    progress_.phase = "Held";
  }
  void stop() override {
    progress_.phase = "Stopped";
    progress_.complete = false;
  }
  ProgramProgress progress() override {
    auto snapshot = progress_;
    if (progress_.phase == "Running") {
      if (++progress_.completed_lines >= lines_) {
        progress_.phase = "Complete";
        progress_.complete = true;
      }
    }
    return snapshot;
  }
};
std::unique_ptr<DeviceProgramExecutor> make_fake_device_program() {
  return std::make_unique<FakeProgram>();
}
} // namespace contour::controllers
