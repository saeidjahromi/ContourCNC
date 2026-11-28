#pragma once
#include <contour/domain/state.hpp>
#include <contour/planner/plan.hpp>
#include <chrono>
#include <span>
#include <memory>
#include <thread>
#include <functional>

namespace contour::controllers {
using namespace contour::domain;
struct Status {
  bool connected{}, armed{}, fault{}, streaming{}, held{}, pending{}, stop_confirmed{true};
  Counts3 counts{};
  std::array<std::int32_t, 8> all_counts{};
  unsigned axes{3}, max_batch{28};
  Json details = Json::object();
};
struct Diagnostics {
  std::uint64_t horizon_us{}, accepted_slots{}, submitted_batches{};
  unsigned capacity{128};
  bool uncertain{}, stop_confirmed{true};
  Json details = Json::object();
};
struct SubmissionCancelled : std::runtime_error {
  SubmissionCancelled() : std::runtime_error("Motion submission interrupted by Stop") {}
};
// The controller answered a status read and reported a fault or a stop (for example its
// watchdog state 101). The adapter has already stopped and switched outputs off; unlike a
// failed read, the link itself still works, so Reset can clear the stop on this connection.
struct ControllerStopped : std::runtime_error {
  using std::runtime_error::runtime_error;
};
// apply_settings refused before its first write: the controller is exactly as it was.
struct SettingsRefused : std::runtime_error {
  using std::runtime_error::runtime_error;
};
class Controller {
public:
  virtual ~Controller() = default;
  virtual Capabilities capabilities() const = 0;
  virtual Json discover() = 0;
  virtual Status connect(const Json &) = 0;
  virtual void disconnect() = 0;
  virtual Json configuration() = 0;
  // Explicit disabled/idle owner-thread operations. Ordinary status and
  // diagnostics never call these or scan additional peripheral channels.
  virtual Json settings_snapshot() {
    throw std::runtime_error("Controller settings are not supported by this provider");
  }
  virtual Json apply_settings(const Json &) {
    throw std::runtime_error("Controller settings are not supported by this provider");
  }
  virtual Json idle_diagnostics() {
    throw std::runtime_error("Idle input diagnostics are not supported by this provider");
  }
  // Returns the exact approved and verified outputs-OFF snapshot, not a later
  // runtime read that could silently approve an unrelated configuration change.
  virtual Json prepare(const MachineConfig &) = 0;
  virtual void arm() = 0;
  virtual Status status() = 0;
  virtual Diagnostics diagnostics() = 0;
  virtual std::size_t submit(std::span<const planner::Frame>) = 0;
  virtual std::size_t submit_interruptible(std::span<const planner::Frame> frames,
                                           const std::function<bool()> &cancelled) {
    if (cancelled && cancelled())
      throw SubmissionCancelled{};
    return submit(frames);
  }
  virtual bool finish_step() = 0;
  virtual void hold_start(const Counts3 &) = 0;
  virtual bool hold_step() = 0;
  virtual void resume() = 0;
  virtual void stop() = 0;
  virtual void spindle(double, int) = 0;
  virtual Json probe_input(const Json &) {
    throw std::runtime_error("This controller has no probing capability");
  }
  virtual void probe_start(const Json &, std::span<const planner::Frame>, unsigned) {
    throw std::runtime_error("Probing not supported");
  }
  virtual Json probe_step() { throw std::runtime_error("Probing not supported"); }
};
std::unique_ptr<Controller> make_simulator(double speed = 1.);
std::unique_ptr<Controller> make_pokeys(const std::filesystem::path &dll);
// Separate capability contract: device-program cards never consume host pulses.
struct ProgramProgress {
  std::string phase{"Empty"};
  std::uint32_t accepted_lines{}, completed_lines{};
  bool complete{};
  std::string fault;
};
class DeviceProgramExecutor {
public:
  virtual ~DeviceProgramExecutor() = default;
  virtual Capabilities capabilities() const = 0;
  virtual void load(std::string_view) = 0;
  virtual void start() = 0;
  virtual void hold() = 0;
  virtual void stop() = 0;
  virtual ProgramProgress progress() = 0;
};
std::unique_ptr<DeviceProgramExecutor> make_fake_device_program();
} // namespace contour::controllers
