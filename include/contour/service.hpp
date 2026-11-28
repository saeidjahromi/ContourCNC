#pragma once
#include <contour/controllers/controller.hpp>
#include <contour/ipc/protocol.hpp>
#include <contour/persistence.hpp>
#include <atomic>
#include <functional>
#include <memory>
#include <thread>

namespace contour::service {
struct Options {
  std::filesystem::path data, engine, dll, legacy;
  bool simulation_only{false};
  // Console only: connect once to the last controller when the app opens (1.12.0).
  bool auto_connect{true};
  bool inherited_kill_job{false};
  bool high_qos_requested{false};
  bool high_priority_requested{false};
  bool memory_floor_requested{false};
  double simulation_speed{1.};
  std::uint64_t parent_pid{};
};
class Core {
public:
  using Sink = std::function<void(const ipc::Envelope &)>;
  Core(Options, Sink);
  ~Core();
  void start();
  bool enqueue(const ipc::Envelope &);
  void heartbeat();
  void acknowledge(std::uint64_t);
  void parent_lost();
  void shutdown();
  bool finished() const;
  domain::Json snapshot() const;
  std::string boot() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace contour::service
