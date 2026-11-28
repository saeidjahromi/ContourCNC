#pragma once

#include "contour/planner/plan.hpp"

namespace contour::planner {

inline constexpr std::uint32_t Held = 1, Done = 2, Holding = 4, ProgramPause = 8;
enum class Action : std::uint32_t { Pull = 0, Hold = 1, Resume = 2, Abort = 3 };

struct LiveBatch {
  std::vector<Frame> frames;
  std::uint32_t flags{};
  Counts3 position{};
  std::uint32_t line{}, feed{}, spindle{};
  float rpm{};
  std::uint64_t emitted_frames{};
};

struct PullRequest {
  Action action{Action::Pull};
  unsigned feed{100}, frames{28};
  std::chrono::milliseconds timeout{2000};
  std::function<bool()> cancelled;
  std::function<void()> on_wait;
  std::chrono::milliseconds service_interval{40};
};

// Create, pull and destroy on one thread. The engine process is started on a helper
// thread (so the owner keeps servicing its controller) and then belongs to the owner.
// Abort/cancellation retires the worker; a partial response is never replayed.
class EngineClient {
public:
  EngineClient(const std::filesystem::path &engine_path, std::string_view source,
               const MachineConfig &config, const Vec3 &initial, const Vec3 &offset,
               unsigned feed = 100, std::string_view restore = {},
               std::string_view prepared_code = {}, std::function<void()> startup_service = {},
               const std::filesystem::path &scratch_root = {});
  ~EngineClient();
  EngineClient(const EngineClient &) = delete;
  EngineClient &operator=(const EngineClient &) = delete;
  EngineClient(EngineClient &&) = delete;
  EngineClient &operator=(EngineClient &&) = delete;
  LiveBatch pull(const PullRequest &request = {});
  void close() noexcept;
  void close(const std::function<void()> &service);
  void abort() noexcept { close(); }
  bool complete() const noexcept;
  Counts3 initial_position() const noexcept;
  std::string diagnostics() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Protocol decoders are also exposed to deterministic transport fault tests.
Frame decode_frame(const char *data);
LiveBatch decode_reply(const std::string &header, const std::string &payload, unsigned quota,
                       const Counts3 &previous, std::uint64_t previous_frames);

} // namespace contour::planner
