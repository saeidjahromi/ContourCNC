#pragma once
#include <contour/domain/types.hpp>
#include <QByteArray>
#include <deque>
#include <map>
#include <mutex>
#include <optional>

namespace contour::ipc {
using domain::Json;
inline constexpr std::uint32_t PriorityLimit = 1024, NormalLimit = 65536;
enum class Kind : std::uint16_t {
  Hello = 1,
  Command = 2,
  Result = 3,
  Telemetry = 4,
  Heartbeat = 5,
  Acknowledge = 6
};
struct Envelope {
  Kind kind{Kind::Command};
  std::string boot;
  std::uint64_t generation{}, operation{}, command{};
  Json body = Json::object();
  // Service-local timing, never accepted from or encoded onto the wire.
  std::uint64_t accepted_monotonic_us{}, owner_dispatch_monotonic_us{};
};
QByteArray encode(const Envelope &, bool priority = false);
// Extract the bounded, authoritative session identity from a published snapshot.
Json session_identity(const Json &snapshot);
class Decoder {
  QByteArray pending_;
  bool priority_{};

public:
  explicit Decoder(bool priority = false) : priority_(priority) {}
  std::vector<Envelope> append(const QByteArray &);
};
// Queues are separated; Stop and release cannot be evicted by ordinary traffic.
class Mailbox {
  mutable std::mutex mutex_;
  std::deque<Envelope> ordinary_, transitions_;
  std::optional<Envelope> stop_, release_, spindle_off_, activation_, feed_, jog_;

public:
  bool push(Envelope);
  std::optional<Envelope> pop();
  std::optional<Envelope> control();
  bool stop_pending(std::string_view boot, std::uint64_t generation, std::uint64_t operation) const;
  void clear();
  std::size_t size() const;
};
} // namespace contour::ipc
