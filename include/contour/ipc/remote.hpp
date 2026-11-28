#pragma once
#include <atomic>
#include <chrono>
#include <memory>

namespace contour::ipc {
// A PC-owned permission, never a browser clock or browser-provided safety flag.
// The worker checks this again at the reservation/activation boundary.
struct RemotePermit {
  std::atomic<bool> cancelled{false};
  std::atomic<bool> abort_after_activation{false};
  std::atomic<std::int64_t> expires_ms{};
  bool probe{};
  static std::int64_t now() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  bool valid() const { return !cancelled.load() && now() < expires_ms.load(); }
};
} // namespace contour::ipc
