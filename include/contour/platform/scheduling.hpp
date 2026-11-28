#pragma once
// Thread and process scheduling requests. Implementations: src/platform/windows/scheduling.cpp
// and src/platform/posix/scheduling.cpp. Every request is best effort: the operating system
// may refuse, and the caller decides whether that matters.
#include <cstddef>
#include <cstdint>

namespace contour::platform {
// Process-local latency policy; does not change the user's power plan or grant
// realtime priority. An unsupported OS may reject the optional QoS request.
bool request_high_qos_for_current_process() noexcept;
// The same request for a process this program started (the planner engine). Silently does
// nothing if the process cannot be opened.
void request_high_qos_for_process(std::uint64_t process_id) noexcept;
// Highest ordinary (never realtime) priority for the calling thread.
bool raise_current_thread_priority() noexcept;
enum class ProcessPriority { below_normal, high };
bool set_current_process_priority(ProcessPriority priority) noexcept;
// Keep at least `minimum_bytes` of this process resident, without an upper limit below
// `maximum_bytes`.
bool request_memory_floor(std::size_t minimum_bytes, std::size_t maximum_bytes) noexcept;
} // namespace contour::platform
