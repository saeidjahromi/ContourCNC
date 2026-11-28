#pragma once
// Looking at processes: this one, the list of all of them, and whether a particular one has
// ended. Implementations: src/platform/windows/processes.cpp and
// src/platform/posix/processes.cpp.
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace contour::platform {
std::uint32_t current_process_id() noexcept;

struct ProcessEntry {
  std::uint32_t pid{};
  std::wstring name; // executable file name without its folder, as the system reports it
};
enum class ProcessListStatus { ok, snapshot_failed, enumeration_failed };
// Every process the system lets this user see. `entries` is replaced.
ProcessListStatus list_processes(std::vector<ProcessEntry> &entries);

// Watches one other process by its id, without owning or controlling it.
class ProcessWatch {
public:
  enum class Access {
    exit_only,    // only needs to learn that the process ended
    exit_and_code // also wants the exit code when the system allows reading it
  };
  enum class Wait { exited, running, unknown };
  ProcessWatch(std::uint64_t process_id, Access access);
  ~ProcessWatch();
  ProcessWatch(const ProcessWatch &) = delete;
  ProcessWatch &operator=(const ProcessWatch &) = delete;
  // False if the process could not be opened (already gone, or not permitted).
  bool valid() const noexcept;
  // Waits up to `timeout` for the process to end. `running` means the time passed and it
  // is still there; `unknown` means the system could not answer.
  Wait wait(std::chrono::milliseconds timeout) const noexcept;
  std::optional<std::uint32_t> exit_code() const noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Ends this process at once, without unwinding or flushing. Last resort of the stop
// supervisor only.
void terminate_current_process(unsigned exit_code) noexcept;
// A line for an attached debugger (Windows) or the error stream (elsewhere).
void debug_output(const wchar_t *message) noexcept;
void debug_output(const char *message) noexcept;

// Windows job objects: a host (an IDE, a test runner) can place this process in a job that
// kills every member when the host closes. Other systems have no such policy and answer
// "no" to both questions.
bool may_break_away_from_job() noexcept;
enum class KillOnCloseJob { unverifiable, absent, present };
KillOnCloseJob inherited_kill_on_close_job() noexcept;
} // namespace contour::platform
