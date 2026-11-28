#pragma once
// How helper programs (motion service, planner engine, companion) are started.
// Implementations: src/platform/windows/child_process.cpp and
// src/platform/posix/child_process.cpp.
class QProcess;

namespace contour::platform {
struct ChildProcessPolicy {
  // Leave a job object that permits it (see may_break_away_from_job in processes.hpp).
  bool breakaway_from_job{};
  // Also ask for a hidden main window, for a child that is not a console program.
  bool hide_startup_window{};
  // Extra Windows process-creation flags (a priority class). Ignored elsewhere.
  unsigned long extra_creation_flags{};
};
// The child never opens a console window. Call before QProcess::start/startDetached.
void start_without_console_window(QProcess &process, const ChildProcessPolicy &policy = {});
} // namespace contour::platform
