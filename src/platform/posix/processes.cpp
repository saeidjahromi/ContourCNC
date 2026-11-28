// POSIX/macOS implementation of contour/platform/processes.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/processes.cpp; see README.md in this folder.
#include <contour/platform/processes.hpp>
#include <QByteArray>
#include <QString>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <thread>
#include <sys/types.h>
#include <unistd.h>
#ifdef __APPLE__
#include <libproc.h>
#include <sys/param.h>
#else
#include <filesystem>
#include <fstream>
#endif

namespace contour::platform {
std::uint32_t current_process_id() noexcept { return std::uint32_t(::getpid()); }

ProcessListStatus list_processes(std::vector<ProcessEntry> &entries) {
  entries.clear();
#ifdef __APPLE__
  const int expected = proc_listallpids(nullptr, 0);
  if (expected <= 0)
    return ProcessListStatus::snapshot_failed;
  std::vector<pid_t> pids(std::size_t(expected) + 64); // room for processes started meanwhile
  const int count = proc_listallpids(pids.data(), int(pids.size() * sizeof(pid_t)));
  if (count <= 0)
    return ProcessListStatus::enumeration_failed;
  for (int i = 0; i < count && std::size_t(i) < pids.size(); ++i) {
    char name[2 * MAXCOMLEN + 1]{};
    if (pids[std::size_t(i)] <= 0 || proc_name(pids[std::size_t(i)], name, sizeof name) <= 0)
      continue; // gone already, or a process this user may not inspect
    entries.push_back({std::uint32_t(pids[std::size_t(i)]), QString::fromUtf8(name).toStdWString()});
  }
  return ProcessListStatus::ok;
#else
  std::error_code error;
  std::filesystem::directory_iterator processes("/proc", error);
  if (error)
    return ProcessListStatus::snapshot_failed;
  for (const auto &entry : processes) {
    const auto text = entry.path().filename().string();
    if (text.empty() || text.size() > 9 ||
        text.find_first_not_of("0123456789") != std::string::npos)
      continue; // not a process folder (9 digits always fit the conversion below)
    std::ifstream file(entry.path() / "comm");
    std::string name;
    if (!std::getline(file, name))
      continue;
    entries.push_back({std::uint32_t(std::stoul(text)), QString::fromStdString(name).toStdWString()});
  }
  return ProcessListStatus::ok;
#endif
}

// kill(pid, 0) asks whether the process exists without sending anything. Limits: a process
// id can be reused by a new process after the old one ends, and a finished child that its
// parent has not collected still counts as existing. Neither applies to how this is used
// (the motion service is started detached; the service watches its parent).
struct ProcessWatch::Impl {
  pid_t pid{-1};
  bool exists() const noexcept { return ::kill(pid, 0) == 0 || errno == EPERM; }
};
ProcessWatch::ProcessWatch(std::uint64_t process_id, Access) : impl_(std::make_unique<Impl>()) {
  impl_->pid = pid_t(process_id);
  if (impl_->pid <= 0 || !impl_->exists())
    impl_->pid = -1;
}
ProcessWatch::~ProcessWatch() = default;
bool ProcessWatch::valid() const noexcept { return impl_->pid > 0; }
ProcessWatch::Wait ProcessWatch::wait(std::chrono::milliseconds timeout) const noexcept {
  if (impl_->pid <= 0)
    return Wait::unknown;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    if (!impl_->exists())
      return Wait::exited;
    if (std::chrono::steady_clock::now() >= deadline)
      return Wait::running;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}
std::optional<std::uint32_t> ProcessWatch::exit_code() const noexcept {
  return std::nullopt; // only a parent can read a child's exit code, and only once
}

void terminate_current_process(unsigned exit_code) noexcept { ::_exit(int(exit_code)); }
void debug_output(const wchar_t *message) noexcept {
  const QByteArray text = QString::fromWCharArray(message).toUtf8();
  const auto written = ::write(STDERR_FILENO, text.constData(), std::size_t(text.size()));
  (void)written;
}
void debug_output(const char *message) noexcept {
  const auto written = ::write(STDERR_FILENO, message, std::strlen(message));
  (void)written;
}

bool may_break_away_from_job() noexcept { return false; }
KillOnCloseJob inherited_kill_on_close_job() noexcept { return KillOnCloseJob::absent; }
} // namespace contour::platform
