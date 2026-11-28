// Windows implementation of contour/platform/processes.hpp.
#include <contour/platform/processes.hpp>
#include <windows.h>
#include <tlhelp32.h>

namespace contour::platform {
std::uint32_t current_process_id() noexcept { return GetCurrentProcessId(); }

ProcessListStatus list_processes(std::vector<ProcessEntry> &entries) {
  entries.clear();
  HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
  if (snapshot == INVALID_HANDLE_VALUE)
    return ProcessListStatus::snapshot_failed;
  struct Close {
    HANDLE value;
    ~Close() { CloseHandle(value); }
  } close{snapshot};
  PROCESSENTRY32W entry{};
  entry.dwSize = sizeof(entry);
  if (!Process32FirstW(snapshot, &entry))
    return ProcessListStatus::enumeration_failed;
  do {
    entries.push_back({entry.th32ProcessID, entry.szExeFile});
  } while (Process32NextW(snapshot, &entry));
  return ProcessListStatus::ok;
}

struct ProcessWatch::Impl {
  HANDLE handle{};
  ~Impl() {
    if (handle)
      CloseHandle(handle);
  }
};
ProcessWatch::ProcessWatch(std::uint64_t process_id, Access access)
    : impl_(std::make_unique<Impl>()) {
  if (access == Access::exit_and_code)
    impl_->handle = OpenProcess(SYNCHRONIZE | PROCESS_QUERY_LIMITED_INFORMATION, FALSE,
                                DWORD(process_id));
  if (!impl_->handle)
    impl_->handle = OpenProcess(SYNCHRONIZE, FALSE, DWORD(process_id));
}
ProcessWatch::~ProcessWatch() = default;
bool ProcessWatch::valid() const noexcept { return impl_->handle != nullptr; }
ProcessWatch::Wait ProcessWatch::wait(std::chrono::milliseconds timeout) const noexcept {
  if (!impl_->handle)
    return Wait::unknown;
  switch (WaitForSingleObject(impl_->handle, DWORD(timeout.count()))) {
  case WAIT_OBJECT_0:
    return Wait::exited;
  case WAIT_TIMEOUT:
    return Wait::running;
  default:
    return Wait::unknown;
  }
}
std::optional<std::uint32_t> ProcessWatch::exit_code() const noexcept {
  DWORD code{};
  if (!GetExitCodeProcess(impl_->handle, &code))
    return std::nullopt;
  return std::uint32_t(code);
}

void terminate_current_process(unsigned exit_code) noexcept {
  TerminateProcess(GetCurrentProcess(), exit_code);
}
void debug_output(const wchar_t *message) noexcept { OutputDebugStringW(message); }
void debug_output(const char *message) noexcept { OutputDebugStringA(message); }

bool may_break_away_from_job() noexcept {
  BOOL in_job = FALSE;
  JOBOBJECT_EXTENDED_LIMIT_INFORMATION job{};
  bool breakaway = false;
  if (IsProcessInJob(GetCurrentProcess(), nullptr, &in_job) && in_job &&
      QueryInformationJobObject(nullptr, JobObjectExtendedLimitInformation, &job, sizeof job,
                                nullptr))
    breakaway = (job.BasicLimitInformation.LimitFlags & JOB_OBJECT_LIMIT_BREAKAWAY_OK) != 0;
  return breakaway;
}
KillOnCloseJob inherited_kill_on_close_job() noexcept {
  BOOL in_job = FALSE;
  JOBOBJECT_EXTENDED_LIMIT_INFORMATION job{};
  if (!IsProcessInJob(GetCurrentProcess(), nullptr, &in_job))
    return KillOnCloseJob::unverifiable;
  if (!in_job)
    return KillOnCloseJob::absent;
  // A job whose limits cannot be read is treated as one that kills on close.
  return !QueryInformationJobObject(nullptr, JobObjectExtendedLimitInformation, &job, sizeof job,
                                    nullptr) ||
                 (job.BasicLimitInformation.LimitFlags & JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE) != 0
             ? KillOnCloseJob::present
             : KillOnCloseJob::absent;
}
} // namespace contour::platform
