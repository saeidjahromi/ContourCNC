// Windows implementation of contour/platform/scheduling.hpp.
#include <contour/platform/scheduling.hpp>
#include <windows.h>

namespace contour::platform {
namespace {
bool request_high_qos(HANDLE process) noexcept {
  PROCESS_POWER_THROTTLING_STATE policy{};
  policy.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
  policy.ControlMask = PROCESS_POWER_THROTTLING_EXECUTION_SPEED;
  policy.StateMask = 0;
  return SetProcessInformation(process, ProcessPowerThrottling, &policy, sizeof policy) != FALSE;
}
} // namespace
bool request_high_qos_for_current_process() noexcept {
  return request_high_qos(GetCurrentProcess());
}
void request_high_qos_for_process(std::uint64_t process_id) noexcept {
  if (auto handle = OpenProcess(PROCESS_SET_INFORMATION, FALSE, DWORD(process_id))) {
    request_high_qos(handle);
    CloseHandle(handle);
  }
}
bool raise_current_thread_priority() noexcept {
  return SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST) != FALSE;
}
bool set_current_process_priority(ProcessPriority priority) noexcept {
  return SetPriorityClass(GetCurrentProcess(), priority == ProcessPriority::high
                                                   ? HIGH_PRIORITY_CLASS
                                                   : BELOW_NORMAL_PRIORITY_CLASS) != FALSE;
}
bool request_memory_floor(std::size_t minimum_bytes, std::size_t maximum_bytes) noexcept {
  return SetProcessWorkingSetSizeEx(GetCurrentProcess(), SIZE_T(minimum_bytes),
                                    SIZE_T(maximum_bytes),
                                    QUOTA_LIMITS_HARDWS_MIN_ENABLE |
                                        QUOTA_LIMITS_HARDWS_MAX_DISABLE) != FALSE;
}
} // namespace contour::platform
