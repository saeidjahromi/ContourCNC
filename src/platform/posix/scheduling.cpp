// POSIX/macOS implementation of contour/platform/scheduling.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/scheduling.cpp; see README.md in this folder.
#include <contour/platform/scheduling.hpp>
#include <sys/resource.h>
#ifdef __APPLE__
#include <pthread.h>
#include <pthread/qos.h>
#endif

namespace contour::platform {
bool request_high_qos_for_current_process() noexcept {
#ifdef __APPLE__
  // macOS has no per-process switch like Windows power throttling. The nearest request is
  // the QoS class of the calling (main) thread, which other threads inherit by default.
  return pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0) == 0;
#else
  return false;
#endif
}
void request_high_qos_for_process(std::uint64_t) noexcept {
  // A child process inherits the QoS of the thread that starts it; nothing to set afterwards.
}
bool raise_current_thread_priority() noexcept {
#ifdef __APPLE__
  return pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0) == 0;
#else
  // Ordinary scheduling is all an unprivileged process gets; that is not a failure.
  return true;
#endif
}
bool set_current_process_priority(ProcessPriority priority) noexcept {
  // Raising priority (a negative nice value) needs privileges and is normally refused.
  return ::setpriority(PRIO_PROCESS, 0, priority == ProcessPriority::high ? -5 : 5) == 0;
}
bool request_memory_floor(std::size_t, std::size_t) noexcept {
  return false; // no equivalent of a working-set minimum
}
} // namespace contour::platform
