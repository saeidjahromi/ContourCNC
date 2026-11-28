// Windows implementation of contour/platform/child_process.hpp.
#include <contour/platform/child_process.hpp>
#include <QProcess>
#include <windows.h>

namespace contour::platform {
void start_without_console_window(QProcess &process, const ChildProcessPolicy &policy) {
  process.setCreateProcessArgumentsModifier([policy](QProcess::CreateProcessArguments *a) {
    a->flags |= CREATE_NO_WINDOW | policy.extra_creation_flags;
    if (policy.breakaway_from_job)
      a->flags |= CREATE_BREAKAWAY_FROM_JOB;
    if (policy.hide_startup_window) {
      a->startupInfo->dwFlags |= STARTF_USESHOWWINDOW;
      a->startupInfo->wShowWindow = SW_HIDE;
    }
  });
}
} // namespace contour::platform
