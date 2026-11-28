// POSIX/macOS implementation of contour/platform/child_process.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/child_process.cpp; see README.md in this folder.
#include <contour/platform/child_process.hpp>
#include <QProcess>

namespace contour::platform {
void start_without_console_window(QProcess &, const ChildProcessPolicy &) {
  // A child started by QProcess never opens a terminal window here, and there are no job
  // objects. The Windows priority-class flag has no equivalent: the child inherits the
  // scheduling of the thread that starts it.
}
} // namespace contour::platform
