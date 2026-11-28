// POSIX/macOS implementation of contour/platform/named_lock.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/named_lock.cpp; see README.md in this folder.
//
// A lock file in the user's private runtime folder, locked with flock(). flock() belongs to
// the open file, so a second NamedLock of the same name is refused even inside one process
// (fcntl() locks would not do that), and the system releases it if the process dies.
#include <contour/platform/named_lock.hpp>
#include "runtime_files.hpp"
#include <cerrno>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace contour::platform {
struct NamedLock::Impl {
  int descriptor{-1};
  State state{State::unavailable};
  explicit Impl(const std::wstring &name) {
    const auto directory = posix_detail::runtime_directory();
    if (directory.empty())
      return;
    const auto path =
        directory / (posix_detail::file_name_for(QString::fromStdWString(name)) + ".lock");
    descriptor = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    if (descriptor < 0)
      return;
    if (::flock(descriptor, LOCK_EX | LOCK_NB) == 0) {
      state = State::held;
      return;
    }
    if (errno == EWOULDBLOCK)
      state = State::held_elsewhere;
    ::close(descriptor);
    descriptor = -1;
  }
  ~Impl() {
    // The lock file is left behind on purpose: removing it could race with another holder.
    if (descriptor >= 0)
      ::close(descriptor);
  }
};
NamedLock::NamedLock(const std::wstring &name) : impl_(std::make_unique<Impl>(name)) {}
NamedLock::~NamedLock() = default;
NamedLock::State NamedLock::state() const noexcept { return impl_->state; }
} // namespace contour::platform
