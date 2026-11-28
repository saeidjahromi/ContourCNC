// POSIX/macOS implementation of contour/platform/wake.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/wake.cpp; see README.md in this folder.
#include <contour/platform/wake.hpp>
#include "runtime_files.hpp"
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <fcntl.h>
#include <unistd.h>

namespace contour::platform {
// The timing accuracy of this wait on macOS (timer coalescing, App Nap) has not been
// measured. It must be measured before a Mac is ever connected to a real controller.
struct Wake::Impl {
  std::mutex mutex;
  std::condition_variable ready;
  bool signalled{};
};
Wake::Wake() : impl_(std::make_unique<Impl>()) {}
Wake::~Wake() = default;
void Wake::signal() {
  {
    std::lock_guard lock(impl_->mutex);
    impl_->signalled = true;
  }
  impl_->ready.notify_one();
}
void Wake::wait(std::chrono::microseconds duration) {
  if (duration.count() <= 0)
    return;
  std::unique_lock lock(impl_->mutex);
  impl_->ready.wait_for(lock, std::min(duration, std::chrono::microseconds(20000)),
                        [this] { return impl_->signalled; });
  impl_->signalled = false; // like an auto-reset event: one wait consumes the signal
}

// Two files in the user's private runtime folder: "<name>.signal" exists while the creator
// is alive, "<name>.set" appears when the signal is set. If the creator disappears, the
// signal counts as set: for its one user (startup cancellation) a vanished client and a
// cancelling client mean the same thing. Windows instead keeps an unset event alive for as
// long as the opener holds it; the service covers that case with its parent-process watch.
struct NamedSignal::Impl {
  std::filesystem::path exists_file, set_file;
  bool creator{};
  ~Impl() {
    if (!creator)
      return;
    std::error_code ignored;
    std::filesystem::remove(set_file, ignored);
    std::filesystem::remove(exists_file, ignored);
  }
};
namespace {
bool make_empty_file(const std::filesystem::path &path) {
  const int descriptor = ::open(path.c_str(), O_WRONLY | O_CREAT | O_CLOEXEC, 0600);
  if (descriptor < 0)
    return false;
  ::close(descriptor);
  return true;
}
} // namespace
NamedSignal::NamedSignal(std::unique_ptr<Impl> impl) noexcept : impl_(std::move(impl)) {}
NamedSignal::NamedSignal(NamedSignal &&) noexcept = default;
NamedSignal &NamedSignal::operator=(NamedSignal &&) noexcept = default;
NamedSignal::~NamedSignal() = default;
NamedSignal NamedSignal::create(const QString &name) {
  const auto directory = posix_detail::runtime_directory();
  if (directory.empty())
    return NamedSignal(nullptr);
  auto impl = std::make_unique<Impl>();
  const auto base = posix_detail::file_name_for(name);
  impl->exists_file = directory / (base + ".signal");
  impl->set_file = directory / (base + ".set");
  std::error_code ignored;
  std::filesystem::remove(impl->set_file, ignored);
  if (!make_empty_file(impl->exists_file))
    return NamedSignal(nullptr);
  impl->creator = true;
  return NamedSignal(std::move(impl));
}
NamedSignal NamedSignal::open(const QString &name, Opened &result) {
  const auto directory = posix_detail::runtime_directory();
  if (directory.empty()) {
    result = Opened::failed;
    return NamedSignal(nullptr);
  }
  auto impl = std::make_unique<Impl>();
  const auto base = posix_detail::file_name_for(name);
  impl->exists_file = directory / (base + ".signal");
  impl->set_file = directory / (base + ".set");
  std::error_code error;
  if (!std::filesystem::exists(impl->exists_file, error)) {
    result = error ? Opened::failed : Opened::missing;
    return NamedSignal(nullptr);
  }
  result = Opened::yes;
  return NamedSignal(std::move(impl));
}
bool NamedSignal::valid() const noexcept { return impl_ != nullptr; }
void NamedSignal::set() noexcept {
  if (valid())
    make_empty_file(impl_->set_file);
}
bool NamedSignal::is_set() const noexcept {
  if (!valid())
    return false;
  std::error_code ignored;
  return std::filesystem::exists(impl_->set_file, ignored) ||
         !std::filesystem::exists(impl_->exists_file, ignored);
}
} // namespace contour::platform
