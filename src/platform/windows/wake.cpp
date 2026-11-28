// Windows implementation of contour/platform/wake.hpp.
#include <contour/platform/wake.hpp>
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <windows.h>

namespace contour::platform {
struct Wake::Impl {
  HANDLE event_ = CreateEventW(nullptr, FALSE, FALSE, nullptr);
  // 0x00000002 is CREATE_WAITABLE_TIMER_HIGH_RESOLUTION; older Windows falls back below.
  HANDLE timer_ = CreateWaitableTimerExW(nullptr, nullptr, 0x00000002, TIMER_ALL_ACCESS);
  Impl() {
    if (!timer_)
      timer_ = CreateWaitableTimerW(nullptr, FALSE, nullptr);
    if (!event_ || !timer_)
      throw std::runtime_error("Cannot create motion wake handles");
  }
  ~Impl() {
    if (event_)
      CloseHandle(event_);
    if (timer_)
      CloseHandle(timer_);
  }
};
Wake::Wake() : impl_(std::make_unique<Impl>()) {}
Wake::~Wake() = default;
void Wake::signal() { SetEvent(impl_->event_); }
void Wake::wait(std::chrono::microseconds us) {
  if (us.count() <= 0)
    return;
  LARGE_INTEGER due;
  due.QuadPart = -std::max<std::int64_t>(1, us.count() * 10);
  if (!SetWaitableTimer(impl_->timer_, &due, 0, nullptr, nullptr, FALSE))
    throw std::runtime_error("Motion wait failed");
  HANDLE handles[]{impl_->event_, impl_->timer_};
  WaitForMultipleObjects(2, handles, FALSE, 20);
}

struct NamedSignal::Impl {
  HANDLE event{};
  ~Impl() {
    if (event)
      CloseHandle(event);
  }
};
NamedSignal::NamedSignal(std::unique_ptr<Impl> impl) noexcept : impl_(std::move(impl)) {}
NamedSignal::NamedSignal(NamedSignal &&) noexcept = default;
NamedSignal &NamedSignal::operator=(NamedSignal &&) noexcept = default;
NamedSignal::~NamedSignal() = default;
NamedSignal NamedSignal::create(const QString &name) {
  auto impl = std::make_unique<Impl>();
  impl->event = CreateEventW(nullptr, TRUE, FALSE, reinterpret_cast<LPCWSTR>(name.utf16()));
  return NamedSignal(std::move(impl));
}
NamedSignal NamedSignal::open(const QString &name, Opened &result) {
  auto impl = std::make_unique<Impl>();
  impl->event = OpenEventW(SYNCHRONIZE, FALSE, reinterpret_cast<LPCWSTR>(name.utf16()));
  if (impl->event)
    result = Opened::yes;
  else
    result = GetLastError() == ERROR_FILE_NOT_FOUND ? Opened::missing : Opened::failed;
  return NamedSignal(std::move(impl));
}
bool NamedSignal::valid() const noexcept { return impl_ && impl_->event; }
void NamedSignal::set() noexcept {
  if (valid())
    SetEvent(impl_->event);
}
bool NamedSignal::is_set() const noexcept {
  return valid() && WaitForSingleObject(impl_->event, 0) == WAIT_OBJECT_0;
}
} // namespace contour::platform
