// Windows implementation of contour/platform/named_lock.hpp: a named mutex object. Holding
// the handle is holding the lock; the mutex itself is never acquired.
#include <contour/platform/named_lock.hpp>
#include <windows.h>

namespace contour::platform {
struct NamedLock::Impl {
  HANDLE handle{};
  State state{State::unavailable};
  explicit Impl(const std::wstring &name) {
    handle = CreateMutexW(nullptr, FALSE, name.c_str());
    if (!handle)
      return;
    if (GetLastError() == ERROR_ALREADY_EXISTS) {
      CloseHandle(handle);
      handle = nullptr;
      state = State::held_elsewhere;
      return;
    }
    state = State::held;
  }
  ~Impl() {
    if (handle)
      CloseHandle(handle);
  }
};
NamedLock::NamedLock(const std::wstring &name) : impl_(std::make_unique<Impl>(name)) {}
NamedLock::~NamedLock() = default;
NamedLock::State NamedLock::state() const noexcept { return impl_->state; }
} // namespace contour::platform
