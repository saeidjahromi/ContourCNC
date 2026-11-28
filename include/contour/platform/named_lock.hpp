#pragma once
// A lock identified by name that only one holder on this computer session can have at a
// time: the single-instance ownership lock for a machine profile or a controller serial.
// Implementations: src/platform/windows/named_lock.cpp and src/platform/posix/named_lock.cpp.
#include <memory>
#include <string>

namespace contour::platform {
class NamedLock {
public:
  enum class State {
    held,           // this object owns the lock until it is destroyed
    held_elsewhere, // another holder (in this or another process) has it
    unavailable     // the operating system could not create the lock at all
  };
  // `name` is the complete Windows object name (for example L"Local\\ContourCNC...").
  // Other systems derive a lock-file name from it.
  explicit NamedLock(const std::wstring &name);
  ~NamedLock();
  NamedLock(const NamedLock &) = delete;
  NamedLock &operator=(const NamedLock &) = delete;
  State state() const noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace contour::platform
