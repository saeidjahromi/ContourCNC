#pragma once
// Events and waits. Implementations: src/platform/windows/wake.cpp and
// src/platform/posix/wake.cpp.
#include <QString>
#include <chrono>
#include <memory>

namespace contour::platform {
// The motion owner's sleep: waits for a precise time or until another thread signals,
// whichever comes first, and never longer than 20 ms. A signal sent while nobody waits is
// kept for the next wait.
class Wake {
public:
  Wake(); // throws std::runtime_error("Cannot create motion wake handles")
  ~Wake();
  Wake(const Wake &) = delete;
  Wake &operator=(const Wake &) = delete;
  void signal();
  void wait(std::chrono::microseconds duration); // throws std::runtime_error("Motion wait failed")

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// A one-way signal between two processes, found by name. It starts unset and stays set once
// set. It disappears when the last process using it lets go.
class NamedSignal {
public:
  enum class Opened { yes, missing, failed };
  // `name` is the complete Windows object name (for example "Local\\...-startup-cancel");
  // it is also passed to the other process unchanged. Other systems derive a file name.
  static NamedSignal create(const QString &name);
  // `missing`: no signal of that name exists (its creator is gone or never made it).
  static NamedSignal open(const QString &name, Opened &result);
  NamedSignal(NamedSignal &&) noexcept;
  NamedSignal &operator=(NamedSignal &&) noexcept;
  ~NamedSignal();
  bool valid() const noexcept;
  void set() noexcept;
  bool is_set() const noexcept; // false when not valid

private:
  struct Impl;
  explicit NamedSignal(std::unique_ptr<Impl> impl) noexcept;
  std::unique_ptr<Impl> impl_;
};
} // namespace contour::platform
