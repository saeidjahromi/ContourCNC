// POSIX/macOS implementation of contour/platform/keyboard.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/keyboard.cpp; see README.md in this folder.
#include <contour/platform/keyboard.hpp>

namespace contour::platform {
bool physical_key_down(int) {
  // Not implemented: every key counts as held, so it is released only by its own key-up
  // event. This is the fallback the console code already had for non-Windows builds. A real
  // implementation (CGEventSourceKeyState on macOS) is required before a Mac may jog a real
  // machine.
  return true;
}
} // namespace contour::platform
