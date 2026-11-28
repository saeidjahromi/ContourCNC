#pragma once
// The real state of the keyboard, independent of which window has focus.
// Implementations: src/platform/windows/keyboard.cpp and src/platform/posix/keyboard.cpp.

namespace contour::platform {
// Whether the key (a Qt::Key value) is physically held down right now. A key the system
// cannot be asked about counts as held, so it stays quarantined until its own key-up event.
bool physical_key_down(int qt_key);
} // namespace contour::platform
