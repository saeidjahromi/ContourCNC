#pragma once
// File names of this project's own programs on the current system.
#include <QString>
#include <string>

namespace contour::platform {
// "ContourMotionService" -> ContourMotionService.exe on Windows, unchanged elsewhere.
inline QString executable_file_name(const char *stem) {
#ifdef _WIN32
  return QString::fromLatin1(stem) + ".exe";
#else
  return QString::fromLatin1(stem);
#endif
}
// The file name a running program has in the process list: L"mach3" -> L"mach3.exe" on
// Windows, unchanged elsewhere.
inline std::wstring process_file_name(const wchar_t *stem) {
#ifdef _WIN32
  return std::wstring(stem) + L".exe";
#else
  return std::wstring(stem);
#endif
}
} // namespace contour::platform
