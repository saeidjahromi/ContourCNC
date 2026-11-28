#pragma once
// Loading a shared library next to the program and finding its functions.
// Implementations: src/platform/windows/dynamic_library.cpp and
// src/platform/posix/dynamic_library.cpp.
#include <filesystem>
#include <string>

namespace contour::platform {
class DynamicLibrary {
public:
  enum class Load {
    loaded,
    existing_unverifiable, // a module of that file name is loaded, its path cannot be read
    existing_differs,      // a module of that file name is loaded from another file
    failed                 // see error_text()
  };
  DynamicLibrary() = default;
  ~DynamicLibrary();
  DynamicLibrary(const DynamicLibrary &) = delete;
  DynamicLibrary &operator=(const DynamicLibrary &) = delete;
  // `path` must be absolute. Dependencies are searched only beside it and in the system
  // folder, never in the working directory or PATH.
  Load load(const std::filesystem::path &path);
  // After Load::failed, for example "Windows error 126".
  std::string error_text() const;
  void *resolve(const char *name) const noexcept;

private:
  void *module_{};
  std::string error_text_;
};
// "PoKeysLib" -> PoKeysLib.dll (Windows), libPoKeysLib.dylib (macOS), libPoKeysLib.so.
std::filesystem::path shared_library_file_name(const char *stem);
// Whether two file names mean the same file on this system (ignores case on Windows).
bool same_file_name(const std::filesystem::path &a, const std::filesystem::path &b);
} // namespace contour::platform
