// Windows implementation of contour/platform/dynamic_library.hpp.
#include <contour/platform/dynamic_library.hpp>
#include <cwchar>
#include <windows.h>

namespace contour::platform {
DynamicLibrary::~DynamicLibrary() {
  if (module_)
    FreeLibrary(static_cast<HMODULE>(module_));
}
DynamicLibrary::Load DynamicLibrary::load(const std::filesystem::path &path) {
  if (auto existing = GetModuleHandleW(path.filename().c_str())) {
    std::wstring loaded(32768, L'\0');
    auto size = GetModuleFileNameW(existing, loaded.data(), DWORD(loaded.size()));
    if (!size || size == loaded.size())
      return Load::existing_unverifiable;
    loaded.resize(size);
    if (!std::filesystem::equivalent(path, std::filesystem::path(loaded)))
      return Load::existing_differs;
  }
  module_ = LoadLibraryExW(path.c_str(), nullptr,
                           LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
  if (!module_) {
    error_text_ = "Windows error " + std::to_string(GetLastError());
    return Load::failed;
  }
  return Load::loaded;
}
std::string DynamicLibrary::error_text() const { return error_text_; }
void *DynamicLibrary::resolve(const char *name) const noexcept {
  return reinterpret_cast<void *>(GetProcAddress(static_cast<HMODULE>(module_), name));
}
std::filesystem::path shared_library_file_name(const char *stem) {
  return std::filesystem::path(std::string(stem) + ".dll");
}
bool same_file_name(const std::filesystem::path &a, const std::filesystem::path &b) {
  return _wcsicmp(a.c_str(), b.c_str()) == 0;
}
} // namespace contour::platform
