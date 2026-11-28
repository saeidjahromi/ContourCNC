// POSIX/macOS implementation of contour/platform/dynamic_library.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/dynamic_library.cpp; see README.md in this folder.
#include <contour/platform/dynamic_library.hpp>
#include <dlfcn.h>

namespace contour::platform {
DynamicLibrary::~DynamicLibrary() {
  if (module_)
    ::dlclose(module_);
}
DynamicLibrary::Load DynamicLibrary::load(const std::filesystem::path &path) {
  // dlopen() with an absolute path loads exactly that file, so the Windows check for a
  // same-named module from another folder is not needed.
  module_ = ::dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (!module_) {
    const char *message = ::dlerror();
    error_text_ = message ? message : "the library could not be loaded";
    return Load::failed;
  }
  return Load::loaded;
}
std::string DynamicLibrary::error_text() const { return error_text_; }
void *DynamicLibrary::resolve(const char *name) const noexcept {
  return module_ ? ::dlsym(module_, name) : nullptr;
}
std::filesystem::path shared_library_file_name(const char *stem) {
#ifdef __APPLE__
  return std::filesystem::path("lib" + std::string(stem) + ".dylib");
#else
  return std::filesystem::path("lib" + std::string(stem) + ".so");
#endif
}
bool same_file_name(const std::filesystem::path &a, const std::filesystem::path &b) {
  return a == b;
}
} // namespace contour::platform
