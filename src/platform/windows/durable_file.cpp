// Windows implementation of contour/platform/durable_file.hpp.
#include <contour/platform/durable_file.hpp>
#include <io.h>
#include <windows.h>

namespace contour::platform {
bool flush_file_to_disk(int descriptor) noexcept {
  auto h = reinterpret_cast<HANDLE>(_get_osfhandle(descriptor));
  return h != INVALID_HANDLE_VALUE && FlushFileBuffers(h);
}
bool flush_directory_to_disk(const std::filesystem::path &) noexcept { return true; }
} // namespace contour::platform
