// POSIX/macOS implementation of contour/platform/durable_file.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/durable_file.cpp; see README.md in this folder.
#include <contour/platform/durable_file.hpp>
#include <fcntl.h>
#include <unistd.h>

namespace contour::platform {
bool flush_file_to_disk(int descriptor) noexcept {
  if (descriptor < 0)
    return false;
#ifdef __APPLE__
  // On macOS fsync() only hands the data to the drive; F_FULLFSYNC asks the drive to write
  // it. Some file systems (network shares) do not support it: fall back to fsync().
  if (::fcntl(descriptor, F_FULLFSYNC) == 0)
    return true;
#endif
  return ::fsync(descriptor) == 0;
}
bool flush_directory_to_disk(const std::filesystem::path &directory) noexcept {
  // A rename is durable only once the folder that holds the name has been flushed.
  const int descriptor =
      ::open(directory.empty() ? "." : directory.c_str(), O_RDONLY | O_CLOEXEC);
  if (descriptor < 0)
    return false;
  const bool flushed = ::fsync(descriptor) == 0;
  ::close(descriptor);
  return flushed;
}
} // namespace contour::platform
