#pragma once
// Forcing written data onto the disk. Implementations: src/platform/windows/durable_file.cpp
// and src/platform/posix/durable_file.cpp.
#include <filesystem>

namespace contour::platform {
// Flush an open file (C runtime descriptor, as QFile::handle() returns) through the
// operating system's cache to the device. False if the descriptor is unusable or the
// flush failed.
bool flush_file_to_disk(int descriptor) noexcept;
// Make a completed rename inside `directory` durable. Nothing to do on Windows, where the
// file system journals the rename itself.
bool flush_directory_to_disk(const std::filesystem::path &directory) noexcept;
} // namespace contour::platform
