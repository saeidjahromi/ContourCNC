#pragma once
// POSIX/macOS only. NOT YET COMPILED OR TESTED ON A MAC.
// Windows named objects (mutexes, events) have no direct POSIX equivalent. Their names are
// mapped to small files in a folder that belongs to the current user.
#include <QString>
#include <filesystem>
#include <string>
#include <system_error>
#include <sys/stat.h>
#include <unistd.h>

namespace contour::platform::posix_detail {
// A private (mode 0700) folder for this user. Empty path if it cannot be made.
inline std::filesystem::path runtime_directory() {
  std::error_code error;
  auto base = std::filesystem::temp_directory_path(error); // $TMPDIR is per user on macOS
  if (error)
    return {};
  auto directory = base / ("contourcnc-" + std::to_string(static_cast<unsigned long>(::getuid())));
  std::filesystem::create_directories(directory, error);
  if (error)
    return {};
  // lstat, and before anything is changed: a link planted under that name, or a folder
  // someone else owns, must not be trusted or touched.
  struct stat info {};
  if (::lstat(directory.c_str(), &info) != 0 || !S_ISDIR(info.st_mode) ||
      info.st_uid != ::getuid())
    return {};
  if (::chmod(directory.c_str(), 0700) != 0)
    return {};
  return directory;
}
// "Local\ContourCNC.Native.Profile.<hash>" -> "Local_ContourCNC.Native.Profile.<hash>".
inline std::string file_name_for(const QString &object_name) {
  std::string result;
  for (const QChar character : object_name) {
    const char16_t unit = character.unicode();
    const bool plain = (unit >= u'a' && unit <= u'z') || (unit >= u'A' && unit <= u'Z') ||
                       (unit >= u'0' && unit <= u'9') || unit == u'.' || unit == u'-';
    result += plain ? static_cast<char>(unit) : '_';
  }
  return result;
}
} // namespace contour::platform::posix_detail
