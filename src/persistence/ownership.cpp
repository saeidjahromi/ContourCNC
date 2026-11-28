#include <QString>
#include <algorithm>
#include <contour/persistence.hpp>
#include <contour/platform/named_lock.hpp>
#include <contour/platform/names.hpp>
#include <contour/platform/processes.hpp>
#include <cwctype>

namespace contour::persistence {
struct ExclusiveLease::Impl {
  platform::NamedLock lock;
  explicit Impl(const std::wstring &name, const char *reason) : lock(name) {
    if (lock.state() == platform::NamedLock::State::unavailable)
      throw std::runtime_error("Cannot create native ownership lock");
    if (lock.state() == platform::NamedLock::State::held_elsewhere)
      throw std::runtime_error(reason);
  }
};
ExclusiveLease::ExclusiveLease(const std::filesystem::path &profile) {
  auto canonical =
      QString::fromStdWString(std::filesystem::weakly_canonical(profile).wstring()).toCaseFolded();
  canonical.replace('\\', '/');
  while (canonical.size() > 3 && canonical.endsWith('/'))
    canonical.chop(1);
  auto hash =
      QString::fromStdString(domain::sha256(canonical.toUtf8().toStdString())).toStdWString();
  impl_ = std::make_unique<Impl>(
      L"Local\\ContourCNC.Native.Profile." + hash,
      "This native machine profile is already open in another motion service");
}
ExclusiveLease::ExclusiveLease(std::uint32_t serial) {
  if (!serial)
    throw std::invalid_argument("Device ownership needs a nonzero serial number");
  impl_ = std::make_unique<Impl>(
      L"Local\\ContourCNC.Native.PoKeys." + std::to_wstring(serial),
      "This PoKeys serial is already owned by another native motion service");
}
ExclusiveLease::~ExclusiveLease() = default;
ExclusiveLease::ExclusiveLease(ExclusiveLease &&) noexcept = default;
ExclusiveLease &ExclusiveLease::operator=(ExclusiveLease &&) noexcept = default;
Json other_controller_processes(std::uint32_t permitted_parent_pid) {
  std::vector<platform::ProcessEntry> processes;
  switch (platform::list_processes(processes)) {
  case platform::ProcessListStatus::snapshot_failed:
    throw std::runtime_error("Cannot check for another CNC application");
  case platform::ProcessListStatus::enumeration_failed:
    throw std::runtime_error("Cannot enumerate CNC applications");
  case platform::ProcessListStatus::ok:
    break;
  }
  Json result = Json::array();
  for (const auto &entry : processes) {
    if (entry.pid == permitted_parent_pid || entry.pid == platform::current_process_id())
      continue;
    std::wstring name = entry.name;
    std::transform(name.begin(), name.end(), name.begin(),
                   [](wchar_t c) { return std::towlower(c); });
    if (name == platform::process_file_name(L"mach3") ||
        name == platform::process_file_name(L"mach4gui") ||
        name == platform::process_file_name(L"pokeys") ||
        name == platform::process_file_name(L"contourcnc"))
      result.push_back({{"pid", entry.pid},
                        {"name", QString::fromStdWString(entry.name).toUtf8().toStdString()}});
  }
  return result;
}
} // namespace contour::persistence
