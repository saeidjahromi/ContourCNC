#include <contour/persistence.hpp>
#include <contour/projects.hpp>
#include <QCoreApplication>
#include <windows.h>
#include <algorithm>
#include <cstring>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string_view>

// Test-process-only import substitution. No DLL on disk, other process or
// production persistence implementation is modified. The shim is restricted
// to this fixture's temporary directory and restores every import on exit.
namespace {
enum class Fault { None, DiskFull, PartialDiskFull, Flush, CrashAfterFlush };
Fault fault = Fault::None;
unsigned hits = 0, checks = 0;
std::wstring scratch_prefix;
using WriteFn = BOOL(WINAPI *)(HANDLE, LPCVOID, DWORD, LPDWORD, LPOVERLAPPED);
using FlushFn = BOOL(WINAPI *)(HANDLE);
WriteFn real_write;
FlushFn real_flush;

void check(bool value, const char *message) {
  ++checks;
  if (!value)
    throw std::runtime_error(message);
}

bool owns(HANDLE file) {
  wchar_t path[32768];
  auto count = GetFinalPathNameByHandleW(file, path, DWORD(std::size(path)), FILE_NAME_NORMALIZED);
  if (!count || count >= std::size(path) || count < scratch_prefix.size())
    return false;
  // Project locks now precede publication. Exercise failed record writes,
  // not merely failure to acquire the lock before a save has even started.
  if (std::wstring_view(path, count).ends_with(L".lock"))
    return false;
  return CompareStringOrdinal(path, int(scratch_prefix.size()), scratch_prefix.c_str(),
                              int(scratch_prefix.size()), TRUE) == CSTR_EQUAL;
}

BOOL WINAPI injected_write(HANDLE file, LPCVOID data, DWORD size, LPDWORD written,
                           LPOVERLAPPED overlapped) {
  if ((fault == Fault::DiskFull || fault == Fault::PartialDiskFull) && owns(file)) {
    ++hits;
    if (fault == Fault::PartialDiskFull && hits == 1 && size > 7)
      return real_write(file, data, 7, written, overlapped);
    if (written)
      *written = 0;
    SetLastError(ERROR_DISK_FULL);
    return FALSE;
  }
  return real_write(file, data, size, written, overlapped);
}

BOOL WINAPI injected_flush(HANDLE file) {
  if (fault == Fault::CrashAfterFlush && owns(file)) {
    if (!real_flush(file))
      TerminateProcess(GetCurrentProcess(), 86);
    // Deliberately exit the disposable child after the temporary file is
    // flushed but before QSaveFile can publish it. No destructor can help.
    TerminateProcess(GetCurrentProcess(), 85);
    return FALSE;
  }
  if (fault == Fault::Flush && owns(file)) {
    ++hits;
    SetLastError(ERROR_WRITE_FAULT);
    return FALSE;
  }
  return real_flush(file);
}

class ImportSubstitution {
  ULONG_PTR *slot_{};
  ULONG_PTR original_{};
  void replace(ULONG_PTR value) {
    DWORD protection{};
    if (!VirtualProtect(slot_, sizeof(*slot_), PAGE_READWRITE, &protection))
      throw std::runtime_error("Cannot make fixture import writable");
    InterlockedExchangePointer(reinterpret_cast<void *volatile *>(slot_),
                               reinterpret_cast<void *>(value));
    DWORD ignored{};
    if (!VirtualProtect(slot_, sizeof(*slot_), protection, &ignored))
      std::terminate();
  }

public:
  ImportSubstitution(HMODULE module, const char *name, ULONG_PTR replacement) {
    if (!module)
      throw std::runtime_error("Fixture module is not loaded");
    const auto base = reinterpret_cast<unsigned char *>(module);
    const auto dos = reinterpret_cast<IMAGE_DOS_HEADER *>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE || dos->e_lfanew <= 0)
      throw std::runtime_error("Fixture module has no DOS header");
    const auto nt = reinterpret_cast<IMAGE_NT_HEADERS64 *>(base + dos->e_lfanew);
    if (nt->Signature != IMAGE_NT_SIGNATURE ||
        nt->OptionalHeader.Magic != IMAGE_NT_OPTIONAL_HDR64_MAGIC)
      throw std::runtime_error("Fixture requires a native x64 PE module");
    const auto extent = nt->OptionalHeader.SizeOfImage;
    const auto table = nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_IMPORT];
    if (!table.VirtualAddress || table.VirtualAddress >= extent ||
        table.Size > extent - table.VirtualAddress)
      throw std::runtime_error("Fixture module has no valid import table");
    auto descriptors = reinterpret_cast<IMAGE_IMPORT_DESCRIPTOR *>(base + table.VirtualAddress);
    for (DWORD i = 0; i < table.Size / sizeof(IMAGE_IMPORT_DESCRIPTOR) && descriptors[i].Name;
         ++i) {
      const auto &entry = descriptors[i];
      if (!entry.OriginalFirstThunk || entry.OriginalFirstThunk >= extent ||
          entry.FirstThunk >= extent)
        continue;
      const auto names = reinterpret_cast<IMAGE_THUNK_DATA64 *>(base + entry.OriginalFirstThunk);
      auto addresses = reinterpret_cast<IMAGE_THUNK_DATA64 *>(base + entry.FirstThunk);
      const auto available =
          std::min(extent - entry.OriginalFirstThunk, extent - entry.FirstThunk) /
          sizeof(IMAGE_THUNK_DATA64);
      for (std::size_t n = 0; n < available && names[n].u1.AddressOfData; ++n) {
        const auto rva = names[n].u1.AddressOfData;
        if (IMAGE_SNAP_BY_ORDINAL64(rva) || rva >= extent || extent - rva < sizeof(WORD) + 1)
          continue;
        const auto imported = reinterpret_cast<IMAGE_IMPORT_BY_NAME *>(base + rva);
        const auto length = std::strlen(name);
        if (length + 1 > extent - rva - sizeof(WORD) ||
            std::memcmp(imported->Name, name, length + 1))
          continue;
        slot_ = &addresses[n].u1.Function;
        original_ = *slot_;
        replace(replacement);
        return;
      }
    }
    throw std::runtime_error(std::string("Required fixture import missing: ") + name);
  }
  ImportSubstitution(const ImportSubstitution &) = delete;
  ~ImportSubstitution() {
    try {
      replace(original_);
    } catch (...) {
      std::terminate();
    }
  }
};

template <class F> void rejects(F action, Fault injected) {
  hits = 0;
  fault = injected;
  bool rejected = false;
  try {
    action();
  } catch (const std::exception &) {
    rejected = true;
  }
  fault = Fault::None;
  check(hits > 0, "Storage failure injection did not reach the OS boundary");
  check(rejected, "Storage failure was not reported to the caller");
}
} // namespace

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  using namespace contour;
  try {
    const bool crash_child = argc == 3 && std::string_view(argv[1]) == "--crash-before-publish";
    if (argc != 2 && !crash_child)
      throw std::runtime_error("Expected isolated scratch directory");
    auto root = crash_child ? std::filesystem::absolute(domain::path_from_utf8(argv[2]))
                            : std::filesystem::absolute(domain::path_from_utf8(argv[1])) /
                                  domain::unique_id();
    root.make_preferred();
    std::filesystem::create_directories(root);
    scratch_prefix = L"\\\\?\\" + root.wstring() + L"\\";
    real_write =
        reinterpret_cast<WriteFn>(GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "WriteFile"));
    real_flush = reinterpret_cast<FlushFn>(
        GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "FlushFileBuffers"));
    check(real_write && real_flush, "Windows file functions are unavailable");
    ImportSubstitution write(GetModuleHandleW(L"Qt6Core.dll"), "WriteFile",
                             reinterpret_cast<ULONG_PTR>(&injected_write));
    ImportSubstitution flush(GetModuleHandleW(nullptr), "FlushFileBuffers",
                             reinterpret_cast<ULONG_PTR>(&injected_flush));
    const auto file = root / "record.json";
    if (crash_child) {
      fault = Fault::CrashAfterFlush;
      persistence::durable_json(file, {{"generation", 99}, {"value", "unpublished child"}});
      throw std::runtime_error("Crash fixture did not reach its flush boundary");
    }
    const domain::Json before = {{"generation", 1}, {"value", "retained"}};
    persistence::durable_json(file, before);
    for (auto injected : {Fault::DiskFull, Fault::PartialDiskFull, Fault::Flush}) {
      rejects(
          [&] { persistence::durable_json(file, {{"generation", 2}, {"value", "replacement"}}); },
          injected);
      check(persistence::read_json(file) == before,
            "Failed publication replaced the original record");
      rejects([&] { persistence::durable_json(root / "new.json", {{"generation", 2}}); }, injected);
      check(!std::filesystem::exists(root / "new.json"),
            "Failed publication created a valid-looking new record");
    }
    {
      const auto executable = QCoreApplication::applicationFilePath().toStdWString();
      std::wstring command =
          L"\"" + executable + L"\" --crash-before-publish \"" + root.wstring() + L"\"";
      STARTUPINFOW startup{};
      startup.cb = sizeof(startup);
      PROCESS_INFORMATION child{};
      check(CreateProcessW(executable.c_str(), command.data(), nullptr, nullptr, FALSE,
                           CREATE_NO_WINDOW, nullptr, root.c_str(), &startup, &child),
            "Cannot start isolated publication-crash fixture");
      CloseHandle(child.hThread);
      const auto waited = WaitForSingleObject(child.hProcess, 10000);
      if (waited != WAIT_OBJECT_0) {
        TerminateProcess(child.hProcess, 87);
        WaitForSingleObject(child.hProcess, 2000);
      }
      DWORD code{};
      GetExitCodeProcess(child.hProcess, &code);
      CloseHandle(child.hProcess);
      check(waited == WAIT_OBJECT_0 && code == 85,
            "Publication-crash fixture did not exit at the verified boundary");
      check(persistence::read_json(file) == before,
            "Process interruption replaced the prior saved record");
      persistence::durable_json(file, {{"generation", 3}});
      check(persistence::read_json(file).at("generation") == 3,
            "Publication could not recover after process interruption");
    }
    persistence::Store store(root / "profile");
    domain::MachineConfig config;
    domain::Coordinates position;
    position.observe({0, 0, 0}, config);
    position.establish({0, 0, 0}, config);
    store.save_reference(position, config, true, false);
    rejects([&] { store.mark_dirty({{"outcome", "Running"}}, position, config); }, Fault::DiskFull);
    check(!std::filesystem::exists(root / "profile" / "dirty.json"),
          "Failed pre-motion marker was published");
    check(store.load_reference().at("clean").get<bool>(),
          "Rejected pre-motion write damaged retained Home");
    store.mark_dirty({{"outcome", "Running"}}, position, config);
    rejects([&] { store.checkpoint({{"outcome", "Complete"}}, position, config, true); },
            Fault::Flush);
    check(std::filesystem::exists(root / "profile" / "dirty.json"),
          "Failed final flush cleared uncertainty");
    check(!store.load_reference().at("clean").get<bool>(),
          "Failed final flush advertised a clean Home");
    store.checkpoint({{"outcome", "Stopped"}}, position, config, true);
    check(!std::filesystem::exists(root / "profile" / "dirty.json"),
          "Healthy recovery could not retire uncertainty");
    const auto project_file = root / "guitar.contour-project";
    auto project = projects::make_project("Retained guitar project");
    projects::save_project(project_file, project);
    const auto project_before = persistence::read_json(project_file);
    auto edited = project;
    edited.title = "Replacement guitar project";
    edited = projects::reconcile_edit(project, edited);
    for (auto injected : {Fault::DiskFull, Fault::PartialDiskFull, Fault::Flush}) {
      rejects([&] { projects::save_project(project_file, edited, project.revision); }, injected);
      check(persistence::read_json(project_file) == project_before,
            "Project publication failure replaced the original record");
      check(projects::load_project(project_file).title == project.title,
            "Project publication failure destroyed readable recovery state");
    }
    projects::save_project(project_file, edited, project.revision);
    check(projects::load_project(project_file).title == edited.title,
          "Project publication did not recover after injected failures");
    const auto home_before_invalidation = store.load_reference();
    for (auto injected : {Fault::DiskFull, Fault::PartialDiskFull, Fault::Flush}) {
      rejects([&] { store.invalidate_reference_mapping("Pending firmware direction edit"); }, injected);
      check(!std::filesystem::exists(store.root() / "reference-mapping-invalid.json"),
            "Failed invalidation write appeared successful");
      check(store.load_reference() == home_before_invalidation,
            "Failed invalidation damaged the retained Home record");
    }
    store.invalidate_reference_mapping("Pending firmware direction edit");
    check(store.inspect_reference(config, position.counts, false).status ==
              persistence::ReferenceRestoreStatus::Incompatible,
          "Durable mapping marker did not block Home restoration");
    auto new_home = position;
    new_home.establish({1, 2, -3}, config);
    for (auto injected : {Fault::DiskFull, Fault::PartialDiskFull, Fault::Flush}) {
      rejects([&] { store.save_reference(new_home, config, true, false); }, injected);
      check(std::filesystem::exists(store.root() / "reference-mapping-invalid.json"),
            "Failed fresh Home save cleared mapping uncertainty");
      check(store.load_reference() == home_before_invalidation,
            "Failed fresh Home save replaced the retained record");
    }
    store.save_reference(new_home, config, true, false);
    check(!std::filesystem::exists(store.root() / "reference-mapping-invalid.json"),
          "Durable fresh Home did not retire mapping uncertainty");
    std::cout << checks
              << " storage fault checks passed; test-process-only disk-full/partial-write/flush "
                 "injection and publication interruption; no hardware\n";
    return 0;
  } catch (const std::exception &e) {
    fault = Fault::None;
    std::cerr << e.what() << '\n';
    return 1;
  }
}
