#pragma once
#include <contour/domain/state.hpp>
#include <filesystem>
#include <memory>

namespace contour::persistence {
using namespace contour::domain;
std::string legacy_canonical(const Json &);
Json read_json(const std::filesystem::path &, std::uint64_t max_bytes = 16 * 1024 * 1024);
Json legacy_recovery(const std::filesystem::path &copied_legacy_data);
// An empty result permits rebuilding the saved job in its original coordinate
// context. It never authorizes movement or identifies a physical resume point.
std::string recovery_context_blocker(const Json &record, const MachineConfig &current,
                                     const Vec3 &reference, bool physical,
                                     const std::string &engine_hash);
void durable_json(const std::filesystem::path &, const Json &);
void durable_bytes(const std::filesystem::path &, const std::string &);
// Process-lifetime ownership, independent of changing Ethernet addresses.
class ExclusiveLease {
  struct Impl;
  std::unique_ptr<Impl> impl_;

public:
  explicit ExclusiveLease(const std::filesystem::path &profile);
  explicit ExclusiveLease(std::uint32_t device_serial);
  ~ExclusiveLease();
  ExclusiveLease(ExclusiveLease &&) noexcept;
  ExclusiveLease &operator=(ExclusiveLease &&) noexcept;
  ExclusiveLease(const ExclusiveLease &) = delete;
  ExclusiveLease &operator=(const ExclusiveLease &) = delete;
};
Json other_controller_processes(std::uint32_t permitted_parent_pid);
enum class ReferenceRestoreStatus { Missing, Restored, ReviewRequired, Incompatible };
// Reasons shown when the controller counters changed and the saved machine position
// was kept on the new counters (1.12.0: Home and work numbers never change on reconnect).
inline constexpr const char *kHomeKeptPowerCycle = "Controller restarted; last position kept";
inline constexpr const char *kHomeKeptUnclean =
    "The last session ended without a verified stop; last position kept. Check the machine "
    "before moving";
inline constexpr const char *kHomeKeptMoved =
    "Controller counters changed while ContourCNC was closed (another program may have moved "
    "the machine); last position kept. Check before moving";
struct ReferenceRestoreReport {
  ReferenceRestoreStatus status{ReferenceRestoreStatus::Missing};
  bool mapping_compatible{}, counters_match{}, can_confirm_retained_position{}, position_kept{};
  Vec3 saved_machine{}, saved_reference{};
  Counts3 saved_counts{};
  std::string reason;
  Json json() const;
};
class Store {
  std::filesystem::path root_;

public:
  explicit Store(std::filesystem::path root);
  const auto &root() const { return root_; }
  MachineConfig load_config() const;
  void save_config(const MachineConfig &);
  // Only for an exact raw approval -> verified outputs-OFF approval conversion.
  // Retains Home trust/counters and a bounded binding across a two-file commit.
  void save_prepared_config(const MachineConfig &before, const MachineConfig &after);
  Json import_legacy(const std::filesystem::path &source);
  Json load_reference() const;
  // Publish before a controller setting can change the physical count mapping.
  // Keeps the original Home record intact. Only a durably saved fresh confirmed
  // Home may retire this marker; reconnect and retained confirmation cannot.
  void invalidate_reference_mapping(const std::string &reason);
  ReferenceRestoreReport inspect_reference(const MachineConfig &, const Counts3 &, bool simulation,
                                           const Json &identity = {}) const;
  bool restore_reference(Coordinates &, const MachineConfig &, const Counts3 &, bool simulation,
                         const Json &identity = {}) const;
  // Explicit operator confirmation that the machine has not physically moved
  // since the last stationary checkpoint despite changed controller counters.
  // Returns a new mapping; caller must save it durably before publishing it.
  Coordinates confirm_retained_position(const MachineConfig &, const Counts3 &, bool simulation,
                                        const Json &identity = {}) const;
  void save_reference(const Coordinates &, const MachineConfig &, bool clean, bool shutdown = false,
                      const std::string &reason = {}, const Json &identity = {});
  void mark_dirty(const Json &operation, const Coordinates &, const MachineConfig &,
                  const Json &identity = {});
  void checkpoint(const Json &, const Coordinates &, const MachineConfig &, bool clean,
                  const Json &identity = {});
  // Periodic job progress is independent of the stationary Home checkpoint.
  void program_progress(const Json &);
  Json recovery() const;
  void receipt(const std::string &boot, std::uint64_t command, const Json &);
  Json receipt(const std::string &boot, std::uint64_t command) const;
  void append_event(const Json &);
};
} // namespace contour::persistence
