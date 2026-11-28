#pragma once
#include <contour/domain/types.hpp>
#include <optional>
#include <string_view>

namespace contour::controllers {
// Pure, exact projection of the bridge's outputs-OFF preparation. No SDK I/O.
// OFF/PWM/watchdog setup and XYZ host-buffered mode are session-owned. Direction,
// calibration, input/output wiring and limits are preserved.
domain::Json prepared_pokeys_configuration(const domain::Json &snapshot,
                                           const domain::Json &mapping);
// During an explicit controller review, compensate changed firmware motor
// direction bits so the previously calibrated physical XYZ directions remain
// unchanged. Does not approve settings, change counters or restore Home.
unsigned pokeys_review_direction_mask(const domain::Json &snapshot,
                                     const domain::Json &previous_mapping);
// Match an existing approval without SDK I/O. The returned complete reviewed
// outputs-OFF snapshot is the stable approval to retain, NOT the current raw
// controller precondition. Keep native verification against fresh raw/readback
// hashes. Serial/identity checks remain the caller's responsibility.
// A retained snapshot must carry the saved mapping fingerprint. Otherwise only
// exact raw/prepared hashes or their known forward arm-gating variants match;
// discarded unused-axis planner/position/fast bits are never guessed or erased
// to reconstruct a prior review. With a full retained snapshot, six/eight-slot
// layouts may match if additional slots are disabled and unmapped; irrelevant
// tuning of wholly disabled unused slots is ignored. All operational mapping
// fields still match. The caller must use the fresh transport width, not the
// retained snapshot's width, for native preparation and submission.
std::optional<domain::Json>
match_pokeys_approval(const domain::Json &snapshot, const domain::Json &mapping,
                      const domain::Json &reviewed_snapshot = domain::Json{});
// Pure settings helpers: never discover/connect or write hardware. The full
// snapshot is bounded (128 KiB), identity-bound and retains unknown hardware
// capabilities as unavailable. Diff paths use JSON-pointer notation.
domain::Json validate_pokeys_settings_edit(const domain::Json &before,
                                          const domain::Json &after,
                                          const domain::Json &mapping = domain::Json::object());
domain::Json pokeys_settings_diff(const domain::Json &before, const domain::Json &after);
bool pokeys_coordinate_mapping_changed(const domain::Json &before, const domain::Json &after);
// Draft that puts the switch, pin, enable-polarity, limit and speed values another host program
// changed back to the approved ones saved in mapping.approval_snapshot. Pure: no SDK I/O.
// Never touched: motor direction and mode bits (axis_config), step/direction signal options,
// E-stop polarity, pin functions, failsafe, and the speed/limit values of unused disabled
// slots (which the approval ignores). If the result would still not match the approval it
// throws and names what differs. Returns the snapshot unchanged when it already matches. The
// draft is ready for controller_settings_apply.
domain::Json pokeys_restore_approved_settings(const domain::Json &snapshot,
                                              const domain::Json &mapping);
std::string export_pokeys_settings(const domain::Json &snapshot);
domain::Json import_pokeys_settings(std::string_view text, const domain::Json &current);
// XML parsing stays at the UI/file boundary. This accepts only numeric Mach3
// profile keys already extracted from an XML document. It returns a review
// proposal; unsupported keys are listed, never loaded as plugins or executed.
domain::Json import_mach3_profile_values(const domain::Json &values,
                                         const domain::MachineConfig &current);
} // namespace contour::controllers
