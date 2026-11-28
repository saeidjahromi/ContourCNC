#include <QCoreApplication>
#include <contour/persistence.hpp>
#include <iostream>
#include <thread>
#include <windows.h>
using namespace contour;
static int checks;
static void check(bool ok) {
  ++checks;
  if (!ok)
    throw std::runtime_error("Persistence check " + std::to_string(checks));
}
template <class F> static void rejects(F f) {
  try {
    f();
  } catch (const std::exception &) {
    ++checks;
    return;
  }
  throw std::runtime_error("Persistence failure was not reported");
}
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    auto root =
        std::filesystem::absolute(argv[1]) / domain::unique_id() / L"\u015E\u00FCk\u00fcr \u96f6";
    persistence::Store store(root);
    check(domain::path_from_utf8(domain::path_to_utf8(root)) == root);
    auto path = root / L"\u00e7al\u0131\u015fma.json";
    persistence::durable_json(path, {{"generation", 1}, {"unicode", "\xc3\xa9"}});
    check(persistence::read_json(path).at("generation") == 1);
    check(!domain::file_sha256(domain::path_to_utf8(path)).empty());
    HANDLE locked = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING,
                                FILE_ATTRIBUTE_NORMAL, nullptr);
    check(locked != INVALID_HANDLE_VALUE);
    rejects([&] { persistence::durable_json(path, {{"generation", 2}}); });
    CloseHandle(locked);
    check(persistence::read_json(path).at("generation") == 1);
    persistence::durable_json(path, {{"generation", 3}});
    check(persistence::read_json(path).at("generation") == 3);
    {
      // 1.12.0: a reader (antivirus, another window, a polling test) that holds the file for a
      // moment must not fail the replacement; it is tried again briefly.
      HANDLE briefly = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                   nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
      check(briefly != INVALID_HANDLE_VALUE);
      std::thread release([briefly] {
        Sleep(15);
        CloseHandle(briefly);
      });
      try {
        persistence::durable_json(path, {{"generation", 4}});
      } catch (...) {
        release.join();
        throw;
      }
      release.join();
      check(persistence::read_json(path).at("generation") == 4);
    }
    domain::MachineConfig config;
    config.device_serial = 12345;
    domain::Coordinates q;
    q.observe({200, 400, -600}, config);
    q.establish({0, 0, 0}, config);
    domain::Json identity = {{"serial", 12345}, {"firmware_major", 0x42}, {"firmware_minor", 9}};
    store.save_reference(q, config, true, false, {}, identity);
    domain::Coordinates restored;
    check(store.restore_reference(restored, config, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed);
    auto changed = identity;
    changed["firmware_minor"] = 10;
    check(store.restore_reference(restored, config, q.counts, false, changed));
    check(restored.trust == domain::ReferenceTrust::ReviewRequired);
    check(restored.reference == q.reference);
    std::filesystem::create_directory(root / "dirty.json");
    rejects([&] { store.mark_dirty({{"line", 12}}, q, config, identity); });
    check(store.load_reference().at("clean").get<bool>());
    std::filesystem::remove(root / "dirty.json");
    store.mark_dirty({{"line", 12}, {"outcome", "Running"}}, q, config, identity);
    check(store.restore_reference(restored, config, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::ReviewRequired);
    check(restored.reason.find("stationary") == std::string::npos &&
          restored.reason.find("check the machine position") != std::string::npos);
    store.checkpoint({{"line", 15}, {"outcome", "Unconfirmed"}}, q, config, false, identity);
    check(std::filesystem::exists(root / "dirty.json"));
    store.checkpoint({{"line", 15}, {"outcome", "Stopped"}}, q, config, true, identity);
    check(!std::filesystem::exists(root / "dirty.json"));
    check(persistence::read_json(root / "recovery.previous.json").at("outcome") == "Unconfirmed");
    auto damaged = persistence::read_json(root / "reference.json");
    damaged["record"]["raw_counts"][0] = true;
    damaged["checksum"] = domain::sha256(damaged.at("record").dump());
    persistence::durable_json(root / "reference.json", damaged);
    rejects([&] { store.restore_reference(restored, config, q.counts, false, identity); });
    rejects([&] { store.receipt("../outside", 1, {}); });
    domain::Json recovery = {{"original_start", domain::Vec3{1, 2, -3}},
                             {"reference", q.reference},
                             {"config", config.to_json()},
                             {"physical", true},
                             {"engine_hash", "build-a"}};
    check(persistence::recovery_context_blocker(recovery, config, q.reference, true, "build-a")
              .empty());
    check(!persistence::recovery_context_blocker(recovery, config, q.reference, false, "build-a")
               .empty());
    check(!persistence::recovery_context_blocker(recovery, config, q.reference, true, "build-b")
               .empty());
    auto changed_reference = q.reference;
    changed_reference[0] += 1.;
    check(
        !persistence::recovery_context_blocker(recovery, config, changed_reference, true, "build-a")
             .empty());
    auto changed_config = config;
    changed_config.work_offset[2] += 1.;
    check(!persistence::recovery_context_blocker(recovery, changed_config, q.reference, true,
                                                 "build-a")
               .empty());
    auto incomplete = recovery;
    incomplete.erase("reference");
    check(!persistence::recovery_context_blocker(incomplete, config, q.reference, true, "build-a")
               .empty());
    recovery["kind"] = "program";
    recovery["origin"] = "run";
    recovery["source_path"] = "retained.nc";
    recovery["outcome"] = "Running";
    store.mark_dirty(recovery, q, config, identity);
    recovery["outcome"] = "Stopped";
    store.checkpoint(recovery, q, config, true, identity);
    store.mark_dirty({{"kind", "jog"}, {"origin", "jog"}}, q, config, identity);
    store.checkpoint({{"kind", "jog"}, {"origin", "jog"}, {"outcome", "Jog complete"}}, q, config,
                     true, identity);
    check(persistence::read_json(root / "last-program.json") == recovery);
    check(persistence::read_json(root / "last-program.previous.json").at("outcome") == "Running");
    check(store.recovery() == recovery);
    store.mark_dirty({{"kind", "probe"}, {"origin", "probe"}}, q, config, identity);
    store.checkpoint({{"kind", "probe"}, {"origin", "probe"}, {"outcome", "Probe complete"}}, q,
                     config, true, identity);
    check(store.recovery() == recovery);

    persistence::Store migrated(root / "prepared-approval");
    auto raw_config = config;
    raw_config.hardware["axes"] = 6;
    raw_config.hardware["fingerprint"] = 123u;
    auto off_config = raw_config;
    off_config.hardware["fingerprint"] = 456u;
    migrated.save_config(raw_config);
    migrated.save_reference(q, raw_config, true, false, {}, identity);
    const auto original_home = migrated.load_reference();
    persistence::durable_json(migrated.root() / "last-program.json", recovery);
    // Simulate failure between the retained reference binding and machine.json.
    locked = CreateFileW((migrated.root() / "machine.json").c_str(), GENERIC_READ, FILE_SHARE_READ,
                         nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    check(locked != INVALID_HANDLE_VALUE);
    rejects([&] { migrated.save_prepared_config(raw_config, off_config); });
    CloseHandle(locked);
    check(migrated.load_config().hardware.at("fingerprint") == 123u);
    check(migrated.restore_reference(restored, raw_config, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed);
    migrated.save_prepared_config(raw_config, off_config);
    check(migrated.load_config().hardware.at("fingerprint") == 456u);
    check(migrated.restore_reference(restored, off_config, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed && restored.reference == q.reference);
    auto retained_home = migrated.load_reference();
    retained_home["calibration"].erase("prepared_fingerprint");
    check(retained_home == original_home);
    check(persistence::read_json(migrated.root() / "last-program.json") == recovery);
    auto unrelated = off_config;
    unrelated.hardware["axes"] = 8u;
    check(migrated.restore_reference(restored, unrelated, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed && restored.reference == q.reference);
    unrelated.hardware["axes"] = 2u;
    check(!migrated.restore_reference(restored, unrelated, q.counts, false, identity));
    unrelated = off_config;
    unrelated.hardware["direction_invert_mask"] = 4u;
    check(!migrated.restore_reference(restored, unrelated, q.counts, false, identity));
    unrelated = off_config;
    unrelated.hardware["fingerprint"] = 789u;
    check(migrated.restore_reference(restored, unrelated, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed);
    unrelated.probe_setup["plate_thickness"] = 5.;
    unrelated.set_work_offset({12, 34, 56});
    check(migrated.restore_reference(restored, unrelated, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed &&
          restored.reference == q.reference && restored.offset == unrelated.get_work_offset());
    auto report = migrated.inspect_reference(unrelated, q.counts, false, identity);
    check(report.mapping_compatible && report.counters_match &&
          report.status == persistence::ReferenceRestoreStatus::Restored &&
          !report.can_confirm_retained_position);
    unrelated = off_config;
    unrelated.hardware["controlled_axes_mask"] = 3u;
    check(!migrated.restore_reference(restored, unrelated, q.counts, false, identity));
    unrelated = off_config;
    unrelated.steps_per_mm[0] += 1;
    rejects([&] { migrated.save_prepared_config(raw_config, unrelated); });

    persistence::Store corrected_store(root / "direction-correction");
    auto corrected_config = off_config;
    corrected_config.hardware["direction_invert_mask"] = 4u;
    auto corrected_home = q;
    corrected_home.reference[2] *= -1;
    corrected_home.observe(q.counts, corrected_config);
    corrected_store.save_reference(corrected_home, corrected_config, true, true, {}, identity);
    check(corrected_store.restore_reference(restored, corrected_config, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed);
    check(restored.counts == q.counts && restored.machine == corrected_home.machine);
    check(std::abs(restored.machine[2] + q.machine[2]) < 1e-9);

    // The historical mask4 Home must remain present, but can never be loaded
    // under today's mask0 or approved by a counter-reset confirmation shortcut.
    const auto prior_incompatible = corrected_store.load_reference();
    report = corrected_store.inspect_reference(off_config, q.counts, false, identity);
    check(report.status == persistence::ReferenceRestoreStatus::Incompatible &&
          !report.mapping_compatible && !report.can_confirm_retained_position);
    check(!corrected_store.restore_reference(restored, off_config, q.counts, false, identity));
    rejects([&] { corrected_store.confirm_retained_position(off_config, q.counts, false, identity); });
    check(corrected_store.load_reference() == prior_incompatible);

    // A controller power cycle after a clean stop resets the counters to 0. The
    // saved machine position is kept on the new counters and trusted (1.12.0).
    const domain::Counts3 reset_counts{0, 0, 0};
    report = migrated.inspect_reference(off_config, reset_counts, false, identity);
    check(report.status == persistence::ReferenceRestoreStatus::Restored &&
          report.mapping_compatible && !report.counters_match && report.position_kept &&
          !report.can_confirm_retained_position && report.saved_machine == q.machine);
    check(migrated.restore_reference(restored, off_config, reset_counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed && restored.machine == q.machine &&
          restored.counts == reset_counts && restored.reason == persistence::kHomeKeptPowerCycle);
    const auto confirmed = restored;
    migrated.save_reference(confirmed, off_config, true, false, {}, identity);
    check(migrated.restore_reference(restored, off_config, reset_counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed && restored.machine == q.machine &&
          !migrated.inspect_reference(off_config, reset_counts, false, identity).position_kept);
    // Changed firmware, incomplete Home or dirty operation cannot make this
    // specific retained-position confirmation available.
    report = migrated.inspect_reference(off_config, q.counts, false, changed);
    check(!report.can_confirm_retained_position &&
          report.status == persistence::ReferenceRestoreStatus::ReviewRequired);
    auto partial = confirmed; partial.homed[2] = false;
    migrated.save_reference(partial, off_config, true, false, {}, identity);
    report = migrated.inspect_reference(off_config, q.counts, false, identity);
    check(!report.can_confirm_retained_position);

    q.trust = domain::ReferenceTrust::ReviewRequired;
    q.reason = "Uncertain previous motion";
    migrated.save_reference(q, raw_config, false, false, q.reason, identity);
    persistence::durable_json(migrated.root() / "dirty.json", {{"retained", true}});
    migrated.save_prepared_config(raw_config, off_config);
    check(migrated.restore_reference(restored, off_config, q.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::ReviewRequired &&
          restored.reference == q.reference);
    check(persistence::read_json(migrated.root() / "dirty.json").at("retained") == true);
    report = migrated.inspect_reference(off_config, reset_counts, false, identity);
    check(!report.can_confirm_retained_position &&
          report.status == persistence::ReferenceRestoreStatus::ReviewRequired);
    rejects([&] { migrated.confirm_retained_position(off_config, reset_counts, false, identity); });

    {
      // home_kept_*: a power-cycle case (counters at shutdown X 48264, Y -4826).
      persistence::Store kept(root / "power-cycle");
      auto same_xyz = [](const domain::Vec3 &a, const domain::Vec3 &b) {
        return std::abs(a[0] - b[0]) < 1e-9 && std::abs(a[1] - b[1]) < 1e-9 &&
               std::abs(a[2] - b[2]) < 1e-9;
      };
      domain::Coordinates p;
      p.observe({48264, -4826, 1600}, config);
      p.establish({465.0125, 736.64375, -20.}, config);
      kept.save_reference(p, config, true, true, {}, identity);
      domain::Coordinates r;
      // home_kept_after_power_cycle
      check(kept.restore_reference(r, config, {0, 0, 0}, false, identity));
      check(same_xyz(r.machine, p.machine) && r.trust == domain::ReferenceTrust::Confirmed &&
            r.reason == persistence::kHomeKeptPowerCycle);
      check(kept.inspect_reference(config, {0, 0, 0}, false, identity).position_kept);
      // home_kept_counters_moved_elsewhere
      check(kept.restore_reference(r, config, {100, 200, 300}, false, identity));
      check(same_xyz(r.machine, p.machine) && r.trust == domain::ReferenceTrust::ReviewRequired &&
            r.reason == persistence::kHomeKeptMoved);
      // home_unchanged_when_counters_match
      check(kept.restore_reference(r, config, p.counts, false, identity));
      check(same_xyz(r.machine, p.machine) && r.trust == domain::ReferenceTrust::Confirmed &&
            !kept.inspect_reference(config, p.counts, false, identity).position_kept);
      // home_kept_after_unclean_stop
      kept.save_reference(p, config, false, false, "lost link", identity);
      check(kept.restore_reference(r, config, {0, 0, 0}, false, identity));
      check(same_xyz(r.machine, p.machine) && r.trust == domain::ReferenceTrust::ReviewRequired &&
            r.reason == persistence::kHomeKeptUnclean);
      // confirm_retires_dirty
      kept.mark_dirty({{"kind", "jog"}, {"origin", "jog"}}, p, config, identity);
      check(std::filesystem::exists(kept.root() / "dirty.json"));
      check(kept.restore_reference(r, config, {0, 0, 0}, false, identity));
      check(same_xyz(r.machine, p.machine) && r.trust == domain::ReferenceTrust::ReviewRequired);
      r.trust = domain::ReferenceTrust::Confirmed;
      r.reason.clear();
      kept.save_reference(r, config, true, false, {}, identity);
      check(!std::filesystem::exists(kept.root() / "dirty.json"));
    }

    {
      // A 1.11 record carrying retained_counter_reset keeps its outer (last saved)
      // machine numbers, which the work offsets were set against, and asks for a check.
      persistence::Store old_store(root / "retained-1-11");
      domain::Coordinates checkpoint, outer;
      checkpoint.observe({48264, -4826, 1600}, config);
      checkpoint.establish({465.0125, 736.64375, -20.}, config);
      old_store.save_reference(checkpoint, config, true, true, {}, identity);
      const auto checkpoint_record = old_store.load_reference();
      outer.observe({0, 0, 0}, config);
      outer.establish({163.3625, 766.80625, -58.3}, config);
      old_store.save_reference(outer, config, false, false, "Disconnected without movement", identity);
      auto record = old_store.load_reference();
      record["last_stationary_checkpoint"] = checkpoint_record;
      record["retained_counter_reset"] = true;
      persistence::durable_json(old_store.root() / "reference.json",
                                {{"schema", 2}, {"record", record}, {"checksum", domain::sha256(record.dump())}});
      domain::Coordinates r;
      check(old_store.restore_reference(r, config, {0, 0, 0}, false, identity));
      check(std::abs(r.machine[0] - 163.3625) < 1e-9 && std::abs(r.machine[1] - 766.80625) < 1e-9 &&
            r.trust == domain::ReferenceTrust::ReviewRequired);
      check(old_store.restore_reference(r, config, {100, 0, 0}, false, identity));
      check(std::abs(r.machine[0] - 163.3625) < 1e-9 && r.trust == domain::ReferenceTrust::ReviewRequired);
    }

    persistence::Store mapping_store(root / "firmware-mapping");
    auto stationary = confirmed;
    mapping_store.save_reference(stationary, off_config, true, false, {}, identity);
    const auto original_mapping_record = mapping_store.load_reference();
    mapping_store.invalidate_reference_mapping("Firmware direction or signal mapping may have changed");
    check(mapping_store.load_reference() == original_mapping_record);
    report = mapping_store.inspect_reference(off_config, stationary.counts, false, identity);
    check(report.status == persistence::ReferenceRestoreStatus::Incompatible &&
          !report.mapping_compatible && !report.can_confirm_retained_position);
    domain::Coordinates missing;
    check(!mapping_store.restore_reference(missing, off_config, stationary.counts, false, identity));
    check(missing.trust == domain::ReferenceTrust::Missing &&
          missing.homed == std::array<bool, 3>{false, false, false});
    rejects([&] { mapping_store.confirm_retained_position(off_config, q.counts, false, identity); });
    // Generic shutdown/save of the Missing state cannot clear the marker.
    mapping_store.save_reference(missing, off_config, true, true, {}, identity);
    persistence::Store reopened_mapping(mapping_store.root());
    check(reopened_mapping.inspect_reference(off_config, stationary.counts, false, identity).status ==
          persistence::ReferenceRestoreStatus::Incompatible);
    check(reopened_mapping.load_reference() == original_mapping_record);
    auto freshly_homed = missing;
    freshly_homed.observe(stationary.counts, off_config);
    freshly_homed.establish({10, 20, -30}, off_config);
    locked = CreateFileW((mapping_store.root() / "reference.json").c_str(), GENERIC_READ,
                         FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    check(locked != INVALID_HANDLE_VALUE);
    rejects([&] { mapping_store.save_reference(freshly_homed, off_config, true, false, {}, identity); });
    CloseHandle(locked);
    check(mapping_store.load_reference() == original_mapping_record);
    check(mapping_store.inspect_reference(off_config, stationary.counts, false, identity).status ==
          persistence::ReferenceRestoreStatus::Incompatible);
    mapping_store.save_reference(freshly_homed, off_config, true, false, {}, identity);
    check(!std::filesystem::exists(mapping_store.root() / "reference-mapping-invalid.json"));
    check(mapping_store.restore_reference(restored, off_config, stationary.counts, false, identity));
    check(restored.trust == domain::ReferenceTrust::Confirmed &&
          restored.machine == freshly_homed.machine && restored.reference == freshly_homed.reference);
    mapping_store.invalidate_reference_mapping("Another mapping change pending");
    persistence::durable_json(mapping_store.root() / "reference-mapping-invalid.json", nullptr);
    rejects([&] { mapping_store.restore_reference(restored, off_config, stationary.counts, false, identity); });
    rejects([&] { mapping_store.inspect_reference(off_config, stationary.counts, false, identity); });
    rejects([&] { mapping_store.invalidate_reference_mapping(""); });
    std::cout << checks
              << " persistence checks passed (atomic replace failure, UTF-8, "
                 "identity, dirty recovery); no hardware\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
