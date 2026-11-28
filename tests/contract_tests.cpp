#include <contour/controllers/controller.hpp>
#include <contour/persistence.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <contour/ipc/protocol.hpp>
#include <QCoreApplication>
#include <iostream>
#include <future>
#include <thread>
using namespace contour;
static int checks = 0;
void check(bool v) {
  ++checks;
  if (!v)
    throw std::runtime_error("check " + std::to_string(checks));
}
template <class F> void rejects(F f) {
  try {
    f();
  } catch (const std::exception &) {
    ++checks;
    return;
  }
  throw std::runtime_error("Expected rejection after check " + std::to_string(checks));
}
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    {
      const auto root = std::filesystem::path(argv[1]).parent_path().parent_path().parent_path();
      const auto fixture =
          persistence::read_json(root / "tests/corpus/pokeys-preparation-golden.json");
      const auto base = fixture.at("projected");
      auto mapping = fixture.at("mapping");
      mapping["axes"] = 8;
      mapping["fingerprint"] = 2978125312u;
      // Exact configuration delta from the recorded operator receipts.
      auto gated = base;
      gated["axis_config"] = {129, 131, 129, 128, 128, 128, 128, 128};
      gated["fingerprint"] = 3066376613u;
      auto matches_base = [&](const domain::Json &current,
                              const domain::Json &retained = domain::Json{}) {
        const auto match = controllers::match_pokeys_approval(current, mapping, retained);
        return match && *match == base;
      };
      check(matches_base(base));
      check(matches_base(fixture.at("snapshot")));
      check(matches_base(base, base));
      check(matches_base(gated, base));
      // A base hash alone cannot reconstruct modes erased in the live state.
      check(!controllers::match_pokeys_approval(gated, mapping));
      auto partial = base;
      partial["axis_config"][0] = 129;
      partial["fingerprint"] = 1059318656u;
      check(matches_base(partial, base));
      mapping["fingerprint"] = 3066376613u;
      check(matches_base(base));
      check(matches_base(base, gated));
      // Checksums below were independently calculated from ABI-10 little-endian
      // fixture bytes; these are valid changed snapshots, not checksum errors.
      auto dormant_mode = base;
      dormant_mode["axis_config"][3] = 5;
      dormant_mode["fingerprint"] = 1661986532u;
      check(!controllers::match_pokeys_approval(dormant_mode, mapping));
      check(!controllers::match_pokeys_approval(dormant_mode, mapping, gated));
      mapping["fingerprint"] = 2978125312u;
      check(!controllers::match_pokeys_approval(dormant_mode, mapping, base));
      auto changed_direction = base;
      changed_direction["axis_config"][0] = 3;
      changed_direction["fingerprint"] = 526033602u;
      check(!controllers::match_pokeys_approval(changed_direction, mapping, base));
      auto changed_limit = base;
      changed_limit["soft_max"][0] = 1;
      changed_limit["fingerprint"] = 1754077109u;
      check(!controllers::match_pokeys_approval(changed_limit, mapping, base));
      auto changed_generator = base;
      changed_generator["generator"] = 129;
      changed_generator["fingerprint"] = 4284525261u;
      check(!controllers::match_pokeys_approval(changed_generator, mapping, base));
      rejects([&] { controllers::match_pokeys_approval(base, mapping, gated); });
      mapping["axes"] = 6;
      check(!controllers::match_pokeys_approval(base, mapping));
      const auto direction_case =
          persistence::read_json(root / "tests/corpus/pokeys-direction-change.json");
      const auto before_mapping = direction_case.at("before_mapping");
      const auto after_snapshot = direction_case.at("after_snapshot");
      // Recorded machine regression: Mach3 changes Z's firmware direction;
      // retaining host reversal4 produced physical UP during a Z- search.
      check(controllers::pokeys_review_direction_mask(after_snapshot, before_mapping) == 0);
      check(controllers::pokeys_review_direction_mask(
                before_mapping.at("approval_snapshot"), before_mapping) == 4);
      auto committed_mapping = before_mapping;
      committed_mapping["direction_invert_mask"] = 0;
      committed_mapping["approval_snapshot"] = after_snapshot;
      committed_mapping["fingerprint"] = after_snapshot.at("fingerprint");
      committed_mapping["axes"] = after_snapshot.at("axes");
      check(controllers::pokeys_review_direction_mask(after_snapshot, committed_mapping) == 0);
      check(controllers::pokeys_review_direction_mask(
                before_mapping.at("approval_snapshot"), committed_mapping) == 4);
      // Ordinary arm gating does not reverse physical motors.
      auto gated_mapping = fixture.at("mapping");
      gated_mapping["direction_invert_mask"] = 4;
      gated_mapping["approval_snapshot"] = base;
      gated_mapping["fingerprint"] = base.at("fingerprint");
      check(controllers::pokeys_review_direction_mask(gated, gated_mapping) == 4);
      check(controllers::pokeys_review_direction_mask(changed_direction, gated_mapping) == 5);
      gated_mapping["approval_snapshot"]["axis_config"][2] = 3;
      rejects([&] { controllers::pokeys_review_direction_mask(gated, gated_mapping); });
      const auto startup = persistence::read_json(root / "tests/corpus/pokeys-startup-mode.json");
      // Actual operator readback; projected hash calculated independently from
      // ABI bytes. The complete approved raw snapshot contains X/Y mode 5/7.
      const auto startup_projection = controllers::prepared_pokeys_configuration(
          startup.at("snapshot"), startup.at("mapping"));
      check(startup_projection == startup.at("projected"));
      const auto startup_match = controllers::match_pokeys_approval(
          startup.at("snapshot"), startup.at("mapping"), startup.at("snapshot"));
      check(startup_match && *startup_match == startup.at("projected"));
      const auto repeat_match = controllers::match_pokeys_approval(
          startup.at("projected"), startup.at("mapping"), startup.at("snapshot"));
      check(repeat_match && *repeat_match == startup.at("projected"));
    }
    check(persistence::legacy_canonical(
              domain::Json{{"a", 1.0}, {"b", -0.0}, {"c", 1e-5}, {"d", 1e16}, {"e", "\xc3\xa9"}}) ==
          "{\"a\": 1.0, \"b\": -0.0, \"c\": 1e-05, \"d\": 1e+16, \"e\": \"\\u00e9\"}");
    // The legacy operator data is not part of this repository.
    // Without that folder the legacy-import checks cannot run; everything else still does.
    // A folder that exists but is incomplete is a failure, as it always was.
    const bool operator_data = std::filesystem::is_directory(std::filesystem::path(argv[1]));
    domain::Json old;
    if (operator_data) {
    old = persistence::read_json(std::filesystem::path(argv[1]) / "machine-reference.json");
    check(domain::sha256(persistence::legacy_canonical(old.at("record"))) ==
          old.at("checksum").get<std::string>());
    auto recovery = persistence::legacy_recovery(argv[1]);
    check(recovery.is_object() && !recovery.at("source").get<std::string>().empty());
    }
    {
      auto path = std::filesystem::path(argv[2]) / "ownership";
      persistence::ExclusiveLease lease(path);
      rejects([&] { persistence::ExclusiveLease duplicate(path / "."); });
    }
    {
      persistence::ExclusiveLease lease(std::uint32_t(987654321));
      rejects([&] { persistence::ExclusiveLease duplicate(std::uint32_t(987654321)); });
    }
    {
      persistence::ExclusiveLease released(std::uint32_t(987654321));
    }
    domain::MachineConfig config;
    if (operator_data) {
    auto scratch = std::filesystem::path(argv[2]) / domain::unique_id();
    persistence::Store store(scratch);
    auto manifest = store.import_legacy(argv[1]);
    check(manifest.at("files").size() > 100);
    config = store.load_config();
    check(config.device_serial == 10001);
    check(config.steps_per_mm == domain::Vec3({160, 160, 160}));
    auto ref = store.load_reference();
    check(ref.at("reference") == old.at("record").at("reference"));
    rejects([&] { store.import_legacy(argv[1]); });
    domain::Coordinates q;
    domain::Counts3 counts{-1803, -88227, 1081};
    check(store.restore_reference(q, config, counts, false));
    check(q.trust == domain::ReferenceTrust::ReviewRequired);
    q.trust = domain::ReferenceTrust::Confirmed;
    store.save_reference(q, config, true);
    check(store.restore_reference(q, config, counts, false));
    check(q.trust == domain::ReferenceTrust::Confirmed);
    auto shifted = counts;
    shifted[0] = 0;
    check(store.restore_reference(q, config, shifted, false));
    check(q.trust == domain::ReferenceTrust::ReviewRequired);
    store.mark_dirty({{"line", 12}}, q, config);
    check(std::filesystem::exists(scratch / "dirty.json"));
    q.trust = domain::ReferenceTrust::Confirmed;
    store.checkpoint({{"complete", true}}, q, config, true);
    check(!std::filesystem::exists(scratch / "dirty.json"));
    check(std::filesystem::exists(scratch / "reference.previous.json"));
    check(persistence::read_json(scratch / "recovery.previous.json").at("line") == 12);
    q.homed[2] = false;
    store.save_reference(q, config, true);
    check(store.restore_reference(q, config, shifted, false));
    check(q.trust == domain::ReferenceTrust::ReviewRequired && !q.homed[2]);
    auto saved = persistence::read_json(scratch / "reference.json");
    saved["record"]["machine"][0] = 12345.;
    saved["checksum"] = domain::sha256(saved.at("record").dump());
    persistence::durable_json(scratch / "reference.json", saved);
    const auto unchanged = q.machine;
    rejects([&] { store.restore_reference(q, config, shifted, false); });
    check(q.machine == unchanged);
    saved["checksum"] = "corrupt";
    persistence::durable_json(scratch / "reference.json", saved);
    rejects([&] { store.load_reference(); });
    }
    auto sim = controllers::make_simulator(100.);
    sim->connect({});
    sim->prepare(config);
    sim->arm();
    std::vector<planner::Frame> f(28);
    for (auto &x : f)
      x.delta = {1, -1, 1};
    check(sim->submit(f) == 28);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    check(sim->finish_step());
    check(sim->status().counts == domain::Counts3({28, -28, 28}));
    sim->hold_start({28, -28, 28});
    check(sim->hold_step());
    rejects([&] { sim->submit(f); });
    sim->resume();
    sim->stop();
    check(!sim->status().armed);
    check(std::async(std::launch::async, [&] {
            try {
              sim->status();
              return false;
            } catch (...) {
              return true;
            }
          }).get());
    auto device = controllers::make_fake_device_program();
    check(device->capabilities().model == domain::ExecutionModel::DeviceProgram);
    check(device->capabilities().period_us == 0);
    rejects([&] { device->start(); });
    device->load("G0 X1");
    device->start();
    device->hold();
    device->stop();
    ipc::Envelope e;
    e.boot = domain::unique_id();
    e.generation = 4;
    e.operation = 9;
    e.command = 100;
    e.body = {{"action", "stop"}};
    auto bytes = ipc::encode(e, true);
    ipc::Decoder d(true);
    check(d.append(bytes.first(7)).empty());
    auto decoded = d.append(bytes.sliced(7));
    check(decoded.size() == 1 && decoded[0].command == 100);
    ipc::Decoder bad;
    auto invalid = bytes;
    invalid[4] = 2;
    rejects([&] { bad.append(invalid); });
    e.body["large"] = std::string(2000, 'a');
    rejects([&] { ipc::encode(e, true); });
    ipc::Mailbox queue;
    for (unsigned i = 0; i < 128; ++i) {
      e.command = i;
      e.body = {{"action", "normal"}};
      check(queue.push(e));
    }
    check(!queue.push(e));
    e.body = {{"action", "stop"}};
    check(queue.push(e));
    check(queue.stop_pending(e.boot, e.generation, e.operation));
    check(!queue.stop_pending("stale", e.generation, e.operation));
    check(!queue.stop_pending(e.boot, e.generation + 1, e.operation));
    check(!queue.stop_pending(e.boot, e.generation, e.operation + 1));
    check(queue.control()->body.at("action") == "stop");
    check(!queue.stop_pending(e.boot, e.generation, e.operation));
    for (unsigned i = 0; i < 16; ++i) {
      e.body = {{"action", i % 2 ? "resume" : "pause"}};
      check(queue.push(e));
    }
    check(!queue.push(e));
    queue.clear();
    check(queue.size() == 0);
    if (!operator_data) {
      std::cout << checks << " checks passed; no hardware access\n"
                << "SKIPPED: the legacy-import checks need the operator baseline data ("
                << argv[1] << "), which is not in this copy of the project.\n";
      return 77; // reported by ctest as skipped (SKIP_RETURN_CODE)
    }
    std::cout << checks << " checks passed; no hardware access\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
