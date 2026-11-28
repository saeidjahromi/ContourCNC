#include <QCoreApplication>
#include <QLockFile>
#include <contour/projects.hpp>
#include <contour/persistence.hpp>
#include <cmath>
#include <iostream>
#include <limits>
#include <barrier>
#include <thread>
#include <atomic>
#include <windows.h>
using namespace contour;
using namespace contour::domain;
using namespace contour::projects;
namespace fs = std::filesystem;
static unsigned checks;
static void check(bool ok, const char *why) {
  ++checks;
  if (!ok) throw std::runtime_error(why);
}
template <class F> void rejects(F action, const char *why) {
  bool rejected = false;
  try { action(); } catch (const std::exception &) { rejected = true; }
  check(rejected, why);
}
static bool same(const Vec3 &a, const Vec3 &b) {
  for (unsigned i = 0; i < 3; ++i) if (std::abs(a[i] - b[i]) > 1e-9) return false;
  return true;
}
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    if (argc != 2) throw std::runtime_error("Expected isolated scratch directory");
    const auto root = fs::absolute(path_from_utf8(argv[1])) / unique_id() / L"guitar-\u015f\u96f6";
    fs::create_directories(root / "programs");
    const auto path = root / "guitar.contour-project";
    const auto source = root / "programs" / "front.nc";
    persistence::durable_bytes(source, "G21 G90\nG1 X10 F200\nM30\n");
    auto p = make_project("Double-sided guitar");
    p.stock = {100, 200, 40}; p.flip.pivot = {50, 100};
    p.centerline = {Vec3{50, 0, 0}, Vec3{50, 200, 0}};
    p.locating_pins = {{50, 10, -20}, {50, 190, -20}};
    p.clamps = Json::array({{{"title", "Left clamp"}, {"minimum", Vec3{-5, 40, -40}},
                            {"maximum", Vec3{0, 60, 5}}}});
    save_project(path, p, 0);
    check(load_project(path).to_json() == p.to_json(), "Project failed round trip");
    {
      const auto contested = root / "concurrent.contour-project";
      auto base = make_project("Concurrent save fixture");
      save_project(contested, base, 0);
      const auto original = persistence::read_json(contested);
      auto edit = base; edit.title = "First update";
      edit = reconcile_edit(base, edit);
      auto lockPath = fs::weakly_canonical(contested); lockPath += ".lock";
      QLockFile other(QString::fromStdWString(lockPath.wstring()));
      other.setStaleLockTime(0);
      check(other.tryLock(), "Cannot hold project writer fixture");
      rejects([&] { save_project(contested, edit, base.revision); },
              "A competing project writer was allowed to publish");
      check(persistence::read_json(contested) == original &&
            !fs::exists(fs::path(contested).concat(".previous")),
            "Rejected save modified the project or retained evidence");
      other.unlock();
      auto second = edit; second.title = "Second update";
      std::barrier start(3);
      std::atomic<unsigned> published{}, rejected{};
      auto write = [&](const Project &draft) {
        start.arrive_and_wait();
        try { save_project(contested, draft, base.revision); ++published; }
        catch (const std::exception &) { ++rejected; }
      };
      std::thread first(write, std::cref(edit)), next(write, std::cref(second));
      start.arrive_and_wait(); first.join(); next.join();
      check(published == 1 && rejected == 1, "Competing revisions were both published");
      const auto winner = load_project(contested);
      check(winner.revision == edit.revision &&
            (winner.title == edit.title || winner.title == second.title),
            "Concurrent publication did not retain one complete revision");
      check(persistence::read_json(fs::path(contested).concat(".previous")) == original,
            "Concurrent save overwrote the retained original record");
    }
    auto before = p;
    Operation front;
    front.id = unique_id(); front.title = "Front roughing"; front.setup_id = p.setups[0].id;
    front.source = identify_source(source, path); front.tool = 8; front.tool_description = "8 mm ball";
    front.context = {{"reference", Vec3{1, 2, 3}}, {"fixture_offset", Vec3{0, 0, 40}},
                      {"engine_hash", "fixture-engine"}, {"steps_per_mm", Vec3{200, 200, 200}},
                      {"physical", false}, {"air_run", true}};
    auto back = front; back.id = unique_id(); back.title = "Back finishing"; back.setup_id = p.setups[1].id;
    p.operations = {front, back};
    p = reconcile_edit(before, p);
    check(p.revision == 2 && p.operations[0].status == OperationStatus::Pending,
          "Adding operations failed revision/status tracking");
    save_project(path, p, before.revision);
    check(fs::exists(fs::path(path).concat(".previous")), "Previous project was not retained");
    check(!path_from_utf8(front.source.path).is_absolute(), "Program path was not made relative");
    check(resolve_source(front.source, path) == source, "Relative program resolved incorrectly");
    check(source_blocker(front.source, path).empty(), "Unchanged source was rejected");
    const auto relocated = root / "moved";
    fs::create_directories(relocated / "programs");
    fs::copy_file(source, relocated / "programs" / "front.nc");
    save_project(relocated / "guitar.contour-project", p);
    check(source_blocker(front.source, relocated / "guitar.contour-project").empty(),
          "Project and relative source cannot be moved together");
    check(operation_blockers(p, 0, path).empty(), "First fresh operation is blocked");
    check(!operation_blockers(p, 1, path).empty(), "Queue skipped the incomplete first operation");
    auto changed_context = front.context; changed_context["reference"][0] = 999;
    rejects([&] { begin_operation(p, 0, path, changed_context); }, "Changed context started a run");
    const auto pristine = p.to_json();
    rejects([&] { begin_operation(p, 0, path, Json::object()); }, "Unreviewed context started a run");
    check(p.to_json() == pristine, "Rejected begin changed project state");
    begin_operation(p, 0, path, front.context);
    save_project(path, p);
    auto interrupted = load_project(path);
    check(interrupted.operations[0].status == OperationStatus::Interrupted,
          "Reopen treated an unfinished operation as running/complete");
    check(!interrupted.operations[0].recovery.at("automatic_resume").get<bool>(),
          "Recovery authorized replay");
    rejects([&] { reconcile_edit(p, p); }, "Active operation permitted editing");
    rejects([&] { begin_operation(p, 1, path, back.context); }, "Two operations were active");
    rejects([&] { finish_operation(p, 0, true, {{"stop_confirmed", false}}); },
            "Unconfirmed stop was promoted to completed operation");
    finish_operation(p, 0, true, {{"stop_confirmed", true}, {"last_submitted_line", 12}});
    check(p.operations[0].status == OperationStatus::Complete, "Completion did not persist status");
    check(!p.operations[0].recovery.at("line_is_physical_position").get<bool>(),
          "Submitted line was misrepresented as physical position");
    check(operation_blockers(p, 1, path).empty(), "Verified first operation blocked explicit second");
    check(p.operations[1].status == OperationStatus::Pending, "Queue advanced automatically");

    auto mode_fixture = [&](const Json &prior_context, const Json &next_context) {
      auto mode_project = make_project("Execution mode prerequisites");
      auto first = front, second = back;
      first.setup_id = mode_project.setups.front().id;
      second.setup_id = mode_project.setups.back().id;
      first.context = prior_context; second.context = next_context;
      second.fixture = "G55"; second.tool = 9;
      mode_project.operations = {first, second};
      begin_operation(mode_project, 0, path, prior_context);
      finish_operation(mode_project, 0, true, {{"stop_confirmed", true}});
      return mode_project;
    };
    auto cut_context = front.context;
    cut_context["physical"] = true; cut_context["air_run"] = false;
    auto next_cut_context = cut_context;
    next_cut_context["reference"] = Vec3{4, 5, 6};
    next_cut_context["fixture_offset"] = Vec3{10, 20, 0};
    next_cut_context["fixture"] = "G55"; next_cut_context["tool"] = 9;
    auto same_mode = mode_fixture(cut_context, next_cut_context);
    begin_operation(same_mode, 1, path, next_cut_context);
    check(same_mode.operations[0].status == OperationStatus::Complete &&
          same_mode.operations[1].status == OperationStatus::InProgress,
          "Matching execution modes rejected a legitimate fixture/tool/reference change");
    auto reject_mode = [&](const Json &prior_context, const Json &next_context, const char *why) {
      auto mode_project = mode_fixture(prior_context, next_context);
      check(operation_blockers(mode_project, 1, path).empty(),
            "Mode fixture was rejected for an unrelated queue prerequisite");
      const auto unchanged = mode_project.to_json();
      rejects([&] { begin_operation(mode_project, 1, path, next_context); }, why);
      check(mode_project.to_json() == unchanged, "Mode rejection changed project evidence or revision");
    };
    auto air_context = cut_context; air_context["air_run"] = true;
    reject_mode(air_context, next_cut_context, "Air-run prefix qualified a cutting operation");
    auto simulation_context = cut_context; simulation_context["physical"] = false;
    reject_mode(simulation_context, next_cut_context, "Simulation prefix qualified a physical operation");
    auto missing_prior_mode = cut_context; missing_prior_mode.erase("physical");
    reject_mode(missing_prior_mode, next_cut_context, "Legacy prefix without physical mode qualified queue advance");
    auto unknown_prior_mode = cut_context; unknown_prior_mode["air_run"] = "unknown";
    reject_mode(unknown_prior_mode, next_cut_context, "Unknown prefix Air run mode qualified queue advance");
    auto missing_next_mode = next_cut_context; missing_next_mode.erase("air_run");
    reject_mode(cut_context, missing_next_mode, "Queue advance accepted a missing requested Air run mode");
    auto unknown_next_mode = next_cut_context; unknown_next_mode["physical"] = 1;
    reject_mode(cut_context, unknown_next_mode, "Queue advance accepted a nonboolean requested physical mode");

    begin_operation(p, 1, path, back.context);
    finish_operation(p, 1, true, {{"stop_confirmed", true}});
    const auto complete = p;
    save_project(path, complete);
    check(load_project(path).to_json() == complete.to_json(), "Completed evidence failed round trip");
    auto edit = complete; edit.title = "Renamed guitar";
    edit = reconcile_edit(complete, edit);
    check(edit.operations[0].status == OperationStatus::Complete &&
          edit.operations[1].status == OperationStatus::Complete,
          "Project title unnecessarily invalidated physical work");
    edit = complete; edit.setups[1].reference_origin[0] = 2;
    edit = reconcile_edit(complete, edit);
    check(edit.operations[0].status == OperationStatus::Complete &&
          edit.operations[1].status == OperationStatus::NeedsReview,
          "Back origin edit did not isolate affected completion");
    check(edit.operations[1].recovery == complete.operations[1].recovery,
          "Invalidation discarded recovery evidence");
    edit = complete; edit.operations[0].tool = 9; edit = reconcile_edit(complete, edit);
    check(edit.operations[0].status == OperationStatus::NeedsReview &&
          edit.operations[1].status == OperationStatus::NeedsReview,
          "Upstream tool change retained downstream completion");
    edit = complete; std::swap(edit.operations[0], edit.operations[1]);
    edit = reconcile_edit(complete, edit);
    check(edit.operations[0].status == OperationStatus::NeedsReview &&
          edit.operations[1].status == OperationStatus::NeedsReview,
          "Queue reorder retained incompatible completion");
    edit = complete; edit.stock.thickness = 41; edit = reconcile_edit(complete, edit);
    check(edit.operations[0].status == OperationStatus::NeedsReview &&
          edit.operations[1].status == OperationStatus::NeedsReview,
          "Stock thickness change retained completion");
    edit = complete; edit.operations[0].fixture = "G55";
    rejects([&] { save_project(path, edit); }, "Changed completed context saved without review");
    rejects([&] { save_project(path, complete, complete.revision - 1); }, "Stale writer overwrote project");
    auto other = make_project();
    rejects([&] { save_project(path, other); }, "Different project silently overwrote destination");
    const auto prior_record = persistence::read_json(path);
    HANDLE locked = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING,
                                FILE_ATTRIBUTE_NORMAL, nullptr);
    check(locked != INVALID_HANDLE_VALUE, "Cannot lock atomic publication fixture");
    rejects([&] { save_project(path, complete); }, "Atomic replace failure was ignored");
    CloseHandle(locked);
    check(persistence::read_json(path) == prior_record, "Failed save damaged prior project");
    auto damaged = prior_record; damaged["project"]["title"] = "Corrupted";
    const auto damaged_path = root / "damaged.project";
    persistence::durable_json(damaged_path, damaged);
    rejects([&] { load_project(damaged_path); }, "Corrupt checksum was accepted");
    rejects([&] { save_project(damaged_path, complete); }, "Corrupted project was silently replaced");
    auto bad = p.to_json(); bad["schema"] = 2;
    rejects([&] { Project::from_json(bad); }, "Future schema accepted");
    bad = p.to_json(); bad["stop_between_operations"] = false;
    rejects([&] { Project::from_json(bad); }, "Automatic queue policy accepted");
    bad = p.to_json(); bad["operations"][0]["source"]["bytes"] = -1;
    rejects([&] { Project::from_json(bad); }, "Negative source size accepted");
    bad = p.to_json(); bad["operations"][0]["tool"] = -1;
    rejects([&] { Project::from_json(bad); }, "Negative tool number accepted");
    bad = p.to_json(); bad["operations"][0]["recovery"]["automatic_resume"] = true;
    rejects([&] { Project::from_json(bad); }, "Automatic restart record accepted");
    bad = p.to_json(); bad["operations"][0]["source"]["path"] = std::string(4097, 'a');
    rejects([&] { Project::from_json(bad); }, "Overlong source path accepted");
    bad = p.to_json(); bad["operations"][0]["notes"] = std::string(16385, 'a');
    rejects([&] { Project::from_json(bad); }, "Overlong operation notes accepted");
    bad = p.to_json(); bad["operations"][1]["id"] = bad["operations"][0]["id"];
    rejects([&] { Project::from_json(bad); }, "Duplicate operation identities accepted");
    bad = p.to_json(); bad["stock"]["thickness"] = std::numeric_limits<double>::infinity();
    rejects([&] { Project::from_json(bad); }, "Infinite stock thickness accepted");
    bad = p.to_json(); Json nested = Json::object();
    for (unsigned i = 0; i < 20; ++i) nested = {{"child", nested}};
    bad["operations"][0]["context"] = nested;
    rejects([&] { Project::from_json(bad); }, "Excessive context nesting accepted");
    persistence::durable_bytes(source, "G21 G90\nG1 X99 F200\nM30\n");
    check(!source_blocker(front.source, path).empty(), "Same-size source modification went undetected");
    check(!operation_blockers(complete, 1, path).empty(), "Changed upstream source left queue ready");
    auto external_change = load_project(path);
    check(external_change.operations[0].status == OperationStatus::NeedsReview &&
          external_change.operations[1].status == OperationStatus::NeedsReview,
          "Reopen retained completion assumptions after external source changes");
    fs::remove(source);
    check(!source_blocker(front.source, path).empty(), "Missing source went undetected");
    check(load_project(path).operations[0].recovery == complete.operations[0].recovery,
          "Missing external file discarded durable recovery evidence");
    Stock stock{100, 200, 40}; Flip flip{FlipAxis::Y, {50, 100}};
    check(same(flip_point({10, 20, -3}, stock, flip), {90, 20, -37}),
          "Y flip ignored pivot or stock thickness");
    check(same(flip_point({10, 20, -40}, stock, flip), {90, 20, 0}),
          "Back stock surface did not become top");
    const Vec3 original{17, 28, -11};
    check(same(flip_point(flip_point(original, stock, flip), stock, flip), original),
          "Physical flip was not involutive");
    flip.axis = FlipAxis::X;
    check(same(flip_point({10, 20, -3}, stock, flip), {10, 180, -37}), "X flip failed");
    Setup sf{"front", "Front", Side::Front, {10, 20, 0}},
          sb{"back", "Back", Side::Back, {5, 6, 0}};
    flip.axis = FlipAxis::Y;
    check(same(overlay_point({0, 0, 0}, sf, sb, stock, flip), {85, 14, -40}),
          "Overlay failed physical flip with distinct work origins");
    check(same(overlay_point(overlay_point(original, sf, sb, stock, flip), sb, sf, stock, flip),
               original), "Overlay round trip failed");
    check(same(overlay_point(original, sf, sf, stock, flip), original), "Same setup moved overlay");
    check(complete.operations[0].source.sha256 == front.source.sha256,
          "Overlay modified execution source identity");
    const Json binding = {{"generation", 3}, {"reference", Vec3{1, 2, 3}}};
    const auto route = tool_change_route({10, 20, -5}, {100, 200}, 10, binding);
    const auto departure = tool_change_departure(route);
    check(departure.size() == 2 && same(departure[0], {10, 20, 10}) &&
          same(departure[1], {100, 200, 10}), "Tool change did not lift before XY park");
    const auto xy = tool_change_return_xy(route, {100, 200, 30}, binding);
    check(same(xy.back(), {10, 20, 30}), "Return XY lowered an already-higher cutter");
    rejects([&] { tool_change_lower_z(route, xy.back(), false, binding); },
            "Lowering permitted without re-established tool Z");
    rejects([&] { tool_change_lower_z(route, {11, 20, 30}, true, binding); },
            "Lowering permitted before XY return");
    check(same(tool_change_lower_z(route, xy.back(), true, binding), {10, 20, -5}),
          "Explicit guarded Z return is incorrect");
    auto new_binding = binding; new_binding["generation"] = 4;
    rejects([&] { tool_change_return_xy(route, {100, 200, 30}, new_binding); },
            "Stale session allowed saved toolchange return");
    rejects([&] { tool_change_route({10, 20, 5}, {100, 200}, 0, binding); },
            "Toolchange clearance below departure was accepted");
    std::cout << checks << " project checks passed; atomic records, queue/context invalidation, "
                 "physical-flip overlays, toolchange legs; no hardware\n";
    return 0;
  } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
