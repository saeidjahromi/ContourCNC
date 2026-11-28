#include <contour/service.hpp>
#include <contour/planner/engine_client.hpp>
#include <contour/planner/jog_stream.hpp>
#include <contour/programs/restart.hpp>
#include <contour/service/probing.hpp>
#include <contour/service/run_progress.hpp>
#include <contour/projects.hpp>
#include <contour/planner/pin_holes.hpp>
#include <contour/surfacing.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <contour/platform/processes.hpp>
#include <contour/platform/scheduling.hpp>
#include <contour/platform/wake.hpp>
#include <QFile>
#include <QString>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <unordered_map>
#include <sstream>
#include <string_view>
#include <condition_variable>
#include <deque>
#include <future>
#include <optional>

namespace contour::service {
using namespace domain;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
namespace fs = std::filesystem;
namespace {
struct Stopped : std::runtime_error {
  using std::runtime_error::runtime_error;
};
// The controller answered but reported a fault or stop (for example its watchdog state 101). The
// link itself still works, unlike a failed status read.
struct ControllerFault : std::runtime_error {
  using std::runtime_error::runtime_error;
};
// The PoKeys bridge's code for "the controller reported a fault or left RUNNING" (PKC_FAULT).
constexpr int controller_stop_code = -1005;
using platform::Wake;
std::int64_t millis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch())
      .count();
}
std::uint64_t micros() {
  return std::uint64_t(
      std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch())
          .count());
}
std::string read_source(const fs::path &path) {
  if (!fs::exists(path) || fs::file_size(path) > programs::maximum_source_bytes)
    throw std::runtime_error("Program file missing or larger than 32 MiB");
  QFile f(QString::fromStdWString(path.wstring()));
  if (!f.open(QIODevice::ReadOnly))
    throw std::runtime_error("Cannot open program");
  return f.readAll().toStdString();
}
std::string point_code(const Vec3 &p, double feed) {
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s.precision(17);
  s << "G21G90G94\nG1X" << p[0] << "Y" << p[1] << "Z" << p[2] << "F" << feed << "\nM2\n";
  return s.str();
}
bool starts_operation(const std::string &a) {
  return a == "run" || a == "mdi" || a == "jog" || a == "go_zero" || a == "probe" ||
         a == "toolchange_park" || a == "toolchange_return_xy" || a == "toolchange_return_z";
}
bool coordinate_configuration_changed(const MachineConfig &a, const MachineConfig &b) {
  return a.device_serial != b.device_serial || a.steps_per_mm != b.steps_per_mm ||
         a.enabled_axes != b.enabled_axes ||
         a.hardware.value("axes", 3u) != b.hardware.value("axes", 3u) ||
         a.hardware.value("controlled_axes_mask", 7u) != b.hardware.value("controlled_axes_mask", 7u) ||
         a.hardware.value("direction_invert_mask", 0u) != b.hardware.value("direction_invert_mask", 0u);
}
std::string route_code(const std::vector<Vec3> &points, double feed) {
  if (!std::isfinite(feed) || feed <= 0 || feed > 100000)
    throw std::runtime_error("Tool-change feed must be positive and finite");
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out.precision(17);
  out << "G21G90G94\n";
  for (const auto &point : points) {
    for (double value : point)
      if (!std::isfinite(value))
        throw std::runtime_error("Tool-change position must be finite");
    out << "G1X" << point[0] << "Y" << point[1] << "Z" << point[2] << "F" << feed << "\n";
  }
  out << "M2\n";
  return out.str();
}
bool urgent(const std::string &a) {
  return a == "stop" || a == "shutdown" || a == "jog_release" || a == "spindle_off";
}
// Receipts only answer a reconnecting client within one service run, and job copies back
// the recovery records. Older ones just accumulate. This never touches settings, Home,
// offsets, projects or the operator's own G-code files.
void prune_history(const fs::path &root) {
  std::error_code ec;
  using Aged = std::pair<fs::file_time_type, fs::path>;
  auto newest_first = [](const Aged &a, const Aged &b) { return a.first > b.first; };
  std::vector<Aged> boots;
  if (fs::is_directory(root / "receipts", ec))
    for (const auto &entry : fs::directory_iterator(root / "receipts", ec)) {
      std::error_code item;
      if (entry.is_directory(item))
        boots.emplace_back(entry.last_write_time(item), entry.path());
    }
  std::sort(boots.begin(), boots.end(), newest_first);
  for (std::size_t i = 8; i < boots.size(); ++i)
    fs::remove_all(boots[i].second, ec);
  std::set<std::wstring> referenced;
  for (const auto &folder : {root, root / "simulation"})
    for (const char *name : {"recovery.json", "recovery.previous.json", "last-program.json",
                             "last-program.previous.json", "dirty.json"}) {
      try {
        const auto record = persistence::read_json(folder / name);
        for (const auto &candidate : {record, record.is_object() ? record.value("operation", Json::object())
                                                                 : Json::object()}) {
          const auto path = candidate.is_object() ? candidate.value("source_path", std::string{})
                                                  : std::string{};
          if (!path.empty())
            referenced.insert(path_from_utf8(path).filename().wstring());
        }
      } catch (...) {
        return; // An unreadable recovery record: keep every job copy.
      }
    }
  std::vector<Aged> jobs;
  if (fs::is_directory(root / "jobs", ec))
    for (const auto &entry : fs::directory_iterator(root / "jobs", ec)) {
      std::error_code item;
      if (entry.is_regular_file(item) && entry.path().extension() == ".nc")
        jobs.emplace_back(entry.last_write_time(item), entry.path());
    }
  std::sort(jobs.begin(), jobs.end(), newest_first);
  const auto now = fs::file_time_type::clock::now();
  for (std::size_t i = 100; i < jobs.size(); ++i)
    if (now - jobs[i].first > std::chrono::hours(24 * 30) &&
        !referenced.contains(jobs[i].second.filename().wstring()))
      fs::remove(jobs[i].second, ec);
}
} // namespace
struct Core::Impl {
  Options options;
  Sink sink;
  std::thread worker;
  std::atomic<bool> quitting{}, parent_dead{}, done{};
  std::atomic<std::int64_t> heartbeat_ms{millis()};
  // Only the companion's one-way Stop sets this admission fence. It does not
  // alter trajectory planning, buffering, controller polling or step timing.
  std::atomic<std::uint64_t> companion_stop_fence{};
  Wake wake;
  ipc::Mailbox mailbox;
  persistence::ExclusiveLease profile_lease;
  std::unique_ptr<persistence::ExclusiveLease> device_lease;
  persistence::Store store;
  std::unique_ptr<persistence::Store> reference_store;
  Json controller_identity = Json::object();
  Json cached_diagnostics = Json::object();
  Json cached_controller_status = Json::object(), cached_inputs = Json::object();
  Json reference_restore = Json::object(), toolchange = Json::object();
  Json project_status = Json::object();
  Json pin_status = Json::object();
  std::string running_pin_id, running_pin_token;
  std::string running_surface_hash, running_surface_token;
  std::optional<projects::Project> running_project;
  fs::path running_project_path;
  std::size_t running_project_index{};
  bool running_project_full_run{};
  Json diagnostic_events = Json::array();
  Clock::time_point inputs_at{};
  Clock::time_point diagnostics_at{};
  MachineConfig config;
  MachineState state;
  std::unique_ptr<controllers::Controller> controller;
  // When the service accepted the release of the current jog (0: not released yet).
  std::uint64_t jog_release_accepted_us{};
  bool physical{}, abort{}, paused{}, jogging{}, jog_lease{}, jog_released{}, submitted{},
      run_air{}, spindle_interrupted{}, probe_active{}, cleanup_attempted{}, activation_ready{},
      spindle_off_known{};
  // Controller counters read when this connection opened, and whether any motion was started
  // on it since. A stop with no motion and unchanged counters is a clean stop (1.12.0): closing
  // the app straight after connecting must not turn a kept Home into "check the position".
  std::array<std::int32_t, 8> connect_all_counts{};
  bool motion_since_connect{};
  // Set when a running spindle is kept for this plan, until its first moving frame.
  bool spindle_kept_until_motion{};
  // When the spindle was last started (manual start or a program's spindle start). A kept
  // spindle still waits out the rest of its spin-up time from then.
  Clock::time_point spindle_started{};
  planner::Action next_action{planner::Action::Pull};
  Counts3 accepted_counts{}, raw_offset{};
  std::array<std::int32_t, 8> inactive{};
  std::uint32_t output_flags{};
  double output_rpm{};
  std::uint64_t last_manual_spindle_off{}, manual_spindle_off_generation{};
  Clock::time_point last_poll{}, last_report{}, jog_deadline{}, spindle_off_until{};
  Vec3 jog_vector{}, next_jog_vector{};
  bool vector_change{};
  std::uint64_t jog_input_generation{};
  std::shared_ptr<planner::PlanArtifact> active_plan;
  std::uint64_t next_operation{}, snapshot_revision{};
  std::uint64_t run_command{};
  bool has_recovery{}, operation_started{};
  std::string operation_kind{"none"}, operation_origin;
  Json probe_progress = Json::object();
  RunProgress run_progress;
  Json recovery_status = Json::object();
  Clock::time_point progress_saved_at{}, spindle_wait_until{};
  std::atomic<bool> progress_write_pending{};
  bool resume_preparing{}, progress_drained{};
  std::uint32_t programmed_spindle_flags{};
  double programmed_spindle_rpm{};
  double future_spindle_wait{};
  // Fixed-size host timing history. No allocations, files or extra controller
  // requests on this recording path; serialize only after an operation ends.
  struct TimingRow {
    const char *stage{};
    std::uint64_t begin{}, end{}, horizon{};
    std::uint32_t line{}, frames{};
    std::int64_t accepted{-1}, heartbeat_age_ms{};
    int planner_action{-1};
    unsigned planner_flags{}, nonzero_frames{};
  };
  std::array<TimingRow, 512> timing_rows{};
  std::uint64_t timing_total{}, timing_operation{}, timing_started{}, timing_first_submit{},
      timing_client_request{}, timing_service_accept{}, timing_release{}, timing_max_submit{},
      timing_max_planner{}, timing_max_status{};
  // Host responsiveness evidence (observation only). The PoKeys stops itself after 300 ms
  // without contact and holds at most 128 ms of motion, so the longest time between two
  // control passes of this thread while motion is enabled, and the smallest queued-motion
  // estimate seen before a submission, show how close a run came to either.
  std::uint64_t pass_at_us{}, pause_operation_us{}, pause_session_us{};
  std::uint64_t margin_operation_us{UINT64_MAX}, margin_session_us{UINT64_MAX};
  void note_pass() noexcept {
    const auto now = micros();
    if (state.armed && pass_at_us) {
      const auto gap = now - pass_at_us;
      pause_operation_us = std::max(pause_operation_us, gap);
      pause_session_us = std::max(pause_session_us, gap);
    }
    pass_at_us = state.armed ? now : 0;
  }
  void note_margin(std::uint64_t horizon_us) noexcept {
    margin_operation_us = std::min(margin_operation_us, horizon_us);
    margin_session_us = std::min(margin_session_us, horizon_us);
  }
  Json latency() const {
    auto ms = [](std::uint64_t us) { return std::round(double(us) / 100.) / 10.; };
    auto margin = [&](std::uint64_t us) { return us == UINT64_MAX ? Json() : Json(ms(us)); };
    return {{"watchdog_ms", physical ? Json(300) : Json()},
            {"operation", state.operation},
            {"longest_pause_ms", ms(pause_operation_us)},
            {"longest_pause_session_ms", ms(pause_session_us)},
            {"smallest_buffer_ms", margin(margin_operation_us)},
            {"smallest_buffer_session_ms", margin(margin_session_us)},
            {"high_priority", options.high_priority_requested},
            {"memory_floor", options.memory_floor_requested}};
  }
  void timing_add(const char *stage, std::uint64_t begin, std::uint64_t horizon = 0,
                  unsigned frames = 0, std::int64_t accepted = -1, int planner_action = -1,
                  unsigned planner_flags = 0, unsigned nonzero_frames = 0) noexcept {
    if (!timing_operation || timing_operation != state.operation)
      return;
    const auto end = micros();
    timing_rows[timing_total++ % timing_rows.size()] = {
        stage,      begin,  end,      horizon,
        state.line, frames, accepted, std::max<std::int64_t>(0, millis() - heartbeat_ms.load()),
        planner_action, planner_flags, nonzero_frames};
    const auto elapsed = end - begin;
    if (std::string_view(stage) == "submit") {
      if (!timing_first_submit)
        timing_first_submit = begin;
      timing_max_submit = std::max(timing_max_submit, elapsed);
    } else if (std::string_view(stage) == "planner")
      timing_max_planner = std::max(timing_max_planner, elapsed);
    else if (std::string_view(stage) == "status")
      timing_max_status = std::max(timing_max_status, elapsed);
  }
  struct TimingScope {
    Impl &owner;
    const char *stage;
    std::uint64_t begin{micros()}, horizon{};
    unsigned frames{};
    std::int64_t accepted{-1};
    int planner_action{-1};
    unsigned planner_flags{}, nonzero_frames{};
    ~TimingScope() { owner.timing_add(stage, begin, horizon, frames, accepted,
                                    planner_action, planner_flags, nonzero_frames); }
  };
  void timing_begin(const ipc::Envelope &e) {
    timing_operation = e.command;
    pause_operation_us = 0;
    margin_operation_us = UINT64_MAX;
    timing_total = timing_first_submit = timing_release = 0;
    timing_max_submit = timing_max_planner = timing_max_status = 0;
    timing_started = micros();
    const auto request = e.body.find("client_monotonic_us");
    timing_client_request = request != e.body.end() && request->is_number_unsigned()
                                ? request->get<std::uint64_t>()
                                : 0;
    timing_service_accept = e.accepted_monotonic_us;
  }
  Json queue_timing(const std::string &outcome, const std::string &message) {
    const auto finished = micros();
    auto path =
        store.root() / "timing" / (state.boot + "-" + std::to_string(timing_operation) + ".json");
    Json report = {{"version", 1},
                   {"boot", state.boot},
                   {"operation", timing_operation},
                   {"physical", physical},
                   {"kind", operation_kind},
                   {"outcome", outcome},
                   {"message", message},
                   {"fault", state.fault},
                   {"stop_confirmed", state.stop_confirmed},
                   {"recorded", utc_now()},
                   {"clock", "Windows steady_clock microseconds; host observations only"},
                   {"client_request_us", timing_client_request},
                   {"service_accept_us", timing_service_accept},
                   {"operation_start_us", timing_started},
                   {"first_submit_us", timing_first_submit},
                   {"jog_release_us", timing_release},
                   {"finished_us", finished},
                   {"max_submit_us", timing_max_submit},
                   {"max_planner_us", timing_max_planner},
                   {"max_status_us", timing_max_status},
                   {"latency", latency()},
                   {"events_total", timing_total},
                   {"events_retained", std::min<std::uint64_t>(timing_total, timing_rows.size())},
                   {"source_line_is_submitted_not_physical", true},
                   {"buffer_horizon_is_host_estimate", true},
                   {"device", controller_identity},
                   {"buffer", cached_diagnostics}};
    if (timing_client_request && timing_service_accept >= timing_client_request)
      report["client_to_service_us"] = timing_service_accept - timing_client_request;
    if (timing_service_accept && timing_started >= timing_service_accept)
      report["service_to_operation_us"] = timing_started - timing_service_accept;
    const auto rows = timing_rows;
    const auto total = timing_total;
    timing_operation = 0;
    {
      std::lock_guard lock(storage_mutex);
      if (storage_queue.size() >= 272)
        return {{"queued", false}, {"reason", "Diagnostic storage queue full"}};
      storage_queue.push_back([path, report = std::move(report), rows, total]() mutable {
        try {
          auto events = Json::array();
          const auto first = total > rows.size() ? total - rows.size() : 0;
          for (auto i = first; i < total; ++i) {
            const auto &row = rows[i % rows.size()];
            events.push_back({{"stage", row.stage},
                              {"begin_us", row.begin},
                              {"elapsed_us", row.end - row.begin},
                              {"horizon_before_us", row.horizon},
                              {"submitted_line", row.line},
                              {"requested_frames", row.frames},
                              {"accepted_frames", row.accepted},
                              {"heartbeat_age_ms", row.heartbeat_age_ms},
                              {"planner_request_action", row.planner_action},
                              {"planner_reply_flags", row.planner_flags},
                              {"nonzero_frames", row.nonzero_frames}});
          }
          report["events"] = std::move(events);
          persistence::durable_json(path, report);
          if (report.at("outcome") == "Rejected" || report.at("outcome") == "Indeterminate" ||
              !report.at("fault").get<std::string>().empty())
            persistence::durable_json(path.parent_path() / "last-failure.json", report);
          // Diagnostic traces are a bounded rolling history, separate from
          // required recovery records. A logging failure must not block motion.
          std::vector<fs::directory_entry> files;
          for (const auto &entry : fs::directory_iterator(path.parent_path()))
            if (entry.is_regular_file() && entry.path().extension() == ".json" &&
                entry.path().filename() != "last-failure.json")
              files.push_back(entry);
          std::sort(files.begin(), files.end(), [](const auto &a, const auto &b) {
            return a.last_write_time() > b.last_write_time();
          });
          for (std::size_t i = 32; i < files.size(); ++i)
            fs::remove(files[i].path());
        } catch (...) {
          platform::debug_output("ContourCNC: optional timing trace could not be saved\n");
        }
      });
    }
    storage_ready.notify_one();
    return {{"queued", true}, {"path", path_to_utf8(path)}};
  }
  std::vector<ipc::Envelope> deferred_stop, deferred_controls;
  std::deque<ipc::Envelope> transitions;
  struct Reservation {
    std::uint64_t command{}, generation{}, base{};
    bool cancelled{}, step{}, activated{};
    std::deque<ipc::Envelope> early;
  };
  std::mutex activation_mutex;
  std::optional<Reservation> reservation;
  mutable std::mutex snapshot_mutex;
  Json cached = Json::object();
  std::mutex ledger_mutex;
  std::map<std::uint64_t, Json> ledger;
  std::set<std::uint64_t> pending, seen, durable, acknowledged;
  std::uint64_t high_water{};
  std::atomic<bool> persistence_failed{};
  std::mutex storage_mutex;
  std::condition_variable storage_ready;
  std::deque<std::function<void()>> storage_queue;
  std::thread storage_worker;
  bool storage_quit{};
  Impl(Options o, Sink s)
      : options(std::move(o)), sink(std::move(s)), profile_lease(options.data),
        store(options.data) {
    if (!options.legacy.empty() && !fs::exists(store.root() / "machine.json"))
      store.import_legacy(options.legacy);
    planner::prune_plan_cache(store.root() / "plans");
    planner::prune_plan_cache(store.root() / "preview");
    config = store.load_config();
    const auto saved_job = store.recovery();
    has_recovery = !saved_job.is_null();
    if (has_recovery) set_recovery_status(saved_job);
    publish();
    storage_queue.push_back([root = store.root()] {
      try {
        prune_history(root);
      } catch (...) {
        platform::debug_output("ContourCNC: optional history cleanup failed\n");
      }
    });
    storage_worker = std::thread([this] {
      for (;;) {
        std::function<void()> task;
        {
          std::unique_lock lock(storage_mutex);
          storage_ready.wait(lock, [&] { return storage_quit || !storage_queue.empty(); });
          if (storage_queue.empty()) {
            if (storage_quit)
              break;
            continue;
          }
          task = std::move(storage_queue.front());
          storage_queue.pop_front();
        }
        try {
          task();
        } catch (...) {
          persistence_failed = true;
        }
      }
    });
  }
  ~Impl() {
    if (storage_worker.joinable()) {
      {
        std::lock_guard lock(storage_mutex);
        storage_quit = true;
      }
      storage_ready.notify_all();
      storage_worker.join();
    }
  }
  void durability(std::function<void()> operation, bool cancel_after = true,
                  bool service_controller = true) {
    auto completion = std::make_shared<std::promise<void>>();
    auto ready = completion->get_future();
    {
      std::lock_guard lock(storage_mutex);
      if (storage_queue.size() >= 272)
        throw std::runtime_error("Storage queue is full");
      storage_queue.push_back([operation = std::move(operation), completion] {
        try {
          operation();
          completion->set_value();
        } catch (...) {
          completion->set_exception(std::current_exception());
        }
      });
    }
    storage_ready.notify_one();
    std::exception_ptr servicing_error;
    while (ready.wait_for(0ms) != std::future_status::ready) {
      try {
        controls();
        if (service_controller && !servicing_error)
          refresh();
      } catch (...) {
        if (!servicing_error)
          servicing_error = std::current_exception();
        abort = true;
      }
      if (abort && controller && !cleanup_attempted) {
        cleanup_attempted = true;
        try {
          controller->stop();
        } catch (...) {
          state.stop_confirmed = false;
        }
        state.armed = false;
      }
      wake.wait(5000us);
    }
    ready.get();
    if (servicing_error)
      std::rethrow_exception(servicing_error);
    if (cancel_after)
      check();
  }
  controllers::Diagnostics diagnostics() {
    auto value = controller->diagnostics();
    cached_diagnostics = {{"estimated_horizon_us", value.horizon_us},
                          {"queue_occupancy_known", false},
                          {"queue_occupancy", nullptr},
                          {"capacity_slots", value.capacity},
                          {"accepted_slots", value.accepted_slots},
                          {"submitted_batches", value.submitted_batches},
                          {"motion_ack_uncertain", value.uncertain},
                          {"stop_confirmed", value.stop_confirmed},
                          {"detail", value.details}};
    diagnostics_at = Clock::now();
    return value;
  }
  ipc::Envelope envelope(ipc::Kind kind, std::uint64_t command, Json body) const {
    return {kind, state.boot, state.generation, state.operation, command, std::move(body)};
  }
  void result(const ipc::Envelope &e, const std::string &status, const std::string &message = {},
              Json details = Json::object()) {
    if (status != "Accepted" && starts_operation(e.body.value("action", std::string{})) &&
        e.command == timing_operation) {
      try {
        details["timing_trace"] = queue_timing(status, message);
      } catch (...) {
        timing_operation = 0;
        platform::debug_output("ContourCNC: optional timing enqueue failed; preserving result\n");
      }
    }
    if (e.accepted_monotonic_us && e.owner_dispatch_monotonic_us >= e.accepted_monotonic_us)
      details["dispatch_timing"] = {
          {"accepted_monotonic_us", e.accepted_monotonic_us},
          {"owner_dispatch_monotonic_us", e.owner_dispatch_monotonic_us},
          {"accepted_to_dispatch_us", e.owner_dispatch_monotonic_us - e.accepted_monotonic_us},
          {"includes_sdk_acknowledgement", false}};
    Json body = {{"status", status},
                 {"action", e.body.value("action", std::string{})},
                 {"message", message},
                 {"details", std::move(details)}};
    bool transient = e.body.value("action", std::string{}) == "feed" ||
                     e.body.value("action", std::string{}) == "jog_intent" ||
                     e.body.value("action", std::string{}) == "probe_input" ||
                     e.body.value("action", std::string{}) == "activate";
    if (!transient && status != "Accepted") {
      diagnostic_events.push_back({{"time", utc_now()}, {"action", e.body.value("action", "")},
          {"status", status}, {"message", message.substr(0, 1024)},
          {"operation", state.operation}, {"submitted_line", state.line}});
      if (diagnostic_events.size() > 32)
        diagnostic_events.erase(diagnostic_events.begin());
      // Terminal results run on the owner thread. Their target identity
      // remains unchanged; this separate session lets the next command be
      // addressed correctly even when telemetry is still in another pipe.
      publish();
      Json session = {{"boot", state.boot},
                      {"generation", state.generation},
                      {"operation", state.operation},
                      {"snapshot_revision", snapshot_revision}};
      body["session"] = session;
      if (body.dump().size() > 16 * 1024)
        body = {{"status", "Indeterminate"},
                {"action", e.body.value("action", std::string{})},
                {"message", "Terminal detail exceeds retention bound"},
                {"session", std::move(session)}};
      {
        std::lock_guard lock(ledger_mutex);
        pending.erase(e.command);
        ledger[e.command] = body;
      }
      {
        std::lock_guard lock(storage_mutex);
        if (storage_queue.size() >= 272)
          persistence_failed = true;
        else
          storage_queue.push_back([this, id = e.command, body, boot = state.boot] {
            store.receipt(boot, id, body);
            std::lock_guard lock(ledger_mutex);
            durable.insert(id);
            if (acknowledged.erase(id)) {
              ledger.erase(id);
              durable.erase(id);
            }
          });
      }
      storage_ready.notify_one();
    }
    sink({ipc::Kind::Result, boot_id(), e.generation,
          starts_operation(e.body.value("action", std::string{})) ? e.command : e.operation,
          e.command, std::move(body)});
  }
  void publish() {
    save_progress_if_due();
    auto j = state.json(config);
    j["snapshot_revision"] = ++snapshot_revision;
    j["config"] = config.to_json();
    j["physical"] = physical;
    j["inherited_kill_job"] = options.inherited_kill_job;
    if (controller) {
      j["capabilities"] = controller->capabilities().json();
      j["capabilities"]["identity"] = controller_identity;
    }
    j["controller_identity"] = controller_identity;
    j["controller_status"] = cached_controller_status;
    if (last_poll != Clock::time_point{})
      j["controller_status"]["sample_age_ms"] =
          std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - last_poll).count();
    j["reference_restore"] = reference_restore;
    j["toolchange"] = toolchange;
    j["project"] = project_status;
    j["pin_holes"] = pin_status;
    j["diagnostics"] = {{"inputs", cached_inputs}, {"events", diagnostic_events},
                        {"input_sampling", "Explicit scan while disabled; cached during motion"},
                        {"measured_spindle_rpm", nullptr}};
    if (inputs_at != Clock::time_point{})
      j["diagnostics"]["input_sample_age_ms"] =
          std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - inputs_at).count();
    j["diagnostics"]["inputs_live"] = false;
    j["diagnostics"]["service_high_qos_requested"] = options.high_qos_requested;
    j["spindle_measured_rpm"] = nullptr;
    j["buffer"] = cached_diagnostics;
    j["latency"] = latency();
    if (diagnostics_at != Clock::time_point{})
      j["buffer"]["sample_age_us"] =
          std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - diagnostics_at)
              .count();
    j["run_blocker"] = state.blocker(config, true);
    if (operation_kind == "probe")
      j["probe"] = probe_progress;
    j["recoverable"] = has_recovery;
    // Lets the console tell a jog from a program: a jog must not flash Cycle Start and Pause.
    j["operation_kind"] = operation_kind;
    j["recovery_status"] = recovery_status;
    j["run_timing"] = operation_kind == "program" ? run_progress.timing(state.feed_override,
        automatic_wait_remaining()) : Json::object();
    j["progress"] = operation_kind == "program" ? run_progress.progress(config, progress_drained) : Json::object();
    j["resume_spindle"] = {{"air_run", run_air},
        {"programmed_rpm", (programmed_spindle_flags & 1) ? programmed_spindle_rpm : 0.},
        {"commanded_rpm", state.spindle_rpm},
        {"direction", (programmed_spindle_flags & 1) ? ((programmed_spindle_flags & 2) ? -1 : 1) : 0},
        {"spindle_required", bool(programmed_spindle_flags & 1)}, {"interrupted", spindle_interrupted}};
    {
      std::lock_guard l(snapshot_mutex);
      cached = j;
    }
    sink(envelope(ipc::Kind::Telemetry, 0, std::move(j)));
    last_report = Clock::now();
  }
  void refresh(bool force = false) {
    if (!controller || !state.connected)
      return;
    auto now = Clock::now();
    if (force || now - last_poll >= 40ms) {
      TimingScope timing{*this, "status"};
      auto s = [&] {
        try {
          return controller->status();
        } catch (const controllers::ControllerStopped &stopped) {
          throw ControllerFault(stopped.what());
        }
      }();
      cached_controller_status = s.details;
      cached_controller_status["raw_counts"] = s.all_counts;
      cached_controller_status["connected"] = s.connected;
      cached_controller_status["fault"] = s.fault;
      cached_controller_status["stop_confirmed"] = s.stop_confirmed;
      state.connected = s.connected;
      state.armed = s.armed;
      if (!s.connected)
        throw std::runtime_error("Controller connection was lost");
      state.coordinates.observe(s.counts, config);
      if (s.fault) {
        // A fault ends whatever runs. When the controller itself reported the stop (its watchdog
        // state 101, "PoKeys reported a fault"), the link works: once everything is stopped and
        // the fault is shown, the connection stays and Reset clears the stop. Any other latched
        // fault (a lost reply, an uncertain settings write) still needs Disconnect and Connect.
        const bool controller_stop =
            controller->diagnostics().details.value("fault_code", 0) == controller_stop_code;
        if (!controller_stop)
          throw std::runtime_error("Controller reported a fault");
        if (state.armed || moving(state.phase) || state.phase == Phase::Held || state.fault.empty())
          throw ControllerFault("Controller reported a fault");
      }
      if (!s.pending && !s.streaming && !cached_diagnostics.empty())
        cached_diagnostics["estimated_horizon_us"] = 0;
      last_poll = now;
    }
    if (now - last_report >= 40ms)
      publish();
  }
  bool current(const ipc::Envelope &e) const {
    return e.boot == state.boot && e.generation == state.generation &&
           e.operation == state.operation;
  }
  std::string resume_guard_error(const Json &request) const {
    const auto guard = request.value("spindle_guard", std::string{});
    if (guard.empty()) {
      if (spindle_interrupted) return "Spindle was switched off; review spindle before resuming";
      return physical ? "Confirm the spindle condition in Cycle Start before resuming" : "";
    }
    if (run_air)
      return guard == "air_run" ? "" : "Air run keeps the spindle OFF; confirm an air-run resume";
    if (guard == "air_run") return "Air run is not active for this cycle";
    if (!(programmed_spindle_flags & 1))
      return guard == "program_off" && state.spindle_rpm == 0. ? "" :
          "The program currently specifies spindle OFF; confirm that resume condition";
    if (guard == "confirm_running")
      return !spindle_interrupted && (output_flags & 1) &&
                     output_flags == programmed_spindle_flags &&
                     std::abs(state.spindle_rpm - programmed_spindle_rpm) < .5
                 ? "" : "The spindle is commanded OFF or at a different speed; select Start spindle and resume";
    if (guard == "start_spindle") {
      if (physical && (!config.hardware.value("spindle_verified", false) ||
          programmed_spindle_rpm > config.hardware.value("spindle_max_rpm", 0.) ||
          ((programmed_spindle_flags & 2) && !config.hardware.value("direction_pin", 0))))
        return "The requested spindle speed/direction exceeds the reviewed configuration";
      return "";
    }
    return "Choose how to confirm the spindle before resuming";
  }
  double spindle_transition_wait(std::uint32_t before, double old_rpm,
                                 std::uint32_t after, double rpm) const {
    if (!physical || run_air || (before == after && old_rpm == rpm)) return 0.;
    const bool reverse = (before & 1) && (after & 1) && ((before & 2) != (after & 2));
    return ((before & 1) && (!(after & 1) || reverse) ? config.hardware.value("spindle_stop_delay", 15.) : 0.) +
           ((after & 1) ? config.hardware.value("spindle_start_delay", 15.) : 0.);
  }
  double automatic_wait_remaining() const {
    const auto now = Clock::now();
    return std::max(0., future_spindle_wait) +
        (now < spindle_wait_until ? std::chrono::duration<double>(spindle_wait_until - now).count() : 0.);
  }
  void set_recovery_status(const Json &record) {
    recovery_status = {{"available", record.value("outcome", std::string{}) != "Complete"},
        {"outcome", record.value("outcome", std::string{})},
        {"recorded", record.value("recorded", std::string{})},
        {"source_path", record.value("source_path", std::string{})},
        {"progress", record.value("progress", Json::object())},
        {"run_timing", record.value("run_timing", Json::object())}};
  }
  void save_progress_if_due(bool force = false) {
    if (operation_kind != "program" || !run_progress.active() || !operation_started ||
        !reference_store) return;
    const auto now = Clock::now();
    if (!force && (now - progress_saved_at < 2s || progress_write_pending.load())) return;
    auto record = operation_record(paused ? "Paused" : "Running");
    const auto destination = reference_store->root();
    set_recovery_status(record);
    progress_saved_at = now;
    if (force) {
      // A verified hold has no queued motion. Commit it before accepting resume.
      durability([destination, record] { persistence::Store(destination).program_progress(record); }, false);
    } else {
      std::lock_guard lock(storage_mutex);
      if (storage_queue.size() >= 256) return;
      progress_write_pending = true;
      storage_queue.push_back([this, destination, record = std::move(record)] {
        try {
          persistence::Store(destination).program_progress(record);
          progress_write_pending = false;
        } catch (...) { progress_write_pending = false; throw; }
      });
      storage_ready.notify_one();
    }
  }
  void advance_controls() {
    if (resume_preparing) return;
    if (next_action == planner::Action::Resume && !paused)
      return;
    while (!transitions.empty()) {
      auto &e = transitions.front();
      auto action = e.body.value("action", std::string{});
      if (action == "pause") {
        if (paused) {
          result(e, "Applied", "Hold established");
          transitions.pop_front();
          continue;
        }
        next_action = planner::Action::Hold;
        if (state.phase != Phase::Planning)
          state.phase = Phase::Holding;
        break;
      }
      const auto guard_error = resume_guard_error(e.body);
      if (!guard_error.empty()) {
        result(e, "Rejected", guard_error);
        transitions.pop_front();
        continue;
      }
      if (paused) {
        next_action = planner::Action::Resume;
        break;
      }
      result(e, "Rejected", "Resume requires a verified pause");
      transitions.pop_front();
    }
  }
  void controls() {
    note_pass();
    if (parent_dead || millis() - heartbeat_ms.load() > 3000) {
      abort = true;
      quitting = true;
    }
    while (auto e = mailbox.control()) {
      if (e->accepted_monotonic_us)
        e->owner_dispatch_monotonic_us = micros();
      auto a = e->body.value("action", std::string{});
      if (a == "jog_release" && current(*e) && timing_operation == state.operation)
        timing_release = micros();
      if (!current(*e)) {
        bool captured = false;
        {
          std::lock_guard lock(activation_mutex);
          if (reservation && reservation->generation == state.generation &&
              reservation->base == state.operation && e->boot == state.boot &&
              e->generation == reservation->generation && e->operation == reservation->command) {
            if (a == "activate") {
              reservation->activated = true;
              captured = true;
            } else if (a == "stop" || a == "shutdown") {
              reservation->cancelled = true;
              abort = true;
              if (a == "shutdown")
                quitting = true;
              deferred_stop.push_back(*e);
              captured = true;
            } else if (a == "feed" || a == "jog_intent") {
              auto it = std::find_if(
                  reservation->early.begin(), reservation->early.end(),
                  [&](const auto &v) { return v.body.value("action", std::string{}) == a; });
              if (it != reservation->early.end())
                *it = *e;
              else if (reservation->early.size() < 16)
                reservation->early.push_back(*e);
              captured = true;
            } else if (reservation->early.size() < 16) {
              reservation->early.push_back(*e);
              captured = true;
            }
          }
        }
        if (!captured && a != "activate")
          result(*e, "Rejected",
                 "Expired controller session/operation or early-control queue full");
        continue;
      }
      if (controller && (a == "pause" || a == "resume" || a == "feed" || a == "jog_intent")) {
        auto reason = capability_blocker(controller->capabilities(), a == "jog_intent" ? "jog" : a);
        if (!reason.empty()) {
          result(*e, "Rejected", reason);
          continue;
        }
      }
      if (a == "activate")
        activation_ready = true;
      else if (a == "stop" || a == "shutdown") {
        abort = true;
        if (a == "shutdown")
          quitting = true;
        deferred_stop.push_back(*e);
      } else if (a == "jog_release") {
        if (jogging && jog_lease) {
          if (!jog_released)
            jog_release_accepted_us = e->accepted_monotonic_us;
          jog_released = true;
          next_action = planner::Action::Hold;
          deferred_controls.push_back(*e);
        } else
          result(*e, "Applied", "No held jog to release");
      } else if (a == "jog_intent") {
        auto g = e->body.value("input_generation", std::uint64_t{});
        if (jogging && jog_lease && !jog_released && g == jog_input_generation &&
            Clock::now() < jog_deadline) {
          jog_deadline = Clock::now() + 250ms;
          auto v = as_vec3(e->body.at("vector"), "Jog vector");
          next_jog_vector = v;
          // Keep the latest direction while the old segment drains. Its
          // Hold is issued once; lease renewals must not hold the next worker.
          if (!vector_change && v != jog_vector) {
            vector_change = true;
            next_action = planner::Action::Hold;
          }
        }
      } else if (a == "feed") {
        auto p = e->body.at("percent").get<double>();
        if (!std::isfinite(p) || p < 10 || p > 200) {
          result(*e, "Rejected", "Feed override must be 10 to 200 percent");
          continue;
        }
        state.feed_override = std::round(p);
      } else if (a == "spindle_off") {
        if(manual_spindle_off_generation!=e->generation) last_manual_spindle_off=0;
        manual_spindle_off_generation=e->generation;
        last_manual_spindle_off = std::max(last_manual_spindle_off, e->command);
        if (controller && state.connected) {
          controller->spindle(0, 0);
          spindle_off_until =
              Clock::now() +
              std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(
                  physical ? config.hardware.value("spindle_stop_delay", 15.) : 0.));
        }
        state.spindle_rpm = output_rpm = 0;
        output_flags = 0;
        spindle_off_known = true;
        if (moving(state.phase) || paused) {
          spindle_interrupted = true;
          if (!paused)
            next_action = planner::Action::Hold;
        }
        result(*e, "Applied", "Spindle OFF requested; active motion holds before restart");
      } else if (a == "pause" || a == "resume") {
        if (probe_active) {
          result(*e, "Rejected",
                 "Stop cancels probing; pause/resume is unavailable during probe transaction");
          continue;
        }
        if (!(moving(state.phase) || paused) || jogging || transitions.size() >= 16) {
          result(*e, "Rejected", "No active program or transition queue is full");
          continue;
        }
        transitions.push_back(*e);
        result(*e, "Accepted", a == "pause" ? "Feed hold requested" : "Resume queued after hold");
      }
    }
    if (jogging && jog_lease && !jog_released && Clock::now() >= jog_deadline) {
      // The lease ran out: no renewal for 250 ms. Stamp it as a release made 250 ms ago, so a
      // jog whose lease expired before its motion started is cancelled (stale), never moved.
      jog_release_accepted_us = micros() > 250000 ? micros() - 250000 : 1;
      jog_released = true;
      next_action = planner::Action::Hold;
    }
    advance_controls();
    if (quitting)
      abort = true;
  }
  void check() {
    controls();
    if (abort)
      throw Stopped("Stopped by operator or client loss");
  }
  bool stop_requested() const {
    // SDK wait callback: observation only, with no device I/O or queue consumption.
    return abort || parent_dead || quitting || millis() - heartbeat_ms.load() > 3000 ||
           mailbox.stop_pending(state.boot, state.generation, state.operation);
  }
  void await_activation() {
    const auto deadline = Clock::now() + 2s;
    while (!activation_ready) {
      check();
      if (Clock::now() >= deadline)
        throw std::runtime_error("Client did not activate the reserved operation");
      refresh();
      wake.wait(5000us);
    }
    check();
  }
  void wait(std::chrono::microseconds time) {
    check();
    wake.wait(std::min(time, 5000us));
    check();
  }
  void drained_wait(double seconds, const std::string &message) {
    TimingScope timing{*this, "spindle_wait"};
    auto end = Clock::now() +
               std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
    spindle_wait_until = end;
    while (Clock::now() < end) {
      check();
      refresh();
      state.message =
          message + " · " +
          std::to_string(std::max(
              0, int(std::ceil(std::chrono::duration<double>(end - Clock::now()).count())))) +
          " s";
      wait(5000us);
    }
    state.message.clear();
    spindle_wait_until = {};
  }
  void drain() {
    if (!submitted)
      return;
    state.phase = Phase::Draining;
    while (!controller->finish_step()) {
      check();
      wait(1000us);
      if (Clock::now() - last_report >= 40ms)
        publish();
    }
    submitted = false;
    refresh(true);
    if (operation_kind == "program" && run_progress.active()) {
      const auto observed = controller->status();
      bool matches = observed.connected && !observed.fault && !observed.pending && !observed.streaming;
      for (int axis = 0; axis < 3; ++axis)
        matches = matches && observed.counts[axis] == config.direction_sign(axis) * accepted_counts[axis] + raw_offset[axis];
      if (matches) { run_progress.drained(); progress_drained = true; }
    }
  }
  void spindle_event(std::uint32_t flags, double rpm) {
    if (run_air || spindle_interrupted) {
      flags = 0;
      rpm = 0.;
    }
    if (flags == output_flags && rpm == output_rpm)
      return;
    drain();
    check();
    bool reverse = (output_flags & 1) && (flags & 1) && ((flags & 2) != (output_flags & 2));
    if ((output_flags & 1) && (!(flags & 1) || reverse)) {
      controller->spindle(0, 0);
      spindle_off_known = true;
      state.spindle_rpm = 0;
      output_flags = 0;
      output_rpm = 0;
      double delay = physical ? config.hardware.value("spindle_stop_delay", 15.) : 0.;
      spindle_off_until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                             std::chrono::duration<double>(delay));
      drained_wait(delay, "Spindle OFF wait");
    }
    if (flags & 1) {
      if (Clock::now() < spindle_off_until)
        drained_wait(std::chrono::duration<double>(spindle_off_until - Clock::now()).count(),
                     "Spindle OFF wait");
      // OFF during a coast-down/reversal wait cancels the pending start too.
      if (spindle_interrupted) {
        output_flags = 0; output_rpm = state.spindle_rpm = 0.;
        return;
      }
      if (physical && (!config.hardware.value("spindle_verified", false) ||
                       rpm > config.hardware.value("spindle_max_rpm", 0.) ||
                       ((flags & 2) && !config.hardware.value("direction_pin", 0))))
        throw std::runtime_error("Program spindle event exceeds reviewed settings");
      controller->spindle(rpm, (flags & 2) ? -1 : 1);
      spindle_started = Clock::now();
      spindle_off_known = false;
      state.spindle_rpm = rpm;
      drained_wait(physical ? config.hardware.value("spindle_start_delay", 15.) : 0.,
                   "Spindle speed wait");
    }
    if (spindle_interrupted) {
      output_flags = 0; output_rpm = state.spindle_rpm = 0.;
      return; // A priority OFF during the wait must not be overwritten in the display.
    }
    output_flags = flags;
    output_rpm = (flags & 1) ? rpm : 0.;
    state.spindle_rpm = output_rpm;
  }
  void validate(const std::vector<planner::Frame> &frames, const MachineConfig &run_config) {
    auto trial = accepted_counts;
    for (const auto &row : frames) {
      for (int i = 0; i < 3; ++i) {
        if (row.delta[i] && !run_config.enabled_axes[i])
          throw std::runtime_error("Motion requested on a disabled axis");
        if (std::abs(std::int64_t(row.delta[i])) > 125)
          throw std::runtime_error("Pulse rate exceeds controller interval");
        trial[i] += row.delta[i];
        auto mm = double(trial[i]) / run_config.steps_per_mm[i];
        auto tol = .51 / run_config.steps_per_mm[i];
        if (run_config.soft_limits_enabled &&
            (mm < run_config.minimum[i] - tol || mm > run_config.maximum[i] + tol))
          throw std::runtime_error(std::string(1, "XYZ"[i]) + " live soft limit exceeded");
        auto raw = run_config.direction_sign(i) * trial[i] + raw_offset[i];
        if (raw < INT32_MIN || raw > INT32_MAX)
          throw std::runtime_error("Physical pulse counter overflow");
      }
    }
  }
  Json operation_record(const std::string &outcome) const {
    const bool program = active_plan && operation_kind == "program";
    Json record = {{"version", 2},
                   {"boot", state.boot},
                   {"generation", state.generation},
                   {"operation", state.operation},
                   {"kind", operation_kind},
                   {"origin", operation_origin},
                   {"physical", physical},
                   {"outcome", outcome},
                   {"last_submitted_line", state.line},
                   {"line_is_physical_position", false},
                   {"machine", state.coordinates.machine},
                   {"reference", state.coordinates.reference},
                   {"counts", state.coordinates.counts},
                   {"observed_raw_counts", state.coordinates.counts},
                   {"accepted_planner_counts", accepted_counts},
                   {"planner_to_raw_offset", raw_offset},
                   {"planner_to_raw_sign",
                    {config.direction_sign(0), config.direction_sign(1), config.direction_sign(2)}},
                   {"source_hash", program ? active_plan->source_hash : ""},
                   {"source_path", program ? path_to_utf8(store.root() / "jobs" /
                                                          (state.boot + "-" +
                                                           std::to_string(state.operation) + ".nc"))
                                           : ""},
                   {"config", config.to_json()},
                   {"controller_identity", controller_identity},
                   {"recorded", utc_now()},
                   {"air_run", run_air},
                   {"stop_confirmed", state.stop_confirmed}};
    if (program && running_project)
      record["project"] = {{"path", path_to_utf8(running_project_path)},
                            {"id", running_project->id},
                            {"operation_id", running_project->operations.at(running_project_index).id},
                            {"execution_fingerprint", running_project->operations.at(running_project_index).execution_fingerprint}};
    if (controller)
      record["capabilities"] = controller->capabilities().json();
    if (program) {
      record["progress"] = run_progress.progress(config, progress_drained);
      record["run_timing"] = run_progress.timing(state.feed_override, automatic_wait_remaining());
      record["original_start"] = active_plan->source_start.value_or(active_plan->start);
      record["config_signature"] = active_plan->config_signature;
      record["engine_hash"] = active_plan->engine_hash;
      record["frame_hash"] = active_plan->frame_hash;
      record["normalized_hash"] = active_plan->normalized_hash;
      record["start_line"] = active_plan->start_line;
      record["planned_feed_percent"] = active_plan->feed_percent;
    }
    return record;
  }
  void begin_pin_run(const Json &request, const planner::PlanArtifact &plan) {
    if (!request.contains("pin_pattern_id")) return;
    const auto id = request.at("pin_pattern_id").get<std::string>();
    const auto revision = request.at("pin_pattern_revision").get<std::uint64_t>();
    const auto placement = planner::pin_placement(plan, "Saved pin-hole G-code",
      planner::pin_machine_context(config,physical,state.coordinates.reference,controller_identity));
    const Json evidence{{"boot",state.boot},{"operation",state.operation},
      {"physical",physical},{"air_run",run_air},{"whole_run",request.value("from_line",1u)<=1},
      {"frame_hash",plan.frame_hash},{"engine_hash",plan.engine_hash}};
    auto saved = std::make_shared<Json>();
    const auto data = store.root(); const auto hash = plan.source_hash;
    durability([data,id,revision,hash,placement,evidence,saved] {
      *saved = pins::begin_run(data,id,revision,hash,placement,evidence);
    }, false);
    running_pin_id=id; running_pin_token=saved->at("last_run").at("token").get<std::string>();
    pin_status={{"id",id},{"revision",saved->at("revision")},{"status","Running"}};
    check();
  }
  void begin_surface_run(const Json &request, const planner::PlanArtifact &plan) {
    if (plan.source.find(surfacing::marker) == std::string::npos) return;
    const auto binding = surfacing::run_binding(config, physical, state.coordinates.reference);
    const Json evidence{{"boot",state.boot},{"operation",state.operation},
      {"physical",physical},{"air_run",run_air},{"whole_run",request.value("from_line",1u)<=1}};
    const auto data=store.root();const auto source=plan.source;
    auto saved=std::make_shared<Json>();
    durability([data,source,binding,evidence,saved] {
      *saved=surfacing::begin_run(data,source,binding,evidence);
    },false);
    running_surface_hash=saved->at("source_hash").get<std::string>();
    running_surface_token=saved->at("last_run").at("token").get<std::string>();
    check();
  }
  void finish_surface_run(bool completed, const Json &evidence) {
    if(running_surface_hash.empty()) return;
    const auto data=store.root();const auto hash=running_surface_hash,token=running_surface_token;
    const Json compact{{"stop_confirmed",evidence.value("stop_confirmed",false)},
      {"spindle_interrupted",spindle_interrupted},
      {"outcome",evidence.value("outcome",std::string{})},{"machine",state.coordinates.machine}};
    try {
      durability([data,hash,token,completed,compact] {
        surfacing::finish_run(data,hash,token,completed,compact);
      },false,false);
    } catch(...) {
      running_surface_hash.clear();running_surface_token.clear();persistence_failed=true;throw;
    }
    running_surface_hash.clear();running_surface_token.clear();
  }
  void finish_pin_run(bool completed, const Json &evidence) {
    if(running_pin_id.empty()) return;
    const auto data=store.root(); const auto id=running_pin_id, token=running_pin_token;
    auto saved=std::make_shared<Json>();
    // Storage worker only, before motion starts and after its final drain/stop.
    Json compact{{"stop_confirmed",evidence.value("stop_confirmed",false)},
      {"outcome",evidence.value("outcome",std::string{})},
      {"last_submitted_line",evidence.value("last_submitted_line",0u)},
      {"machine",state.coordinates.machine}};
    try {
      durability([data,id,token,completed,compact,saved] {
        *saved=pins::finish_run(data,id,token,completed,compact);
      },false,false);
    } catch(...) {
      // Do not let a later unrelated job certify this failed-save operation.
      running_pin_id.clear();running_pin_token.clear();
      pin_status={{"id",id},{"status","Completion save failed"}};
      persistence_failed=true;
      throw;
    }
    pin_status={{"id",id},{"revision",saved->at("revision")},{"status",saved->at("last_run").at("status")}};
    running_pin_id.clear(); running_pin_token.clear();
  }
  void begin_project(const Json &request, const planner::PlanArtifact &plan) {
    running_project.reset();
    if (!request.contains("project_path")) {
      project_status = Json::object();
      return;
    }
    const auto path = path_from_utf8(request.at("project_path").get<std::string>());
    const auto operation_id = request.at("project_operation_id").get<std::string>();
    const auto reviewed_revision = request.at("project_revision").get<std::uint64_t>();
    const auto reviewed_fingerprint = request.at("project_operation_fingerprint").get<std::string>();
    const bool whole_run = request.value("from_line", 1u) <= 1;
    auto prepared = std::make_shared<projects::Project>();
    auto index = std::make_shared<std::size_t>(0);
    auto context = Json{{"config_signature", planner::config_signature(config)},
                        {"fixture", config.active_fixture}, {"air_run", state.air_run},
                        {"physical", physical},
                        {"reference", state.coordinates.reference}};
    const auto hash = plan.source_hash;
    const auto tools = plan.tool_numbers;
    durability([path, operation_id, prepared, index, context, hash, reviewed_revision,
                reviewed_fingerprint, whole_run, tools]() mutable {
      *prepared = projects::load_project(path);
      auto found = std::find_if(prepared->operations.begin(), prepared->operations.end(),
          [&](const auto &op) { return op.id == operation_id; });
      if (found == prepared->operations.end())
        throw std::runtime_error("Project operation no longer exists");
      *index = std::size_t(found - prepared->operations.begin());
      if (prepared->revision != reviewed_revision ||
          projects::operation_fingerprint(*prepared, *index) != reviewed_fingerprint)
        throw std::runtime_error("Project changed after review; review and load the operation again");
      if (found->source.sha256 != hash || found->fixture != context.at("fixture").get<std::string>())
        throw std::runtime_error("Project source or active fixture differs from this reviewed run");
      if (!tools.empty() && (tools.size() != 1 || tools.front() != found->tool))
        throw std::runtime_error("Program tool word differs from the reviewed project tool");
      if (!whole_run && found->status == projects::OperationStatus::Pending)
        throw std::runtime_error("A new project operation must run from its beginning; review interrupted operations separately");
      context["tool"] = found->tool;
      const auto revision = prepared->revision;
      projects::begin_operation(*prepared, *index, path, context);
      projects::save_project(path, *prepared, revision);
    }, false);
    running_project = std::move(*prepared);
    running_project_path = path;
    running_project_index = *index;
    running_project_full_run = whole_run;
    project_status = {{"path", path_to_utf8(path)}, {"operation_id", operation_id},
                      {"status", "InProgress"}, {"automatic_advance", false}};
    check();
  }
  void finish_project(bool completed, const Json &evidence) {
    if (!running_project)
      return;
    auto next = *running_project;
    const auto revision = next.revision;
    const bool full_completion = completed && running_project_full_run;
    auto qualification = evidence;
    qualification["whole_operation_run"] = running_project_full_run;
    qualification["segment_completed"] = completed;
    projects::finish_operation(next, running_project_index, full_completion, qualification);
    const auto path = running_project_path;
    durability([path, next, revision] { projects::save_project(path, next, revision); }, false, false);
    running_project.reset();
    project_status["status"] = full_completion ? "Complete" : "Interrupted";
    project_status["message"] = full_completion ? "Operation complete; review and start the next file explicitly"
                               : completed ? "Restart segment finished; full operation remains unconfirmed"
                                           : "Operation interrupted; review recovery before restarting";
  }
  void complete_plan(bool changing_jog) {
    if (operation_kind == "program") {
      run_progress.drained();
      progress_drained = true;
      run_progress.finish(true);
      future_spindle_wait = 0.;
    }
    state.phase = changing_jog ? Phase::Planning : Phase::Idle;
    state.stop_confirmed = true;
    auto final_record = operation_record(jogging ? "Jog complete" : "Complete");
    if (operation_kind == "program") set_recovery_status(final_record);
    auto final_coordinates = state.coordinates;
    auto final_config = config;
    auto clean = !probe_active;
    auto identity = controller_identity;
    if (!changing_jog)
      durability([this, final_record, final_coordinates, final_config, clean, identity] {
        reference_store->checkpoint(final_record, final_coordinates, final_config, clean, identity);
      });
    if (!changing_jog && operation_kind == "program")
      finish_project(true, final_record);
    if (!changing_jog && operation_kind == "program")
      finish_pin_run(true, final_record);
    if (!changing_jog && operation_kind == "program")
      finish_surface_run(true, final_record);
    if (!changing_jog && !probe_active)
      operation_started = false; // Later idle faults cannot relabel a completed job as stopped.
    state.message = changing_jog ? "Changing jog direction" : jogging ? "Jog stopped" : "Complete";
    for (auto &control : deferred_controls)
      result(control, "Applied", state.message);
    deferred_controls.clear();
    for (auto &control : transitions)
      result(control, "Rejected", "Program completed before transition");
    transitions.clear();
    publish();
  }
  // A running spindle a program may keep (1.12.0): on with a known direction, not interrupted,
  // no air run, reviewed spindle. Restart planning and run_plan both use this one answer.
  std::optional<std::pair<std::uint32_t, double>> keepable_spindle() const {
    if (!(output_flags & 1) || state.spindle_rpm <= 0 || spindle_interrupted || run_air ||
        (physical && !config.hardware.value("spindle_verified", false)))
      return std::nullopt;
    return std::pair<std::uint32_t, double>{output_flags, state.spindle_rpm};
  }
  void run_plan(const std::shared_ptr<planner::PlanArtifact> &plan,
                const MachineConfig &run_config) {
    motion_since_connect = true;
    require_execution_model(controller->capabilities(), ExecutionModel::HostTrajectory);
    if (physical && !run_air && plan->spindle_used &&
        (!config.hardware.value("spindle_verified", false) ||
         plan->spindle_peak_rpm > config.hardware.value("spindle_max_rpm", 0.) ||
         (plan->spindle_ccw && !config.hardware.value("direction_pin", 0))))
      throw std::runtime_error("Program spindle events exceed the reviewed machine configuration");
    active_plan = plan;
    future_spindle_wait = 0.;
    std::uint32_t prior_flags = 0;
    double prior_rpm = 0.;
    for (const auto &event : plan->output_events) {
      future_spindle_wait += spindle_transition_wait(prior_flags, prior_rpm, event.spindle, event.rpm);
      prior_flags = event.spindle; prior_rpm = event.rpm;
    }
    if (operation_kind == "program") {
      run_progress.begin(plan, controller->diagnostics().capacity, physical ? 1. : options.simulation_speed);
      progress_saved_at = Clock::now();
      progress_drained = true;
    }
    auto s = controller->status();
    state.coordinates.observe(s.counts, config);
    for (int i = 0; i < 3; ++i)
      if (std::abs(state.coordinates.machine[i] - plan->start[i]) >
          .51 / run_config.steps_per_mm[i])
        throw std::runtime_error("Machine moved since planning; regenerate toolpath");
    accepted_counts = plan->initial_counts;
    for (int i = 0; i < 3; ++i)
      raw_offset[i] = s.counts[i] - run_config.direction_sign(i) * accepted_counts[i];
    inactive = s.all_counts;
    submitted = false;
    paused = false;
    // 1.12.0: a jog leaves the spindle exactly as it is (on, off, speed and any
    // coast-down deadline). Jogging with the spindle on is used to drill by hand;
    // Stop and faults still switch it off through stop_owned.
    // 1.12.0: a spindle already running in exactly the state the plan has at its first move
    // (same direction and speed) is kept: no OFF, no coast-down wait, no speed wait.
    const auto first_spindle = jogging ? std::nullopt : planner::spindle_at_first_motion(*plan);
    const auto keepable = jogging ? std::nullopt : keepable_spindle();
    const bool keep_spindle = keepable && first_spindle && first_spindle->first == keepable->first &&
                              std::abs(double(first_spindle->second) - keepable->second) < .5;
    spindle_kept_until_motion = keep_spindle;
    if (keep_spindle) {
      // The program itself has not switched the spindle on yet: a pause that comes before
      // any frame (M0 first) then applies OFF, never a kept spindle.
      programmed_spindle_flags = 0;
      programmed_spindle_rpm = 0;
      // Kept, but started only a moment ago: finish its spin-up before the first move.
      const double spin_up = physical ? config.hardware.value("spindle_start_delay", 15.) : 0.;
      const double running_for =
          std::chrono::duration<double>(Clock::now() - spindle_started).count();
      if (running_for < spin_up)
        drained_wait(spin_up - running_for, "Spindle speed wait");
    } else if (!jogging) {
      output_flags = 0;
      output_rpm = 0;
      programmed_spindle_flags = 0;
      programmed_spindle_rpm = 0;
    }
    if (!jogging && !keep_spindle &&
        (!physical || config.hardware.value("spindle_verified", false) || run_air)) {
      controller->spindle(0, 0);
      if (physical && (!spindle_off_known || state.spindle_rpm > 0))
        spindle_off_until =
            Clock::now() +
            std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(config.hardware.value("spindle_stop_delay", 15.)));
      spindle_off_known = true;
      state.spindle_rpm = 0;
      if (Clock::now() < spindle_off_until)
        drained_wait(std::chrono::duration<double>(spindle_off_until - Clock::now()).count(),
                     "Spindle OFF wait");
    }
    if (!probe_active && !operation_started) {
      auto source = plan->source;
      auto path =
          store.root() / "jobs" / (state.boot + "-" + std::to_string(state.operation) + ".nc");
      auto record = operation_record("Running");
      auto coordinates = state.coordinates;
      auto machine = config;
      auto identity = controller_identity;
      durability(
          [this, path, source, record, coordinates, machine, identity] {
            persistence::durable_bytes(path, source);
            reference_store->mark_dirty(record, coordinates, machine, identity);
          },
          false);
    }
    operation_started = true;
    reference_restore = Json::object();
    has_recovery = true;
    if (operation_kind == "program") set_recovery_status(operation_record("Running"));
    check();
    std::vector<planner::Frame> controller_rows;
    // A jog is one straight line: its motion is generated right here, so it starts at once and
    // no planner process is started or stopped for it (see JogStream). Everything else is
    // planned by the grblHAL engine.
    std::optional<planner::JogStream> jog_stream;
    std::optional<planner::EngineClient> engine;
    if (jogging)
      jog_stream.emplace(*plan, run_config);
    else
      engine.emplace(
          options.engine, plan->execution_source.empty() ? plan->source : plan->execution_source,
          run_config, plan->start, plan->offset, unsigned(state.feed_override), plan->restore,
          plan->prepared_code, [&] {
            check();
            refresh(true);
          },
          store.root() / "plans");
    auto retire_engine = [&] {
      if (engine)
        engine->close([&] {
          check();
          refresh();
        });
    };
    std::unordered_map<unsigned, double> line_feeds;
    for (const auto &ps : plan->parser_states)
      line_feeds[ps.value("line", 0u)] = ps.value("feed", 0.);
    state.phase = Phase::Running;
    state.message = jogging ? "Jogging" : "Cycle running";
    publish();
    auto jog_hold_deadline = Clock::time_point{};
    // Bound a failed planner hold as well as failed communications. Previously
    // an endless stream of stationary, unfinished frames could leave the UI
    // stuck in Jogging until the operator pressed Stop. Allow the configured
    // full-speed deceleration and buffer to drain, then use normal stop cleanup.
    double jog_hold_seconds = 2.;
    for (int axis = 0; axis < 3; ++axis)
      jog_hold_seconds = std::max(jog_hold_seconds,
        run_config.max_feed[axis] / 60. / run_config.acceleration[axis] + 1.);
    auto pull = [&]() {
      check();
      if (jogging && jog_hold_deadline != Clock::time_point{} && Clock::now() >= jog_hold_deadline)
        throw std::runtime_error("Jog direction change or release did not finish; motion stopped. Release the keys before Reset.");
      planner::PullRequest request;
      request.frames = 64;
      request.feed = jogging ? 100u : unsigned(state.feed_override);
      request.action = next_action;
      next_action = planner::Action::Pull;
      if (jogging && request.action == planner::Action::Hold && jog_hold_deadline == Clock::time_point{})
        jog_hold_deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(jog_hold_seconds));
      request.cancelled = [&] {
        controls();
        return abort;
      };
      request.on_wait = [&] {
        check();
        if (!submitted)
          refresh();
      };
      request.service_interval = submitted ? 10ms : 40ms;
      if (submitted) {
        // A nearly empty controller queue (after a late reply) is a pause, not a fault: the
        // controller waits for the next frames and continues, the way Mach3's plugin runs. The
        // planner normally answers in well under a millisecond; always give it 100 ms, so a
        // busy PC right after a pause does not end the job.
        request.timeout = 100ms;
      }
      TimingScope timing{*this, "planner"};
      timing.planner_action = int(request.action);
      timing.frames = request.frames;
      planner::LiveBatch batch;
      try {
        batch = jog_stream ? jog_stream->pull(request) : engine->pull(request);
      } catch (const planner::PlanError &) {
        // Waiting for the planner is also ended by an operator Stop. That is a Stop, and
        // must be handled as one (a verified stop keeps Home), not reported as a planner
        // fault that leaves Home marked for review.
        check();
        throw;
      }
      timing.accepted = std::int64_t(batch.frames.size());
      timing.planner_flags = batch.flags;
      for (const auto &frame : batch.frames)
        if (frame.moving()) ++timing.nonzero_frames;
      return batch;
    };
    struct UnstartedJog {};
    auto empty_since = Clock::time_point{};
    // A direction change before the first pulse replaces the jog. A release does not: a tap
    // always makes its short move (JogStream applies the hold after a minimum travel). Only a
    // release that waited more than 250 ms (the jog lease) before this jog could start, behind
    // other work, still cancels it, so a tap never moves long after the key came up.
    const auto motion_started_us = micros();
    auto require_current_jog = [&] {
      const bool stale_release = jog_released && jog_release_accepted_us &&
                                 motion_started_us > jog_release_accepted_us + 250000;
      if (jogging && jog_lease && (vector_change || stale_release) &&
          accepted_counts == plan->initial_counts)
        throw UnstartedJog{};
    };
    try {
      while (true) {
        check();
        require_current_jog();
        if (paused) {
          if (next_action == planner::Action::Resume) {
            if (transitions.empty()) { next_action = planner::Action::Pull; continue; }
            const auto request = transitions.front();
            resume_preparing = true;
            const auto guard = request.body.value("spindle_guard", std::string{});
            if (guard == "start_spindle") {
              spindle_interrupted = false;
              spindle_event(programmed_spindle_flags, programmed_spindle_rpm);
              if (spindle_interrupted) {
                resume_preparing = false;
                next_action = planner::Action::Pull;
                state.message = "Spindle start cancelled; cycle remains paused";
                transitions.pop_front();
                result(request, "Rejected", state.message);
                continue;
              }
            } else if (guard == "air_run" || guard == "program_off")
              spindle_interrupted = false;
            controller->resume();
            transitions.pop_front();
            resume_preparing = false;
            paused = false;
            if (operation_kind == "program") run_progress.pause(false);
            state.phase = Phase::Running;
            state.message = "Cycle running";
            result(request, "Applied", "Resume applied");
          } else {
            refresh();
            wait(5000us);
            continue;
          }
        }
        auto batch = pull();
        check();
        require_current_jog();
        // Before, a low controller queue ended a run whose planner stopped producing motion.
        // Now that a low queue is a pause, bound that case explicitly.
        if (batch.frames.empty() && !(batch.flags & (planner::Held | planner::Done))) {
          if (empty_since == Clock::time_point{})
            empty_since = Clock::now();
          else if (Clock::now() - empty_since > 2s)
            throw std::runtime_error("The planner produced no motion for 2 s; the run was stopped");
        } else
          empty_since = Clock::time_point{};
        std::vector<planner::Frame> rows = std::move(batch.frames);
        std::vector<std::pair<std::size_t, Counts3>> checkpoints{{rows.size(), batch.position}};
        std::size_t cursor = 0, checkpoint = 0;
        auto verify = [&] {
          while (checkpoint < checkpoints.size() && cursor == checkpoints[checkpoint].first) {
            if (accepted_counts != checkpoints[checkpoint].second)
              throw std::runtime_error("Accepted pulse counts differ from the planner");
            ++checkpoint;
          }
        };
        validate(rows, run_config);
        verify();
        while (cursor < rows.size()) {
          check();
          auto output = [&](const planner::Frame &f) {
            return std::pair{run_air ? 0u : f.spindle, (run_air || !(f.spindle & 1)) ? 0.f : f.rpm};
          };
          auto event = output(rows[cursor]);
          future_spindle_wait = std::max(0., future_spindle_wait - spindle_transition_wait(
              programmed_spindle_flags, programmed_spindle_rpm, rows[cursor].spindle, rows[cursor].rpm));
          std::size_t end = cursor + 1;
          while (end < rows.size() && output(rows[end]) == event)
            ++end;
          // A jog's frames carry no spindle state of their own: it stays as it is (1.12.0).
          // A kept spindle also ignores the program's spindle state on the non-moving frames
          // before its first move (the program's own M3 to the same speed comes with it).
          const bool preamble = spindle_kept_until_motion &&
              std::none_of(rows.begin() + cursor, rows.begin() + end,
                           [](const planner::Frame &frame) { return frame.moving(); });
          if (!jogging) {
            programmed_spindle_flags = rows[cursor].spindle;
            programmed_spindle_rpm = rows[cursor].rpm;
          }
          if (!jogging && !preamble) {
            spindle_kept_until_motion = false;
            spindle_event(event.first, event.second);
          }
          if (!submitted && end == rows.size() && end - cursor < 64 &&
              !(batch.flags & (planner::Held | planner::Done))) {
            auto more = pull();
            if (more.frames.empty() && !(more.flags & (planner::Held | planner::Done)))
              throw std::runtime_error("Planner returned empty unfinished output");
            rows.insert(rows.end(), more.frames.begin(), more.frames.end());
            batch = std::move(more);
            checkpoints.emplace_back(rows.size(), batch.position);
            std::vector<planner::Frame> remaining(rows.begin() + cursor, rows.end());
            validate(remaining, run_config);
            continue;
          }
          auto stalled = Clock::time_point{};
          while (cursor < end) {
            check();
            require_current_jog();
            auto n = std::min<std::size_t>(s.max_batch, end - cursor);
            if (!n)
              throw std::runtime_error("Invalid controller packet size");
            std::uint64_t horizon_before{};
            while (submitted) {
              auto d = diagnostics();
              horizon_before = d.horizon_us;
              auto capacity = std::min(128u, d.capacity);
              auto target = capacity > n ? (capacity - n) * 1000 : 0;
              if (target <= 40000 || d.horizon_us <= target)
                break;
              wait(std::chrono::microseconds(std::min<std::uint64_t>(5000, d.horizon_us - target)));
            }
            check();
            require_current_jog();
            if (submitted && horizon_before)
              note_margin(horizon_before);
            auto outgoing = std::span<const planner::Frame>(rows).subspan(cursor, n);
            if (run_config.hardware.value("direction_invert_mask", 0u)) {
              controller_rows.assign(outgoing.begin(), outgoing.end());
              for (auto &row : controller_rows)
                for (unsigned axis = 0; axis < 3; ++axis)
                  row.delta[axis] *= run_config.direction_sign(axis);
              outgoing = controller_rows;
            }
            std::size_t count;
            try {
              TimingScope timing{*this, "submit"};
              timing.horizon = horizon_before; // Reuse the pacing estimate; no extra SDK call.
              timing.frames = unsigned(outgoing.size());
              count =
                  controller->submit_interruptible(outgoing, [this] { return stop_requested(); });
              timing.accepted = std::int64_t(count);
            } catch (const controllers::SubmissionCancelled &) {
              check(); // Consume and receipt the matching priority Stop on its owner.
              throw;
            }
            if (!count) {
              if (stalled == Clock::time_point{})
                stalled = Clock::now();
              else if (Clock::now() - stalled > 150ms)
                throw std::runtime_error("Controller buffer stopped accepting motion");
              wait(1000us);
              continue;
            }
            stalled = {};
            submitted = true;
            for (std::size_t k = 0; k < count; ++k) {
              const auto &row = rows[cursor++];
              for (int i = 0; i < 3; ++i)
                accepted_counts[i] += row.delta[i];
              if (operation_kind == "program") {
                run_progress.accept(row, accepted_counts, state.feed_override);
                progress_drained = false;
              }
              if (row.line) {
                state.line = row.line;
                if (auto found = line_feeds.find(row.line); found != line_feeds.end())
                  state.feed_programmed = found->second;
                state.feed_effective = state.feed_programmed * state.feed_override / 100.;
              }
              verify();
            }
            state.phase = next_action == planner::Action::Hold ? Phase::Holding : Phase::Running;
            if (Clock::now() - last_report >= 40ms) {
              auto d = diagnostics();
              if (d.details.contains("last_positions")) {
                auto raw = d.details.at("last_positions");
                Counts3 c{};
                for (int i = 0; i < 3; ++i)
                  c[i] = raw.at(i).get<std::int64_t>();
                state.coordinates.observe(c, config);
              } else
                state.coordinates.observe(controller->status().counts, config);
              publish();
            }
          }
        }
        if (accepted_counts != batch.position)
          throw std::runtime_error("Planner batch endpoint mismatch");
        if (batch.flags & planner::Held) {
          Counts3 raw{};
          for (int i = 0; i < 3; ++i)
            raw[i] = run_config.direction_sign(i) * accepted_counts[i] + raw_offset[i];
          controller->hold_start(raw);
          while (!controller->hold_step()) {
            check();
            wait(1000us);
          }
          submitted = false;
          refresh(true);
          if (jogging) {
            controller->resume();
            retire_engine();
            break;
          }
          // A pause before the first move ends a kept spindle: the program's own spindle state
          // so far applies before pausing (M5 then M0 stops it, as without the keep).
          if (spindle_kept_until_motion) {
            spindle_kept_until_motion = false;
            spindle_event(programmed_spindle_flags, programmed_spindle_rpm);
          }
          paused = true;
          if (operation_kind == "program") {
            run_progress.drained();
            progress_drained = true;
            run_progress.pause(true);
            save_progress_if_due(true);
          }
          state.phase = Phase::Held;
          advance_controls();
          state.message = spindle_interrupted ? "Spindle OFF; review spindle before resuming"
                          : (batch.flags & planner::ProgramPause)
                              ? "Program pause; press Cycle Start to continue"
                              : "Paused; press Cycle Start to continue";
          publish();
        } else if (batch.flags & planner::Done) {
          drain();
          retire_engine();
          auto final = controller->status();
          for (int i = 0; i < 3; ++i)
            if (final.counts[i] !=
                run_config.direction_sign(i) * accepted_counts[i] + raw_offset[i])
              throw std::runtime_error("Final controller counts differ from plan");
          for (unsigned i = 3; i < final.axes; ++i)
            if (final.all_counts[i] != inactive[i])
              throw std::runtime_error("Uncontrolled controller axis changed");
          if (accepted_counts != plan->end_counts)
            throw std::runtime_error("Final endpoint differs from preview");
          break;
        }
      }
    } catch (const UnstartedJog &) {
      // The accepted prefix, if any, has zero pulses only. Drain it before
      // replacing the direction; never submit stale movement after release.
      if (submitted)
        drain();
      retire_engine();
    }
    refresh(true);
    complete_plan(jogging && vector_change && !jog_released);
  }
  planner::PlanOptions plan_options() {
    planner::PlanOptions o;
    o.engine_path = options.engine;
    o.cache_directory = store.root() / "plans";
    o.cancelled = [&] {
      controls();
      return abort;
    };
    o.service = [&] {
      check();
      refresh();
    };
    o.enforce_limits = config.soft_limits_enabled;
    o.config_revision = state.revision;
    return o;
  }
  void stationary() {
    if (moving(state.phase) || state.phase == Phase::Held)
      throw std::runtime_error("Finish or stop the current operation first");
    if (!controller || !state.connected)
      throw std::runtime_error("Connect a controller first");
    refresh(true);
  }
  void enabled() {
    stationary();
    if (!state.armed)
      throw std::runtime_error("Press Reset to enable motion");
  }
  void prepare_controller() {
    stationary();
    state.prepared = false;
    auto readback = controller->prepare(config);
    if (physical && (config.hardware.value("fingerprint", Json()) != readback.at("fingerprint") ||
                     config.hardware.value("approval_snapshot", Json()) != readback)) {
      // Adopt only the predetermined outputs-OFF projection verified by the
      // adapter. Structural changes still require the operator's review.
      auto before = config;
      auto next = config;
      next.hardware["fingerprint"] = readback.at("fingerprint");
      next.hardware["approval_snapshot"] = readback;
      next.hardware["approval_snapshot_schema"] = 1;
      auto committed = std::make_shared<std::atomic<bool>>(false);
      try {
        durability(
            [this, before, next, committed] {
              store.save_prepared_config(before, next);
              committed->store(true);
            },
            false);
      } catch (...) {
        if (committed->load()) {
          config = next;
          ++state.revision;
        }
        throw;
      }
      config = next;
      ++state.revision;
      check();
    }
    state.prepared = true;
    state.armed = false;
    state.fault.clear();
    state.phase = Phase::Prepared;
    spindle_off_known = !physical || config.hardware.value("spindle_verified", false);
    if (physical && spindle_off_known)
      spindle_off_until =
          Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(
                             config.hardware.value("spindle_stop_delay", 15.)));
    state.message = "Controller prepared; outputs OFF";
  }
  void save_home(Coordinates next) {
    const auto machine = config;
    const auto identity = controller_identity;
    const auto counts = state.coordinates.counts;
    durability(
        [this, next, machine, identity] {
          reference_store->save_reference(next, machine, next.trust == ReferenceTrust::Confirmed,
                                          false, next.reason, identity);
        },
        false);
    refresh(true);
    if (state.coordinates.counts != counts) {
      state.coordinates.trust = ReferenceTrust::ReviewRequired;
      state.reference_review_ack = false;
      state.coordinates.reason = "Controller counters changed while Home was being saved";
      throw std::runtime_error(state.coordinates.reason);
    }
    state.coordinates = std::move(next);
    reference_restore = Json::object();
    toolchange = Json::object();
    state.reference_review_ack = state.coordinates.trust == ReferenceTrust::Confirmed;
    ++state.revision;
    check();
  }
  Json toolchange_binding() const {
    return {{"generation", state.generation}, {"reference", state.coordinates.reference},
            {"fixture", config.active_fixture}, {"steps_per_mm", config.steps_per_mm},
            {"direction", config.hardware.value("direction_invert_mask", 0u)},
            {"enabled_axes", config.enabled_axes},
            {"offset_xy", {config.get_work_offset()[0], config.get_work_offset()[1]}}};
  }
  void require_toolchange() const {
    if (!toolchange.value("active", false))
      throw std::runtime_error("No verified tool-change departure is available");
    if (toolchange.at("binding") != toolchange_binding())
      throw std::runtime_error("Home, fixture, XY zero or controller session changed after parking");
  }
  std::string toolchange_source(const std::string &action, const Json &request) {
    if (state.spindle_rpm != 0)
      throw std::runtime_error("Stop the spindle before tool-change positioning");
    const auto current = state.coordinates.machine;
    if (action == "toolchange_park") {
      if (toolchange.value("active", false))
        throw std::runtime_error("Finish or cancel the saved tool change before parking again");
      const auto safe_z = request.at("safe_z_mm").get<double>();
      const std::array<double, 2> xy{request.at("x_mm").get<double>(), request.at("y_mm").get<double>()};
      const auto feed = request.value("feed_mm_min", 600.);
      const auto route = projects::tool_change_route(current, xy, safe_z, toolchange_binding());
      auto source = route_code(projects::tool_change_departure(route), feed);
      toolchange = {{"active", false}, {"departure", current}, {"park_xy", xy},
                    {"safe_z_mm", safe_z}, {"feed_mm_min", feed},
                    {"departure_work_z", state.coordinates.work()[2]},
                    {"binding", toolchange_binding()}, {"return_xy_complete", false},
                    {"tool_z_reestablished", false}, {"message", "Moving to tool-change position"}};
      return source;
    }
    require_toolchange();
    const auto departure = as_vec3(toolchange.at("departure"), "Tool-change departure");
    const auto feed = toolchange.at("feed_mm_min").get<double>();
    if (action == "toolchange_return_xy") {
      Vec3 clearance = current;
      clearance[2] = std::max(current[2], toolchange.at("safe_z_mm").get<double>());
      Vec3 returned{departure[0], departure[1], clearance[2]};
      toolchange["return_xy_complete"] = false;
      return route_code({clearance, returned}, feed);
    }
    if (!toolchange.value("return_xy_complete", false) ||
        !toolchange.value("tool_z_reestablished", false))
      throw std::runtime_error("Return XY and confirm the new tool's Z touch-off before lowering");
    if (config.tool_length_mode != "touch_off")
      throw std::runtime_error("Tool-change Z return currently requires touch-off tool length mode");
    if (toolchange.at("confirmed_offset_z").get<double>() != config.get_work_offset()[2])
      throw std::runtime_error("Work Z changed after confirmation; confirm the new tool's touch-off again");
    for (int axis = 0; axis < 2; ++axis)
      if (std::abs(current[axis] - departure[axis]) > .51 / config.steps_per_mm[axis])
        throw std::runtime_error("XY moved from the saved departure; use Return XY again");
    Vec3 target{departure[0], departure[1],
                toolchange.at("departure_work_z").get<double>() + config.get_work_offset()[2]};
    if (target[2] > current[2] + .51 / config.steps_per_mm[2])
      throw std::runtime_error("Saved work Z is above the current position; review the tool-change route");
    return route_code({target}, feed);
  }
  void stop_owned(const std::string &reason) {
    const bool moving_before =
        moving(state.phase) || state.phase == Phase::Held || submitted || !state.fault.empty();
    if (moving_before && !toolchange.empty()) {
      toolchange["active"] = false;
      toolchange["message"] = "Return cancelled because motion or position was interrupted";
    }
    const bool require_spindle_wait = physical && (!spindle_off_known || state.spindle_rpm > 0);
    const auto first = state.fault;
    bool stopped = !controller, position_uncertain = false, settled_position = !controller;
    bool unchanged_since_connect = false;
    std::string detail;
    try {
      if (controller) {
        if (!cleanup_attempted) {
          cleanup_attempted = true;
          controller->stop();
        }
        auto status = controller->status();
        auto diagnostic = diagnostics();
        stopped = status.connected && !status.armed && !status.streaming && !status.pending &&
                  diagnostic.stop_confirmed;
        position_uncertain = diagnostic.uncertain;
        // STOP clears queued intervals, not the controller's pulse counters.
        // A normal acknowledged Stop retains the same Home mapping only after
        // fresh, fault-free stationary readbacks agree. Never promote an
        // already uncertain Home or clear a communication/controller fault.
        unchanged_since_connect = !motion_since_connect && !moving_before && status.connected &&
            !status.armed && !status.streaming && !status.pending && !status.fault &&
            status.all_counts == connect_all_counts;
        if ((stopped || unchanged_since_connect) && !status.fault && !position_uncertain) {
          const auto settled = controller->status();
          settled_position = settled.connected && !settled.armed && !settled.streaming &&
              !settled.pending && !settled.fault && settled.axes == status.axes &&
              settled.all_counts == status.all_counts && settled.counts == status.counts;
        }
        state.connected = status.connected;
        state.coordinates.observe(status.counts, config);
        last_poll = Clock::now();
        if (!stopped)
          detail = "Controller STOP/OFF acknowledgement remains uncertain";
      }
    } catch (const std::exception &e) {
      stopped = false;
      detail = e.what();
    }
    state.armed = false;
    state.spindle_rpm = 0;
    if (stopped && (!physical || config.hardware.value("spindle_verified", false))) {
      spindle_off_known = true;
      if (require_spindle_wait)
        spindle_off_until =
            Clock::now() +
            std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(config.hardware.value("spindle_stop_delay", 15.)));
    } else
      spindle_off_known = false;
    state.stop_confirmed = stopped;
    if (operation_kind == "program") run_progress.finish(false);
    state.phase = stopped ? Phase::Stopped : Phase::Fault;
    state.message = reason;
    if (!stopped)
      state.fault = (first.empty() ? reason : first) + "; STOP/OFF unconfirmed: " + detail;
    else
      state.fault = first;
    const bool operator_stop = std::any_of(deferred_stop.begin(), deferred_stop.end(),
        [](const auto &command) { return command.body.value("action", std::string{}) == "stop"; });
    const bool clean = (state.stop_confirmed || unchanged_since_connect) && settled_position &&
                       !position_uncertain &&
                       first.empty() && (!moving_before || (operator_stop && !parent_dead &&
                       millis() - heartbeat_ms.load() <= 3000)) &&
                       state.coordinates.trust == ReferenceTrust::Confirmed;
    if (clean) {
      state.coordinates.reason.clear();
      reference_restore = Json::object();
      state.reference_review_ack = true;
    }
    // Nothing moved since connect: keep a warning's own reason.
    if (!clean && state.coordinates.trust != ReferenceTrust::Missing &&
        !(unchanged_since_connect && state.coordinates.trust == ReferenceTrust::ReviewRequired)) {
      state.coordinates.trust = ReferenceTrust::ReviewRequired;
      state.coordinates.reason =
          position_uncertain ? "The controller's reply to a move was lost; check the machine "
                               "position before continuing"
          : stopped ? "The machine stopped during a move; check its position"
                    : "The stop position was not confirmed; check the machine position";
      state.reference_review_ack = false;
    }
    if (reference_store) {
      try {
        auto record = operation_record("Stopped");
        if (operation_kind == "program") {
          run_progress.finish(false);
          record = operation_record("Stopped");
          set_recovery_status(record);
        }
        auto coordinates = state.coordinates;
        auto machine = config;
        auto identity = controller_identity;
        auto shutdown = clean && quitting;
        auto record_operation = operation_started && moving_before;
        durability(
            [this, record, coordinates, machine, identity, clean, shutdown, record_operation] {
              if (record_operation)
                reference_store->checkpoint(record, coordinates, machine, clean, identity);
              else
                reference_store->save_reference(coordinates, machine, clean, shutdown,
                                                coordinates.reason, identity);
              if (record_operation && shutdown)
                reference_store->save_reference(coordinates, machine, true, true, {}, identity);
            },
            false, false);
      } catch (const std::exception &e) {
        persistence_failed = true;
        if (state.fault.empty())
          state.fault = e.what();
      }
    }
    if (running_project) {
      try {
        finish_project(false, operation_record("Stopped"));
      } catch (const std::exception &error) {
        persistence_failed = true;
        if (state.fault.empty()) state.fault = error.what();
      }
    }
    if (!running_pin_id.empty()) {
      try { finish_pin_run(false, operation_record("Stopped")); }
      catch (const std::exception &error) {
        persistence_failed=true;
        if(state.fault.empty()) state.fault=error.what();
      }
    }
    if (!running_surface_hash.empty()) {
      try { finish_surface_run(false, operation_record("Stopped")); }
      catch (const std::exception &error) {
        persistence_failed=true;if(state.fault.empty())state.fault=error.what();
      }
    }
    for (auto &e : deferred_stop)
      result(e, state.stop_confirmed ? "Applied" : "Indeterminate", state.message,
             {{"stop_confirmed", state.stop_confirmed}});
    deferred_stop.clear();
    for (auto &control : deferred_controls)
      result(control, "Applied", "Motion is stopped");
    deferred_controls.clear();
    for (auto &control : transitions)
      result(control, "Rejected", "Operation stopped");
    transitions.clear();
    jogging = false;
    submitted = false;
    paused = false;
    abort = false;
    resume_preparing = false;
    spindle_wait_until = {};
    publish();
  }
  void execute(const ipc::Envelope &e) {
    auto action = e.body.value("action", std::string{});
    std::optional<Reservation> starting;
    if (starts_operation(action)) {
      std::lock_guard lock(activation_mutex);
      if (reservation && reservation->command == e.command) {
        starting = std::move(reservation);
        reservation.reset();
      }
    }
    if (starting &&
        (starting->generation != state.generation || starting->base != state.operation ||
         starting->base != e.operation || e.boot != state.boot)) {
      for (auto &control : starting->early)
        if (control.body.value("action", std::string{}) != "activate")
          result(control, "Rejected",
                 "Controller session changed before the reserved operation started");
      result(e, "Rejected", "Controller session changed before the reserved operation started");
      return;
    }
    if (!current(e) && !starting) {
      result(e, "Rejected", "Expired controller session or operation");
      return;
    }
    activation_ready = starting && starting->activated;
    if (starting && starting->cancelled) {
      for (auto &control : starting->early)
        if (control.body.value("action", std::string{}) != "feed" &&
            control.body.value("action", std::string{}) != "jog_intent")
          result(control, "Rejected", "Operation cancelled before start");
      for (auto &control : deferred_controls)
        result(control, "Applied", "Jog cancelled before movement");
      deferred_controls.clear();
      state.operation = e.command;
      result(e, "Applied", "Operation cancelled before movement", {{"cancelled", true}});
      publish();
      return;
    }
    try {
      if(!urgent(action) && e.command<=companion_stop_fence.load())
        throw std::runtime_error("Cancelled by iPad Reset before dispatch; use the PC to enable again");
      if(e.body.contains("companion_guard")) {
        const auto &guard=e.body.at("companion_guard");
        if((action!="jog" && action!="probe") || state.phase!=Phase::Idle ||
            !state.armed || state.spindle_rpm!=0 ||
            guard.at("revision")!=Json(state.revision) || guard.at("counts")!=Json(state.coordinates.counts) ||
            toolchange.value("active",false))
          throw std::runtime_error("Machine changed before remote dispatch; review its position on the iPad");
      }
      if (controller && (starts_operation(action) || action == "spindle" || action == "home" ||
                         action == "confirm_home" || action == "work_zero" ||
                         action == "work_set" || action == "work_restore" ||
                         action == "fixture")) {
        const auto capabilities = controller->capabilities();
        auto reason = capability_blocker(
            capabilities,
            action == "run" && e.body.value("from_line", 1u) > 1 ? "restart" : action);
        if (!reason.empty())
          throw std::runtime_error(reason);
        if (starts_operation(action))
          require_execution_model(capabilities, ExecutionModel::HostTrajectory);
      }
      if (action == "discover") {
        stationary_disconnected();
        if (options.simulation_only)
          throw std::runtime_error("Hardware is disabled in this service instance");
        auto discovery = controllers::make_pokeys(options.dll);
        result(e, "Applied", "Controllers found", {{"devices", discovery->discover()}});
        return;
      }
      if (action == "connect") {
        if (state.connected)
          throw std::runtime_error("Disconnect the current session first");
        // A failed status poll leaves its transport and serial lease in
        // this owner. Retire both before acquiring the replacement; the
        // retained Home record keeps its existing uncertainty.
        if (controller) {
          try {
            controller->disconnect();
          } catch (...) {
            state.stop_confirmed = false;
          }
          controller.reset();
        }
        device_lease.reset();
        controller_identity = Json::object();
        state.armed = state.prepared = false;
        auto provider = e.body.value("provider", std::string("simulation"));
        if (provider != "simulation" && provider != "pokeys")
          throw std::runtime_error("Unsupported controller provider");
        physical = provider == "pokeys";
        auto device = e.body.value("device", Json::object());
        if (physical && options.simulation_only)
          throw std::runtime_error("Hardware is disabled in this service instance");
        if (physical && options.inherited_kill_job)
          throw std::runtime_error(
              "Launch ContourCNC outside the containing host job before connecting hardware; its "
              "close policy could terminate the motion service before STOP/OFF");
        if (physical) {
          auto conflicts =
              persistence::other_controller_processes(std::uint32_t(options.parent_pid));
          if (!conflicts.empty())
            throw std::runtime_error("Close competing controller software before connecting: " +
                                     conflicts.dump());
          const auto serial = device.value("serial", config.device_serial);
          if (!serial)
            throw std::runtime_error(
                "Find and select your PoKeys controller once before connecting");
          device["serial"] = serial;
          device_lease = std::make_unique<persistence::ExclusiveLease>(serial);
        }
        controller = physical ? controllers::make_pokeys(options.dll)
                              : controllers::make_simulator(options.simulation_speed);
        if (physical) {
          // DHCP addresses are not controller identity. Resolve the selected
          // serial on every explicit Connect, including recovery after a loss.
          const auto serial = device.at("serial").get<std::uint32_t>();
          state.message = "Finding PoKeys " + std::to_string(serial);
          publish();
          const auto found = controller->discover();
          const auto match = std::find_if(found.begin(), found.end(), [&](const Json &candidate) {
            return candidate.at("serial").get<std::uint32_t>() == serial;
          });
          if (match == found.end())
            throw std::runtime_error(
                "PoKeys " + std::to_string(serial) +
                " was not found. Check power and Ethernet, then click Connect.");
          device = *match;
          check();
        }
        auto s = controller->connect(device);
        controller_identity = s.details.value("identity", Json::object());
        cached_controller_status = s.details;
        cached_controller_status["raw_counts"] = s.all_counts;
        cached_inputs = Json::object();
        inputs_at = {};
        toolchange = Json::object();
        cached_diagnostics = Json::object();
        diagnostics_at = {};
        pause_session_us = pause_operation_us = 0;
        margin_session_us = margin_operation_us = UINT64_MAX;
        spindle_off_known = !physical;
        spindle_off_until = {};
        ++state.generation;
        state.connected = true;
        state.armed = state.prepared = false;
        state.fault.clear();
        state.phase = Phase::Connected;
        state.coordinates = Coordinates{};
        reference_store = std::make_unique<persistence::Store>(
            physical ? store.root() : store.root() / "simulation");
        const auto prior_program = reference_store->recovery();
        has_recovery = !prior_program.is_null();
        recovery_status = Json::object();
        if (has_recovery) set_recovery_status(prior_program);
        reference_store->restore_reference(state.coordinates, config, s.counts, !physical,
                                           controller_identity);
        reference_restore = reference_store->inspect_reference(config, s.counts, !physical,
                                                               controller_identity).json();
        state.coordinates.observe(s.counts, config);
        connect_all_counts = s.all_counts;
        motion_since_connect = false;
        state.reference_review_ack = false;
        state.message =
            physical ? "PoKeys connected; outputs remain disabled" : "Simulation connected";
      } else if (action == "disconnect") {
        if (controller) {
          stop_owned("Disconnected");
          controller->disconnect();
          controller.reset();
          device_lease.reset();
          controller_identity = Json::object();
        }
        ++state.generation;
        state.connected = state.prepared = state.armed = false;
        state.phase = Phase::Disconnected;
        state.fault.clear();
      } else if (action == "configuration") {
        stationary();
        result(e, "Applied", "Controller configuration",
               {{"configuration", controller->configuration()}});
        return;
      } else if (action == "diagnostics_read") {
        stationary();
        if (state.armed || state.spindle_rpm != 0)
          throw std::runtime_error("Disable motion before scanning additional controller inputs");
        cached_inputs = controller->idle_diagnostics();
        inputs_at = Clock::now();
        publish();
        result(e, "Applied", "Input snapshot read; timestamps identify cached readings",
               {{"inputs", cached_inputs}});
        return;
      } else if (action == "controller_settings_read" || action == "controller_settings_apply") {
        stationary();
        if (state.armed || state.spindle_rpm != 0)
          throw std::runtime_error("Disable motion before reading or applying controller settings");
        if (action == "controller_settings_read") {
          result(e, "Applied", "Controller settings read", {{"snapshot", controller->settings_snapshot()}});
          return;
        }
        if (e.body.value("expected_revision", ~0ull) != state.revision)
          throw std::runtime_error("Settings changed; read the controller again before applying");
        auto document = e.body.at("document");
        const auto before = controller->settings_snapshot();
        auto previous_settings = document.at("before"), fresh_settings = before;
        // Optional backlash inventory includes a live compensation register.
        // It is not writable and must not make unchanged settings look stale.
        previous_settings.erase("backlash");
        fresh_settings.erase("backlash");
        if (fresh_settings != previous_settings)
          throw std::runtime_error("Controller settings changed; read and review them again");
        auto host_mapping = config.hardware;
        host_mapping["probe_pin"] = config.probe_setup.value("pin_number", 19u);
        controllers::validate_pokeys_settings_edit(document.at("before"), document.at("after"), host_mapping);
        document["before"] = before;
        if (before.contains("backlash"))
          document["after"]["backlash"] = before.at("backlash");
        else
          document["after"].erase("backlash");
        controllers::validate_pokeys_settings_edit(before, document.at("after"), host_mapping);
        const auto backup = store.root() / "controller-backups" /
                            (state.boot + "-" + std::to_string(e.command) + ".json");
        durability([backup, before] { persistence::durable_json(backup, before); });
        if (controllers::pokeys_coordinate_mapping_changed(before, document.at("after"))) {
          const std::string reason = "Controller coordinate mapping changed; establish a fresh machine Home";
          state.coordinates.trust = ReferenceTrust::Missing;
          state.coordinates.homed = {};
          state.reference_review_ack = false;
          state.coordinates.reason = reason;
          reference_restore = Json::object();
          // The durable marker precedes the hardware write. A process exit or
          // incomplete write cannot revive the previous clean Home on reconnect.
          durability([this, reason] { reference_store->invalidate_reference_mapping(reason); }, false);
        }
        check();
        state.prepared = false;
        toolchange = Json::object();
        ++state.revision;
        try {
          const auto after = controller->apply_settings(document);
          if (controllers::pokeys_coordinate_mapping_changed(before, after)) {
            state.coordinates.trust = ReferenceTrust::Missing;
            state.coordinates.homed = {};
            state.reference_review_ack = false;
            state.coordinates.reason = "Controller coordinate mapping changed; review motor mapping and Home";
            reference_restore = Json::object();
          }
          cached_inputs = Json::object();
          inputs_at = {};
          state.message = "Controller settings verified; review mapping before Reset";
          result(e, "Applied", state.message, {{"snapshot", after}, {"backup", path_to_utf8(backup)}});
        } catch (const controllers::SettingsRefused &refused) {
          // Refused by the stopped/disabled guards before any write: nothing changed, so
          // this is neither a fault nor a reason to distrust Home.
          state.message = refused.what();
          result(e, "Rejected", state.message,
                 {{"backup", path_to_utf8(backup)}, {"error", refused.what()}});
          return;
        } catch (const std::exception &error) {
          state.message = "Controller settings outcome is uncertain; reconnect and read back before Reset";
          state.fault = error.what();
          state.phase = Phase::Fault;
          // A failed transaction may have changed direction or pin roles. Do not
          // treat its old coordinate evidence as freshly verified.
          if (state.coordinates.trust != ReferenceTrust::Missing) {
            state.coordinates.trust = ReferenceTrust::ReviewRequired;
            state.coordinates.reason = state.message;
            state.reference_review_ack = false;
          }
          result(e, "Indeterminate", state.message,
                 {{"backup", path_to_utf8(backup)}, {"readback_required", true},
                  {"error", error.what()}});
          return;
        }
        return;
      } else if (action == "probe_input") {
        stationary();
        if (state.armed || state.spindle_rpm != 0)
          throw std::runtime_error("Disable motion with Reset before testing probe contact");
        auto mapping = e.body.at("settings");
        // Contact commissioning reads the existing input. It cannot prepare,
        // arm, configure pins, or start a probe move, even with an unverified pin.
        mapping["input_verified"] = false;
        const auto input = controller->probe_input(mapping);
        // This command samples only the probe. Retiring the older full scan
        // prevents its GPIO/limit values from acquiring the probe's fresh age.
        cached_inputs = {{"probe", input}};
        inputs_at = Clock::now();
        result(e, "Applied", {}, {{"input", input}});
        return;
      } else if (action == "prepare") {
        prepare_controller();
      } else if (action == "reset") {
        stationary();
        if (state.armed) {
          stop_owned("Reset: motion disabled");
        } else {
          // After a controller stop (its watchdog state 101, a reported fault) only the
          // outputs-OFF reset that Prepare performs clears it, even on a connection that was
          // prepared before. Before 1.11.2 Reset then only re-verified and was refused ("state 101
          // ... verification did not reset it") until Disconnect and Connect.
          const bool controller_stopped =
              cached_controller_status.value("fault", false) ||
              cached_controller_status.value("engine_state", 0u) == 101u;
          if (!state.prepared || controller_stopped) {
            state.message = "Initializing controller";
            publish();
            prepare_controller();
          }
          // Stop queued during initialization wins before the motors arm.
          check();
          controller->arm();
          cleanup_attempted = false;
          state.armed = true;
          state.fault.clear();
          state.phase = Phase::Idle;
          state.message = "Motion enabled";
          check();
        }
      } else if (action == "home") {
        stationary();
        auto position = as_vec3(e.body.value("position", Json::array({0., 0., 0.})), "Home point");
        auto axes = e.body.value("axes", std::array<bool, 3>{true, true, true});
        auto next = state.coordinates;
        next.establish(position, config, axes);
        save_home(std::move(next));
        state.message = "Machine Home mapping saved; no motion commanded";
      } else if (action == "confirm_home") {
        stationary();
        if (state.coordinates.trust == ReferenceTrust::Missing ||
            std::none_of(state.coordinates.homed.begin(), state.coordinates.homed.end(),
                         [](bool value) { return value; }))
          throw std::runtime_error("No Home record exists");
        auto next = state.coordinates;
        next.trust = ReferenceTrust::Confirmed;
        next.reason.clear();
        save_home(std::move(next));
        state.message = "Retained Home confirmed";
      } else if (action == "confirm_retained_position") {
        stationary();
        if (!e.body.value("physical_position_unchanged", false))
          throw std::runtime_error("Confirm the machine is still at the saved physical position");
        auto next = reference_store->confirm_retained_position(
            config, state.coordinates.counts, !physical, controller_identity);
        save_home(std::move(next));
        state.message = "Saved physical position confirmed against current controller counters";
      } else if (action == "work_zero" || action == "work_set") {
        stationary();
        int axis = e.body.at("axis").get<int>();
        if (axis < 0 || axis > 2)
          throw std::runtime_error("Choose X, Y or Z");
        auto next = config;
        auto offset = config.get_work_offset();
        double value = action == "work_zero" ? 0. : e.body.at("value").get<double>();
        if (!std::isfinite(value))
          throw std::runtime_error("Work coordinate must be finite");
        offset[axis] = state.coordinates.machine[axis] - value;
        next.set_work_offset(offset);
        durability([this, next] { store.save_config(next); }, false);
        config = next;
        state.coordinates.offset = offset;
        ++state.revision;
        check();
        state.message = "Work offset saved";
      } else if (action == "work_restore") {
        // Undo of the latest work-zero change (1.12.0). Refused, writing nothing, unless the
        // fixture still holds the offset the console saw after that change.
        stationary();
        const auto fixture = e.body.value("fixture", config.active_fixture);
        const auto previous = as_vec3(e.body.at("offset"), "Previous work offset");
        const auto expected = as_vec3(e.body.at("expected_offset"), "Current work offset");
        const auto current = config.get_work_offset(fixture);
        for (int axis = 0; axis < 3; ++axis)
          if (std::abs(current[axis] - expected[axis]) > 1e-9)
            throw std::runtime_error("The work zero changed since; Undo not applied");
        auto next = config;
        next.set_work_offset(previous, fixture);
        durability([this, next] { store.save_config(next); }, false);
        config = next;
        state.coordinates.offset = config.get_work_offset();
        ++state.revision;
        check();
        state.message = "Work zero restored";
      } else if (action == "fixture") {
        stationary();
        auto fixture = e.body.at("fixture").get<std::string>();
        config.get_work_offset(fixture);
        auto next = config;
        next.active_fixture = fixture;
        durability([this, next] { store.save_config(next); }, false);
        config = next;
        state.coordinates.offset = config.get_work_offset();
        ++state.revision;
        check();
      } else if (action == "soft_limits") {
        stationary();
        if (!e.body.contains("expected_revision") ||
            e.body.at("expected_revision").get<std::uint64_t>() != state.revision)
          throw std::runtime_error("Settings changed; try Soft limits again");
        const bool enable = e.body.at("enabled").get<bool>();
        if (enable) {
          if (state.coordinates.trust == ReferenceTrust::Missing)
            throw std::runtime_error(
                "Soft limits need a saved machine Home. Set Home at a known machine point");
          for (int i = 0; i < 3; ++i) {
            if (!config.enabled_axes[i])
              continue;
            if (!state.coordinates.homed[i])
              throw std::runtime_error(std::string(1, "XYZ"[i]) +
                                       " needs a machine Home before enabling Soft limits");
            const auto position = state.coordinates.machine[i];
            if (position < config.minimum[i] - .5 / config.steps_per_mm[i] ||
                position > config.maximum[i] + .5 / config.steps_per_mm[i])
              throw std::runtime_error(std::string("Soft limits remain off: machine ") + "XYZ"[i] +
                                       " is " + std::to_string(position) + " mm; allowed range " +
                                       std::to_string(config.minimum[i]) + " to " +
                                       std::to_string(config.maximum[i]) +
                                       " mm. Jog inside the range first");
          }
        }
        auto next = config;
        next.soft_limits_enabled = enable;
        durability([this, next] { store.save_config(next); }, false);
        config = next;
        ++state.revision;
        check();
        state.message = enable ? "Soft limits enabled" : "Soft limits disabled";
      } else if (action == "probe_settings") {
        if (state.connected)
          stationary();
        if (e.body.value("expected_revision", ~0ull) != state.revision)
          throw std::runtime_error("Settings changed; reopen Probe to save the current values");
        const auto setup = e.body.at("settings");
        auto parsed = ProbeSettings::from_json(setup);
        // An unmeasured thickness may be saved for the contact-only test.
        if (!parsed.plate_thickness)
          parsed.plate_thickness = 1.;
        parsed.validate(true);
        if (!setup.value("input_verified", Json(false)).is_boolean())
          throw std::runtime_error("Invalid probe contact verification value");
        auto next = config;
        next.probe_setup = setup;
        durability([this, next] { store.save_config(next); }, false);
        config = next;
        ++state.revision;
        check();
        state.message = "Probe settings saved";
      } else if (action == "settings") {
        if (!e.body.contains("expected_revision") ||
            e.body.at("expected_revision").get<std::uint64_t>() != state.revision)
          throw std::runtime_error(
              "Settings changed since this edit began; review the current values");
        if (state.connected)
          stationary();
        if (state.armed)
          throw std::runtime_error("Disable motion before changing motor settings");
        auto next = MachineConfig::from_json(e.body.at("config"));
        const bool mapping_changed = coordinate_configuration_changed(config, next);
        const bool changed = mapping_changed || next.hardware != config.hardware;
        durability([this, next] { store.save_config(next); }, false);
        config = next;
        ++state.revision;
        if (changed) {
          state.prepared = false;
          if (mapping_changed) {
            state.coordinates.trust = ReferenceTrust::Missing;
            state.coordinates.homed = {};
            state.coordinates.reason = "Coordinate calibration changed; establish its machine Home";
            state.reference_review_ack = false;
            reference_restore = Json::object();
            toolchange = Json::object();
          }
        }
        state.coordinates.observe(state.coordinates.counts, config);
      } else if (action == "air_run") {
        stationary();
        state.air_run = e.body.at("enabled").get<bool>();
        if (state.air_run) {
          controller->spindle(0, 0);
          if (!spindle_off_known || state.spindle_rpm > 0)
            spindle_off_until =
                Clock::now() +
                std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(
                    physical ? config.hardware.value("spindle_stop_delay", 15.) : 0.));
          spindle_off_known = true;
          state.spindle_rpm = 0;
        }
        state.message = state.air_run ? "Air run: spindle commands inhibited"
                                      : "Program spindle commands enabled";
      } else if (action == "toolchange_confirm_length") {
        stationary();
        require_toolchange();
        if (state.spindle_rpm != 0)
          throw std::runtime_error("Stop the spindle before confirming the new tool");
        if (!e.body.value("touch_off_confirmed", false))
          throw std::runtime_error("Confirm the new cutter was touched off at the same work Z datum");
        if (config.tool_length_mode != "touch_off")
          throw std::runtime_error("Tool-change Z return requires touch-off tool length mode");
        toolchange["tool_z_reestablished"] = true;
        toolchange["confirmed_offset_z"] = config.get_work_offset()[2];
        toolchange["message"] = "New tool touch-off confirmed; Z return remains a separate action";
        state.message = toolchange.at("message");
      } else if (action == "toolchange_cancel") {
        stationary();
        toolchange = Json::object();
        state.message = "Saved tool-change return cancelled; no motion commanded";
      } else if (action == "spindle") {
        if(e.body.value("require_running",false) && state.spindle_rpm<=0)
          throw std::runtime_error("Spindle is OFF; use Spindle start and confirm before starting");
        // Priority OFF can overtake a queued manual start. Never let that older
        // command turn the spindle back on after OFF has been acknowledged.
        if (e.generation==manual_spindle_off_generation && e.command < last_manual_spindle_off)
          throw std::runtime_error("Spindle start cancelled by a newer OFF command");
        enabled();
        auto rpm = e.body.at("rpm").get<double>();
        auto dir = e.body.value("direction", 1);
        if (rpm > 0 && toolchange.value("active", false))
          throw std::runtime_error("Finish or cancel the saved tool change before starting the spindle");
        if (state.air_run && rpm > 0)
          throw std::runtime_error("Air run is active; spindle output is inhibited");
        controller->spindle(rpm, dir);
        if (rpm > 0)
          spindle_started = Clock::now();
        // Record what is running (on bit 1, reverse bit 2) so a program asking for the same
        // can keep it (1.12.0); before, a manual start left the direction unknown.
        output_flags = rpm > 0 ? (1u | (dir < 0 ? 2u : 0u)) : 0u;
        output_rpm = rpm > 0 ? rpm : 0.;
        if (rpm == 0 && (!spindle_off_known || state.spindle_rpm > 0))
          spindle_off_until =
              Clock::now() +
              std::chrono::duration_cast<Clock::duration>(
                  std::chrono::duration<double>(config.hardware.value("spindle_stop_delay", 15.)));
        spindle_off_known = rpm == 0;
        state.spindle_rpm = rpm;
      } else if (action == "probe") {
        enabled();
        if (e.body.value("expected_revision", state.revision) != state.revision)
          throw std::runtime_error("Settings changed; reopen Probe before starting");
        auto blocker = state.blocker(config, true);
        if (!blocker.empty())
          throw std::runtime_error(blocker);
        // The common blocker requires a trusted Home only with soft limits on.
        // Without limits, probing uses bounded relative travel and verified raw
        // counters; it does not establish or promote the machine reference.
        const auto probe_setup = e.body.value("settings", config.probe_setup);
        ProbeSettings::from_json(probe_setup).validate(physical);
        auto configured = config;
        configured.probe_setup = probe_setup;
        abort = false;
        state.operation = e.command;
        timing_begin(e);
        operation_kind = "probe";
        operation_origin = "probe";
        probe_progress = {{"phase", "Starting"}, {"message", "Preparing the probe contact check"}};
        state.line = 0;
        operation_started = false;
        run_air = true;
        jogging = false;
        spindle_interrupted = false;
        next_action = planner::Action::Pull;
        probe_active = true;
        active_plan.reset();
        state.phase = Phase::Planning;
        if (starting) {
          for (auto &control : starting->early)
            if (!mailbox.push(control))
              result(control, "Rejected", "Early control queue full");
          starting->early.clear();
        }
        publish();
        await_activation();
        // Publish the reserved operation before a durability wait services
        // priority messages; otherwise its activation can be consumed as stale.
        durability([this, configured] { store.save_config(configured); }, false);
        config = configured;
        ++state.revision;
        check();
        const auto initial = state.coordinates.machine, reference = state.coordinates.reference;
        const auto generation = state.generation;
        const auto operation = state.operation;
        auto probe_record = operation_record("Probing");
        auto probe_coordinates = state.coordinates;
        auto probe_config = config;
        auto identity = controller_identity;
        const bool prior_reference_ack = state.reference_review_ack;
        std::optional<controllers::Status> probe_initial_status;
        std::optional<controllers::Diagnostics> probe_initial_diagnostics;
        ProbeCallbacks callbacks;
        callbacks.before_motion = [&] {
          check();
          if (!operation_started) {
            durability(
                [this, probe_record, probe_coordinates, probe_config, identity] {
                  reference_store->mark_dirty(probe_record, probe_coordinates, probe_config,
                                              identity);
                },
                false);
            operation_started = true;
          }
          check();
        };
        callbacks.check_stop = [&] { check(); };
        callbacks.still_current = [&] {
          return state.generation == generation && state.operation == operation;
        };
        callbacks.refresh = [&] { refresh(); };
        callbacks.wait = [&](auto duration) {
          wait(std::chrono::duration_cast<std::chrono::microseconds>(duration));
        };
        bool probe_off_reported = false;
        callbacks.update = [&](const ProbeUpdate &update) {
          if (update.phase == "Spindle off" && !probe_off_reported) {
            probe_off_reported = true;
            // A spindle already known to be off does not owe a new coast-down wait.
            const bool was_off = spindle_off_known && state.spindle_rpm == 0;
            state.spindle_rpm = 0;
            spindle_off_known = true;
            if (!was_off)
              spindle_off_until =
                Clock::now() +
                std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(
                    config.hardware.value("spindle_stop_delay", 15.)));
          }
          state.message = update.message;
          probe_progress = update.json();
          state.coordinates.machine = update.position;
          publish();
        };
        callbacks.spindle_stop_remaining = [&]() -> double {
          const double full = config.hardware.value("spindle_stop_delay", 15.);
          if (!spindle_off_known || state.spindle_rpm > 0)
            return full;
          const auto at = Clock::now();
          return at < spindle_off_until
                     ? std::chrono::duration<double>(spindle_off_until - at).count()
                     : 0.;
        };
        callbacks.rearm = [&] {
          check();
          controller->arm();
          cleanup_attempted = false;
          state.armed = true;
        };
        callbacks.run_move = [&](auto move) { run_plan(move, config); };
        ProbeResult probe_result;
        try {
          probe_initial_status = controller->status();
          probe_initial_diagnostics = controller->diagnostics();
          probe_result = run_touch_off(config, initial, reference, probe_setup, *controller,
                                       !physical, callbacks, plan_options());
          cleanup_attempted = true;
          probe_active = false;
        } catch (...) {
          cleanup_attempted = true;
          probe_active = false;
          state.phase = Phase::Planning;
          // An input check can fail or be cancelled without ever reaching motion.
          // Preserve the existing Home only with a confirmed stop and unchanged
          // counters/topology/submission history. Never promote an uncertain Home.
          bool unchanged = false;
          if (!operation_started && !persistence_failed && callbacks.still_current() &&
              probe_initial_status && probe_initial_diagnostics) {
            try {
              const auto stopped = controller->status();
              const auto diagnostic = controller->diagnostics();
              const auto &before = *probe_initial_status;
              unchanged =
                  before.connected && before.armed && !before.fault && !before.streaming &&
                  !before.pending && !before.held && before.counts == probe_coordinates.counts &&
                  !probe_initial_diagnostics->uncertain && stopped.connected && !stopped.armed &&
                  !stopped.fault && !stopped.streaming && !stopped.pending && !stopped.held &&
                  stopped.stop_confirmed && diagnostic.stop_confirmed && !diagnostic.uncertain &&
                  stopped.axes == before.axes && stopped.counts == before.counts &&
                  stopped.all_counts == before.all_counts &&
                  diagnostic.accepted_slots == probe_initial_diagnostics->accepted_slots &&
                  diagnostic.submitted_batches == probe_initial_diagnostics->submitted_batches;
              if (unchanged) {
                const bool clean = probe_coordinates.trust == ReferenceTrust::Confirmed;
                durability(
                    [this, probe_coordinates, probe_config, identity, clean] {
                      reference_store->save_reference(probe_coordinates, probe_config, clean, false,
                                                      probe_coordinates.reason, identity);
                    },
                    false, false);
                state.coordinates = probe_coordinates;
                state.reference_review_ack = prior_reference_ack;
                state.armed = false;
                state.spindle_rpm = 0;
                state.stop_confirmed = true;
                state.phase = Phase::Stopped;
                state.fault.clear();
                submitted = paused = false;
              }
            } catch (...) {
              unchanged = false;
            }
          }
          if (!unchanged)
            operation_started = true; // Keep uncertain cleanup on the existing fault path.
          throw;
        }
        auto status = controller->status();
        if (!status.connected || status.armed || status.streaming || status.pending || status.fault)
          throw std::runtime_error(
              "Probe commit requires a confirmed stationary disabled controller");
        auto next = config;
        if (physical)
          next.probe_setup["input_verified"] = true;
        auto offset = next.get_work_offset();
        offset[2] = probe_result.work_offset_z;
        next.set_work_offset(offset);
        auto coordinates = state.coordinates;
        coordinates.observe(status.counts, next);
        state.armed = false;
        state.phase = Phase::Stopped;
        state.stop_confirmed = true;
        auto record = operation_record("Probe complete");
        record["config"] = next.to_json();
        record["machine"] = coordinates.machine;
        record["counts"] = coordinates.counts;
        durability(
            [this, next, coordinates, record, identity] {
              reference_store->checkpoint(record, coordinates, next, true, identity);
              store.save_config(next);
            },
            false, false);
        config = next;
        state.coordinates = coordinates;
        operation_started = false;
        ++state.revision;
        check();
        state.message = std::string(probe_result.passes == 2 ? "Both contacts agree; " : "Single touch verified; ") + config.active_fixture + " Z saved";
        publish();
        result(e, "Applied", state.message, probe_result.json());
        return;
      } else if (action == "run" || action == "mdi" || action == "go_zero" || action == "jog" ||
                 action == "toolchange_park" || action == "toolchange_return_xy" ||
                 action == "toolchange_return_z") {
        enabled();
        const bool tool_positioning = action.rfind("toolchange_", 0) == 0;
        if ((action == "run" || action == "mdi" || action == "go_zero") &&
            toolchange.value("active", false))
          throw std::runtime_error("Finish or cancel the saved tool change before starting another operation");
        abort = false;
        run_command = e.command;
        state.operation = e.command;
        timing_begin(e);
        operation_started = false;
        run_air = state.air_run;
        jogging = action == "jog";
        operation_kind = jogging ? "jog" : action == "run" ? "program" : "positioning";
        operation_origin = action;
        active_plan.reset();
        state.line = 0;
        state.feed_programmed = state.feed_effective = 0;
        jog_lease = jogging && !e.body.contains("step");
        jog_released = false;
        jog_release_accepted_us = 0;
        vector_change = false;
        spindle_interrupted = false;
        next_action = planner::Action::Pull;
        MachineConfig run_config = config;
        if (jogging) {
          jog_vector = as_vec3(e.body.at("vector"), "Jog vector");
          next_jog_vector = jog_vector;
          jog_input_generation = e.body.at("input_generation").get<std::uint64_t>();
          jog_deadline = Clock::now() + 250ms;
        }
        if (!jogging) {
          auto blocker = state.blocker(config, true);
          if (!blocker.empty())
            throw std::runtime_error(blocker);
        }
        state.phase = Phase::Planning;
        state.message = "Validating immutable operation";
        if (starting) {
          for (auto &control : starting->early)
            if (!mailbox.push(control))
              result(control, "Rejected", "Early control queue full");
          starting->early.clear();
        }
        publish();
        await_activation();
        std::string source;
        if (tool_positioning) {
          source = toolchange_source(action, e.body);
          run_air = true;
        } else if (action == "go_zero") {
          Vec3 target = state.coordinates.machine;
          auto work = e.body.value("space", std::string("work")) == "work";
          auto axes = e.body.value("axes", std::string("XY"));
          for (int i = 0; i < 3; ++i)
            if (axes.find("XYZ"[i]) != std::string::npos)
              target[i] = work ? config.get_work_offset()[i] : 0.;
          source = point_code(target, e.body.value("feed", 300.));
        } else if (action == "mdi")
          source = e.body.at("source").get<std::string>();
        else if (!jogging) {
          auto path = path_from_utf8(e.body.at("path").get<std::string>());
          auto text = std::make_shared<std::string>();
          durability([path, text] { *text = read_source(path); });
          source = std::move(*text);
          if (sha256(source) != e.body.at("source_hash").get<std::string>())
            throw std::runtime_error("G-code changed after review");
          if (e.body.at("config_signature").get<std::string>() != planner::config_signature(config))
            throw std::runtime_error("Machine/fixture/tool configuration changed after preview");
        }
        auto opts = plan_options();
        opts.feed_percent = jogging ? 100 : int(state.feed_override);
        opts.enforce_limits = run_config.soft_limits_enabled;
        auto initial = state.coordinates.machine;
        auto work_offset = (jogging || action == "go_zero" || tool_positioning)
                               ? Vec3{} : config.get_work_offset();
        if (action == "run") {
          initial = as_vec3(
              e.body.at(e.body.value("from_line", 1u) > 1 ? "original_start" : "preview_start"),
              "Reviewed program start");
          if (e.body.value("from_line", 1u) <= 1)
            for (int axis = 0; axis < 3; ++axis)
              if (std::abs(initial[axis] - state.coordinates.machine[axis]) >
                  .51 / config.steps_per_mm[axis])
                throw std::runtime_error(
                    "Machine start changed after preview; regenerate toolpath");
        }
        auto make_jog = [&] {
          return planner::jog_plan(run_config, state.coordinates.machine, state.coordinates.homed,
                                   jog_vector, e.body.value("feed", 300.),
                                   e.body.contains("step")
                                       ? std::optional<double>(e.body.at("step").get<double>())
                                       : std::nullopt,
                                   state.revision);
        };
        auto plan = [&] {
          TimingScope timing{*this, "planning"};
          return jogging ? make_jog()
                         : planner::plan(source, run_config, initial, work_offset, opts);
        }();
        if (!plan->tool_numbers.empty()) {
          auto reason = capability_blocker(controller->capabilities(), "tool_table");
          if (!reason.empty())
            throw std::runtime_error(reason);
        }
        if (action == "run" && e.body.value("from_line", 1u) > 1) {
          auto line = e.body.at("from_line").get<unsigned>();
          // The operator confirmed an approach computed from this position; refuse if the
          // machine has moved since, so the approach that runs is the one that was shown.
          if (e.body.contains("approach_from")) {
            const auto confirmed = as_vec3(e.body.at("approach_from"), "Confirmed restart position");
            for (int axis = 0; axis < 3; ++axis)
              if (std::abs(confirmed[axis] - state.coordinates.machine[axis]) >
                  .51 / config.steps_per_mm[axis])
                throw std::runtime_error(
                    "The machine moved after you confirmed the restart; press Cycle Start again");
          }
          // The plan starts where the machine stands and approaches the restart point itself
          // (lift, move, spindle, lower); the operator confirmed that in the Start cycle question.
          // A spindle already running at the restored speed and direction stays on (1.12.0).
          // The same decision run_plan makes, so the approach and the start always agree.
          const auto running = keepable_spindle();
          auto restart = programs::restart_plan(*plan, line, run_config, work_offset, opts,
                                                state.coordinates.machine, running);
          plan = restart.first;
        }
        if (action == "run")
          begin_project(e.body, *plan);
        if (action == "run")
          begin_pin_run(e.body, *plan);
        if (action == "run")
          begin_surface_run(e.body, *plan);
        do {
          run_plan(plan, run_config);
          if (!jogging || !vector_change || jog_released) {
            if (jogging && state.phase == Phase::Planning)
              complete_plan(false);
            break;
          }
          jog_vector = next_jog_vector;
          vector_change = false;
          next_action = planner::Action::Pull;
          run_config = config;
          try {
            plan = make_jog();
          } catch (const planner::PlanError &) {
            // The preceding direction has already drained and its counters
            // are verified. A rejected new target (e.g. Z+ at Z0) is not a
            // motion fault; commit that settled point before reporting it.
            complete_plan(false);
            throw;
          }
        } while (true);
        jogging = false;
        if (tool_positioning) {
          toolchange["active"] = action != "toolchange_return_z";
          if (action == "toolchange_return_xy")
            toolchange["return_xy_complete"] = true;
          toolchange["message"] = action == "toolchange_park"
                                      ? "Parked. Change the tool, then re-establish its work Z"
                                  : action == "toolchange_return_xy"
                                      ? "XY returned; Z stays at clearance until separately requested"
                                      : "Tool-change return complete; start the next operation explicitly";
          state.message = toolchange.at("message");
          publish();
        }
        result(e, "Applied", state.message, {{"end", state.coordinates.machine}});
        return;
      } else if (action == "stop" || action == "shutdown") {
        deferred_stop.push_back(e);
        if (action == "shutdown")
          quitting = true;
        stop_owned("Stopped by operator");
        return;
      } else if (action == "receipt") {
        auto saved = std::make_shared<Json>();
        auto id = e.body.at("id").get<std::uint64_t>();
        auto boot = state.boot;
        durability([this, saved, id, boot] { *saved = store.receipt(boot, id); });
        result(e, "Applied", "Saved result", {{"receipt", *saved}});
        return;
      } else
        throw std::runtime_error("Unsupported command: " + action);
      publish();
      result(e, "Applied", state.message);
    } catch (const Stopped &error) {
      stop_owned(error.what());
      if (starting)
        for (auto &control : starting->early)
          result(control, "Rejected", "Operation stopped before control applied");
      result(e, state.stop_confirmed ? "Applied" : "Indeterminate", "Operation stopped",
             {{"stop_confirmed", state.stop_confirmed}});
    } catch (const std::exception &error) {
      if (action == "connect" && !state.connected) {
        controller.reset();
        device_lease.reset();
        controller_identity = Json::object();
      }
      bool active = moving(state.phase) || state.phase == Phase::Held;
      std::string first = error.what();
      if (active && operation_started) {
        state.fault = first;
        stop_owned(first);
      } else {
        state.message = first;
        if (active)
          state.phase = state.armed ? Phase::Idle : Phase::Stopped;
        jogging = false;
        if (running_project) {
          try { finish_project(false, operation_record("Rejected before motion")); }
          catch (...) { persistence_failed = true; }
        }
        if (!running_pin_id.empty()) {
          try { finish_pin_run(false, operation_record("Rejected before motion")); }
          catch (...) { persistence_failed = true; }
        }
        if (!running_surface_hash.empty()) {
          try { finish_surface_run(false, operation_record("Rejected before motion")); }
          catch (...) { persistence_failed = true; }
        }
      }
      if (starting)
        for (auto &control : starting->early)
          result(control, "Rejected", "Initiating operation rejected");
      for (auto &control : transitions)
        result(control, "Rejected", "Initiating operation rejected");
      transitions.clear();
      result(e, "Rejected", first);
      publish();
    }
  }
  void stationary_disconnected() {
    if (state.connected)
      throw std::runtime_error("Disconnect before discovery or vendor configuration");
  }
  std::string boot_id() const {
    std::lock_guard lock(snapshot_mutex);
    return cached.value("boot", std::string{});
  }
  void loop() {
    try {
      if (!platform::raise_current_thread_priority())
        throw std::runtime_error("Cannot set the native motion owner's scheduling priority");
      while (!quitting) {
        controls();
        if (abort) {
          stop_owned("Client or operator requested Stop");
          continue;
        }
        if (auto e = mailbox.pop()) {
          e->owner_dispatch_monotonic_us = micros();
          execute(*e);
        } else {
          try {
            refresh();
          } catch (const ControllerFault &e) {
            // The controller answered: keep the connection so Reset can clear the stop.
            state.fault = e.what();
            stop_owned(e.what());
            state.prepared = false;
            publish();
          } catch (const std::exception &e) {
            state.fault = e.what();
            stop_owned(e.what());
            state.connected = false;
            ++state.generation;
            state.prepared = false;
            publish();
          }
          wake.wait(5000us);
        }
      }
      stop_owned("Service shutdown");
      if (controller) {
        try {
          controller->disconnect();
        } catch (const std::exception &e) {
          state.message = e.what();
        }
        controller.reset();
      }
    } catch (const std::exception &e) {
      state.fault = e.what();
      try {
        stop_owned(e.what());
      } catch (...) {
      }
    }
    if (controller) {
      try {
        controller->disconnect();
      } catch (...) {
      }
      controller.reset();
    }
    while (auto command = mailbox.control())
      result(*command, "Rejected", "Service is stopping");
    while (auto command = mailbox.pop())
      result(*command, "Rejected", "Service stopped before this command started");
    {
      std::lock_guard lock(activation_mutex);
      if (reservation) {
        for (auto &control : reservation->early)
          result(control, "Rejected", "Service stopped before operation started");
        reservation.reset();
      }
    }
    done = true;
  }
};
Core::Core(Options o, Sink s) : impl_(std::make_unique<Impl>(std::move(o), std::move(s))) {}
Core::~Core() {
  shutdown();
  if (impl_->worker.joinable())
    impl_->worker.join();
}
void Core::start() {
  impl_->worker = std::thread([this] { impl_->loop(); });
}
bool Core::enqueue(const ipc::Envelope &e) {
  auto action = e.body.value("action", std::string{});
  bool transient =
      action == "feed" || action == "jog_intent" || action == "activate" || action == "probe_input";
  bool emergency = urgent(action);
  const auto accepted_at = micros();
  if (impl_->done)
    return false;
  if (!transient) {
    std::lock_guard l(impl_->ledger_mutex);
    if (auto i = impl_->ledger.find(e.command); i != impl_->ledger.end()) {
      impl_->sink({ipc::Kind::Result, impl_->boot_id(), e.generation,
                   starts_operation(action) ? e.command : e.operation, e.command, i->second});
      return true;
    }
    if (impl_->pending.contains(e.command))
      return true;
    if (impl_->seen.contains(e.command) ||
        (e.command <= impl_->high_water && impl_->high_water - e.command > 4096))
      return false;
    // A rejected admission is still a consumed identity. Clearing space
    // later must never turn a previously rejected ID into new movement.
    impl_->high_water = std::max(impl_->high_water, e.command);
    impl_->seen.insert(e.command);
    while (!impl_->seen.empty() && impl_->high_water - *impl_->seen.begin() > 4096)
      impl_->seen.erase(impl_->seen.begin());
    if ((!emergency &&
         (impl_->pending.size() >= 128 || impl_->ledger.size() + impl_->pending.size() >= 256 ||
          impl_->persistence_failed)) ||
        (emergency && impl_->ledger.size() + impl_->pending.size() >= 272))
      return false;
    impl_->pending.insert(e.command);
  }
  bool reserved = false;
  if(action=="stop" && e.body.value("companion_reset",false)) {
    const auto s=snapshot();
    if(e.boot==s.value("boot",std::string{}) && e.generation==s.value("generation",0ull)) {
      auto before=impl_->companion_stop_fence.load();
      while(before<e.command && !impl_->companion_stop_fence.compare_exchange_weak(before,e.command)) {}
    }
  }
  if (starts_operation(action)) {
    auto state = snapshot();
    std::lock_guard lock(impl_->activation_mutex);
    auto phase = state.value("phase", std::string{});
    if (impl_->reservation || e.boot != state.value("boot", std::string{}) ||
        e.generation != state.value("generation", 0ull) ||
        e.operation != state.value("operation", 0ull) || phase == "Running" ||
        phase == "Planning" || phase == "Pausing" || phase == "Paused" || phase == "Finishing") {
      std::lock_guard pending_lock(impl_->ledger_mutex);
      impl_->pending.erase(e.command);
      return false;
    }
    impl_->reservation = Impl::Reservation{
        e.command, e.generation, e.operation, false, e.body.contains("step"), false, {}};
    reserved = true;
  }
  auto queued = e;
  queued.accepted_monotonic_us = accepted_at;
  queued.owner_dispatch_monotonic_us = 0;
  if (!impl_->mailbox.push(std::move(queued))) {
    {
      std::lock_guard l(impl_->ledger_mutex);
      impl_->pending.erase(e.command);
    }
    if (reserved) {
      std::lock_guard lock(impl_->activation_mutex);
      impl_->reservation.reset();
    }
    return false;
  }
  if (reserved)
    impl_->result(e, "Accepted", "Operation reserved; priority controls precede activation");
  impl_->wake.signal();
  return true;
}
void Core::heartbeat() { impl_->heartbeat_ms = millis(); }
void Core::acknowledge(std::uint64_t id) {
  std::lock_guard lock(impl_->ledger_mutex);
  if (impl_->durable.erase(id))
    impl_->ledger.erase(id);
  else if (impl_->ledger.contains(id))
    impl_->acknowledged.insert(id);
}
void Core::parent_lost() {
  impl_->parent_dead = true;
  impl_->wake.signal();
}
void Core::shutdown() {
  impl_->quitting = true;
  impl_->wake.signal();
}
bool Core::finished() const { return impl_->done; }
Json Core::snapshot() const {
  std::lock_guard l(impl_->snapshot_mutex);
  return impl_->cached;
}
std::string Core::boot() const {
  std::lock_guard l(impl_->snapshot_mutex);
  return impl_->cached.value("boot", std::string{});
}
} // namespace contour::service
