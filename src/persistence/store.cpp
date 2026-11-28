#include <QFile>
#include <QSaveFile>
#include <QString>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <contour/persistence.hpp>
#include <contour/platform/durable_file.hpp>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <chrono>
#include <string_view>
#include <thread>

namespace contour::persistence {
namespace fs = std::filesystem;
static QString qs(const fs::path &p) { return QString::fromStdWString(p.wstring()); }
static std::string python_float(double value) {
  if (!std::isfinite(value))
    throw std::invalid_argument("Non-finite legacy value");
  if (value == 0.)
    return std::signbit(value) ? "-0.0" : "0.0";
  char buf[64];
  auto [end, ec] = std::to_chars(buf, buf + 64, value, std::chars_format::scientific);
  if (ec != std::errc{})
    throw std::runtime_error("Float canonicalization failed");
  std::string s(buf, end), sign;
  if (s.front() == '-') {
    sign = "-";
    s.erase(0, 1);
  }
  auto e = s.find('e');
  int exponent = std::stoi(s.substr(e + 1));
  std::string digits = s.substr(0, e);
  digits.erase(std::remove(digits.begin(), digits.end(), '.'), digits.end());
  if (exponent >= -4 && exponent < 16) {
    int point = exponent + 1;
    if (point <= 0)
      return sign + "0." + std::string(-point, '0') + digits;
    if (point >= int(digits.size()))
      return sign + digits + std::string(point - int(digits.size()), '0') + ".0";
    return sign + digits.substr(0, point) + "." + digits.substr(point);
  }
  std::string m(1, digits.front());
  if (digits.size() > 1)
    m += "." + digits.substr(1);
  std::string ex = std::to_string(std::abs(exponent));
  if (ex.size() < 2)
    ex = "0" + ex;
  return sign + m + "e" + (exponent < 0 ? "-" : "+") + ex;
}
std::string legacy_canonical(const Json &j) {
  if (j.is_number_float())
    return python_float(j.get<double>());
  if (j.is_array()) {
    std::string out = "[";
    for (std::size_t i = 0; i < j.size(); ++i) {
      if (i)
        out += ", ";
      out += legacy_canonical(j[i]);
    }
    return out + "]";
  }
  if (j.is_object()) {
    std::string out = "{";
    bool first = true;
    for (auto it = j.begin(); it != j.end(); ++it) {
      if (!first)
        out += ", ";
      first = false;
      out += Json(it.key()).dump(-1, ' ', true) + ": " + legacy_canonical(it.value());
    }
    return out + "}";
  }
  return j.dump(-1, ' ', true);
}
Json read_json(const fs::path &path, std::uint64_t cap) {
  if (!fs::exists(path))
    return Json();
  if (fs::file_size(path) > cap)
    throw std::runtime_error("Settings exceed size limit: " + path_to_utf8(path));
  QFile f(qs(path));
  if (!f.open(QIODevice::ReadOnly))
    throw std::runtime_error("Cannot read " + path_to_utf8(path));
  return Json::parse(f.readAll().toStdString());
}
Json legacy_recovery(const fs::path &data) {
  auto pointer = read_json(data / "recovery" / "current.json");
  if (pointer.is_null())
    return pointer;
  auto id = pointer.at("session").get<std::string>();
  if (id.size() != 32 || id.find_first_not_of("0123456789abcdef") != std::string::npos)
    throw std::runtime_error("Invalid legacy recovery session");
  auto folder = data / "recovery" / "runs" / id;
  auto job = read_json(folder / "job.json", 64 * 1024 * 1024),
       state = read_json(folder / "state.json");
  if (job.is_null() || state.is_null() || job.value("session", std::string{}) != id ||
      state.value("session", std::string{}) != id)
    throw std::runtime_error("Legacy recovery files do not identify the same operation");
  if (sha256(legacy_canonical(job)) != pointer.at("job_checksum").get<std::string>())
    throw std::runtime_error("Legacy recovery setup checksum failed");
  auto source = job.at("source").get<std::string>();
  if (sha256(source) != job.at("source_hash").get<std::string>())
    throw std::runtime_error("Legacy recovery program checksum failed");
  auto config = MachineConfig::from_json(job.at("machine_config"));
  as_vec3(job.at("initial"), "Legacy original start");
  as_vec3(job.at("offset"), "Legacy work offset");
  as_vec3(job.at("reference"), "Legacy reference");
  as_vec3(state.at("position"), "Legacy checkpoint");
  Json signature = Json::object(), raw = config.to_json();
  for (const auto *field : {"enabled_axes", "steps_per_mm", "max_feed", "acceleration", "minimum",
                            "maximum", "tool_lengths"})
    signature[field] = raw.at(field);
  if (!config.soft_limits_enabled)
    signature["soft_limits_enabled"] = false;
  if (config.tool_length_mode != "table") {
    signature["tool_length_mode"] = config.tool_length_mode;
    signature["tool_lengths"] = config.effective_tool_lengths();
  }
  signature["active_fixture"] = config.active_fixture;
  signature["work_offsets"] = config.get_work_offsets();
  if (sha256(legacy_canonical(signature)) != job.at("config_signature").get<std::string>())
    throw std::runtime_error("Legacy recovery machine signature failed");
  if (!state.at("line").is_number_integer() || state.at("line").get<std::int64_t>() < 0)
    throw std::runtime_error("Invalid legacy submitted line");
  return {{"source", source},
          {"source_hash", job.at("source_hash")},
          {"original_start", job.at("initial")},
          {"reference", job.at("reference")},
          {"config", config.to_json()},
          {"outcome", state.value("phase", std::string("Unknown"))},
          {"last_submitted_line", state.at("line")},
          {"line_is_physical_position", false},
          {"simulation", job.at("simulation")},
          {"air_run", job.value("spindle_inhibited", false)},
          {"automatic_resume", false}};
}
std::string recovery_context_blocker(const Json &record, const MachineConfig &current,
                                     const Vec3 &reference, bool physical,
                                     const std::string &engine_hash) {
  try {
    as_vec3(record.at("original_start"), "Saved original start");
    if (record.contains("simulation") && record.at("simulation").get<bool>() == physical)
      return "The saved job belongs to a different controller mode";
    if (record.contains("physical") && record.at("physical").get<bool>() != physical)
      return "The saved job belongs to a different controller mode";
    auto saved = MachineConfig::from_json(record.at("config")).to_json();
    auto now = current.to_json();
    saved.erase("setup_source");
    now.erase("setup_source");
    if (saved != now)
      return "Machine settings, fixtures or tool lengths differ from the saved "
             "job";
    auto saved_reference = as_vec3(record.at("reference"), "Saved Home mapping");
    for (int axis = 0; axis < 3; ++axis)
      if (std::abs(saved_reference[axis] - reference[axis]) > 1e-9)
        return "The machine Home mapping differs from the saved job";
    if (!record.contains("engine_hash") ||
        record.at("engine_hash").get<std::string>() != engine_hash)
      return "The saved job was made with a different or unrecorded engine "
             "build";
    return {};
  } catch (const std::exception &error) {
    return std::string("The saved restart context is incomplete: ") + error.what();
  }
}
static void durable_bytes_once(const fs::path &path, const std::string &data) {
  QSaveFile f(qs(path));
  f.setDirectWriteFallback(false);
  if (!f.open(QIODevice::WriteOnly) ||
      f.write(data.data(), qint64(data.size())) != qint64(data.size()) || !f.flush())
    throw std::runtime_error("Cannot persist " + path_to_utf8(path));
  if (!platform::flush_file_to_disk(f.handle()))
    throw std::runtime_error("Durable flush failed: " + path_to_utf8(path));
  if (!f.commit())
    throw std::runtime_error("Atomic replacement failed: " + path_to_utf8(path));
  // Nothing to do on Windows; elsewhere the rename is durable only after this.
  if (!platform::flush_directory_to_disk(path.parent_path()))
    throw std::runtime_error("Durable flush failed: " + path_to_utf8(path));
}
// 1.12.0: a reader that holds the file for a moment (antivirus, another window, a polling
// check) makes the atomic rename fail with a sharing violation. Try again briefly: three
// tries, 10 ms apart, so a caller on the motion thread waits at most about 20 ms more.
void durable_bytes(const fs::path &path, const std::string &data) {
  fs::create_directories(path.parent_path());
  for (int attempt = 0;; ++attempt) {
    try {
      durable_bytes_once(path, data);
      return;
    } catch (const std::runtime_error &error) {
      if (attempt >= 2 || std::string_view(error.what()).find("Atomic replacement failed") != 0)
        throw;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}
void durable_json(const fs::path &p, const Json &j) { durable_bytes(p, j.dump(2)); }
static void retain_previous(const fs::path &path) {
  if (!fs::exists(path))
    return;
  if (fs::file_size(path) > 16 * 1024 * 1024)
    throw std::runtime_error("Existing durable record exceeds retention limit");
  QFile current(qs(path));
  if (!current.open(QIODevice::ReadOnly))
    throw std::runtime_error("Cannot retain previous record: " + path_to_utf8(path));
  auto previous = path;
  previous.replace_extension(".previous.json");
  durable_bytes(previous, current.readAll().toStdString());
}
Store::Store(fs::path root) : root_(fs::absolute(root).lexically_normal()) {
  fs::create_directories(root_);
}
MachineConfig Store::load_config() const {
  auto j = read_json(root_ / "machine.json");
  return j.is_null() ? MachineConfig{} : MachineConfig::from_json(j);
}
void Store::save_config(const MachineConfig &c) {
  durable_json(root_ / "machine.json", c.to_json());
}
Json Store::import_legacy(const fs::path &source) {
  const auto src = fs::weakly_canonical(source), dst = fs::weakly_canonical(root_);
  auto inside = [](const fs::path &a, const fs::path &b) {
    auto rel = a.lexically_relative(b);
    return !rel.empty() && *rel.begin() != L"..";
  };
  if (src == dst || inside(src, dst) || inside(dst, src))
    throw std::runtime_error("Legacy and native data directories must be separate");
  if (fs::exists(root_ / "machine.json") || fs::exists(root_ / "migration.json"))
    throw std::runtime_error("Native profile already exists; import never overwrites it");
  auto config = MachineConfig::from_json(read_json(src / "machine.json"));
  Json manifest = {{"version", 1},
                   {"source", path_to_utf8(src)},
                   {"recorded", utc_now()},
                   {"files", Json::array()}};
  std::uint64_t total = 0;
  for (auto &entry : fs::recursive_directory_iterator(src)) {
    if (entry.is_symlink())
      throw std::runtime_error("Legacy import cannot follow symlinks");
    if (!entry.is_regular_file())
      continue;
    auto size = entry.file_size();
    if (size > 512ull * 1024 * 1024 || (total += size) > 2ull * 1024 * 1024 * 1024)
      throw std::runtime_error("Legacy import exceeds 2 GiB budget");
    if (entry.path().extension() == ".json") {
      auto j = read_json(entry.path());
      if (j.is_object() && j.contains("record") && j.contains("checksum")) {
        if (sha256(legacy_canonical(j.at("record"))) != j.at("checksum").get<std::string>())
          throw std::runtime_error("Legacy record checksum mismatch: " +
                                   path_to_utf8(entry.path()));
      }
    }
    auto rel = entry.path().lexically_relative(src);
    auto target = root_ / "legacy" / rel;
    fs::create_directories(target.parent_path());
    if (!fs::exists(target))
      fs::copy_file(entry.path(), target);
    auto hash = file_sha256(path_to_utf8(entry.path()));
    if (file_sha256(path_to_utf8(target)) != hash)
      throw std::runtime_error("Import copy failed checksum");
    manifest["files"].push_back({{"path", path_to_utf8(rel)}, {"bytes", size}, {"sha256", hash}});
  }
  auto oldref = read_json(src / "machine-reference.json");
  if (oldref.is_object() && oldref.contains("record")) {
    auto record = oldref.at("record");
    record["native_imported"] = true;
    record["clean_shutdown"] = false;
    durable_json(root_ / "reference.json",
                 {{"schema", 2}, {"record", record}, {"checksum", sha256(record.dump())}});
  }
  // Histories and unfinished jobs are preserved verbatim; importing never
  // resumes them.
  for (auto name : {"ui-state.json", "file-history.json"})
    if (fs::exists(src / name))
      durable_json(root_ / name, read_json(src / name));
  save_config(config);
  durable_json(root_ / "migration.json", manifest);
  return manifest;
}
Json Store::load_reference() const {
  auto j = read_json(root_ / "reference.json");
  if (j.is_null())
    return j;
  if (j.value("schema", 0) != 2 || !j.contains("record") ||
      sha256(j.at("record").dump()) != j.value("checksum", std::string{}))
    throw std::runtime_error("Saved Home checksum failed; original record retained");
  return j.at("record");
}
static std::string reference_mapping_blocker(const fs::path &root) {
  const auto path = root / "reference-mapping-invalid.json";
  if (!fs::exists(path))
    return {};
  const auto marker = read_json(path, 16 * 1024);
  if (!marker.is_object() || marker.value("schema", 0) != 1 ||
      !marker.contains("reason") || !marker.at("reason").is_string())
    throw std::runtime_error("Invalid Home mapping uncertainty marker; establish fresh Home");
  auto reason = marker.at("reason").get<std::string>();
  if (reason.empty() || reason.size() > 2048 || reason.find('\0') != std::string::npos)
    throw std::runtime_error("Invalid Home mapping uncertainty reason; establish fresh Home");
  return reason;
}
void Store::invalidate_reference_mapping(const std::string &reason) {
  if (reason.empty() || reason.size() > 2048 || reason.find('\0') != std::string::npos)
    throw std::invalid_argument("Home mapping invalidation requires a bounded reason");
  durable_json(root_ / "reference-mapping-invalid.json",
               {{"schema", 1}, {"reason", reason}, {"recorded", utc_now()},
                {"requires_fresh_home", true}});
}
void Store::save_prepared_config(const MachineConfig &before, const MachineConfig &after) {
  auto permitted = before;
  permitted.hardware["fingerprint"] = after.hardware.at("fingerprint");
  if (after.hardware.contains("approval_snapshot")) {
    if (after.hardware.value("approval_snapshot_schema", 0) != 1 ||
        !after.hardware.at("approval_snapshot").is_object() ||
        after.hardware.at("approval_snapshot").at("fingerprint") !=
            after.hardware.at("fingerprint"))
      throw std::runtime_error("Invalid retained controller approval");
    permitted.hardware["approval_snapshot"] = after.hardware.at("approval_snapshot");
    permitted.hardware["approval_snapshot_schema"] = 1;
  }
  if (permitted.to_json() != after.to_json())
    throw std::runtime_error("Outputs-OFF approval cannot change machine calibration or mapping");
  auto record = load_reference();
  if (record.is_object() && record.value("serial", 0u) == before.device_serial &&
      record.at("calibration").at("steps_per_mm") == Json(before.steps_per_mm) &&
      record.at("calibration").at("enabled_axes") == Json(before.enabled_axes) &&
      record.at("calibration").value("controller_axes", 3u) == before.hardware.value("axes", 3u) &&
      record.at("calibration").value("direction_invert_mask", 0u) ==
          before.hardware.value("direction_invert_mask", 0u) &&
      record.at("calibration").value("controller_fingerprint", Json()) ==
          before.hardware.at("fingerprint")) {
    // Write the exact equivalence first. Either old or new machine.json is then
    // valid if a crash interrupts this commit. No trust or dirty marker changes.
    record["calibration"]["prepared_fingerprint"] = after.hardware.at("fingerprint");
    retain_previous(root_ / "reference.json");
    durable_json(root_ / "reference.json",
                 {{"schema", 2}, {"record", record}, {"checksum", sha256(record.dump())}});
  }
  save_config(after);
}
Json ReferenceRestoreReport::json() const {
  const char *name = status == ReferenceRestoreStatus::Restored ? "restored"
                     : status == ReferenceRestoreStatus::ReviewRequired ? "review_required"
                     : status == ReferenceRestoreStatus::Incompatible ? "incompatible" : "missing";
  return {{"status", name}, {"mapping_compatible", mapping_compatible},
          {"counters_match", counters_match},
          {"can_confirm_retained_position", can_confirm_retained_position},
          {"position_kept", position_kept},
          {"saved_machine", saved_machine}, {"saved_reference", saved_reference},
          {"saved_counts", saved_counts}, {"reason", reason},
          {"physical_position_proven", false}};
}
static ReferenceRestoreReport assess_reference(const Json &outer, const MachineConfig &c,
                                               const Counts3 &counts, bool simulation,
                                               const Json &identity, bool dirty) {
  ReferenceRestoreReport report;
  if (outer.is_null())
    return report;
  // A non-motion shutdown after a counter reset must not replace the original
  // stationary checkpoint with coordinates derived from the reset counters.
  // This candidate remains operator-confirmed only; any dirty motion marker
  // prevents its use for confirmation, even across another application reopen.
  const auto &j = outer.value("retained_counter_reset", false)
                      ? outer.at("last_stationary_checkpoint") : outer;
  const auto &calibration = j.at("calibration");
  const auto steps = as_vec3(calibration.at("steps_per_mm"), "Saved calibration");
  report.saved_reference = as_vec3(j.at("reference"), "Saved Home");
  report.saved_machine = as_vec3(j.at("machine"), "Saved machine position");
  const auto &homed = j.at("homed_axes");
  const auto &raw = j.at("raw_counts");
  if (!homed.is_array() || homed.size() != 3 || !raw.is_array() || raw.size() < 3 || raw.size() > 8)
    throw std::runtime_error("Invalid saved Home axis record; original retained");
  for (const auto &n : raw)
    if (!n.is_number_integer() || n.get<double>() < INT32_MIN || n.get<double>() > INT32_MAX)
      throw std::runtime_error("Invalid saved raw controller counter");
  bool complete = true;
  for (unsigned i = 0; i < 3; ++i) {
    if (!homed[i].is_boolean() || steps[i] <= 0)
      throw std::runtime_error("Invalid saved Home confirmation or calibration");
    report.saved_counts[i] = raw[i].get<std::int64_t>();
    const int saved_sign = (calibration.value("direction_invert_mask", 0u) & (1u << i)) ? -1 : 1;
    if (std::abs(saved_sign * double(report.saved_counts[i]) / steps[i] -
                 report.saved_reference[i] - report.saved_machine[i]) > 1e-7)
      throw std::runtime_error("Saved Home mapping and counters disagree; original retained");
    if (c.enabled_axes[i] && !homed[i].get<bool>())
      complete = false;
  }
  // Fingerprints include unrelated inputs, spindle outputs and approval metadata.
  // They are still checked by controller preparation, not by Home calibration.
  const auto saved_slots = calibration.value("controller_axes", 3u);
  const auto current_slots = c.hardware.value("axes", 3u);
  const bool same_xyz_slots = saved_slots >= 3 && saved_slots <= 8 &&
      current_slots >= 3 && current_slots <= 8 &&
      calibration.value("controlled_axes_mask", 7u) == 7 &&
      c.hardware.value("controlled_axes_mask", 7u) == 7;
  const bool compatible = j.value("serial", 0u) == c.device_serial &&
      steps == c.steps_per_mm && calibration.at("enabled_axes") == Json(c.enabled_axes) &&
      (saved_slots == current_slots || same_xyz_slots) &&
      calibration.value("controlled_axes_mask", 7u) == c.hardware.value("controlled_axes_mask", 7u) &&
      calibration.value("direction_invert_mask", 0u) == c.hardware.value("direction_invert_mask", 0u);
  report.mapping_compatible = compatible;
  report.counters_match = report.saved_counts == counts;
  if (!compatible) {
    report.status = ReferenceRestoreStatus::Incompatible;
    report.reason = "Saved Home is retained but its device, axis mapping, motor direction or "
                    "steps/mm differs; establish Home for the current calibration";
    return report;
  }
  const bool identity_matches = identity.is_null() || identity.empty() ||
      j.value("device_identity", Json()) == identity;
  // A 1.11 record may carry the older stationary checkpoint beside the last saved position
  // (retained_counter_reset). The work offsets were set against the last saved one, so keep
  // those numbers and ask for a check.
  const bool retained_reset = outer.value("retained_counter_reset", false);
  const bool clean = j.value("clean", false) && j.value("valid", false) &&
      !j.value("native_imported", false) && identity_matches && !dirty && !retained_reset;
  // 1.12.0: when the counters changed (a controller power cycle restarts them at 0),
  // the saved machine position is kept on the new counters instead of applying the
  // old reference to them. The numbers never change; only the trust and the reason do.
  report.position_kept = complete && !report.counters_match;
  if (retained_reset && complete) {
    report.saved_machine = as_vec3(outer.at("machine"), "Saved machine position");
    report.position_kept = true;
  }
  const bool power_cycle = counts == Counts3{};
  report.can_confirm_retained_position =
      clean && complete && !report.counters_match && !report.position_kept;
  if (clean && complete && (report.counters_match || power_cycle)) {
    report.status = ReferenceRestoreStatus::Restored;
    if (report.position_kept)
      report.reason = kHomeKeptPowerCycle;
    else if (simulation)
      report.reason = "Simulation Home restored from a separate simulation profile";
  } else {
    report.status = ReferenceRestoreStatus::ReviewRequired;
    report.reason = !complete ? "One or more enabled axes have no saved Home mapping"
        : !identity_matches ? "Firmware or hardware identity differs; review the retained Home mapping"
        : report.position_kept ? (clean ? kHomeKeptMoved : kHomeKeptUnclean)
        : j.value("uncertainty", std::string{});
    if (report.reason.empty())
      report.reason = "The last move did not finish normally; check the machine position";
  }
  return report;
}
ReferenceRestoreReport Store::inspect_reference(const MachineConfig &c, const Counts3 &counts,
                                                bool simulation, const Json &identity) const {
  auto report = assess_reference(load_reference(), c, counts, simulation, identity,
                                 fs::exists(root_ / "dirty.json"));
  const auto mapping_blocker = reference_mapping_blocker(root_);
  if (!mapping_blocker.empty()) {
    report.status = ReferenceRestoreStatus::Incompatible;
    report.mapping_compatible = false;
    report.can_confirm_retained_position = false;
    report.reason = mapping_blocker + "; establish fresh machine Home. The prior record is retained";
  }
  return report;
}
bool Store::restore_reference(Coordinates &q, const MachineConfig &c, const Counts3 &counts,
                              bool simulation, const Json &identity) const {
  if (!reference_mapping_blocker(root_).empty())
    return false;
  const auto j = load_reference();
  const auto report = assess_reference(j, c, counts, simulation, identity,
                                       fs::exists(root_ / "dirty.json"));
  if (!report.mapping_compatible)
    return false;
  Coordinates restored;
  restored.reference = report.saved_reference;
  restored.homed = j.at("homed_axes").get<std::array<bool, 3>>();
  restored.observe(counts, c);
  if (report.position_kept)
    restored.establish(report.saved_machine, c, restored.homed);
  restored.trust = report.status == ReferenceRestoreStatus::Restored
                       ? ReferenceTrust::Confirmed : ReferenceTrust::ReviewRequired;
  restored.reason = report.reason;
  q = std::move(restored);
  return true;
}
Coordinates Store::confirm_retained_position(const MachineConfig &c, const Counts3 &counts,
                                            bool simulation, const Json &identity) const {
  const auto report = inspect_reference(c, counts, simulation, identity);
  if (!report.can_confirm_retained_position)
    throw std::runtime_error("Retained position confirmation is unavailable: " + report.reason);
  Coordinates next;
  next.observe(counts, c);
  next.establish(report.saved_machine, c);
  next.reason = "Operator confirmed retained physical position after controller counter change";
  return next;
}
void Store::save_reference(const Coordinates &q, const MachineConfig &c, bool clean, bool shutdown,
                           const std::string &reason, const Json &identity) {
  if (q.trust == ReferenceTrust::Missing)
    return;
  clean = clean && q.trust == ReferenceTrust::Confirmed;
  Json raw = Json::array();
  for (auto n : q.counts)
    raw.push_back(n);
  while (raw.size() < 8)
    raw.push_back(0);
  Json record = {{"version", 1},
                 {"serial", c.device_serial},
                 {"calibration",
                  {{"steps_per_mm", c.steps_per_mm},
                   {"enabled_axes", c.enabled_axes},
                   {"controller_axes", c.hardware.value("axes", 3u)},
                   {"controlled_axes_mask", c.hardware.value("controlled_axes_mask", 7u)},
                   {"direction_invert_mask", c.hardware.value("direction_invert_mask", 0u)},
                   {"controller_fingerprint", c.hardware.value("fingerprint", Json())}}},
                 {"reference", q.reference},
                 {"homed_axes", q.homed},
                 {"raw_counts", raw},
                 {"machine", q.machine},
                 {"valid", true},
                 {"clean", clean},
                 {"clean_shutdown", clean && shutdown},
                 {"uncertainty", clean ? "" : reason},
                 {"recorded", utc_now()},
                 {"checkpoint_recorded", utc_now()}};
  if (!identity.is_null() && !identity.empty())
    record["device_identity"] = identity;
  if (!clean && reason.empty())
    record["uncertainty"] = q.reason;
  if (!clean && q.trust == ReferenceTrust::ReviewRequired &&
      !fs::exists(root_ / "dirty.json")) {
    const auto previous = load_reference();
    const auto retained = assess_reference(previous, c, q.counts, false, identity, false);
    if (retained.can_confirm_retained_position && q.reference == retained.saved_reference) {
      auto checkpoint = previous.value("retained_counter_reset", false)
                            ? previous.at("last_stationary_checkpoint") : previous;
      checkpoint.erase("last_stationary_checkpoint");
      checkpoint.erase("retained_counter_reset");
      record["last_stationary_checkpoint"] = std::move(checkpoint);
      record["retained_counter_reset"] = true;
    }
  }
  retain_previous(root_ / "reference.json");
  durable_json(root_ / "reference.json",
               {{"schema", 2}, {"record", record}, {"checksum", sha256(record.dump())}});
  if (clean && fs::exists(root_ / "dirty.json") && !fs::remove(root_ / "dirty.json"))
    throw std::runtime_error("Cannot retire the saved uncertainty marker");
  // The service makes reference state Missing before writing controller
  // settings. It can supply a clean Confirmed state here only after a new
  // explicit manual Home; stale retained-confirmation actions remain blocked.
  if (clean && fs::exists(root_ / "reference-mapping-invalid.json") &&
      !fs::remove(root_ / "reference-mapping-invalid.json"))
    throw std::runtime_error("Cannot retire the saved Home mapping invalidation marker");
}
static void retain_file_job(const fs::path &root, const Json &op) {
  if (op.value("kind", std::string{}) != "program" || op.value("origin", std::string{}) != "run" ||
      op.value("source_path", std::string{}).empty())
    return;
  retain_previous(root / "last-program.json");
  durable_json(root / "last-program.json", op);
}
void Store::mark_dirty(const Json &op, const Coordinates &q, const MachineConfig &c,
                       const Json &identity) {
  durable_json(root_ / "dirty.json",
               {{"recorded", utc_now()}, {"operation", op}, {"uncertain", true}});
  save_reference(q, c, false, false, "A move was in progress; check the machine position",
                 identity);
  retain_previous(root_ / "recovery.json");
  durable_json(root_ / "recovery.json", op);
  retain_file_job(root_, op);
}
void Store::checkpoint(const Json &op, const Coordinates &q, const MachineConfig &c, bool clean,
                       const Json &identity) {
  retain_previous(root_ / "recovery.json");
  durable_json(root_ / "recovery.json", op);
  retain_file_job(root_, op);
  save_reference(q, c, clean, false, clean ? "" : "Operation ended without a verified position",
                 identity);
}
Json Store::recovery() const {
  // Jogging and probing have their own recovery observations, but must not
  // replace the last file job the operator may explicitly choose to recover.
  auto program = read_json(root_ / "last-program.json");
  return program.is_null() ? read_json(root_ / "recovery.json") : program;
}
void Store::program_progress(const Json &record) {
  if (record.value("kind", std::string{}) != "program" ||
      record.value("origin", std::string{}) != "run") return;
  retain_previous(root_ / "recovery.json");
  durable_json(root_ / "recovery.json", record);
  retain_file_job(root_, record);
}
void Store::receipt(const std::string &boot, std::uint64_t command, const Json &j) {
  if (boot.find_first_not_of("0123456789abcdef-") != std::string::npos)
    throw std::runtime_error("Invalid service identity");
  durable_json(root_ / "receipts" / boot / (std::to_string(command) + ".json"), j);
}
Json Store::receipt(const std::string &boot, std::uint64_t command) const {
  if (boot.find_first_not_of("0123456789abcdef-") != std::string::npos)
    throw std::runtime_error("Invalid service identity");
  return read_json(root_ / "receipts" / boot / (std::to_string(command) + ".json"), 64 * 1024);
}
void Store::append_event(const Json &j) {
  auto path = root_ / "events.jsonl";
  if (fs::exists(path) && fs::file_size(path) > 8 * 1024 * 1024) {
    auto old = root_ / "events.previous.jsonl";
    std::error_code ec;
    fs::remove(old, ec);
    fs::rename(path, old);
  }
  std::ofstream f(path, std::ios::app | std::ios::binary);
  f << j.dump() << '\n';
  if (!f)
    throw std::runtime_error("Event log write failed");
}
} // namespace contour::persistence
