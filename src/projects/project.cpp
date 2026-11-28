#include <contour/projects.hpp>
#include <contour/persistence.hpp>
#include <QLockFile>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace contour::projects {
namespace fs = std::filesystem;
using namespace domain;
namespace {
constexpr std::uint64_t project_limit = 4 * 1024 * 1024;
constexpr std::uint64_t source_limit = 32 * 1024 * 1024;
void text(const std::string &s, std::size_t cap, const char *name, bool empty = true) {
  if ((!empty && s.empty()) || s.size() > cap || s.find('\0') != std::string::npos)
    throw std::invalid_argument(std::string("Invalid ") + name);
}
void valid_id(const std::string &s) {
  text(s, 80, "project/setup/operation identity", false);
  if (s.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-") !=
      std::string::npos)
    throw std::invalid_argument("Invalid project/setup/operation identity characters");
}
void point(const Vec3 &p) {
  for (auto x : p)
    if (!std::isfinite(x) || std::abs(x) > 1000000.)
      throw std::invalid_argument("Project coordinate is not finite or exceeds 1000000 mm");
}
void tree(const Json &j, unsigned depth, std::size_t &nodes, std::size_t limit = 8192) {
  if (depth > 16 || ++nodes > limit)
    throw std::invalid_argument("Project context exceeds structural limits");
  if (j.is_number_float() && !std::isfinite(j.get<double>()))
    throw std::invalid_argument("Project context contains non-finite numbers");
  if (j.is_string())
    text(j.get<std::string>(), 16384, "project context string");
  if (j.is_structured())
    for (const auto &v : j)
      tree(v, depth + 1, nodes, limit);
}
void object(const Json &j, const char *name) {
  if (!j.is_object())
    throw std::invalid_argument(std::string(name) + " must be an object");
  std::size_t nodes = 0;
  tree(j, 0, nodes);
  if (j.dump().size() > 64 * 1024)
    throw std::invalid_argument(std::string(name) + " exceeds 64 KiB");
}
void geometry(const Stock &stock, const Flip &flip) {
  if (!std::isfinite(stock.width) || !std::isfinite(stock.length) ||
      !std::isfinite(stock.thickness) || stock.width <= 0 || stock.length <= 0 ||
      stock.thickness <= 0 || stock.width > 100000 || stock.length > 100000 ||
      stock.thickness > 100000)
    throw std::invalid_argument("Stock dimensions must be positive finite millimetres");
  point({flip.pivot[0], flip.pivot[1], 0});
  if (flip.axis != FlipAxis::X && flip.axis != FlipAxis::Y)
    throw std::invalid_argument("Unknown stock flip axis");
}
void source_valid(const SourceIdentity &s) {
  text(s.path, 4096, "program path", false);
  if (s.sha256.size() != 64 ||
      s.sha256.find_first_not_of("0123456789abcdef") != std::string::npos ||
      s.bytes > source_limit)
    throw std::invalid_argument("Invalid program hash or size");
  const auto path = path_from_utf8(s.path);
  if (path.has_root_name() && !path.is_absolute())
    throw std::invalid_argument("Drive-relative program paths are ambiguous");
}
Json setup_json(const Setup &s) {
  return {{"id", s.id}, {"title", s.title}, {"side", s.side == Side::Front ? "front" : "back"},
          {"reference_origin", s.reference_origin}};
}
Json source_json(const SourceIdentity &s) {
  return {{"path", s.path}, {"sha256", s.sha256}, {"bytes", s.bytes}};
}
Json operation_json(const Operation &o, bool evidence) {
  Json j = {{"id", o.id}, {"title", o.title}, {"setup_id", o.setup_id},
            {"source", source_json(o.source)}, {"tool", o.tool},
            {"tool_description", o.tool_description}, {"fixture", o.fixture},
            {"notes", o.notes}, {"context", o.context}};
  if (evidence) {
    j["status"] = status_name(o.status);
    j["execution_fingerprint"] = o.execution_fingerprint;
    j["review_reason"] = o.review_reason;
    j["recovery"] = o.recovery;
  }
  return j;
}
OperationStatus parse_status(const std::string &s) {
  if (s == "pending") return OperationStatus::Pending;
  if (s == "in_progress") return OperationStatus::InProgress;
  if (s == "complete") return OperationStatus::Complete;
  if (s == "interrupted") return OperationStatus::Interrupted;
  if (s == "needs_review") return OperationStatus::NeedsReview;
  throw std::invalid_argument("Unknown project operation status");
}
void bump(Project &p) {
  if (p.revision >= 9007199254740991ull)
    throw std::runtime_error("Project revision exhausted");
  ++p.revision;
}
void route_valid(const ToolChangeRoute &r) {
  point(r.departure);
  point(r.park);
  if (!std::isfinite(r.clearance_z) || r.clearance_z < r.departure[2] ||
      r.park[2] != r.clearance_z)
    throw std::invalid_argument("Tool change clearance must be at or above departure Z");
  object(r.binding, "Tool change binding");
  if (r.binding.empty())
    throw std::invalid_argument("Tool change requires a session/reference binding");
}
} // namespace

std::string status_name(OperationStatus status) {
  switch (status) {
  case OperationStatus::Pending: return "pending";
  case OperationStatus::InProgress: return "in_progress";
  case OperationStatus::Complete: return "complete";
  case OperationStatus::Interrupted: return "interrupted";
  case OperationStatus::NeedsReview: return "needs_review";
  }
  throw std::invalid_argument("Unknown project operation status");
}
void Project::validate() const {
  if (schema != 1 || revision == 0 || revision > 9007199254740991ull)
    throw std::invalid_argument("Unsupported project schema or revision");
  valid_id(this->id);
  text(title, 256, "project title", false);
  geometry(stock, flip);
  if (setups.empty() || setups.size() > 32 || operations.size() > 256 || locating_pins.size() > 256)
    throw std::invalid_argument("Project setup, operation or pin count is out of bounds");
  std::set<std::string> setup_ids, operation_ids;
  for (const auto &s : setups) {
    valid_id(s.id); text(s.title, 256, "setup title", false); point(s.reference_origin);
    if ((s.side != Side::Front && s.side != Side::Back) || !setup_ids.insert(s.id).second)
      throw std::invalid_argument("Unknown side or duplicate setup identity");
  }
  for (const auto &p : locating_pins) point(p);
  point(centerline[0]); point(centerline[1]);
  if (centerline[0] == centerline[1])
    throw std::invalid_argument("Centerline endpoints must differ");
  if (!clamps.is_array() || clamps.size() > 256)
    throw std::invalid_argument("Clamps must be a bounded array");
  for (const auto &clamp : clamps) {
    object(clamp, "Clamp");
    text(clamp.at("title").get<std::string>(), 256, "clamp title", false);
    const auto lo = as_vec3(clamp.at("minimum"), "Clamp minimum");
    const auto hi = as_vec3(clamp.at("maximum"), "Clamp maximum");
    point(lo); point(hi);
    for (unsigned i = 0; i < 3; ++i)
      if (lo[i] > hi[i]) throw std::invalid_argument("Clamp extents are reversed");
  }
  unsigned running = 0;
  for (const auto &o : operations) {
    valid_id(o.id); text(o.title, 256, "operation title", false);
    if (!operation_ids.insert(o.id).second || !setup_ids.contains(o.setup_id))
      throw std::invalid_argument("Duplicate operation identity or missing setup");
    source_valid(o.source);
    text(o.tool_description, 512, "tool description"); text(o.notes, 16384, "operation notes");
    text(o.review_reason, 2048, "operation review reason");
    if (o.tool > 100000 || std::find(Fixtures.begin(), Fixtures.end(), o.fixture) == Fixtures.end())
      throw std::invalid_argument("Invalid operation tool or fixture");
    object(o.context, "Operation context"); object(o.recovery, "Operation recovery");
    if (!o.execution_fingerprint.empty() && (o.execution_fingerprint.size() != 64 ||
        o.execution_fingerprint.find_first_not_of("0123456789abcdef") != std::string::npos))
      throw std::invalid_argument("Invalid operation context fingerprint");
    status_name(o.status);
    running += o.status == OperationStatus::InProgress;
    if (o.recovery.value("automatic_resume", false))
      throw std::invalid_argument("Project records cannot authorize automatic resume");
  }
  if (running > 1) throw std::invalid_argument("Only one project operation can be in progress");
}
Json Project::to_json() const {
  Json setup_array = Json::array(), operation_array = Json::array();
  for (const auto &s : setups) setup_array.push_back(setup_json(s));
  for (const auto &o : operations) operation_array.push_back(operation_json(o, true));
  return {{"schema", schema}, {"id", id}, {"title", title}, {"revision", revision},
          {"stock", {{"width", stock.width}, {"length", stock.length}, {"thickness", stock.thickness}}},
          {"flip", {{"axis", flip.axis == FlipAxis::X ? "x" : "y"}, {"pivot", flip.pivot}}},
          {"setups", setup_array}, {"locating_pins", locating_pins}, {"centerline", centerline},
          {"clamps", clamps}, {"operations", operation_array}, {"stop_between_operations", true}};
}
Project Project::from_json(const Json &j) {
  std::size_t nodes = 0;
  tree(j, 0, nodes, 131072);
  if (!j.is_object() || j.dump().size() > project_limit)
    throw std::invalid_argument("Project exceeds its record size limit");
  Project p;
  if (j.at("schema") != 1 || !j.at("stop_between_operations").is_boolean() ||
      !j.at("stop_between_operations").get<bool>())
    throw std::invalid_argument("Project schema or explicit-stop policy is unsupported");
  p.id = j.at("id").get<std::string>(); p.title = j.at("title").get<std::string>();
  if (!j.at("revision").is_number_unsigned() &&
      (!j.at("revision").is_number_integer() || j.at("revision").get<std::int64_t>() < 1))
    throw std::invalid_argument("Invalid project revision");
  p.revision = j.at("revision").get<std::uint64_t>();
  const auto &st = j.at("stock");
  p.stock = {st.at("width").get<double>(), st.at("length").get<double>(), st.at("thickness").get<double>()};
  const auto axis = j.at("flip").at("axis").get<std::string>();
  if (axis != "x" && axis != "y") throw std::invalid_argument("Unknown flip axis");
  p.flip.axis = axis == "x" ? FlipAxis::X : FlipAxis::Y;
  const auto &pivot = j.at("flip").at("pivot");
  if (!pivot.is_array() || pivot.size() != 2) throw std::invalid_argument("Flip pivot requires XY");
  p.flip.pivot = pivot.get<std::array<double, 2>>();
  if (!j.at("setups").is_array() || j.at("setups").size() > 32 ||
      !j.at("operations").is_array() || j.at("operations").size() > 256 ||
      !j.at("locating_pins").is_array() || j.at("locating_pins").size() > 256)
    throw std::invalid_argument("Project collection exceeds its limit");
  for (const auto &s : j.at("setups")) {
    auto side = s.at("side").get<std::string>();
    if (side != "front" && side != "back") throw std::invalid_argument("Unknown setup side");
    p.setups.push_back({s.at("id").get<std::string>(), s.at("title").get<std::string>(),
                        side == "front" ? Side::Front : Side::Back,
                        as_vec3(s.at("reference_origin"), "Setup origin")});
  }
  for (const auto &pin : j.at("locating_pins"))
    p.locating_pins.push_back(as_vec3(pin, "Locating pin"));
  if (!j.at("centerline").is_array() || j.at("centerline").size() != 2)
    throw std::invalid_argument("Centerline requires two points");
  p.centerline = {as_vec3(j.at("centerline")[0], "Centerline"),
                  as_vec3(j.at("centerline")[1], "Centerline")};
  p.clamps = j.at("clamps");
  for (const auto &o : j.at("operations")) {
    Operation v;
    v.id = o.at("id").get<std::string>(); v.title = o.at("title").get<std::string>();
    v.setup_id = o.at("setup_id").get<std::string>();
    const auto &src = o.at("source");
    if ((!src.at("bytes").is_number_unsigned() && !src.at("bytes").is_number_integer()) ||
        src.at("bytes").get<double>() < 0 || src.at("bytes").get<double>() > source_limit ||
        !o.at("tool").is_number_integer() || o.at("tool").get<double>() < 0 ||
        o.at("tool").get<double>() > 100000)
      throw std::invalid_argument("Invalid source size or tool number");
    v.source = {src.at("path").get<std::string>(), src.at("sha256").get<std::string>(),
                src.at("bytes").get<std::uint64_t>()};
    v.tool = o.at("tool").get<unsigned>(); v.fixture = o.at("fixture").get<std::string>();
    v.tool_description = o.at("tool_description").get<std::string>();
    v.notes = o.at("notes").get<std::string>(); v.context = o.at("context");
    v.status = parse_status(o.at("status").get<std::string>());
    v.execution_fingerprint = o.at("execution_fingerprint").get<std::string>();
    v.review_reason = o.at("review_reason").get<std::string>(); v.recovery = o.at("recovery");
    p.operations.push_back(std::move(v));
  }
  p.validate();
  return p;
}
Project make_project(const std::string &title) {
  Project p;
  p.id = unique_id(); p.title = title;
  p.setups = {{unique_id(), "Front", Side::Front, {}}, {unique_id(), "Back", Side::Back, {}}};
  p.validate();
  return p;
}
Project load_project(const fs::path &path, bool recover_in_progress) {
  const auto envelope = persistence::read_json(path, project_limit);
  if (!envelope.is_object() || envelope.at("format") != "contour-guitar-project" ||
      envelope.at("checksum") != sha256(envelope.at("project").dump()))
    throw std::runtime_error("Project is missing, unsupported or failed its checksum");
  auto p = Project::from_json(envelope.at("project"));
  std::string source_change;
  for (std::size_t i = 0; i < p.operations.size(); ++i) {
    auto &o = p.operations[i];
    if (recover_in_progress && o.status == OperationStatus::InProgress) {
      o.status = OperationStatus::Interrupted;
      o.review_reason = "Application closed during this operation; physical outcome is unconfirmed";
    }
    if (o.status != OperationStatus::Pending &&
        o.execution_fingerprint != operation_fingerprint(p, i)) {
      o.status = OperationStatus::NeedsReview;
      o.review_reason = "Saved execution context differs from the current project";
    }
    if (recover_in_progress) {
      auto problem = source_blocker(o.source, path);
      if (!problem.empty() && source_change.empty()) source_change = problem;
      if (!source_change.empty() && o.status != OperationStatus::Pending) {
        o.status = OperationStatus::NeedsReview;
        o.review_reason = "Operation or earlier source needs review: " + source_change;
        if (o.review_reason.size() > 2048) o.review_reason.resize(2048);
      }
    }
  }
  return p;
}
void save_project(const fs::path &path, const Project &p, std::optional<std::uint64_t> expected) {
  p.validate();
  for (std::size_t i = 0; i < p.operations.size(); ++i)
    if ((p.operations[i].status == OperationStatus::Complete ||
         p.operations[i].status == OperationStatus::InProgress) &&
        p.operations[i].execution_fingerprint != operation_fingerprint(p, i))
      throw std::runtime_error("Review changed operation context before saving execution evidence");
  const auto body = p.to_json();
  const Json envelope = {{"format", "contour-guitar-project"}, {"project", body},
                         {"checksum", sha256(body.dump())}};
  if (envelope.dump(2).size() > project_limit)
    throw std::invalid_argument("Project exceeds 4 MiB publication limit");
  // Serialize the revision check, retained previous record and publication.
  // Atomic rename alone cannot prevent two writers from replacing each other.
  const auto absolute = fs::absolute(path);
  fs::create_directories(absolute.parent_path());
  auto lock_path = fs::weakly_canonical(absolute);
  lock_path += ".lock";
  QLockFile writer(QString::fromStdWString(lock_path.wstring()));
  writer.setStaleLockTime(0); // A slow but live writer still owns this record.
  if (!writer.tryLock(0)) {
    if (writer.error() == QLockFile::LockFailedError)
      throw std::runtime_error("Another window is saving this project; retry shortly. "
                               "Reopen the project if its revision has changed");
    if (writer.error() == QLockFile::PermissionError)
      throw std::runtime_error("Cannot write to this project folder; choose a writable "
                               "location with Save As");
    throw std::runtime_error("Cannot create the project save lock; check folder access "
                             "and available disk space");
  }
  if (fs::exists(path)) {
    // Verify before retaining; never replace a corrupted file silently.
    const auto old = load_project(path, false);
    if (old.id != p.id) throw std::runtime_error("Destination contains a different project");
    if (expected && old.revision != *expected)
      throw std::runtime_error("Project was changed by another writer; reopen before saving");
    if (p.revision < old.revision)
      throw std::runtime_error("Project save would replace a newer revision");
    const auto old_record = persistence::read_json(path, project_limit);
    auto previous = path; previous += ".previous";
    persistence::durable_json(previous, old_record);
  } else if (expected && *expected != 0) {
    throw std::runtime_error("Expected project revision is missing");
  }
  persistence::durable_json(path, envelope);
}
SourceIdentity identify_source(const fs::path &program, const fs::path &project_file) {
  const auto absolute = fs::absolute(program).lexically_normal();
  if (!fs::is_regular_file(absolute) || fs::file_size(absolute) > source_limit)
    throw std::runtime_error("Program is missing or exceeds 32 MiB");
  auto relative = absolute.lexically_relative(fs::absolute(project_file).parent_path());
  SourceIdentity s{path_to_utf8(relative.empty() ? absolute : relative),
                    file_sha256(path_to_utf8(absolute)), fs::file_size(absolute)};
  source_valid(s);
  return s;
}
fs::path resolve_source(const SourceIdentity &source, const fs::path &project_file) {
  source_valid(source);
  auto path = path_from_utf8(source.path);
  return (path.is_absolute() ? path : fs::absolute(project_file).parent_path() / path).lexically_normal();
}
std::string source_blocker(const SourceIdentity &source, const fs::path &project_file) {
  try {
    const auto path = resolve_source(source, project_file);
    if (!fs::is_regular_file(path)) return "G-code source is missing: " + source.path;
    if (fs::file_size(path) != source.bytes ||
        file_sha256(path_to_utf8(path)) != source.sha256)
      return "G-code source changed since it was added: " + source.path;
    return {};
  } catch (const std::exception &e) { return std::string("Cannot verify G-code source: ") + e.what(); }
}
std::string operation_fingerprint(const Project &p, std::size_t index) {
  p.validate();
  if (index >= p.operations.size()) throw std::out_of_range("Project operation index");
  const auto &o = p.operations[index];
  const auto setup = std::find_if(p.setups.begin(), p.setups.end(),
                                [&](const Setup &s) { return s.id == o.setup_id; });
  Json prior = Json::array();
  // Prefix definitions include setup geometry: a changed upstream cut can alter
  // stock/fixturing assumptions of all following cuts without editing their files.
  for (std::size_t i = 0; i < index; ++i) {
    const auto &previous = p.operations[i];
    const auto previous_setup = std::find_if(p.setups.begin(), p.setups.end(),
        [&](const Setup &s) { return s.id == previous.setup_id; });
    prior.push_back({{"operation", operation_json(previous, false)},
                    {"setup", setup_json(*previous_setup)}});
  }
  const Json context = {{"project", p.id}, {"stock", {p.stock.width, p.stock.length, p.stock.thickness}},
                         {"flip_axis", p.flip.axis == FlipAxis::X ? "x" : "y"},
                         {"flip_pivot", p.flip.pivot}, {"setup", setup_json(*setup)},
                         {"pins", p.locating_pins}, {"centerline", p.centerline},
                         {"clamps", p.clamps}, {"operation", operation_json(o, false)},
                         {"preceding_operations", prior}, {"stop_between_operations", true}};
  return sha256(context.dump());
}
Project reconcile_edit(const Project &before, Project draft) {
  before.validate(); draft.validate();
  if (before.id != draft.id) throw std::invalid_argument("Cannot edit a different project identity");
  for (const auto &o : before.operations)
    if (o.status == OperationStatus::InProgress)
      throw std::runtime_error("Stop the active project operation before editing its definition");
  for (std::size_t i = 0; i < draft.operations.size(); ++i) {
    auto &o = draft.operations[i];
    const auto old = std::find_if(before.operations.begin(), before.operations.end(),
        [&](const Operation &v) { return v.id == o.id; });
    if (old == before.operations.end()) {
      o.status = OperationStatus::Pending; o.execution_fingerprint.clear();
      o.recovery = Json::object(); o.review_reason.clear();
      continue;
    }
    const auto old_index = std::size_t(old - before.operations.begin());
    o.status = old->status; o.execution_fingerprint = old->execution_fingerprint;
    o.recovery = old->recovery; o.review_reason = old->review_reason;
    if (operation_fingerprint(before, old_index) != operation_fingerprint(draft, i) &&
        o.status != OperationStatus::Pending) {
      o.status = OperationStatus::NeedsReview;
      o.review_reason = "Project geometry, order, source, tool, fixture or context changed; prior "
                        "completion and restart assumptions are invalid";
    }
  }
  draft.revision = before.revision;
  if (draft.to_json() != before.to_json()) bump(draft);
  draft.validate();
  return draft;
}
std::vector<std::string> operation_blockers(const Project &p, std::size_t index,
                                          const fs::path &project_file) {
  p.validate();
  if (index >= p.operations.size()) throw std::out_of_range("Project operation index");
  std::vector<std::string> out;
  for (std::size_t i = 0; i < p.operations.size(); ++i)
    if (p.operations[i].status == OperationStatus::InProgress)
      out.push_back("A project operation is already in progress");
  for (std::size_t i = 0; i <= index; ++i) {
    auto source = source_blocker(p.operations[i].source, project_file);
    if (!source.empty()) out.push_back(source);
    if (i < index && (p.operations[i].status != OperationStatus::Complete ||
        p.operations[i].execution_fingerprint != operation_fingerprint(p, i)))
      out.push_back("Earlier operation requires completion/review: " + p.operations[i].title);
  }
  if (p.operations[index].status == OperationStatus::Complete)
    out.push_back("This operation is already complete; add a new operation to repeat it explicitly");
  return out;
}
void begin_operation(Project &p, std::size_t index, const fs::path &project_file,
                     const Json &execution_context) {
  object(execution_context, "Execution context");
  if (execution_context.empty())
    throw std::runtime_error("Review and record the machine/fixture/tool context before starting");
  auto blockers = operation_blockers(p, index, project_file);
  if (!blockers.empty()) throw std::runtime_error(blockers.front());
  if (p.operations[index].context != execution_context)
    throw std::runtime_error("Current execution context differs from the reviewed operation context");
  // Simulation and spindle-inhibited runs cannot establish prerequisites for
  // a different execution mode. Other setup values may legitimately change
  // between queue operations, including the fixture, cutter and Home mapping.
  for (std::size_t i = 0; i < index; ++i) {
    const auto &prior = p.operations[i];
    for (const auto *field : {"physical", "air_run"}) {
      if (!execution_context.contains(field) || !execution_context.at(field).is_boolean() ||
          !prior.context.contains(field) || !prior.context.at(field).is_boolean())
        throw std::runtime_error("Earlier operation requires explicit physical/simulation and "
                                 "Air run mode evidence before queue advance: " + prior.title);
      if (prior.context.at(field) != execution_context.at(field))
        throw std::runtime_error("Earlier operation was completed in a different physical/simulation "
                                 "or Air run mode; review and run it in this mode first: " + prior.title);
    }
  }
  auto next = p;
  auto &o = next.operations[index];
  o.execution_fingerprint = operation_fingerprint(next, index);
  o.status = OperationStatus::InProgress; o.review_reason.clear();
  o.recovery = {{"started", utc_now()}, {"automatic_resume", false},
                 {"line_is_physical_position", false}, {"outcome", "Started"}};
  bump(next); next.validate(); p = std::move(next);
}
void finish_operation(Project &p, std::size_t index, bool completed, const Json &evidence) {
  p.validate(); object(evidence, "Operation evidence");
  if (index >= p.operations.size() || p.operations[index].status != OperationStatus::InProgress)
    throw std::runtime_error("There is no matching active project operation");
  if (completed && (!evidence.value("stop_confirmed", false) ||
                    p.operations[index].execution_fingerprint != operation_fingerprint(p, index)))
    throw std::runtime_error("Completion requires a confirmed stationary result and unchanged context");
  auto next = p;
  auto &o = next.operations[index];
  o.status = completed ? OperationStatus::Complete : OperationStatus::Interrupted;
  o.recovery = evidence;
  o.recovery["recorded"] = utc_now(); o.recovery["automatic_resume"] = false;
  o.recovery["line_is_physical_position"] = false;
  o.review_reason = completed ? "" : "Operation stopped before verified completion; review before a new run";
  bump(next); next.validate(); p = std::move(next);
}
Vec3 flip_point(const Vec3 &p, const Stock &stock, const Flip &flip) {
  geometry(stock, flip); point(p);
  auto out = p;
  const unsigned reflected_axis = flip.axis == FlipAxis::X ? 1u : 0u;
  out[reflected_axis] = 2 * flip.pivot[reflected_axis] - p[reflected_axis];
  out[2] = -stock.thickness - p[2];
  return out;
}
Vec3 overlay_point(const Vec3 &p, const Setup &source, const Setup &destination,
                   const Stock &stock, const Flip &flip) {
  geometry(stock, flip); point(p); point(source.reference_origin); point(destination.reference_origin);
  if ((source.side != Side::Front && source.side != Side::Back) ||
      (destination.side != Side::Front && destination.side != Side::Back))
    throw std::invalid_argument("Unknown overlay setup side");
  auto out = p;
  for (unsigned i = 0; i < 3; ++i) out[i] += source.reference_origin[i];
  if (source.side != destination.side) out = flip_point(out, stock, flip);
  for (unsigned i = 0; i < 3; ++i) out[i] -= destination.reference_origin[i];
  return out;
}
ToolChangeRoute tool_change_route(const Vec3 &departure, const std::array<double, 2> &park_xy,
                                 double clearance_z, const Json &binding) {
  ToolChangeRoute route{departure, {park_xy[0], park_xy[1], clearance_z}, clearance_z, binding};
  route_valid(route); return route;
}
std::vector<Vec3> tool_change_departure(const ToolChangeRoute &r) {
  route_valid(r);
  return {{r.departure[0], r.departure[1], r.clearance_z}, r.park};
}
std::vector<Vec3> tool_change_return_xy(const ToolChangeRoute &r, const Vec3 &current,
                                      const Json &current_binding) {
  route_valid(r); point(current);
  if (r.binding != current_binding)
    throw std::runtime_error("Tool change session or Home reference changed; saved return is invalid");
  const auto z = std::max(current[2], r.clearance_z);
  return {{current[0], current[1], z}, {r.departure[0], r.departure[1], z}};
}
Vec3 tool_change_lower_z(const ToolChangeRoute &r, const Vec3 &current,
                         bool tool_z_reestablished, const Json &current_binding) {
  route_valid(r); point(current);
  if (r.binding != current_binding || !tool_z_reestablished)
    throw std::runtime_error("Re-establish tool length / Z and confirm unchanged Home before lowering");
  if (std::abs(current[0] - r.departure[0]) > 1e-7 ||
      std::abs(current[1] - r.departure[1]) > 1e-7 || current[2] < r.departure[2])
    throw std::runtime_error("Return XY at clearance before lowering to the saved departure Z");
  return r.departure;
}
} // namespace contour::projects
