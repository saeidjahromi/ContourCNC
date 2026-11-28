#include <contour/pin_holes.hpp>
#include <contour/persistence.hpp>
#include <QLockFile>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace contour::pins {
namespace fs = std::filesystem;
namespace {
fs::path directory(const fs::path &data, const std::string &id) {
  if (id.size() != 36 || !std::all_of(id.begin(), id.end(), [](unsigned char c) {
        return std::isxdigit(c) || c == '-'; }))
    throw std::runtime_error("Invalid pin-hole pattern identifier");
  return data / "pin-holes" / id;
}
Vec3 point(const Json &j) {
  const auto p = as_vec3(j, "Pin-hole position");
  for (double v : p) if (!std::isfinite(v) || std::abs(v) > 1e8)
    throw std::runtime_error("Invalid pin-hole coordinate");
  return p;
}
void validate(const Json &j, const std::string &id) {
  if (j.value("schema",0) != 1 || j.value("kind",std::string{}) != "contour-pin-holes" ||
      j.at("id") != id || j.at("revision").get<std::uint64_t>() == 0 ||
      j.at("name").get<std::string>().empty() || j.at("name").get<std::string>().size() > 240)
    throw std::runtime_error("Invalid pin-hole pattern record");
  const auto hash = j.at("source_hash").get<std::string>();
  if (hash.size() != 64 || !std::all_of(hash.begin(),hash.end(),[](unsigned char c){return std::isxdigit(c);}))
    throw std::runtime_error("Invalid pin-hole source hash");
  validate_placement(j.at("planned"));
  if (j.at("planned").at("source").at("sha256") != hash)
    throw std::runtime_error("Pin-hole source and placement disagree");
  if (j.contains("completed_placement")) {
    validate_placement(j.at("completed_placement"));
    if(j.at("completed_placement").at("source").at("sha256")!=hash)
      throw std::runtime_error("Completed pin-hole placement has a different source");
  }
  if (j.contains("last_run")) {
    const auto &run = j.at("last_run");
    run.at("token").get<std::string>(); run.at("status").get<std::string>();
    const auto &evidence=run.at("evidence");
    if(!evidence.is_object())throw std::runtime_error("Invalid pin-hole run evidence");
    for(const char *key:{"physical","air_run","whole_run"})
      if(!evidence.at(key).is_boolean())throw std::runtime_error("Invalid pin-hole run mode");
    validate_placement(run.at("placement"));
    if (run.at("placement").at("source").at("sha256") != hash)
      throw std::runtime_error("Pin-hole run source changed");
  }
}
template<class F> Json mutate(const fs::path &data, const std::string &id, F change) {
  const auto dir = directory(data,id);
  QLockFile lock(QString::fromStdWString((dir / "writer.lock").wstring()));
  // Never wait on a UI or motion thread. The caller uses the storage worker.
  if (!lock.tryLock(0)) throw std::runtime_error("Pin-hole record is busy; try again when it is saved");
  auto record = load(data,id);
  change(record);
  record["revision"] = record.at("revision").get<std::uint64_t>() + 1;
  record["updated_utc"] = utc_now();
  validate(record,id);
  persistence::durable_json(dir / "record.json",record);
  return record;
}
}
void validate_placement(const Json &j) {
  if (j.value("schema",0) != 1 || j.value("kind",std::string{}) != "contour-reference-overlay" ||
      j.value("space",std::string{}) != "machine_mm")
    throw std::runtime_error("Pin-hole placement must be in machine millimetres");
  const auto &p = j.at("placement");
  point(p.at("original_start"));
  const auto f = p.at("active_fixture").get<std::string>();
  if (std::find(Fixtures.begin(),Fixtures.end(),f) == Fixtures.end() || !p.at("work_offsets").contains(f))
    throw std::runtime_error("Pin-hole placement is missing its fixture");
  for (const auto &v : p.at("work_offsets").items()) {
    if(std::find(Fixtures.begin(),Fixtures.end(),v.key())==Fixtures.end())
      throw std::runtime_error("Unknown fixture in pin-hole placement");
    point(v.value());
  }
  const auto context=j.value("machine_context",Json::object());
  if(!context.is_object())throw std::runtime_error("Invalid pin-hole machine context");
  if(context.contains("reference"))point(context.at("reference"));
  if(context.contains("physical")&&!context.at("physical").is_boolean())throw std::runtime_error("Invalid pin-hole machine mode");
  if(context.contains("device_serial"))context.at("device_serial").get<std::uint32_t>();
  const auto &g = j.at("machine_geometry");
  const auto lo = point(g.at("minimum")), hi = point(g.at("maximum"));
  const auto &points = g.at("points");
  if (!points.is_array() || points.empty() || points.size() > 40001)
    throw std::runtime_error("Pin-hole preview is empty or too large");
  for (int a=0;a<3;++a) if (lo[a]>hi[a]) throw std::runtime_error("Invalid pin-hole bounds");
  for (const auto &v : points) {
    auto xyz = point(v);
    for (int a=0;a<3;++a) if(xyz[a]<lo[a]-1e-6 || xyz[a]>hi[a]+1e-6)
      throw std::runtime_error("Pin-hole preview exceeds its bounds");
  }
}
fs::path source_path(const fs::path &data, const std::string &id) { return directory(data,id) / "source.nc"; }
Json load(const fs::path &data, const std::string &id) {
  auto j = persistence::read_json(directory(data,id) / "record.json");
  validate(j,id);
  return j;
}
Json list(const fs::path &data) {
  Json result = Json::array();
  const auto dir = data / "pin-holes";
  if (!fs::exists(dir)) return result;
  for (const auto &entry : fs::directory_iterator(dir)) {
    if (!entry.is_directory() || !fs::exists(entry.path()/"record.json")) continue;
    const auto id = path_to_utf8(entry.path().filename());
    try {
      auto j = load(data,id);
      result.push_back({{"id",id},{"name",j.at("name")},{"revision",j.at("revision")},
        {"status",placement_label(j)}});
    } catch(const std::exception &e) {
      result.push_back({{"id",id},{"name",id},{"error",e.what()}});
    }
  }
  std::sort(result.begin(),result.end(),[](const auto &a,const auto &b){return a.at("name")<b.at("name");});
  return result;
}
Json create(const fs::path &data, const std::string &name, const std::string &source, const Json &placement) {
  if (name.empty() || name.size()>240 || source.empty() || source.size()>32*1024*1024)
    throw std::runtime_error("Enter a pattern name and a G-code file smaller than 32 MiB");
  if (placement.at("source").at("sha256") != sha256(source))
    throw std::runtime_error("Pin-hole G-code changed during preview");
  const auto id = unique_id();
  Json j{{"schema",1},{"kind","contour-pin-holes"},{"id",id},{"revision",1},
    {"name",name},{"source_hash",sha256(source)},{"created_utc",utc_now()},
    {"planned",placement},{"history",Json::array()}};
  validate(j,id);
  fs::create_directories(directory(data,id));
  persistence::durable_bytes(source_path(data,id),source);
  persistence::durable_json(directory(data,id)/"record.json",j);
  return j;
}
Json begin_run(const fs::path &data, const std::string &id, std::uint64_t revision,
               const std::string &hash, const Json &placement, const Json &evidence) {
  validate_placement(placement);
  return mutate(data,id,[&](Json &j){
    if (j.at("revision") != revision) throw std::runtime_error("Pin-hole record changed; reopen Pin holes before starting");
    if (j.at("source_hash") != hash || placement.at("source").at("sha256") != hash ||
        fs::file_size(source_path(data,id)) > 32*1024*1024 ||
        file_sha256(path_to_utf8(source_path(data,id))) != hash)
      throw std::runtime_error("Pin-hole source differs from the saved program");
    if (j.contains("last_run")) {
      auto summary = j.at("last_run"); summary.erase("placement");
      if(summary.value("status",std::string{})=="Running") summary["status"]="Unconfirmed";
      auto &history = j["history"]; history.push_back(summary);
      while(history.size()>16) history.erase(history.begin());
    }
    j["last_run"]={{"token",unique_id()},{"status","Running"},{"started_utc",utc_now()},
      {"placement",placement},{"evidence",evidence}};
  });
}
Json finish_run(const fs::path &data, const std::string &id, const std::string &token,
                bool completed, const Json &evidence) {
  return mutate(data,id,[&](Json &j){
    auto &run = j.at("last_run");
    if (run.at("token") != token || run.at("status") != "Running")
      throw std::runtime_error("Pin-hole run identity changed; completion was not recorded");
    const auto start = run.at("evidence");
    const bool whole = start.value("whole_run",false);
    const bool verified = completed && evidence.value("stop_confirmed",false);
    run["status"] = verified ? (whole ? "Complete" : "Segment complete") : "Interrupted";
    run["finished_utc"] = utc_now();
    run["completion"] = evidence;
    // A simulation, air run, or suffix restart never overwrites physical history.
    if (verified && whole && start.value("physical",false) && !start.value("air_run",true)) {
      j["completed_placement"] = run.at("placement");
      j["completed_run"] = run; j["completed_run"].erase("placement");
    }
  });
}
const Json &display_placement(const Json &j) {
  return j.contains("completed_placement") ? j.at("completed_placement") : j.at("planned");
}
std::string placement_label(const Json &j) {
  return j.contains("completed_placement") ? "Completed machine run" : "Planned placement - not yet cut";
}
std::string warning(const Json &j, const MachineConfig &config, const Json &context) {
  const auto &record = display_placement(j);
  const auto &p = record.at("placement");
  const auto f = p.at("active_fixture").get<std::string>();
  std::ostringstream out; out<<std::fixed<<std::setprecision(3);
  if(config.active_fixture!=f) out<<"Active fixture is "<<config.active_fixture<<"; pin holes used "<<f<<". ";
  for (const auto &v : p.at("work_offsets").items()) {
    const auto original = v.value().get<Vec3>(), current = config.get_work_offset(v.key());
    bool changed=false; for(int a=0;a<3;++a) changed|=std::abs(current[a]-original[a])>.0005;
    if(!changed) continue;
    out<<v.key()<<" offset changed:";
    for(int a=0;a<3;++a) if(std::abs(current[a]-original[a])>.0005)
      out<<" "<<"XYZ"[a]<<std::showpos<<(current[a]-original[a])<<std::noshowpos;
    out<<" mm. ";
  }
  const auto saved = record.value("machine_context",Json::object());
  if(saved.contains("steps_per_mm") && saved.at("steps_per_mm")!=Json(config.steps_per_mm))
    out<<"Motor calibration differs from the saved placement. ";
  if(saved.contains("direction_invert_mask") && saved.at("direction_invert_mask")!=config.hardware.value("direction_invert_mask",0u))
    out<<"Motor direction mapping differs from the saved placement. ";
  if(saved.contains("tool_lengths") &&
      (saved.at("tool_lengths")!=Json(config.effective_tool_lengths()) ||
       saved.value("tool_length_mode",std::string{})!=config.tool_length_mode))
    out<<"Tool-length settings changed; review Z placement. ";
  if(saved.value("physical",false) && context.value("connected",false)) {
    if(!context.value("physical",false)) out<<"Reference belongs to the physical machine. ";
    else if(saved.value("device_serial",0u)!=config.device_serial) out<<"Controller differs from the saved pin-hole machine. ";
    if(saved.contains("reference") && context.contains("reference")) {
      auto a=saved.at("reference").get<Vec3>(), b=context.at("reference").get<Vec3>();
      bool changed=false;for(int i=0;i<3;++i)changed|=std::abs(a[i]-b[i])>.0005;
      if(changed)out<<"Home mapping changed; verify the saved placement. ";
    }
  }
  return out.str();
}
} // namespace contour::pins
