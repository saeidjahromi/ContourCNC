#include <QCryptographicHash>
#include <QDateTime>
#include <QFile>
#include <QUuid>
#include <algorithm>
#include <cmath>
#include <contour/domain/types.hpp>
#include <limits>
#include <stdexcept>

namespace contour::domain {
namespace {
bool fixture_valid(const std::string &f) {
  return std::find(Fixtures.begin(), Fixtures.end(), f) != Fixtures.end();
}
void finite(const Vec3 &v, const std::string &n) {
  for (auto x : v)
    if (!std::isfinite(x))
      throw std::invalid_argument(n + ": expected finite values");
}
} // namespace
Vec3 as_vec3(const Json &j, const std::string &name) {
  if (!j.is_array() || j.size() != 3)
    throw std::invalid_argument(name + ": expected three numbers");
  Vec3 v{};
  for (int i = 0; i < 3; ++i) {
    if (!j[i].is_number())
      throw std::invalid_argument(name + ": expected numbers");
    v[i] = j[i].get<double>();
  }
  finite(v, name);
  return v;
}
std::int64_t round_ties_even(double x) {
  if (!std::isfinite(x) || x < -9223372036854775808.0 || x >= 9223372036854775808.0)
    throw std::overflow_error("Pulse counter outside signed 64-bit range");
  double lo = std::floor(x), frac = x - lo;
  if (frac > .5 || (frac == .5 && std::fmod(std::abs(lo), 2.) == 1.))
    lo += 1.;
  return static_cast<std::int64_t>(lo);
}
void MachineConfig::validate() const {
  if (hardware.contains("direction_invert_mask")) {
    const auto &mask = hardware.at("direction_invert_mask");
    if (!mask.is_number_integer() || mask.get<std::int64_t>() < 0 || mask.get<std::int64_t>() > 7)
      throw std::invalid_argument("Axis direction mask must select only X, Y and Z (0-7)");
  }
  if (!std::any_of(enabled_axes.begin(), enabled_axes.end(), [](bool b) { return b; }))
    throw std::invalid_argument("Enable at least one XYZ motor");
  if (!fixture_valid(active_fixture) || work_offsets.size() != 6)
    throw std::invalid_argument("Fixture table must contain exactly G54 to G59");
  for (auto f : Fixtures) {
    if (!work_offsets.contains(f))
      throw std::invalid_argument("Missing fixture");
    finite(get_work_offset(f), f);
  }
  if (tool_length_mode != "table" && tool_length_mode != "touch_off")
    throw std::invalid_argument("Unknown tool length mode");
  for (const auto *j : {&hardware, &spindle_setup, &fault_input_setup, &probe_setup, &tool_lengths})
    if (!j->is_object())
      throw std::invalid_argument("Machine setup must be a JSON object");
  if (hardware.contains("max_pulses_per_slot")) {
    const auto &ceiling = hardware.at("max_pulses_per_slot");
    // Preview and live validation currently support only the fixed 125-pulse
    // ceiling. Reject other commissioned limits before preparing any motion.
    if (!ceiling.is_number_integer() || ceiling != 125)
      throw std::invalid_argument(
          "Unsupported pulse ceiling: this version requires integer max_pulses_per_slot = 125");
  }
  for (auto it = tool_lengths.begin(); it != tool_lengths.end(); ++it) {
    int t = 0;
    try {
      t = std::stoi(it.key());
    } catch (...) {
      throw std::invalid_argument("Invalid tool number");
    }
    if (t < 1 || t > 32 || std::to_string(t) != it.key() || !it.value().is_number() ||
        !std::isfinite(it.value().get<double>()) || std::abs(it.value().get<double>()) > 1000.)
      throw std::invalid_argument("Tool lengths require tools 1 to 32 and "
                                  "finite lengths within 1000 mm");
  }
  for (auto *v : {&steps_per_mm, &max_feed, &acceleration, &minimum, &maximum, &work_offset})
    finite(*v, "Machine settings");
  for (int i = 0; i < 3; ++i) {
    if (steps_per_mm[i] < 1 || steps_per_mm[i] > 100000 || max_feed[i] < 1 ||
        max_feed[i] > 100000 || acceleration[i] <= 0 || acceleration[i] > 10000)
      throw std::invalid_argument("Invalid motor calibration, speed or acceleration");
    if (minimum[i] >= maximum[i])
      throw std::invalid_argument("Minimum travel must be less than maximum");
    for (double v : {minimum[i], maximum[i]})
      if (std::abs(v * steps_per_mm[i]) > 2147483647.)
        throw std::invalid_argument("Travel exceeds signed 32-bit pulse counter range");
    if (max_feed[i] / 60. * steps_per_mm[i] > 125000.)
      throw std::invalid_argument("Motor pulse rate exceeds 125 kHz");
  }
}
Vec3 MachineConfig::get_work_offset(const std::string &f) const {
  const auto &k = f.empty() ? active_fixture : f;
  if (!fixture_valid(k))
    throw std::invalid_argument("Choose G54 to G59");
  return k == "G54" ? work_offset : work_offsets.at(k);
}
std::map<std::string, Vec3> MachineConfig::get_work_offsets() const {
  auto out = work_offsets;
  out["G54"] = work_offset;
  return out;
}
void MachineConfig::set_work_offset(const Vec3 &v, const std::string &f) {
  finite(v, "Work offset");
  const auto k = f.empty() ? active_fixture : f;
  if (!fixture_valid(k))
    throw std::invalid_argument("Choose G54 to G59");
  work_offsets[k] = v;
  if (k == "G54")
    work_offset = v;
}
std::map<std::string, double> MachineConfig::effective_tool_lengths() const {
  std::map<std::string, double> out;
  if (tool_length_mode == "touch_off")
    for (int i = 1; i <= 32; ++i)
      out[std::to_string(i)] = 0.;
  else
    for (auto it = tool_lengths.begin(); it != tool_lengths.end(); ++it)
      out[it.key()] = it.value().get<double>();
  return out;
}
MachineConfig MachineConfig::from_json(const Json &j) {
  if (!j.is_object())
    throw std::invalid_argument("Machine profile must be an object");
  MachineConfig c;
  if (j.contains("enabled_axes")) {
    const auto &a = j.at("enabled_axes");
    if (!a.is_array() || a.size() != 3)
      throw std::invalid_argument("Three motor selections required");
    for (int i = 0; i < 3; ++i) {
      if (!a[i].is_boolean())
        throw std::invalid_argument("Motor selections must be boolean");
      c.enabled_axes[i] = a[i].get<bool>();
    }
  }
#define VEC_FIELD(k)                                                                               \
  if (j.contains(#k))                                                                              \
  c.k = as_vec3(j.at(#k), #k)
  VEC_FIELD(steps_per_mm);
  VEC_FIELD(max_feed);
  VEC_FIELD(acceleration);
  VEC_FIELD(minimum);
  VEC_FIELD(maximum);
  VEC_FIELD(work_offset);
#undef VEC_FIELD
  if (j.contains("soft_limits_enabled"))
    c.soft_limits_enabled = j.at("soft_limits_enabled").get<bool>();
  if (j.contains("device_serial")) {
    const auto &s = j.at("device_serial");
    if (!s.is_number_integer() || s.get<double>() < 0 || s.get<double>() > 4294967295.)
      throw std::invalid_argument("Invalid controller serial");
    c.device_serial = s.get<std::uint32_t>();
  }
  c.setup_source = j.value("setup_source", c.setup_source);
  c.active_fixture = j.value("active_fixture", c.active_fixture);
  c.tool_length_mode = j.value("tool_length_mode", c.tool_length_mode);
#define OBJ_FIELD(k)                                                                               \
  if (j.contains(#k))                                                                              \
  c.k = j.at(#k)
  OBJ_FIELD(hardware);
  OBJ_FIELD(spindle_setup);
  OBJ_FIELD(fault_input_setup);
  OBJ_FIELD(probe_setup);
  OBJ_FIELD(tool_lengths);
#undef OBJ_FIELD
  if (j.contains("work_offsets")) {
    if (!j.at("work_offsets").is_object())
      throw std::invalid_argument("Invalid fixture table");
    for (auto it = j.at("work_offsets").begin(); it != j.at("work_offsets").end(); ++it)
      c.work_offsets[it.key()] = as_vec3(it.value(), it.key());
    if (j.at("work_offsets").contains("G54")) {
      auto g54 = c.work_offsets.at("G54");
      if (c.work_offset != Vec3{} && c.work_offset != g54)
        throw std::invalid_argument("Conflicting G54 aliases");
      c.work_offset = g54;
    }
  }
  c.work_offsets["G54"] = c.work_offset;
  c.validate();
  return c;
}
Json MachineConfig::to_json() const {
  validate();
  return Json{{"enabled_axes", enabled_axes},
              {"steps_per_mm", steps_per_mm},
              {"max_feed", max_feed},
              {"acceleration", acceleration},
              {"minimum", minimum},
              {"maximum", maximum},
              {"work_offset", work_offset},
              {"soft_limits_enabled", soft_limits_enabled},
              {"device_serial", device_serial},
              {"setup_source", setup_source},
              {"active_fixture", active_fixture},
              {"tool_length_mode", tool_length_mode},
              {"hardware", hardware},
              {"spindle_setup", spindle_setup},
              {"fault_input_setup", fault_input_setup},
              {"probe_setup", probe_setup},
              {"tool_lengths", tool_lengths},
              {"work_offsets", get_work_offsets()}};
}
void to_json(Json &j, const MachineConfig &c) { j = c.to_json(); }
void from_json(const Json &j, MachineConfig &c) { c = MachineConfig::from_json(j); }
std::string unique_id() { return QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString(); }
std::string utc_now() {
  return QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs).toStdString();
}
std::string sha256(const std::string &s) {
  return QCryptographicHash::hash(QByteArray::fromStdString(s), QCryptographicHash::Sha256)
      .toHex()
      .toStdString();
}
std::string file_sha256(const std::string &path) {
  QFile f(QString::fromStdString(path));
  if (!f.open(QIODevice::ReadOnly))
    throw std::runtime_error("Cannot read file for checksum: " + path);
  QCryptographicHash h(QCryptographicHash::Sha256);
  if (!h.addData(&f))
    throw std::runtime_error("Checksum read failed");
  return h.result().toHex().toStdString();
}
std::filesystem::path path_from_utf8(const std::string &path) {
  return std::filesystem::path(
      QString::fromUtf8(path.data(), qsizetype(path.size())).toStdWString());
}
std::string path_to_utf8(const std::filesystem::path &path) {
  return QString::fromStdWString(path.wstring()).toUtf8().toStdString();
}
} // namespace contour::domain
