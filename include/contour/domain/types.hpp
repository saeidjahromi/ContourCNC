#pragma once
#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <filesystem>
#include <vector>
#include <nlohmann/json.hpp>

namespace contour::domain {
using Json = nlohmann::json;
using Vec3 = std::array<double, 3>;
using Counts3 = std::array<std::int64_t, 3>;
inline constexpr std::array<const char *, 6> Fixtures{"G54", "G55", "G56", "G57", "G58", "G59"};

struct MachineConfig {
  std::array<bool, 3> enabled_axes{true, true, true};
  Vec3 steps_per_mm{200., 200., 200.}, max_feed{1000., 1000., 500.};
  Vec3 acceleration{50., 50., 30.}, minimum{0., 0., -170.}, maximum{566., 800., 0.};
  Vec3 work_offset{0., 0., 0.};
  bool soft_limits_enabled{true};
  std::uint32_t device_serial{};
  std::string setup_source, active_fixture{"G54"}, tool_length_mode{"table"};
  Json hardware = Json::object(), spindle_setup = Json::object(),
       fault_input_setup = Json::object();
  Json probe_setup = Json::object(), tool_lengths = Json::object();
  std::map<std::string, Vec3> work_offsets{{"G54", {}}, {"G55", {}}, {"G56", {}},
                                           {"G57", {}}, {"G58", {}}, {"G59", {}}};
  void validate() const;
  // Logical axis sign relative to the raw buffered pulse/counter direction.
  int direction_sign(unsigned axis) const {
    return (hardware.value("direction_invert_mask", 0u) & (1u << axis)) ? -1 : 1;
  }
  Vec3 get_work_offset(const std::string &fixture = {}) const;
  std::map<std::string, Vec3> get_work_offsets() const;
  std::map<std::string, double> effective_tool_lengths() const;
  void set_work_offset(const Vec3 &, const std::string &fixture = {});
  static MachineConfig from_json(const Json &);
  Json to_json() const;
};
void to_json(Json &, const MachineConfig &);
void from_json(const Json &, MachineConfig &);
std::int64_t round_ties_even(double);
Vec3 as_vec3(const Json &, const std::string &name);
std::string unique_id();
std::string utc_now();
std::string sha256(const std::string &);
std::string file_sha256(const std::string &);
std::filesystem::path path_from_utf8(const std::string &);
std::string path_to_utf8(const std::filesystem::path &);
} // namespace contour::domain
