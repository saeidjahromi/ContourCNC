#pragma once
#include <contour/domain/types.hpp>
#include <optional>

namespace contour::surfacing {
using namespace domain;
using Point = std::array<double, 2>;
inline constexpr const char *marker = "(ContourCNC surface job ";
struct Settings {
  std::vector<Point> corners;
  bool four_corners{};
  double top{}, base_depth{}, removal{1.}, stepdown{1.}; // machine top and cumulative removal
  double diameter{20.}, stepover_percent{40.}, feed{1200.}, plunge{150.}, rpm{18000.};
  double clearance{5.}, edge_clearance{1.};
  bool along_y{};
  Json json() const;
  static Settings from_json(const Json &);
};
struct Geometry {
  std::vector<Point> stock, passes; // cutter-centre raster for one complete layer
  Point minimum{}, maximum{};
  double width{}, length{};
  unsigned layers{};
};
// Pure geometry and G-code generation. No device access or motion ownership.
Geometry geometry(const Settings &);
std::string generate(const Settings &, const MachineConfig &, const std::string &id);
Json machine_binding(const MachineConfig &, bool physical, const Vec3 &reference);
Json run_binding(const MachineConfig &, bool physical, const Vec3 &reference);
std::string binding_error(const Json &saved, const Json &current);
std::filesystem::path source_path(const std::filesystem::path &data, const std::string &hash);
Json load(const std::filesystem::path &data, const std::string &hash);
Json latest(const std::filesystem::path &data);
Json create(const std::filesystem::path &data, const Settings &, const MachineConfig &,
            bool physical, const Vec3 &reference, const std::string &parent = {});
// Called by the sole motion owner, on its storage worker, before/after motion.
// An ordinary non-surfacing file returns an empty record.
Json begin_run(const std::filesystem::path &data, const std::string &source,
               const Json &binding, const Json &evidence);
Json finish_run(const std::filesystem::path &data, const std::string &hash,
                const std::string &token, bool complete, const Json &evidence);
std::optional<double> completed_depth(const Json &, bool physical);
} // namespace contour::surfacing
