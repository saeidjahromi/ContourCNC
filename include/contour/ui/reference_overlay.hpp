#pragma once
#include <contour/ui.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace contour::ui::reference_overlay {
// Records contain immutable, already-placed machine geometry. The display
// transform never consults current work offsets or changes executable source.
inline domain::Vec3 finite_point(const domain::Json &value) {
  if (!value.is_array() || value.size() != 3)
    throw std::runtime_error("Reference coordinates must contain X, Y and Z.");
  auto p = value.get<domain::Vec3>();
  for (auto v : p)
    if (!std::isfinite(v) || std::abs(v) > 1e8)
      throw std::runtime_error("Reference contains invalid or unbounded coordinates.");
  return p;
}
inline std::shared_ptr<Geometry> geometry(const domain::Json &record, bool apply_flip = true) {
  if (record.value("schema", 0) != 1 || record.value("kind", std::string{}) != "contour-reference-overlay" ||
      record.value("space", std::string{}) != "machine_mm")
    throw std::runtime_error("This file is not a supported machine-space reference placement.");
  const auto &placement = record.at("placement");
  finite_point(placement.at("original_start"));
  const auto fixture = placement.at("active_fixture").get<std::string>();
  if (std::find(domain::Fixtures.begin(), domain::Fixtures.end(), fixture) == domain::Fixtures.end())
    throw std::runtime_error("Reference fixture is invalid.");
  for (const auto &offset : placement.at("work_offsets").items()) finite_point(offset.value());
  if (!placement.at("work_offsets").contains(fixture))
    throw std::runtime_error("Reference is missing its original fixture offset.");
  const auto &saved = record.at("machine_geometry");
  const auto &points = saved.at("points");
  if (!points.is_array() || points.empty() || points.size() > 100000)
    throw std::runtime_error("Reference geometry is empty or exceeds 100,000 preview points.");
  const auto lo = finite_point(saved.at("minimum")), hi = finite_point(saved.at("maximum"));
  for (int a = 0; a < 3; ++a)
    if (lo[a] > hi[a]) throw std::runtime_error("Reference bounds are invalid.");
  const auto display = record.value("display", domain::Json::object());
  const double opacity = display.value("opacity", .65);
  if (!std::isfinite(opacity) || opacity < 0. || opacity > 1.)
    throw std::runtime_error("Reference opacity must be between zero and one.");
  const auto flip = display.value("flip", domain::Json::object());
  const bool enabled = apply_flip && flip.value("enabled", false);
  const auto axis = flip.value("axis", std::string("Y"));
  const auto pivot = finite_point(flip.value("pivot_machine", domain::Json(domain::Vec3{})));
  if (axis != "X" && axis != "Y") throw std::runtime_error("Flip axis must be X or Y.");
  auto transform = [&](domain::Vec3 p) {
    if (enabled) {
      const int cross_axis = axis == "X" ? 1 : 0;
      p[cross_axis] = 2. * pivot[cross_axis] - p[cross_axis];
      p[2] = 2. * pivot[2] - p[2];
    }
    return p;
  };
  auto result = std::make_shared<Geometry>();
  result->minimum = result->maximum = transform(lo);
  for (unsigned mask = 0; mask < 8; ++mask) {
    domain::Vec3 corner;
    for (int a = 0; a < 3; ++a) corner[a] = mask & (1u << a) ? hi[a] : lo[a];
    corner = transform(corner);
    for (int a = 0; a < 3; ++a) {
      result->minimum[a] = std::min(result->minimum[a], corner[a]);
      result->maximum[a] = std::max(result->maximum[a], corner[a]);
    }
  }
  result->points.reserve(points.size());
  for (const auto &value : points) {
    auto p = finite_point(value);
    for (int a = 0; a < 3; ++a)
      if (p[a] < lo[a] - 1e-6 || p[a] > hi[a] + 1e-6)
        throw std::runtime_error("Reference points exceed the saved bounds.");
    result->points.push_back(transform(p));
  }
  return result;
}
inline domain::Json machine_geometry(const planner::PlanArtifact &plan) {
  domain::Json points = domain::Json::array();
  const auto stride = std::max<std::size_t>(1, (plan.points.size() + 39999) / 40000);
  for (std::size_t i = 0; i < plan.points.size(); ++i)
    if (i % stride == 0 || i + 1 == plan.points.size()) points.push_back(plan.points[i]);
  return {{"points", points}, {"minimum", plan.minimum}, {"maximum", plan.maximum}};
}
} // namespace contour::ui::reference_overlay
