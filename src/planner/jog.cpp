#include <contour/planner/plan.hpp>
#include <algorithm>
#include <cmath>
#include <climits>
#include <iomanip>
#include <locale>
#include <limits>
#include <sstream>

namespace contour::planner {
namespace {
std::string fixed(double value) {
  std::ostringstream text;
  text.imbue(std::locale::classic());
  text << std::fixed << std::setprecision(9) << value;
  return text.str();
}
// Match pinned grblHAL nuts_bolts.c::read_float (MAX_INT_DIGITS=9).
// Only internally generated fixed decimals enter here; no G-code is accepted.
float engine_decimal(const std::string &text) {
  unsigned digits = 0;
  std::uint32_t integer = 0;
  int exponent = 0;
  bool decimal = false, negative = false;
  for (char c : text) {
    if (c == '-') {
      negative = true;
      continue;
    }
    if (c == '.') {
      decimal = true;
      continue;
    }
    if (c < '0' || c > '9')
      throw PlanError("Invalid generated jog coordinate");
    const unsigned n = unsigned(c - '0');
    if (n || integer)
      ++digits;
    if (digits <= 9) {
      if (decimal)
        --exponent;
      integer = integer * 10 + n;
    } else if (!decimal)
      ++exponent;
  }
  float value = static_cast<float>(integer);
  if (value != 0.f) {
    while (exponent <= -2) {
      value *= .01f;
      exponent += 2;
    }
    if (exponent < 0)
      value *= .1f;
    else
      while (exponent-- > 0)
        value *= 10.f;
  }
  return negative ? -value : value;
}
std::int64_t engine_count(const std::string &token, double steps) {
  const float product = engine_decimal(token) * static_cast<float>(steps);
  if (!std::isfinite(product) || double(product) < INT32_MIN || double(product) > INT32_MAX)
    throw PlanError("Jog endpoint exceeds controller counter range");
  return std::llround(product); // grblHAL lroundf: nearest, halfway away from zero.
}
} // namespace

std::shared_ptr<PlanArtifact> jog_plan(MachineConfig &config, const Vec3 &initial,
                                       const std::array<bool, 3> &homed, const Vec3 &direction,
                                       double feed, std::optional<double> step,
                                       std::uint64_t revision) {
  config.validate();
  if (!std::isfinite(feed) || feed < 1 || (step && (!std::isfinite(*step) || *step <= 0)))
    throw PlanError("Jog feed and step distance must be positive and finite");
  auto result = std::make_shared<PlanArtifact>();
  result->initial_counts = initial_counts(initial, config);
  result->end_counts = result->initial_counts;
  unsigned axes = 0;
  double distance = step.value_or(std::numeric_limits<double>::infinity());
  const bool soft = config.soft_limits_enabled;
  for (int i = 0; i < 3; ++i) {
    if (direction[i] != -1 && direction[i] != 0 && direction[i] != 1)
      throw PlanError("Jog vector must use -1, 0 or 1");
    const double start = double(result->initial_counts[i]) / config.steps_per_mm[i];
    result->start[i] = result->end[i] = start;
    if (!homed[i] || !soft) {
      const auto travel = config.maximum[i] - config.minimum[i];
      config.minimum[i] = std::max(-2147483000. / config.steps_per_mm[i], start - travel);
      config.maximum[i] = std::min(2147483000. / config.steps_per_mm[i], start + travel);
    }
    if (start < config.minimum[i] - .51 / config.steps_per_mm[i] ||
        start > config.maximum[i] + .51 / config.steps_per_mm[i])
      throw PlanError("Jog start is outside the machine soft limits");
    if (!direction[i])
      continue;
    if (!config.enabled_axes[i])
      throw PlanError("Selected jog axis is disabled");
    ++axes;
    const double limit = direction[i] > 0 ? std::floor(config.maximum[i] * config.steps_per_mm[i])
                                          : std::ceil(config.minimum[i] * config.steps_per_mm[i]);
    distance = std::min(distance, direction[i] * (limit - result->initial_counts[i]) /
                                      config.steps_per_mm[i]);
  }
  if (!axes)
    throw PlanError("Choose a jog direction");
  if (!(distance > 0) || !std::isfinite(distance))
    throw PlanError("Jog direction is at the soft limit");
  config.soft_limits_enabled = true;
  std::string coordinates;
  double length_squared = 0;
  for (int i = 0; i < 3; ++i) {
    if (!direction[i])
      continue;
    auto travel_counts = std::int64_t(std::floor(distance * config.steps_per_mm[i] + 1e-8));
    if (travel_counts > INT32_MAX)
      throw PlanError("Jog travel exceeds the planner's signed step range");
    if (travel_counts < 1)
      throw PlanError("Jog direction is at the soft limit or step is below one motor pulse");
    const auto desired = result->initial_counts[i] + std::int64_t(direction[i]) * travel_counts;
    auto inward = desired;
    std::string token;
    bool representable = false;
    for (unsigned attempt = 0; attempt < 512; ++attempt) {
      token = fixed(double(inward) / config.steps_per_mm[i]);
      auto count = engine_count(token, config.steps_per_mm[i]);
      const auto move = direction[i] * double(count - result->initial_counts[i]);
      if (move > 0 && move <= travel_counts &&
          double(count) / config.steps_per_mm[i] >= config.minimum[i] &&
          double(count) / config.steps_per_mm[i] <= config.maximum[i]) {
        result->end_counts[i] = count;
        representable = true;
        break;
      }
      inward -= std::int64_t(direction[i]);
    }
    if (!representable)
      throw PlanError("Jog endpoint cannot be represented within the selected travel");
    result->end[i] = double(result->end_counts[i]) / config.steps_per_mm[i];
    auto delta = result->end[i] - result->start[i];
    length_squared += delta * delta;
    coordinates += " " + std::string(1, "XYZ"[i]) + token;
  }
  const auto length = std::sqrt(length_squared);
  for (int i = 0; i < 3; ++i) {
    if (direction[i])
      feed =
          std::min(feed, config.max_feed[i] * length / std::abs(result->end[i] - result->start[i]));
    result->minimum[i] = std::min(result->start[i], result->end[i]);
    result->maximum[i] = std::max(result->start[i], result->end[i]);
  }
  result->source = "G21G90G17G94G49\nM5\nG1" + coordinates + " F" + fixed(feed) + "\nM5\nM2\n";
  auto prepared = prepare_program(result->source, config, {});
  result->prepared_code = prepared.code;
  result->source_mapping = prepared.normalized.source_lines;
  result->source_hash = programs::sha256(result->source);
  result->normalized_hash = programs::sha256(prepared.normalized.code);
  result->config_signature = config_signature(config);
  result->config_revision = revision;
  result->source_start = result->start;
  result->active_fixture = config.active_fixture;
  result->work_offsets = fixture_table(config, {});
  result->points = {result->start, result->end};
  result->point_frames = {0, 0};
  result->parser_states.push_back({{"line", 3}, {"feed", feed}});
  return result;
}
} // namespace contour::planner
