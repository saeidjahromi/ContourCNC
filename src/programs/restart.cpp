#include "contour/programs/restart.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>
#include <iomanip>
#include <locale>
#include <sstream>

namespace contour::programs {
namespace {
std::string fixed(double value, int precision = 9) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::fixed << std::setprecision(precision) << value;
  return out.str();
}
std::string general(double value) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << value;
  return out.str();
}
std::string join(const std::vector<std::string> &lines, std::size_t start = 0) {
  std::string result;
  for (std::size_t i = start; i < lines.size(); ++i) {
    if (i != start)
      result += '\n';
    result += lines[i];
  }
  return result;
}
} // namespace

domain::Vec3 checkpoint_position(const domain::Json &state, const domain::MachineConfig &config) {
  domain::Vec3 position{};
  if (!state.contains("position") || !state["position"].is_array() || state["position"].size() != 3)
    throw PlanError("Invalid parser checkpoint position");
  for (unsigned axis = 0; axis < 3; ++axis) {
    // Preserve grblHAL's float32 multiplication/lroundf and the Python
    // reference's float32 count-to-coordinate round trip exactly.
    const float steps = static_cast<float>(config.steps_per_mm[axis]);
    const float parser_position = static_cast<float>(state["position"][axis].get<double>());
    const float pulses = static_cast<float>(parser_position * steps);
    if (!std::isfinite(pulses) || static_cast<double>(pulses) < INT32_MIN - .5 ||
        static_cast<double>(pulses) > INT32_MAX + .5)
      throw PlanError("Restart checkpoint exceeds the signed 32-bit controller range");
    const auto count = static_cast<std::int64_t>(std::llround(static_cast<double>(pulses)));
    if (count < INT32_MIN || count > INT32_MAX)
      throw PlanError("Restart checkpoint exceeds the signed 32-bit controller range");
    // `count` is the motor step the original run reached at this block start. In absolute
    // (G90) mode every later target is absolute, so starting from that step reproduces the
    // remaining path; only the first move differs, by less than half a motor step. In
    // incremental (G91) mode the rounding would shift every later move, so that case is
    // still refused.
    if (static_cast<float>(static_cast<double>(count) / static_cast<double>(steps)) !=
            parser_position &&
        state.value("incremental", 0) != 0)
      throw PlanError("This checkpoint contains a fractional-step parser position in incremental "
                      "(G91) mode. Choose a block start exactly on the motor-step grid, or "
                      "restart from the beginning; rounding it would shift every later move.");
    position[axis] = static_cast<double>(count) / config.steps_per_mm[axis];
  }
  return position;
}

RestartPoint restart_point(const planner::PlanArtifact &original, std::uint32_t line,
                           const domain::MachineConfig &config, const domain::Vec3 &offset) {
  config.validate();
  if (original.config_signature != planner::config_signature(config))
    throw PlanError(
        "Machine, tool or fixture settings changed. Generate a fresh complete-file preview first.");
  if (offset != original.offset)
    throw PlanError("Work offsets changed. Generate a fresh complete-file preview first.");
  if (!original.work_offsets.empty() &&
      original.work_offsets != planner::fixture_table(config, offset))
    throw PlanError("Fixture offsets changed. Generate a fresh complete-file preview first.");
  if (sha256(original.source) != original.source_hash)
    throw PlanError("The file differs from the checked program");
  const auto normalized = normalize(original.source);
  if (std::find(normalized.source_lines.begin(), normalized.source_lines.end(), line) ==
      normalized.source_lines.end())
    throw PlanError("Choose an executable source line before program end (M2/M30), not a comment or blank line");
  const auto &states = original.source_parser_states.empty() ? original.parser_states
                                                             : original.source_parser_states;
  std::vector<std::size_t> indices;
  for (std::size_t i = 0; i < states.size(); ++i)
    if (states[i].value("line", UINT32_MAX) == line)
      indices.push_back(i);
  if (indices.size() != 1)
    throw PlanError("This line was not executed exactly once in the checked program");
  const auto index = indices.front();
  domain::Json state;
  if (index)
    state = states[index - 1];
  else
    state = {{"position", original.source_start.value_or(original.start)},
             {"motion", 0},
             {"plane", 0},
             {"inches", 0},
             {"incremental", 0},
             {"feed_mode", 0},
             {"feed", 0},
             {"spindle", 0},
             {"rpm", 0},
             {"tool_length_mode", 0},
             {"tool", 0},
             {"tool_length", domain::Vec3{}},
             {"fixture", original.active_fixture}};
  const int motion = state.at("motion").get<int>(), plane = state.at("plane").get<int>();
  if (state.at("feed_mode").get<int>() != 0 ||
      (motion != 0 && motion != 10 && motion != 20 && motion != 30 && motion != 800) || plane < 0 ||
      plane > 2)
    throw PlanError("The checkpoint uses a modal state this restart workflow cannot restore");
  const auto position = checkpoint_position(state, config);
  for (unsigned axis = 0; axis < 3; ++axis)
    if (config.soft_limits_enabled &&
        (position[axis] < config.minimum[axis] || position[axis] > config.maximum[axis]))
      throw PlanError("The required restart position is outside the machine travel");
  const auto fixture = state.value("fixture", std::string{});
  if (!valid_fixture(fixture))
    throw PlanError("The checkpoint has no supported fixture metadata. Generate a fresh "
                    "complete-file preview with the current engine.");
  std::vector<std::string> restore{"G21G90G94", fixture, "G" + std::to_string(17 + plane)};
  const int tool = state.value("tool", 0);
  if (tool)
    restore.push_back("T" + std::to_string(tool) + "M6");
  int selected = tool;
  for (std::size_t i = 0; i < normalized.blocks.size() && normalized.source_lines[i] < line; ++i)
    for (const auto &word : words(normalized.blocks[i]))
      if (word.letter == 'T')
        selected = static_cast<int>(word.value);
  state["selected_tool"] = selected;
  if (selected && selected != tool)
    restore.push_back("T" + std::to_string(selected));
  const auto lengths = state.value("tool_length", domain::Json(domain::Vec3{})).get<domain::Vec3>();
  if (std::abs(lengths[0]) > 1e-9 || std::abs(lengths[1]) > 1e-9)
    throw PlanError("Restart supports Z tool lengths only");
  restore.push_back(state.value("tool_length_mode", 0) ? "G43.1Z" + fixed(lengths[2]) : "G49");
  const double feed = state.at("feed").get<double>(), rpm = state.at("rpm").get<double>();
  if (feed > 0)
    restore.push_back("F" + fixed(feed));
  const int spindle = state.at("spindle").get<int>();
  restore.push_back("S" + fixed(rpm) + ((spindle & 1) ? (spindle & 2 ? "M4" : "M3") : "M5"));
  restore.push_back(state.at("inches").get<int>() ? "G20" : "G21");
  restore.push_back(state.at("incremental").get<int>() ? "G91" : "G90");
  restore.push_back(motion == 800                 ? "G80"
                    : motion == 0 || motion == 10 ? "G" + std::to_string(motion / 10)
                                                  : "G1");
  bool nearest_step = false;
  for (unsigned axis = 0; axis < 3; ++axis)
    nearest_step |= std::abs(position[axis] - state["position"][axis].get<double>()) >
                    .01 / config.steps_per_mm[axis];
  const auto description = fixture + ", " + (state.at("inches").get<int>() ? "inches" : "mm") +
                           ", " +
                           (state.at("incremental").get<int>() ? "incremental" : "absolute") +
                           ", G" + std::to_string(17 + plane) + ", feed " + general(feed) +
                           " mm/min, spindle " + general((spindle & 1) ? rpm : 0) + " rpm" +
                           (nearest_step ? ", starting on the nearest motor step" : "");
  return {line, position, join(restore), description, std::move(state)};
}

RestartApproach restart_approach(const planner::PlanArtifact &original, const RestartPoint &point,
                                 const domain::Vec3 &from, const domain::MachineConfig &config,
                                 bool air_run) {
  RestartApproach approach;
  for (unsigned axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(from[axis]))
      throw PlanError("Invalid current position");
    approach.needed |= std::abs(from[axis] - point.position[axis]) > .51 / config.steps_per_mm[axis];
  }
  if (!approach.needed) {
    approach.description = "The machine is at the restart point already.";
    return approach;
  }
  // The program's own clearance: the highest Z it reached before this line, in machine
  // coordinates (parser positions are machine positions). Never lower than where the cutter is
  // now or than the restart point itself.
  const auto &states = original.source_parser_states.empty() ? original.parser_states
                                                             : original.source_parser_states;
  double safe = std::max(from[2], point.position[2]);
  double slowest = 0.;
  for (const auto &state : states) {
    if (state.value("line", UINT32_MAX) == point.line)
      break;
    if (state.contains("position") && state["position"].is_array() && state["position"].size() == 3)
      safe = std::max(safe, state["position"][2].get<double>());
    const double feed = state.value("feed", 0.);
    if (feed > 0. && (slowest == 0. || feed < slowest))
      slowest = feed;
  }
  if (config.soft_limits_enabled && safe > config.maximum[2] + 1e-9)
    throw PlanError("The approach height is above the machine travel");
  // Lower to the restart depth no faster than the slowest feed the program used so far (its
  // plunge feed, typically), and never faster than the Z axis allows.
  approach.safe_z = safe;
  // A program with one feed for everything would otherwise lower at its cutting feed.
  approach.plunge_feed =
      std::min({slowest > 0. ? slowest : 100., restart_plunge_feed_cap, config.max_feed[2]});
  std::vector<std::string> blocks{"G53G0Z" + fixed(safe),
                                  "G53G0X" + fixed(point.position[0]) + "Y" + fixed(point.position[1])};
  const bool lower = point.position[2] < safe - .5 / config.steps_per_mm[2];
  if (lower)
    blocks.push_back("G53G1Z" + fixed(point.position[2]) + "F" + fixed(approach.plunge_feed, 3));
  approach.gcode = join(blocks);
  const int spindle = point.state.at("spindle").get<int>();
  const double rpm = point.state.at("rpm").get<double>();
  approach.description =
      "The machine goes there by itself: lift to machine Z " + fixed(safe, 3) + ", move to X " +
      fixed(point.position[0], 3) + " Y " + fixed(point.position[1], 3) +
      ((spindle & 1) ? (air_run ? std::string(", spindle stays off (air run)")
                                : ", start the spindle at " + general(rpm) + " rpm and wait for speed")
                     : std::string()) +
      (lower ? ", lower to Z " + fixed(point.position[2], 3) + " at " + general(approach.plunge_feed) +
                   " mm/min"
             : "") +
      ", then continue the program.";
  return approach;
}

std::pair<std::shared_ptr<planner::PlanArtifact>, RestartPoint>
restart_plan(const planner::PlanArtifact &original, std::uint32_t line,
             const domain::MachineConfig &config, const domain::Vec3 &offset,
             const planner::PlanOptions &options, const std::optional<domain::Vec3> &from,
             const std::optional<std::pair<std::uint32_t, double>> &running_spindle) {
  auto point = restart_point(original, line, config, offset);
  const auto &state = point.state;
  RestartApproach approach;
  if (from)
    approach = restart_approach(original, point, *from, config);
  auto rows = source_lines(original.source);
  const auto normalized = normalize(original.source);
  const auto selected = state.at("selected_tool").get<int>();
  for (std::size_t i = 0; i < normalized.blocks.size(); ++i) {
    if (normalized.source_lines[i] < line)
      continue;
    const auto parsed = words(normalized.blocks[i]);
    bool change = false, explicit_tool = false;
    for (const auto &word : parsed) {
      change |= word.letter == 'M' && word.value == 6;
      explicit_tool |= word.letter == 'T';
    }
    if (selected && change && !explicit_tool)
      rows.at(normalized.source_lines[i] - 1) =
          "T" + std::to_string(selected) + " " + rows.at(normalized.source_lines[i] - 1);
  }
  const auto motion = state.at("motion").get<int>();
  if (motion == 20 || motion == 30) {
    const auto suffix = normalize(join(rows, line - 1));
    for (std::size_t i = 0; i < suffix.blocks.size(); ++i) {
      const auto parsed = words(suffix.blocks[i]);
      bool selects_motion = false, coordinates = false;
      for (const auto &word : parsed) {
        selects_motion |=
            word.letter == 'G' && (word.value == 0 || word.value == 1 || word.value == 2 ||
                                   word.value == 3 || word.value == 80);
        coordinates |= std::string_view("XYZIJKR").find(word.letter) != std::string_view::npos;
      }
      if (selects_motion)
        break;
      if (coordinates) {
        const auto source_index = line + suffix.source_lines[i] - 2;
        rows.at(source_index) = "G" + std::to_string(motion / 10) + " " + rows.at(source_index);
        break;
      }
    }
  }
  const auto suffix = std::string(line - 1, '\n') + join(rows, line - 1) + '\n';
  auto resumed_options = options;
  resumed_options.restore = point.restore;
  if (approach.needed) {
    // Modal state first (units, fixture, plane, tool, feed), then the approach with the spindle
    // restored above the restart point, then the remaining modal words. The spindle is switched
    // on only after the cutter has been lifted and moved, and before it is lowered.
    std::vector<std::string> before, after;
    std::string spindle_line;
    bool seen = false;
    for (const auto &block : source_lines(point.restore)) {
      const bool is_spindle = !block.empty() && block.front() == 'S' &&
                              (block.ends_with("M3") || block.ends_with("M4") || block.ends_with("M5"));
      if (is_spindle) {
        spindle_line = block;
        seen = true;
      } else
        (seen ? after : before).push_back(block);
    }
    if (!seen)
      throw PlanError("Internal restart state has no spindle line");
    // 1.12.0: a spindle already running in exactly the restored state stays on for the whole
    // approach (same path and stops, no OFF and no speed wait). Otherwise it is off until above the point.
    const int restored_spindle = state.at("spindle").get<int>();
    const bool keep_running = running_spindle && (running_spindle->first & 1) &&
                              (restored_spindle & 1) &&
                              (running_spindle->first & 3u) == (unsigned(restored_spindle) & 3u) &&
                              std::abs(running_spindle->second - state.at("rpm").get<double>()) < .5;
    auto restore = before;
    if (keep_running)
      restore.push_back(spindle_line);
    else
      restore.push_back("M5");
    for (const auto &block : source_lines(approach.gcode))
      if (block.rfind("G53G1", 0) != 0)
        restore.push_back(block);
    // Same exact stop above the point as the spindle start makes, so the path is identical.
    restore.push_back(keep_running ? "G4P0" : spindle_line);
    for (const auto &block : source_lines(approach.gcode))
      if (block.rfind("G53G1", 0) == 0)
        restore.push_back(block);
    const double feed = state.at("feed").get<double>();
    if (feed > 0)
      restore.push_back("F" + fixed(feed));
    restore.insert(restore.end(), after.begin(), after.end());
    resumed_options.restore = join(restore);
  }
  auto result = planner::plan(suffix, config, approach.needed ? *from : point.position, offset,
                              resumed_options);
  result->execution_source = suffix;
  result->source = original.source;
  result->source_hash = original.source_hash;
  result->normalized_hash = original.normalized_hash;
  result->source_start = original.source_start.value_or(original.start);
  result->source_parser_states = original.source_parser_states.empty()
                                     ? original.parser_states
                                     : original.source_parser_states;
  result->tool_numbers = original.tool_numbers;
  result->start_line = line;
  return {std::move(result), std::move(point)};
}

void require_restart_position(const RestartPoint &point, const domain::Vec3 &current,
                              const domain::MachineConfig &config) {
  for (unsigned axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(current[axis]))
      throw PlanError("Invalid current position");
    if (std::abs(current[axis] - point.position[axis]) > .51 / config.steps_per_mm[axis]) {
      std::string xyz;
      for (unsigned i = 0; i < 3; ++i) {
        if (i)
          xyz += "  ";
        xyz += std::string(1, "XYZ"[i]) + " " + fixed(point.position[i], 3);
      }
      throw PlanError("Position at the reviewed block start before running: " + xyz +
                      " mm. No automatic approach is made.");
    }
  }
}

} // namespace contour::programs
