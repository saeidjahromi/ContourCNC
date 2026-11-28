#include "contour/planner/plan.hpp"
#include "contour/planner/engine_client.hpp"
#include "engine_launch.hpp"

#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QLockFile>
#include <QProcess>
#include <QTemporaryDir>
#include <QTemporaryFile>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <regex>
#include <set>
#include <sstream>

namespace contour::planner {
namespace {
QString qpath(const std::filesystem::path &path) {
#ifdef _WIN32
  return QString::fromStdWString(path.wstring());
#else
  return QString::fromStdString(path.string());
#endif
}
std::filesystem::path path_of(const QString &path) {
#ifdef _WIN32
  return std::filesystem::path(path.toStdWString());
#else
  return std::filesystem::path(path.toStdString());
#endif
}
constexpr std::uint64_t cache_limit = 4ull * 1024 * 1024 * 1024;
constexpr std::uint64_t largest_plan = 16 + maximum_preview_frames * frame_record_bytes;
class CacheGuard {
  QLockFile lock_;

public:
  CacheGuard(const std::filesystem::path &directory, const std::function<void()> &service)
      : lock_(qpath(directory / ".contour-plan-cache.lock")) {
    lock_.setStaleLockTime(0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!lock_.tryLock(10)) {
      if (service)
        service();
      if (std::chrono::steady_clock::now() >= deadline)
        throw PlanError("Native plan cache is busy");
    }
  }
};
struct ArtifactFile {
  std::filesystem::path path;
  QLockFile lock;
  explicit ArtifactFile(std::filesystem::path value)
      : path(std::move(value)), lock(qpath(path) + ".lock") {
    lock.setStaleLockTime(0);
    if (!lock.tryLock(0))
      throw PlanError("Could not lease the private plan artifact");
  }
  ~ArtifactFile() {
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
  }
};
std::uint64_t cache_usage(const std::filesystem::path &directory,
                          const std::function<void()> &service) {
  std::uint64_t bytes = 0;
  std::size_t entries = 0;
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const auto &entry : std::filesystem::directory_iterator(directory)) {
    if (++entries > 4096)
      throw PlanError("Native plan cache contains too many entries");
    if ((entries & 63) == 0 && service)
      service();
    auto name = entry.path().filename().wstring();
    if ((name.starts_with(L"scratch-") || name.starts_with(L"live-")) && entry.is_directory()) {
      std::error_code error;
      const auto written = entry.last_write_time(error);
      // A running engine keeps its folder for the whole job; six hours of margin plus
      // the open program file (which Windows will not delete) protect a live one.
      if (!error && now - written > std::chrono::hours(6))
        std::filesystem::remove_all(entry.path(), error);
      continue;
    }
    if (!name.starts_with(L"plan-") || !name.ends_with(L".ctplan") || !entry.is_regular_file())
      continue;
    // The grace period prevents a race between temporary-file creation and
    // its lease acquisition. QLockFile checks the owning PID even for old files.
    if (now - entry.last_write_time() > std::chrono::seconds(60)) {
      QLockFile unused(qpath(entry.path()) + ".lock");
      unused.setStaleLockTime(0);
      if (unused.tryLock(0)) {
        std::error_code error;
        std::filesystem::remove(entry.path(), error);
        if (!error)
          continue;
      }
    }
    const auto size = entry.file_size();
    if (size > cache_limit || bytes > cache_limit - size)
      throw PlanError("Native plan cache exceeds its 4 GiB limit");
    bytes += size;
  }
  return bytes;
}
std::string file_hash(const std::filesystem::path &path,
                      const std::function<void()> &service = {}) {
  QFile file(qpath(path));
  if (!file.open(QIODevice::ReadOnly))
    throw PlanError("Cannot read artifact for its content hash");
  QCryptographicHash hash(QCryptographicHash::Sha256);
  while (!file.atEnd()) {
    if (service)
      service();
    auto part = file.read(1024 * 1024);
    if (part.isEmpty() && file.error() != QFile::NoError)
      throw PlanError("Cannot hash complete planner artifact");
    hash.addData(part);
  }
  return hash.result().toHex().toStdString();
}
std::string number(double value, unsigned precision = 3) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::fixed << std::setprecision(precision) << value;
  return out.str();
}
void finite(const Vec3 &values, const char *name) {
  for (double value : values)
    if (!std::isfinite(value))
      throw PlanError(std::string("Invalid ") + name);
}
void check_cancel(const PlanOptions &options) {
  if (options.cancelled && options.cancelled())
    throw PlanError("Planning stopped; no motion was sent");
}
std::string map_error(std::string error, const programs::PreparedProgram &prepared) {
  static const std::regex line_regex("Line ([0-9]+)");
  std::smatch found;
  if (std::regex_search(error, found, line_regex)) {
    std::uint64_t native_line = 0;
    try {
      native_line = std::stoull(found[1].str());
    } catch (...) {
      return error;
    }
    // input_line starts at one and is advanced by read_char at '\n'. The
    // pinned worker reports input_line-1, a one-based physical input line.
    // The former Python wrapper omitted this final -1 and mislabelled errors.
    if (native_line > prepared.prefix_lines) {
      auto index = native_line - prepared.prefix_lines - 1;
      if (index < prepared.normalized.source_lines.size())
        error.replace(
            static_cast<std::size_t>(found.position()), static_cast<std::size_t>(found.length()),
            "Source line " +
                std::to_string(prepared.normalized.source_lines[static_cast<std::size_t>(index)]));
    }
  }
  return error;
}
void validate_checkpoint(const Json &state, const std::set<std::uint32_t> &source_lines) {
  if (!state.is_object())
    throw PlanError("Malformed parser checkpoint");
  for (const char *field : {"line", "motion", "plane", "inches", "incremental", "feed_mode",
                            "spindle", "tool_length_mode", "tool"})
    if (!state.contains(field) || !state[field].is_number_integer())
      throw PlanError(std::string("Invalid parser checkpoint ") + field);
  if (!source_lines.contains(state.at("line").get<std::uint32_t>()))
    throw PlanError("Unknown source line in parser checkpoint");
  for (const char *field : {"position", "tool_length", "work_offset"}) {
    if (!state.contains(field) || !state[field].is_array() || state[field].size() != 3)
      throw PlanError("Invalid parser checkpoint coordinates");
    for (const auto &value : state[field])
      if (!value.is_number() || !std::isfinite(value.get<double>()))
        throw PlanError("Nonfinite parser checkpoint coordinates");
  }
  for (const char *field : {"feed", "rpm"})
    if (!state.contains(field) || !state[field].is_number() ||
        !std::isfinite(state[field].get<double>()) || state[field].get<double>() < 0)
      throw PlanError(std::string("Invalid parser checkpoint ") + field);
  if (!state.contains("fixture") || !state["fixture"].is_string() ||
      !programs::valid_fixture(state["fixture"].get<std::string>()))
    throw PlanError("Invalid parser checkpoint fixture");
  if (state["rpm"].get<double>() > 24000 || (state["spindle"].get<unsigned>() & ~3u) ||
      state["tool"].get<int>() < 0 || state["tool"].get<int>() > 32)
    throw PlanError("Invalid parser checkpoint tool or spindle");
}
} // namespace

struct FrameReader::Impl {
  std::shared_ptr<void> file_owner;
  std::ifstream file;
  explicit Impl(const std::filesystem::path &path, std::shared_ptr<void> owner)
      : file_owner(std::move(owner)), file(path, std::ios::binary) {
    std::array<char, 8> magic{};
    if (!file.read(magic.data(), static_cast<std::streamsize>(magic.size())) ||
        std::string_view(magic.data(), magic.size()) != "CTPLAN01")
      throw PlanError("Invalid motion plan header");
  }
};
FrameReader::FrameReader(const std::filesystem::path &path, std::shared_ptr<void> owner)
    : impl_(std::make_unique<Impl>(path, std::move(owner))) {}
FrameReader::~FrameReader() = default;
FrameReader::FrameReader(FrameReader &&) noexcept = default;
FrameReader &FrameReader::operator=(FrameReader &&) noexcept = default;
bool FrameReader::next(Frame &frame) {
  std::array<char, frame_record_bytes> row{};
  impl_->file.read(row.data(), static_cast<std::streamsize>(row.size()));
  const auto read = impl_->file.gcount();
  if (read == 0 && impl_->file.eof())
    return false;
  if (read != static_cast<std::streamsize>(row.size()))
    throw PlanError("Truncated motion plan");
  frame = decode_frame(row.data());
  return true;
}
std::vector<Frame> FrameReader::read(std::size_t maximum) {
  if (maximum < 1 || maximum > 65'536)
    throw PlanError("Frame read quota must be 1-65536");
  std::vector<Frame> frames;
  frames.reserve(maximum);
  Frame frame;
  while (frames.size() < maximum && next(frame))
    frames.push_back(frame);
  return frames;
}

Json PlanArtifact::summary() const {
  Json events = Json::array();
  for (const auto &event : output_events)
    events.push_back({{"frame", event.frame_index},
                      {"position_before", event.position_before},
                      {"line", event.line},
                      {"spindle", event.spindle},
                      {"rpm", event.rpm}});
  return {{"version", 1},
          {"path", domain::path_to_utf8(path)},
          {"frame_count", frame_count},
          {"duration", duration()},
          {"start", start},
          {"end", end},
          {"minimum", minimum},
          {"maximum", maximum},
          {"initial_counts", initial_counts},
          {"end_counts", end_counts},
          {"offset", offset},
          {"source_hash", source_hash},
          {"normalized_hash", normalized_hash},
          {"frame_hash", frame_hash},
          {"engine_hash", engine_hash},
          {"config_signature", config_signature},
          {"feed_percent", feed_percent},
          {"spindle_used", spindle_used},
          {"spindle_peak_rpm", spindle_peak_rpm},
          {"spindle_ccw", spindle_ccw},
          {"tool_numbers", tool_numbers},
          {"start_line", start_line},
          {"limits_checked", limits_checked},
          {"limit_violations", limit_violations},
          {"active_fixture", active_fixture},
          {"work_offsets", work_offsets},
          {"source_mapping", source_mapping},
          {"output_events", events},
          {"config_revision", config_revision},
          {"reference_revision", reference_revision}};
}

std::string config_signature(const MachineConfig &config) {
  // Native signatures are explicitly versioned. Legacy Python checksums are
  // verified by the importer before conversion, never compared to this hash.
  Json values{{"signature_format", "contour-native-config-v1"},
              {"enabled_axes", config.enabled_axes},
              {"steps_per_mm", config.steps_per_mm},
              {"max_feed", config.max_feed},
              {"acceleration", config.acceleration},
              {"minimum", config.minimum},
              {"maximum", config.maximum},
              {"tool_lengths", config.effective_tool_lengths()},
              {"tool_length_mode", config.tool_length_mode},
              {"soft_limits_enabled", config.soft_limits_enabled},
              {"active_fixture", config.active_fixture},
              {"work_offsets", config.get_work_offsets()}};
  if (const auto mask = config.hardware.value("direction_invert_mask", 0u))
    values["direction_invert_mask"] = mask;
  return programs::sha256(values.dump());
}
void prune_plan_cache(const std::filesystem::path &directory) {
  if (!std::filesystem::exists(directory))
    return;
  CacheGuard guard(directory, {});
  cache_usage(directory, {});
}

programs::OffsetTable fixture_table(const MachineConfig &config, const Vec3 &offset) {
  finite(offset, "work offset");
  auto table = config.get_work_offsets();
  table[config.active_fixture] = offset;
  return table;
}

Counts3 initial_counts(const Vec3 &initial, const MachineConfig &config) {
  finite(initial, "starting coordinates");
  Counts3 counts{};
  for (unsigned axis = 0; axis < 3; ++axis) {
    counts[axis] = programs::round_ties_even(initial[axis] * config.steps_per_mm[axis]);
    if (counts[axis] < INT32_MIN || counts[axis] > INT32_MAX)
      throw PlanError("Starting counts exceed the controller range");
  }
  return counts;
}

programs::PreparedProgram prepare_program(std::string_view source, const MachineConfig &config,
                                          const Vec3 &offset, std::string_view restore,
                                          const std::function<void()> &service) {
  config.validate();
  const auto lengths = config.effective_tool_lengths();
  auto prepared =
      programs::program_input(source, offset, restore, lengths, fixture_table(config, offset),
                              config.active_fixture, service);
  const auto &normalized = prepared.normalized;
  for (auto tool : normalized.tool_numbers)
    if (!lengths.contains(std::to_string(tool)))
      throw PlanError("Tool " + std::to_string(tool) +
                      ": enter its Z length in Tool settings, or select Touch off installed cutter "
                      "when work Z is set with that cutter");
  bool any_length = std::any_of(lengths.begin(), lengths.end(),
                                [](const auto &item) { return item.second != 0; });
  bool uses_g43 = false;
  unsigned block_index = 0;
  for (const auto &block : normalized.blocks) {
    if (service && (block_index++ % 2048) == 0)
      service();
    bool tlo = false, coordinates = false;
    for (const auto &word : programs::words(block)) {
      tlo |= word.letter == 'G' && (word.value == 43 || word.value == 49);
      uses_g43 |= word.letter == 'G' && word.value == 43;
      coordinates |= word.letter == 'X' || word.letter == 'Y' || word.letter == 'Z';
    }
    if (any_length && tlo && coordinates)
      throw PlanError(
          "Put G43 H or G49 on a separate line before motion when using nonzero tool lengths; this "
          "engine applies the new length after calculating same-block coordinates");
  }
  if (uses_g43 && normalized.tool_numbers.empty() && restore.empty())
    throw PlanError("G43 requires an explicit reviewed T or H tool number");
  return prepared;
}

std::shared_ptr<PlanArtifact> plan(std::string_view source, const MachineConfig &config,
                                   const Vec3 &initial, const Vec3 &offset,
                                   const PlanOptions &options) {
  config.validate();
  if (options.feed_percent < 10 || options.feed_percent > 200)
    throw PlanError("Feed override must be an integer from 10 to 200 percent");
  if (options.engine_path.empty() || options.cache_directory.empty())
    throw PlanError("Planner engine and private cache paths are required");
  if (options.timeout.count() < 1)
    throw PlanError("Invalid planning timeout");
  finite(initial, "starting coordinates");
  finite(offset, "work offset");
  auto preparation_service = [&] {
    check_cancel(options);
    if (options.service)
      options.service();
  };
  const auto prepared =
      prepare_program(source, config, offset, options.restore, preparation_service);
  const auto &normalized = prepared.normalized;
  const auto offsets = fixture_table(config, offset);
  const auto start_counts = initial_counts(initial, config);
  Vec3 start{};
  for (unsigned axis = 0; axis < 3; ++axis)
    start[axis] = static_cast<double>(start_counts[axis]) / config.steps_per_mm[axis];
  std::error_code fs_error;
  std::filesystem::create_directories(options.cache_directory, fs_error);
  if (fs_error)
    throw PlanError("Could not create the native plan cache: " + fs_error.message());
  CacheGuard cache_guard(options.cache_directory, preparation_service);
  if (cache_usage(options.cache_directory, preparation_service) > cache_limit - largest_plan)
    throw PlanError(
        "Native plan cache has no capacity for another full preview; close unused previews");
  QTemporaryFile output(qpath(options.cache_directory) + "/plan-XXXXXX.ctplan");
  if (!output.open())
    throw PlanError("Could not create the private motion plan");
  const auto output_path = path_of(output.fileName());
  output.close();
  auto output_owner = std::make_shared<ArtifactFile>(output_path);
  // Auto-removal remains enabled until the entire artifact has been verified.
  EngineLaunchRequest launch;
  launch.engine = qpath(options.engine_path);
  // Scratch files live beside the plan cache (the data drive), not in Windows Temp.
  launch.scratch_pattern = qpath(options.cache_directory) + "/scratch-XXXXXX";
  launch.code = prepared.code;
  launch.arguments << qpath(output_path);
  for (const auto &values : {config.steps_per_mm, config.max_feed, config.acceleration})
    for (double value : values)
      launch.arguments << QString::number(value, 'g', 17);
  for (auto count : start_counts)
    launch.arguments << QString::number(static_cast<qlonglong>(count));
  launch.arguments << QString::number(options.feed_percent);
  launch.states_file = true;
  launch.start_error = "Cannot start native planner";
  launch.folder_error = "Could not create a private preview directory";
  launch.write_error = "Could not write immutable preview source";
  check_cancel(options);
  // The folder, the source file and the process start happen on a helper thread; a
  // caller that owns a controller keeps servicing it through preparation_service.
  auto launched = launch_engine(std::move(launch), preparation_service);
  auto &process = *launched.process;
  const auto states_path = launched.states_path;
  std::string stderr_text, stdout_text;
  auto collect = [&] {
    for (auto [channel, target] : {std::pair{QProcess::StandardError, &stderr_text},
                                   std::pair{QProcess::StandardOutput, &stdout_text}}) {
      process.setReadChannel(channel);
      while (process.bytesAvailable()) {
        auto data = process.read(4096);
        if (target->size() < 16'384)
          target->append(data.constData(),
                         std::min<std::size_t>(data.size(), 16'384 - target->size()));
      }
    }
  };
  const auto deadline = std::chrono::steady_clock::now() + options.timeout;
  try {
    while (process.state() != QProcess::NotRunning) {
      check_cancel(options);
      if (std::chrono::steady_clock::now() >= deadline)
        throw PlanError("Planning timed out; no motion was sent");
      process.waitForFinished(40);
      collect();
      if (options.service)
        options.service();
      const auto current_size = std::filesystem::file_size(output_path, fs_error);
      if (!fs_error && current_size > 8 + maximum_preview_frames * frame_record_bytes)
        throw PlanError("Offline preview exceeds its 12-hour/size policy");
    }
    collect();
  } catch (...) {
    process.kill();
    process.waitForFinished(1000);
    throw;
  }
  if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0) {
    auto detail = !stderr_text.empty() ? stderr_text
                  : !stdout_text.empty()
                      ? stdout_text
                      : "Native engine exit " + std::to_string(process.exitCode());
    throw PlanError(map_error(detail, prepared));
  }
  auto result = std::make_shared<PlanArtifact>();
  result->file_owner = output_owner;
  result->path = output_path;
  const auto size = std::filesystem::file_size(output_path);
  if (size < 8 || (size - 8) % frame_record_bytes)
    throw PlanError("The planner produced an incomplete file");
  result->frame_count = (size - 8) / frame_record_bytes;
  if (result->frame_count > maximum_preview_frames)
    throw PlanError("Offline preview exceeds its 12-hour/size policy");
  result->start = result->end = result->minimum = result->maximum = start;
  result->initial_counts = start_counts;
  result->source = std::string(source);
  result->source_hash = programs::sha256(source);
  result->normalized_hash = programs::sha256(normalized.code);
  result->source_mapping = normalized.source_lines;
  result->ignored_codes = normalized.ignored;
  result->offset = offset;
  result->feed_percent = options.feed_percent;
  result->restore = options.restore;
  result->config_signature = config_signature(config);
  result->tool_numbers = normalized.tool_numbers;
  result->prepared_code = prepared.code;
  result->source_start = start;
  result->active_fixture = config.active_fixture;
  result->work_offsets = offsets;
  result->config_revision = options.config_revision;
  result->reference_revision = options.reference_revision;
  std::set<std::uint32_t> allowed_lines(normalized.source_lines.begin(),
                                        normalized.source_lines.end());
  allowed_lines.insert(0);
  QFile states_file(states_path);
  if (!states_file.open(QIODevice::ReadOnly) || states_file.size() > 128 * 1024 * 1024)
    throw PlanError("Missing or oversized parser checkpoint artifact (128 MiB maximum)");
  while (!states_file.atEnd()) {
    if (result->parser_states.size() % 256 == 0)
      preparation_service();
    const auto line = states_file.readLine(16'385);
    if (line.size() > 16'384 || (!line.endsWith('\n') && !states_file.atEnd()))
      throw PlanError("Oversized parser checkpoint");
    if (line.trimmed().isEmpty())
      continue;
    Json state;
    try {
      state = Json::parse(line.constData(), line.constData() + line.size());
    } catch (const Json::exception &) {
      throw PlanError("Malformed parser checkpoint JSON");
    }
    validate_checkpoint(state, allowed_lines);
    result->parser_states.push_back(std::move(state));
    if (result->parser_states.size() > normalized.blocks.size() + prepared.prefix_lines + 8)
      throw PlanError("Native parser produced unexpected checkpoint count");
  }
  result->points.push_back(start);
  result->point_frames.push_back(0);
  const auto stride = std::max<std::uint64_t>(1, (result->frame_count + 29'999) / 30'000);
  struct DisplayPoint {
    Vec3 position;
    std::uint64_t frame;
  };
  std::array<DisplayPoint, 3> bucket_min{}, bucket_max{};
  DisplayPoint bucket_last{};
  bool bucket_empty = true;
  auto append_point = [&](const DisplayPoint &point) {
    if (point.position != result->points.back()) {
      result->points.push_back(point.position);
      result->point_frames.push_back(point.frame);
    }
  };
  auto flush_bucket = [&] {
    if (bucket_empty)
      return;
    std::array<DisplayPoint, 7> retained{bucket_min[0], bucket_min[1], bucket_min[2], bucket_max[0],
                                         bucket_max[1], bucket_max[2], bucket_last};
    std::stable_sort(retained.begin(), retained.end(),
                     [](const auto &a, const auto &b) { return a.frame < b.frame; });
    for (const auto &point : retained)
      append_point(point);
    bucket_empty = true;
  };
  auto reader = result->frames();
  Counts3 position = start_counts;
  std::uint32_t previous_spindle = 0;
  float previous_rpm = 0;
  std::uint64_t frame_index = 0;
  Frame frame;
  auto next_service = std::chrono::steady_clock::now() + std::chrono::milliseconds(40);
  while (reader.next(frame)) {
    if ((frame_index % 2048) == 0) {
      check_cancel(options);
      if (options.service && std::chrono::steady_clock::now() >= next_service) {
        options.service();
        next_service = std::chrono::steady_clock::now() + std::chrono::milliseconds(40);
      }
    }
    if (!allowed_lines.contains(frame.line))
      throw PlanError("Unknown editor source line in motion frame");
    if (frame.spindle != previous_spindle || frame.rpm != previous_rpm) {
      result->output_events.push_back(
          {frame_index, position, frame.line, frame.spindle, frame.rpm});
      previous_spindle = frame.spindle;
      previous_rpm = frame.rpm;
    }
    result->spindle_used |= (frame.spindle & 1) != 0;
    if (frame.spindle & 1)
      result->spindle_peak_rpm = std::max(result->spindle_peak_rpm, frame.rpm);
    result->spindle_ccw |= (frame.spindle & 3) == 3;
    if (result->source_spans.empty() || result->source_spans.back().source_line != frame.line)
      result->source_spans.push_back({frame.line, frame_index, frame_index});
    else
      result->source_spans.back().last_frame = frame_index;
    Vec3 mm{};
    for (unsigned axis = 0; axis < 3; ++axis) {
      if (frame.delta[axis] && !config.enabled_axes[axis])
        throw PlanError(
            "Program moves a disabled motor; enable it in Motor settings before running");
      position[axis] += frame.delta[axis];
      if (position[axis] < INT32_MIN || position[axis] > INT32_MAX)
        throw PlanError("Planned counts exceed the signed 32-bit controller range");
      mm[axis] = static_cast<double>(position[axis]) / config.steps_per_mm[axis];
      result->minimum[axis] = std::min(result->minimum[axis], mm[axis]);
      result->maximum[axis] = std::max(result->maximum[axis], mm[axis]);
      const auto tolerance = .51 / config.steps_per_mm[axis];
      if (config.soft_limits_enabled && options.enforce_limits && !options.allow_limit_preview &&
          (mm[axis] < config.minimum[axis] - tolerance ||
           mm[axis] > config.maximum[axis] + tolerance))
        throw PlanError(std::string(1, "XYZ"[axis]) + " soft limit: planned " + number(mm[axis]) +
                        " mm, allowed " + number(config.minimum[axis]) + " to " +
                        number(config.maximum[axis]));
    }
    // A stride-only sample can erase a short excursion between sample times.
    // Retain each axis minimum/maximum and the final sample within the same
    // bounded bucket, in execution order. Complete frames remain unchanged.
    const DisplayPoint display{mm, frame_index};
    if (bucket_empty) {
      bucket_min.fill(display);
      bucket_max.fill(display);
      bucket_empty = false;
    } else
      for (unsigned axis = 0; axis < 3; ++axis) {
        if (mm[axis] < bucket_min[axis].position[axis])
          bucket_min[axis] = display;
        if (mm[axis] > bucket_max[axis].position[axis])
          bucket_max[axis] = display;
      }
    bucket_last = display;
    if ((frame_index + 1) % stride == 0)
      flush_bucket();
    result->end = mm;
    ++frame_index;
  }
  flush_bucket();
  if (frame_index != result->frame_count)
    throw PlanError("Motion artifact changed while being verified");
  result->end_counts = position;
  if (result->end != result->points.back()) {
    result->points.push_back(result->end);
    result->point_frames.push_back(frame_index ? frame_index - 1 : 0);
  }
  for (unsigned axis = 0; axis < 3; ++axis)
    if (result->minimum[axis] < config.minimum[axis] - .51 / config.steps_per_mm[axis] ||
        result->maximum[axis] > config.maximum[axis] + .51 / config.steps_per_mm[axis])
      result->limit_violations.push_back(
          std::string(1, "XYZ"[axis]) + " path " + number(result->minimum[axis]) + " to " +
          number(result->maximum[axis]) + " mm; allowed " + number(config.minimum[axis]) + " to " +
          number(config.maximum[axis]));
  result->limits_checked =
      options.enforce_limits && (!config.soft_limits_enabled || result->limit_violations.empty());
  result->frame_hash = file_hash(output_path, preparation_service);
  result->engine_hash = file_hash(options.engine_path, preparation_service);
  output.setAutoRemove(false);
  return result;
}

std::optional<std::pair<std::uint32_t, float>> spindle_at_first_motion(const PlanArtifact &plan) {
  auto reader = plan.frames();
  Frame frame;
  while (reader.next(frame))
    if (frame.moving())
      return std::pair<std::uint32_t, float>{frame.spindle, frame.rpm};
  return std::nullopt;
}

} // namespace contour::planner
