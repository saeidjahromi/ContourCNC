#pragma once

#include "contour/domain/types.hpp"
#include "contour/programs/validation.hpp"
#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace contour::planner {

using PlanError = programs::PlanError;
using domain::Counts3;
using domain::Json;
using domain::MachineConfig;
using domain::Vec3;

inline constexpr std::size_t frame_record_bytes = 24;
inline constexpr std::uint64_t maximum_preview_frames = 43'200'000;

struct Frame {
  std::array<std::int32_t, 3> delta{};
  std::uint32_t line{};
  std::uint32_t spindle{};
  float rpm{};
  bool moving() const noexcept { return delta[0] != 0 || delta[1] != 0 || delta[2] != 0; }
  bool operator==(const Frame &) const = default;
};

struct OutputEvent {
  std::uint64_t frame_index{};
  Counts3 position_before{};
  std::uint32_t line{}, spindle{};
  float rpm{};
};

struct SourceSpan {
  std::uint32_t source_line{};
  std::uint64_t first_frame{}, last_frame{};
};

// Always checks the explicit little-endian format. No native-layout casts.
class FrameReader {
public:
  explicit FrameReader(const std::filesystem::path &path, std::shared_ptr<void> file_owner = {});
  ~FrameReader();
  FrameReader(FrameReader &&) noexcept;
  FrameReader &operator=(FrameReader &&) noexcept;
  FrameReader(const FrameReader &) = delete;
  FrameReader &operator=(const FrameReader &) = delete;
  bool next(Frame &frame);
  std::vector<Frame> read(std::size_t maximum = 4096);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

struct PlanArtifact {
  std::filesystem::path path;
  // Shared with readers so releasing a preview never deletes a file in use.
  std::shared_ptr<void> file_owner;
  std::uint64_t frame_count{};
  Vec3 start{}, end{}, minimum{}, maximum{}, offset{};
  Counts3 initial_counts{}, end_counts{};
  std::vector<Vec3> points;
  std::vector<std::uint64_t> point_frames;
  std::vector<OutputEvent> output_events;
  std::vector<SourceSpan> source_spans;
  std::vector<std::uint32_t> source_mapping;
  // Loading adjustments to tell the operator about (see NormalizedProgram::ignored).
  std::map<std::string, unsigned> ignored_codes;
  std::string source_hash, normalized_hash, frame_hash, engine_hash;
  std::string source, execution_source, restore, prepared_code, config_signature;
  int feed_percent{100};
  bool spindle_used{}, spindle_ccw{}, limits_checked{true};
  float spindle_peak_rpm{};
  std::vector<unsigned> tool_numbers;
  std::vector<Json> parser_states, source_parser_states;
  std::optional<Vec3> source_start;
  std::uint32_t start_line{1};
  std::vector<std::string> limit_violations;
  std::string active_fixture{"G54"};
  programs::OffsetTable work_offsets;
  std::uint64_t config_revision{}, reference_revision{};

  double duration() const noexcept { return static_cast<double>(frame_count) / 1000.; }
  FrameReader frames() const { return FrameReader(path, file_owner); }
  Json summary() const;
};

struct PlanOptions {
  std::filesystem::path engine_path;
  std::filesystem::path cache_directory;
  int feed_percent{100};
  bool enforce_limits{true};
  bool allow_limit_preview{false};
  std::string restore;
  std::chrono::milliseconds timeout{180'000};
  std::function<bool()> cancelled;
  std::function<void()> service;
  std::uint64_t config_revision{}, reference_revision{};
};

std::string config_signature(const MachineConfig &config);
// Deletes only unlocked, aged disposable plans; never a live preview/reader.
void prune_plan_cache(const std::filesystem::path &directory);
programs::OffsetTable fixture_table(const MachineConfig &config, const Vec3 &offset);
Counts3 initial_counts(const Vec3 &initial, const MachineConfig &config);
programs::PreparedProgram prepare_program(std::string_view source, const MachineConfig &config,
                                          const Vec3 &offset, std::string_view restore = {},
                                          const std::function<void()> &service = {});
std::shared_ptr<PlanArtifact> plan(std::string_view source, const MachineConfig &config,
                                   const Vec3 &initial, const Vec3 &offset,
                                   const PlanOptions &options);
// Generated straight jog only: bounded endpoint, no whole-travel preview/file.
// The live grblHAL worker still plans every acceleration/deceleration frame.
// Adjusts this operation's private limits when no machine reference is available.
// Spindle output flags and rpm in effect at the plan's first moving frame; nullopt if it never
// moves. Used to keep a spindle that is already running in that state (1.12.0).
std::optional<std::pair<std::uint32_t, float>> spindle_at_first_motion(const PlanArtifact &plan);
std::shared_ptr<PlanArtifact> jog_plan(MachineConfig &config, const Vec3 &initial,
                                       const std::array<bool, 3> &homed, const Vec3 &direction,
                                       double feed, std::optional<double> step = {},
                                       std::uint64_t revision = 0);

} // namespace contour::planner
