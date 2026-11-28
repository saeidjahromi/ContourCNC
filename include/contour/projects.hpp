#pragma once
#include <contour/domain/types.hpp>
#include <optional>

// Offline project records and preview geometry only. No device ownership,
// command dispatch, automatic queue advance or execution G-code rewriting.
namespace contour::projects {
using domain::Json;
using domain::Vec3;
enum class Side { Front, Back };
enum class FlipAxis { X, Y };
enum class OperationStatus { Pending, InProgress, Complete, Interrupted, NeedsReview };
struct Stock { double width{100.}, length{100.}, thickness{40.}; };
struct Flip { FlipAxis axis{FlipAxis::Y}; std::array<double, 2> pivot{50., 50.}; };
struct Setup {
  std::string id, title;
  Side side{Side::Front};
  // Work origin in the placed stock frame: front stock top is Z=0, bottom=-thickness.
  // Back uses the physically flipped stock frame; pivot Z is always -thickness/2.
  Vec3 reference_origin{};
};
struct SourceIdentity {
  std::string path, sha256; // UTF-8 path, relative to project file when possible.
  std::uint64_t bytes{};
};
struct Operation {
  std::string id, title, setup_id;
  SourceIdentity source;
  unsigned tool{};
  std::string tool_description, fixture{"G54"}, notes;
  Json context = Json::object(); // Immutable intended machine/fixture/tool context.
  OperationStatus status{OperationStatus::Pending};
  std::string execution_fingerprint, review_reason;
  Json recovery = Json::object(); // Observations only, never replay instructions.
};
struct Project {
  unsigned schema{1};
  std::string id, title{"Untitled guitar"};
  std::uint64_t revision{1};
  Stock stock;
  Flip flip;
  std::vector<Setup> setups;
  std::vector<Vec3> locating_pins;
  std::array<Vec3, 2> centerline{{Vec3{50., 0., 0.}, Vec3{50., 100., 0.}}};
  Json clamps = Json::array(); // Objects {title, minimum:[x,y,z], maximum:[x,y,z]}.
  std::vector<Operation> operations;
  void validate() const;
  Json to_json() const;
  static Project from_json(const Json &);
};
Project make_project(const std::string &title = "Untitled guitar");
// Service may pass false only to settle its matching still-live operation.
// Normal reopen treats an in-progress durable record as interrupted.
Project load_project(const std::filesystem::path &, bool recover_in_progress = true);
// Serialized revision check, atomic publication and previous-record retention.
// Existing different project IDs are rejected. expected_revision rejects stale
// writers when supplied. A competing save rejects promptly; no writer waits on
// another application while holding machine-control responsibilities.
void save_project(const std::filesystem::path &, const Project &,
                  std::optional<std::uint64_t> expected_revision = {});
SourceIdentity identify_source(const std::filesystem::path &program,
                               const std::filesystem::path &project_file);
std::filesystem::path resolve_source(const SourceIdentity &, const std::filesystem::path &project_file);
std::string source_blocker(const SourceIdentity &, const std::filesystem::path &project_file);
std::string operation_fingerprint(const Project &, std::size_t operation_index);
// Keep old recovery evidence but invalidate affected completion/restart assumptions.
Project reconcile_edit(const Project &previous, Project draft);
std::vector<std::string> operation_blockers(const Project &, std::size_t,
                                          const std::filesystem::path &project_file);
// Queue advance also requires completed predecessors with explicit boolean
// physical/air_run modes matching this run; other setup fields may differ.
void begin_operation(Project &, std::size_t, const std::filesystem::path &project_file,
                     const Json &execution_context);
void finish_operation(Project &, std::size_t, bool completed, const Json &evidence);
std::string status_name(OperationStatus);
// Flip is a physical 180-degree rotation, including Z thickness. Transforms
// are exclusively for comparison overlays; execution source is never changed.
Vec3 flip_point(const Vec3 &, const Stock &, const Flip &);
Vec3 overlay_point(const Vec3 &, const Setup &source, const Setup &destination,
                   const Stock &, const Flip &);
struct ToolChangeRoute {
  Vec3 departure{}, park{};
  double clearance_z{};
  Json binding = Json::object();
};
ToolChangeRoute tool_change_route(const Vec3 &departure, const std::array<double, 2> &park_xy,
                                 double clearance_z, const Json &binding);
// Explicit legs only: lift, park XY, return XY, lower Z. No implicit cycle resume.
std::vector<Vec3> tool_change_departure(const ToolChangeRoute &);
std::vector<Vec3> tool_change_return_xy(const ToolChangeRoute &, const Vec3 &current,
                                      const Json &current_binding);
Vec3 tool_change_lower_z(const ToolChangeRoute &, const Vec3 &current,
                         bool tool_z_reestablished, const Json &current_binding);
} // namespace contour::projects
