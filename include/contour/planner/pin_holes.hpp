#pragma once
#include <contour/planner/plan.hpp>
#include <contour/pin_holes.hpp>

namespace contour::planner {
inline domain::Json pin_machine_context(const domain::MachineConfig &config, bool physical,
                                        const domain::Vec3 &reference, const domain::Json &identity) {
  return {{"physical",physical},{"device_serial",config.device_serial},{"reference",reference},
    {"controller_identity",identity},{"steps_per_mm",config.steps_per_mm},
    {"direction_invert_mask",config.hardware.value("direction_invert_mask",0u)},
    {"tool_length_mode",config.tool_length_mode},{"tool_lengths",config.effective_tool_lengths()}};
}
inline domain::Json pin_placement(const PlanArtifact &plan, const std::string &name,
                                  const domain::Json &context) {
  using namespace domain;
  Json points=Json::array();
  const auto stride=std::max<std::size_t>(1,(plan.points.size()+39999)/40000);
  for(std::size_t i=0;i<plan.points.size();++i)
    if(i%stride==0 || i+1==plan.points.size()) points.push_back(plan.points[i]);
  Json record{{"schema",1},{"kind","contour-reference-overlay"},{"space","machine_mm"},
    {"captured_utc",utc_now()},{"source",{{"path",name},{"sha256",plan.source_hash}}},
    {"placement",{{"active_fixture",plan.active_fixture},{"work_offsets",plan.work_offsets},
      {"original_start",plan.source_start.value_or(plan.start)},{"config_signature",plan.config_signature}}},
    {"machine_geometry",{{"points",std::move(points)},{"minimum",plan.minimum},{"maximum",plan.maximum}}},
    {"machine_context",context}, {"display",{{"visible",true},{"opacity",.9}}}};
  pins::validate_placement(record);
  return record;
}
} // namespace contour::planner
