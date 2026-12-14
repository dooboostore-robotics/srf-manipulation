#pragma once

#include "srf_manipulation/planners/planner_manager.hpp"

namespace srf_manipulation {

// 관절 공간에서 시작/목표를 보간한다.
class JointSpacePlanner final : public MoveItPlannerPlugin {
 public:
  [[nodiscard]] PlanningResult plan(const PlanningRequest& request) override;
  [[nodiscard]] std::string type() const override { return "srf_moveit/JointSpacePlanner"; }
};

}  // namespace srf_manipulation
