#pragma once

#include "srf_manipulation/planners/planner_manager.hpp"

namespace srf_manipulation {

// TCP 직선(Cartesian) 궤적을 계획한다. 실패하면 joint-space로 자동 대체한다.
class CartesianPlanner final : public MoveItPlannerPlugin {
 public:
  [[nodiscard]] PlanningResult plan(const PlanningRequest& request) override;
  [[nodiscard]] std::string type() const override { return "srf_moveit/CartesianPlanner"; }
  [[nodiscard]] std::string description() const override { return "TCP 직선 궤적, 실패하면 관절 공간으로 대체"; }
};

}  // namespace srf_manipulation
