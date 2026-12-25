#pragma once

#include "srf_manipulation/planners/planner_manager.hpp"

namespace srf_manipulation {

// TCP 직선(Cartesian) 궤적을 계획한다. 실패하면 joint-space로 자동 대체한다.
class CartesianPlanner final : public MoveItPlannerPlugin {
 public:
  [[nodiscard]] PlanningResult plan(const PlanningRequest& request) override;
  [[nodiscard]] std::string type() const override { return "srf_moveit/CartesianPlanner"; }
  [[nodiscard]] std::string description() const override { return srf_engine::i18n::tr_later("Straight line of the TCP, in joint space when that fails"); }
};

}  // namespace srf_manipulation
