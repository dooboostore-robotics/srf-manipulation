#pragma once

#include "srf_manipulation/planners/planner_manager.hpp"

namespace srf_manipulation {

// 관절 공간의 RRTConnect (Kuffner · LaValle 2000, OMPL 의 기본 계획기와 같은 방법) + 지름길 내기. 난수 씨앗이 정해져 있어 같은 장면이면 같은 경로다.
//   PlanningRequest::why_invalid (3D 지도 · 제 몸) 가 있어야 한다 — 없으면 거절한다
class RRTConnectPlanner final : public MoveItPlannerPlugin {
 public:
  [[nodiscard]] PlanningResult plan(const PlanningRequest& request) override;
  [[nodiscard]] std::string type() const override { return "srf_moveit/RRTConnectPlanner"; }
  [[nodiscard]] std::string description() const override { return "관절 공간 RRTConnect: 3D 지도의 물체 · 못 본 곳 · 제 몸을 피한다"; }
};

}  // namespace srf_manipulation
