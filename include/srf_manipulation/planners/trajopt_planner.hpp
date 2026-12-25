#pragma once

#include "srf_manipulation/planners/rrt_connect_planner.hpp"

namespace srf_manipulation {
namespace trajopt {
class Backend;
}

// 궤적 최적화: 씨 여러 개 (곧은 길 · RRTConnect 의 길 · 그것을 흔든 것) 를 한꺼번에 다듬어, 한계 안에서 가장 빨리 닿는 매끈한 길을 고른다.
//   방법은 cuRobo 의 논문 (arXiv 2310.17274 · 2603.05493) 을 따라 새로 썼다: 3 차 B-스플라인의 제어점을 L-BFGS 로, 걸음 크기 여러 개를 나란히. 난수 씨앗이 정해져 있다.
//   안전은 마지막 검사가 지킨다: 내보낼 점 그대로 (사이는 0.01 rad 마다) why_invalid 를 통과한 것만 낸다. 하나도 없으면 RRTConnect 의 길, 그것도 없으면 거절한다
class TrajOptPlanner final : public MoveItPlannerPlugin {
 public:
  TrajOptPlanner();
  ~TrajOptPlanner() override;
  bool initialize(srf_engine::Node& node, const std::string& name, const ArmChain& chain, const PlanOptions& options) override;
  [[nodiscard]] PlanningResult plan(const PlanningRequest& request) override;
  [[nodiscard]] std::string type() const override { return "srf_moveit/TrajOptPlanner"; }
  [[nodiscard]] std::string description() const override { return srf_engine::i18n::tr_later("Trajectory optimization: smooth and fast, avoids objects, unseen space and the arm itself"); }

 private:
  RRTConnectPlanner rrt_;
  std::unique_ptr<trajopt::Backend> backend_;
};

}  // namespace srf_manipulation
