#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_manipulation/arm_chain.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/i18n.hpp"

// MoveIt의 PlannerManager 플러그인 흉내.
//   move_group은 MotionPlanRequest(여기서는 PlanningRequest)를 플러그인에 넘기고 궤적을 받는다.
namespace srf_manipulation {

class PlanningScene;

struct PlanningRequest {
  std::array<double, 4> start{};
  std::array<double, 4> goal{};
  bool cartesian = true;
  double max_joint_speed = 0.35;
  double max_joint_accel = 1.0;
  double max_joint_jerk = 5.0;  // 재 본 값이 아니다 (TrajOptPlanner 만 쓴다)
  double sample_time = 0.05;
  double cartesian_speed = 0.08;
  double cartesian_accel = 0.25;
  std::function<std::string(const std::array<double, 4>&)> why_invalid;  // 이 자세면 안 되는 까닭 (빈 글 = 된다). 3D 지도를 안 쓰면 비어 있다
  const PlanningScene* scene = nullptr;  // why_invalid 가 보는 그 장면 (TrajOptPlanner 가 거리를 읽는다)
  double allowed_planning_time = 5.0;  // s (MotionPlanRequest 의 이름)
};

// a 에서 b 로 곧게 (관절 공간) 가며 0.01 rad 마다 (손끝이 가장 멀리 가도 9 mm 안팎 — 사이의 자세는 본 자세에서 그 반보다 가깝다) 본 첫 까닭 (빈 글 = 갈 수 있다). a 는 보지 않는다
[[nodiscard]] std::string first_invalid(const std::array<double, 4>& a, const std::array<double, 4>& b, const std::function<std::string(const std::array<double, 4>&)>& why_invalid);

// 같은 손끝 자리에서 숙인 각을 tolerance (rad) 까지 5 도씩 달리하고 팔꿈치도 바꿔 가며 갈 수 있는 자세를 찾는다. 가장 조금 바꾼 것 (없으면 nullopt).
//   ik(각의 변화, 씨앗 자세, 답) 은 그 각으로 푼 자세
struct NearbyGoal {
  std::array<double, 4> joints{};
  double pitch_change = 0.0;
};
[[nodiscard]] std::optional<NearbyGoal> nearby_goal(const std::function<bool(double, const std::array<double, 4>&, std::array<double, 4>&)>& ik, const std::array<double, 4>& start, double tolerance,
                                                    const std::function<std::string(const std::array<double, 4>&)>& why_invalid);

struct PlanningResult {
  bool success = false;
  srf_manipulation::Trajectory trajectory;
  std::string error;
  bool checked = false;  // 계획기가 이 길을 why_invalid 로 끝까지 봤다. 아니면 moveit_planner 가 본다 (둘이 보면 보는 자리가 어긋나 스친 길을 버린다)
};

class MoveItPlannerPlugin {
 public:
  virtual ~MoveItPlannerPlugin() = default;

  virtual bool initialize(srf_engine::Node& node, const std::string& name, const srf_manipulation::ArmChain& chain,
                          const srf_manipulation::PlanOptions& options) {
    (void)name;
    node_ = &node;
    chain_ = &chain;
    options_ = options;
    return true;
  }

  [[nodiscard]] virtual PlanningResult plan(const PlanningRequest& request) = 0;
  [[nodiscard]] virtual std::string type() const = 0;
  // 한 줄 설명 (MoveIt PlannerManager::getDescription). query_planner_interface 의 name 이 된다
  [[nodiscard]] virtual std::string description() const { return type(); }

 protected:
  [[nodiscard]] PlanningResult run(const PlanningRequest& request, bool cartesian) const;

  srf_engine::Node* node_ = nullptr;
  const srf_manipulation::ArmChain* chain_ = nullptr;
  srf_manipulation::PlanOptions options_;
};

using PlannerFactory = std::function<std::unique_ptr<MoveItPlannerPlugin>()>;

class PlannerRegistry {
 public:
  void add(const std::string& type, PlannerFactory factory) { factories_[type] = std::move(factory); }
  [[nodiscard]] std::unique_ptr<MoveItPlannerPlugin> create(const std::string& type) const {
    const auto it = factories_.find(type);
    return it == factories_.end() ? nullptr : it->second();
  }
  [[nodiscard]] bool contains(const std::string& type) const { return factories_.count(type) != 0; }
  [[nodiscard]] std::vector<std::string> names() const {
    std::vector<std::string> result;
    for (const auto& [type, factory] : factories_) {
      (void)factory;
      result.push_back(type);
    }
    return result;
  }

 private:
  std::map<std::string, PlannerFactory> factories_;
};

PlannerRegistry builtin_planners();

}  // namespace srf_manipulation
