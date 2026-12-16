#pragma once

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_engine/node.hpp"

#include "srf_manipulation/kinematics/kinematics_plugins.hpp"
#include "srf_manipulation/planners/planner_manager.hpp"

namespace srf_manipulation {

// Nav2 planner_server에 대응하는 MoveIt planning 노드.
//   moveit/plan action: (목표 자세, 시작 관절) → 관절 궤적.
//   컨트롤러/실행 상태를 전혀 모른다. IK 실패와 컨트롤러 거부가 섞이지 않는다.
class MoveItPlannerNode final : public srf_engine::Node {
 public:
  using PlanHandle = srf_engine::ServerGoalHandle<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback>;

  explicit MoveItPlannerNode(srf_engine::Context& context, std::string name = "moveit_planner",
                         std::map<std::string, srf_engine::ParamValue> parameters = {},
                         KinematicsRegistry kinematics = builtin_kinematics(),
                         PlannerRegistry planners = builtin_planners());
  ~MoveItPlannerNode() override;

  MoveItPlannerNode(const MoveItPlannerNode&) = delete;
  MoveItPlannerNode& operator=(const MoveItPlannerNode&) = delete;

 private:
  void on_robot_description(const srf_engine::msgs::String& message);
  void on_limits();
  void store_pose(const std::string& pose, const std::vector<double>& joints);
  [[nodiscard]] bool rebuild_chain(std::string& error);
  [[nodiscard]] bool solve_ik_locked(const srf_engine::msgs::Vector3& target, double pitch,
                                     const std::array<double, 4>& seed,
                                     std::array<double, 4>& goal, std::string& error) const;
  [[nodiscard]] bool goal_from_request_locked(const srf_manipulation::PlanGoal& goal,
                                              std::array<double, 4>& joints,
                                              std::string& error) const;
  [[nodiscard]] bool nearest_pitch_hint_locked(const srf_manipulation::PlanGoal& goal,
                                               double requested_pitch, std::string& hint) const;
  [[nodiscard]] srf_manipulation::PlanResult plan(const srf_manipulation::PlanGoal& goal,
                                              PlanHandle* handle);

  srf_engine::Parameter<std::string> base_link_;
  srf_engine::Parameter<std::string> tip_link_;
  srf_engine::Parameter<std::vector<std::string>> joint_names_;
  srf_engine::Parameter<std::vector<double>> lower_limits_;
  srf_engine::Parameter<std::vector<double>> upper_limits_;
  srf_engine::Parameter<std::vector<double>> gripper_limits_;  // [하한, 상한] m
  srf_engine::Parameter<double> max_joint_speed_;
  srf_engine::Parameter<double> max_joint_accel_;
  srf_engine::Parameter<double> cartesian_speed_;
  srf_engine::Parameter<double> cartesian_accel_;
  srf_engine::Parameter<double> sample_time_;
  srf_engine::Parameter<double> min_tcp_z_;
  srf_engine::Parameter<std::string> kinematics_plugin_;
  srf_engine::Parameter<std::string> planner_plugin_;
  // 이름 붙은 자세 (preset): 파라미터 pose_names + poses.<이름> = [joint1~4]. 로봇 값은 그 로봇 쪽 설정이 넘긴다
  std::map<std::string, std::array<double, 4>> poses_;

  KinematicsRegistry kinematics_registry_;
  PlannerRegistry planner_registry_;
  srf_manipulation::PlanOptions options_;
  std::unique_ptr<MoveItKinematicsPlugin> kinematics_;
  std::unique_ptr<MoveItPlannerPlugin> planner_;

  mutable std::mutex mutex_;
  std::string robot_description_;
  srf_manipulation::ArmChain chain_;
  bool chain_ready_ = false;

  srf_engine::Subscription<srf_engine::msgs::String> robot_description_subscription_;
  std::unique_ptr<srf_engine::ActionServer<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback,
                               srf_manipulation::PlanResult>>
      action_;
};

}  // namespace srf_manipulation
