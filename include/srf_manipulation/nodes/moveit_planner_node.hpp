#pragma once

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/action/action_server.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/plugin/plugin_slot.hpp"

#include "srf_manipulation/kinematics/kinematics_plugins.hpp"
#include "srf_manipulation/planners/planner_manager.hpp"
#include "srf_manipulation/planning_scene.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_manipulation {

// Nav2 planner_server에 대응하는 MoveIt planning 노드.
//   moveit/plan action: (목표 자세, 시작 관절) → 관절 궤적.
//   컨트롤러/실행 상태를 전혀 모른다. IK 실패와 컨트롤러 거부가 섞이지 않는다.
//   read_esdf_world 를 켜면 (기본 끔) 어느 계획기의 길이든 3D 지도 · 못 본 곳 · 제 몸에 대 보고, 걸리면 까닭과 함께 거절한다 (planning_scene.hpp).
//   지도를 못 읽거나 오래됐으면 계획하지 않는다 — 모르고 움직이지 않는다. 실행 중에 켜고 끈다: 켤 때마다 지나온 곳은 빈 채로 시작한다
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
  void on_read_esdf_world();
  void store_pose(const std::string& pose, const std::vector<double>& joints);
  [[nodiscard]] bool rebuild_chain(std::string& error);
  void prepare_planner_locked(MoveItPlannerPlugin& plugin);  // 이미 했으면 그대로. 안 되면 던진다
  [[nodiscard]] bool solve_ik_locked(const srf_engine::msgs::Vector3& target, double pitch,
                                     const srf_engine::msgs::Quaternion& orientation, const Joints& seed,
                                     Joints& goal, std::string& error) const;
  [[nodiscard]] bool goal_from_request_locked(const srf_manipulation::PlanGoal& goal,
                                              Joints& joints,
                                              std::string& error, bool with_hint = true) const;
  [[nodiscard]] bool nearest_pitch_hint_locked(const srf_manipulation::PlanGoal& goal,
                                               double requested_pitch, std::string& hint) const;
  void on_joint_states(const srf_engine::msgs::JointState& message);  // 몸이 지나온 칸을 적는다
  [[nodiscard]] std::unique_ptr<PlanningScene> planning_scene(const srf_manipulation::PlanGoal& goal, std::string& error);
  [[nodiscard]] srf_manipulation::PlanResult plan(const srf_manipulation::PlanGoal& goal,
                                              PlanHandle* handle);

  srf_engine::Parameter<std::string> base_link_;
  srf_engine::Parameter<std::string> tip_link_;
  srf_engine::Parameter<std::vector<std::string>> joint_names_;
  srf_engine::Parameter<std::vector<double>> lower_limits_;
  srf_engine::Parameter<std::vector<double>> upper_limits_;
  srf_engine::Parameter<std::string> gripper_joint_;
  srf_engine::Parameter<std::vector<double>> gripper_limits_;  // [하한, 상한] m
  srf_engine::Parameter<double> max_joint_speed_;
  srf_engine::Parameter<double> max_joint_accel_;
  srf_engine::Parameter<double> max_joint_jerk_;
  srf_engine::Parameter<std::string> device_;
  srf_engine::Parameter<double> cartesian_speed_;
  srf_engine::Parameter<double> cartesian_accel_;
  srf_engine::Parameter<double> sample_time_;
  srf_engine::Parameter<double> min_tcp_z_;
  srf_engine::Parameter<std::string> kinematics_plugin_;
  srf_engine::Parameter<std::string> planner_plugin_;
  // 이름 붙은 자세 (preset): 파라미터 pose_names + poses.<이름> = [joint1~4]. 로봇 값은 그 로봇 쪽 설정이 넘긴다
  std::map<std::string, Joints> poses_;

  KinematicsRegistry kinematics_registry_;
  PlannerRegistry planner_registry_;
  srf_manipulation::PlanOptions options_;
  std::unique_ptr<MoveItKinematicsPlugin> kinematics_;
  // 지금 계획기: 처음은 planner.plugin, 실행 중에는 set_plugin. id 는 type 그대로 (goal 의 planner_id 와 같은 글). planner_id 를 적은 goal 은 그것이 먼저다
  // 계획하는 중 · URDF 전에 고르면 준비는 다음 계획 · URDF 가 한다: 서비스가 계획이 끝나기를 (몇 초) 기다리지 않는다
  srf_engine::PluginSlot<MoveItPlannerPlugin> planners_{*this, planner_registry_, [this](MoveItPlannerPlugin& plugin, const std::string&) {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (lock && chain_ready_) prepare_planner_locked(plugin);
  }, [](const std::string& type) { return type; }};
  std::set<const MoveItPlannerPlugin*> prepared_;  // 지금 chain_ 으로 initialize 한 것 (mutex_)

  mutable std::mutex mutex_;
  std::string robot_description_;
  srf_manipulation::ArmChain chain_;
  bool chain_ready_ = false;

  // 3D 지도 (read_esdf_world)
  srf_engine::Parameter<bool> read_esdf_world_;
  srf_engine::Parameter<std::string> esdf_service_name_, world_frame_, robot_description_semantic_, unseen_space_;
  srf_engine::Parameter<std::vector<double>> grid_center_m_, grid_size_m_;
  srf_engine::Parameter<double> collision_padding_, esdf_max_age_, allowed_planning_time_;
  SelfPadding self_padding_;  // self_collision_padding · self_collision_paddings.<링크/링크>
  std::mutex scene_mutex_;  // body_ · swept_ · joints_now_ · marked_
  std::shared_ptr<const RobotBody> body_;
  std::unique_ptr<SweptCells> swept_;  // 칸 크기는 지도가 알려 준다 — 첫 물음 전에는 0.01 m
  std::map<std::string, double> joints_now_;
  std::optional<std::pair<srf_engine::msgs::Transform, std::vector<double>>> marked_;  // 마지막으로 적은 자세
  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;  // 처음 켤 때 만든다

  srf_engine::Subscription<srf_engine::msgs::String> robot_description_subscription_;
  std::unique_ptr<srf_engine::ActionServer<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback,
                               srf_manipulation::PlanResult>>
      action_;
};

}  // namespace srf_manipulation
