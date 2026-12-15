#pragma once

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_engine/node.hpp"

#include "srf_manipulation/controllers/controller_manager.hpp"

namespace srf_manipulation {

// Nav2 controller_server에 대응하는 MoveIt 실행 노드.
//   moveit/execute action: 완성된 궤적을 joint_trajectory_controller로 보낸다.
//   IK/planning은 하지 않는다. controller 전환과 goal 거부는 여기서만 일어난다.
class MoveItExecutorNode final : public srf_engine::Node {
 public:
  using ExecuteHandle =
      srf_engine::ServerGoalHandle<srf_manipulation::ExecuteGoal, srf_manipulation::ExecuteFeedback>;

  explicit MoveItExecutorNode(srf_engine::Context& context, std::string name = "moveit_executor",
                          std::map<std::string, srf_engine::ParamValue> parameters = {},
                          ControllerManagerRegistry controllers = builtin_controller_managers());
  ~MoveItExecutorNode() override;

  MoveItExecutorNode(const MoveItExecutorNode&) = delete;
  MoveItExecutorNode& operator=(const MoveItExecutorNode&) = delete;

 private:
  void on_joint_states(const srf_engine::msgs::JointState& message);
  void on_arm_status(const srf_engine::msgs::String& message);
  void ensure_trajectory_controller();
  [[nodiscard]] srf_manipulation::ExecuteResult execute(const srf_manipulation::ExecuteGoal& goal,
                                                    ExecuteHandle* handle);

  srf_engine::Parameter<std::vector<std::string>> joint_names_;
  srf_engine::Parameter<std::string> controller_manager_plugin_;
  srf_engine::Parameter<std::string> switch_service_;
  srf_engine::Parameter<std::string> trajectory_controller_;
  srf_engine::Parameter<std::string> manual_controller_;

  ControllerManagerRegistry controller_registry_;
  std::unique_ptr<MoveItControllerManagerPlugin> controller_manager_;

  mutable std::mutex mutex_;
  std::optional<std::array<double, 4>> current_;
  bool arm_error_ = false;
  std::shared_ptr<FollowJointTrajectoryHandle> follow_;

  srf_engine::Subscription<srf_engine::msgs::JointState> joint_states_subscription_;
  srf_engine::Subscription<srf_engine::msgs::String> arm_status_subscription_;
  std::unique_ptr<srf_engine::ActionServer<srf_manipulation::ExecuteGoal, srf_manipulation::ExecuteFeedback,
                               srf_manipulation::ExecuteResult>>
      action_;

  std::atomic<bool> busy_{false};
};

}  // namespace srf_manipulation
