#include "srf_manipulation/controllers/simple_controller_manager.hpp"

namespace srf_manipulation {

bool SimpleControllerManager::initialize(srf_engine::Node& node, const std::string& name,
                                         const std::vector<std::string>& joints) {
  joints_ = joints;
  // 액션 클라이언트를 여기서 만들어 읽기 전용 (ROS 2 read_only)
  action_name_ = node.declare_parameter<std::string>(
      name + ".action", "joint_trajectory_controller/follow_joint_trajectory",
      srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  client_ = std::make_unique<srf_engine::ActionClient<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                                          srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                                          srf_engine::msgs::control::FollowJointTrajectoryResult>>(
      node, action_name_.value());
  return true;
}

std::shared_ptr<FollowJointTrajectoryHandle> SimpleControllerManager::send(
    const srf_engine::msgs::control::JointTrajectory& trajectory) {
  try {
    srf_engine::msgs::control::FollowJointTrajectoryGoal goal;
    goal.trajectory = trajectory;
    goal.goal_time_tolerance = 0.5;
    return client_->send_goal(goal);
  } catch (const std::exception&) {
    return nullptr;
  }
}

bool SimpleControllerManager::cancel(const std::shared_ptr<FollowJointTrajectoryHandle>& handle) {
  return handle ? handle->cancel() : false;
}

}  // namespace srf_manipulation
