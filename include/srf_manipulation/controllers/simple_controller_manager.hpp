#pragma once

#include "srf_engine/action/action_client.hpp"
#include "srf_manipulation/controllers/controller_manager.hpp"
#include "srf_engine/msgs/control_msgs.hpp"

namespace srf_manipulation {

// moveit_simple_controller_manager와 같은 역할: 정해진 액션 이름으로 궤적을 보낸다.
class SimpleControllerManager final : public MoveItControllerManagerPlugin {
 public:
  bool initialize(srf_engine::Node& node, const std::string& name,
                  const std::vector<std::string>& joints) override;
  [[nodiscard]] std::shared_ptr<FollowJointTrajectoryHandle> send(
      const srf_engine::msgs::control::JointTrajectory& trajectory) override;
  [[nodiscard]] bool cancel(const std::shared_ptr<FollowJointTrajectoryHandle>& handle) override;
  [[nodiscard]] std::string type() const override {
    return "srf_moveit/SimpleControllerManager";
  }

 private:
  srf_engine::Parameter<std::string> action_name_;
  std::vector<std::string> joints_;
  std::unique_ptr<srf_engine::ActionClient<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                               srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                               srf_engine::msgs::control::FollowJointTrajectoryResult>>
      client_;
};

}  // namespace srf_manipulation
