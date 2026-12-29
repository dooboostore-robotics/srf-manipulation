#pragma once

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/action/client_goal_handle.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/plugin/plugin.hpp"
#include "srf_engine/plugin/plugin_registry.hpp"

// MoveIt의 MoveItControllerManager 플러그인 흉내.
//   move_group이 만든 궤적을 control 컨트롤러(JTC)의 FollowJointTrajectory 액션으로 보낸다.
namespace srf_manipulation {

using FollowJointTrajectoryHandle =
    srf_engine::ClientGoalHandle<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                     srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                     srf_engine::msgs::control::FollowJointTrajectoryResult>;

class MoveItControllerManagerPlugin : public srf_engine::Plugin {
 public:
  virtual bool initialize(srf_engine::Node& node, const std::string& name,
                          const std::vector<std::string>& joints) = 0;
  [[nodiscard]] virtual std::shared_ptr<FollowJointTrajectoryHandle> send(
      const srf_engine::msgs::control::JointTrajectory& trajectory) = 0;
  [[nodiscard]] virtual bool cancel(const std::shared_ptr<FollowJointTrajectoryHandle>& handle) = 0;
};

using ControllerManagerRegistry = srf_engine::PluginRegistry<MoveItControllerManagerPlugin>;

ControllerManagerRegistry builtin_controller_managers();

}  // namespace srf_manipulation
