#pragma once

#include <map>
#include <string>
#include <vector>

#include "srf_viz/web/viz_web_plugins.hpp"

namespace srf_manipulation::viz {

// What differs between robots; the app sets it. Pose names, joint limits, planners and the controllers to switch are not
// here: the panels ask the robot (moveit_planner / moveit_executor parameters, moveit_planner/list_plugins).
struct ManipulatorWebOptions {
  std::string command_topic = "arm_joint_command";  // where the joint sliders publish (sensor_msgs/JointState)
  bool joint_torque = false;                        // the robot app offers arm/set_torque_joints: one torque button per joint
  bool arm_servo = false;                           // the robot runs ArmServoNode: a "servo" switch sends arm_servo/joint_target
  std::map<std::string, std::string> pose_titles{};  // pose name -> button text (default: the name)
};

// Web viewer panels for srf-manipulation. Each plugin's configure() adds this repo's artifacts/viz/web (made from viz/web/front/*.ts) to the
// gateway's static folders, registers the wire codecs, relays the moveit_* topics and arm_status and attaches the RPCs:
//   moveit      — in /srf_manipulation.js: the MoveIt tab (drag the TCP target, plan, preview slider) and panel
//   manipulator — in /srf_manipulation.js: joint sliders, torque, poses, stop arm, Reset, recording
//   RPCs (both) — moveit/send_goal, moveit/cancel, moveit/scrub, moveit/list_plugins, moveit/set_plugin, moveit/look_around,
//                 arm/set_torque, arm/set_torque_joints, arm/stop, arm/reset
// The recording buttons beep through the core's host.beep ("buzzer" RPC), which the app adds.
class MoveItWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit MoveItWebPlugin(const ManipulatorWebOptions& options = {});
  void configure(srf_viz::web::VizWebHost& host) override;
};

class ManipulatorWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit ManipulatorWebPlugin(const ManipulatorWebOptions& options = {});
  void configure(srf_viz::web::VizWebHost& host) override;
};

// Adds the plugins named in ids ("moveit", "manipulator"), in that order — like srf_viz::web::register_web_plugins.
void register_web_plugins(srf_viz::web::VizWebPluginRegistry& registry, const std::vector<std::string>& ids,
                          const ManipulatorWebOptions& options = {});

}  // namespace srf_manipulation::viz
