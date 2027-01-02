# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Removed

- **Breaking**: `MoveItExecutor` does not switch controllers any more; the parameters `controller_manager.switch_service`, `controller_manager.trajectory_controller` and `controller_manager.manual_controller` are gone, and so is the manual mode of the `manipulator` panels. A hand that takes a joint slider cancels the motion and publishes to `command_topic`; who moves the arm is picked by `JointStateMuxNode` of srf-mux. Needs the srf-control without a controller manager.

### Added

- Web: Cancel in a page that was loaded again cancels the last goal, also that of a pose button, when the reference ★ is the App that took it. When it is at another App nothing is cancelled and the panel says where it is.
- **Breaking**, web: the goals are sent as goals of an action, and their progress and result come by themselves (needs the srf-viz with `add_action`). `moveit/get_result` and the event `moveit/feedback` are gone. The manipulator panel shows how far its pose is. What the robot is sent is the same.
- Web: `arm/stop` and `moveit/cancel` do not wait for what the page sent before them, and what of that is not done yet is refused (needs the srf-viz with `add_stop_service`, `add_action_cancel` and `add_query_service`).
- `SelfCollision` (`srf_manipulation/self_collision.hpp`): does the robot touch itself, another arm of it included, without a map. `along` looks at a way before it is sent, `Watch` at one pose after another while the robot moves. It knows only the collision shapes of the URDF, not people, tables or a held object. New: `RobotBody::gap`, the distance between two links in cells of 4 mm.
- Arms of any number of joints (was exactly 4): `ArmChain`, the kinematics and planner plugins, `move_group`, `moveit_planner`, `moveit_executor` and `arm_servo` take the joints of `joint_names` with the limits of the URDF. `ArmChain::ik` for the pose of the tip; `arm_servo/target` with `qx` … `qw`. `TrajOptPlanner` too, its GPU kernel is built for the number of joints. The `moveit` panels (web · Qt · terminal) take roll and yaw for an arm that does not have 4 joints and send the target in the `base_link` of that arm. **Breaking**: `look_around` takes `look_around.pan`, `.tilt` and `.pose` (was `.joint1`, `.joint4`, `.joint2_joint3`). `moveit_state` has the `rpy` of the tip for an arm that does not have 4 joints, and `frame`, the `base_link`. `moveit_executor` refuses a trajectory that does not start with its `joint_names`.
- Parameter `gripper_joint` of `move_group` and `moveit_planner` (default `gripper_left_joint`); empty = no gripper in the trajectory.
- `manipulator` panels (web · Qt): while the robot's E-STOP is on (`hardware/e_stop_level`) the sliders do nothing, and the torque buttons that the robot would refuse are greyed out: all of them at `0` (no torque), those that would switch it off at `1` (the torque stays). A refusal is shown with its reason.
- Every topic can be switched off and on while the node runs (`enable_moveit_state`, `enable_command`, …; see srf-engine).
- Arm planning split out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) as its own repository (`srf_manipulation`, CMake target `srf::manipulation`), with its history. Header paths are unchanged (`srf/manipulation/...`, `srf/manipulation/arm_servo.hpp`, `srf/manipulation/arm_chain.hpp`).
- MoveIt-style nodes: `MoveGroup` (`move_action`), `MoveItPlanner` (`moveit/plan`), `MoveItExecutor` (`moveit/execute`).
- Plugins: `ArmChainKinematics`, `CartesianPlanner`, `JointSpacePlanner`, `SimpleControllerManager`.
- `ArmServo`: follows a changing tip or joint target within speed and acceleration limits.
- `ArmChain`: URDF arm chain with FK, IK and trajectory timing.
- Tests (`srf_manipulation_tests`): move_group with plugins, arm chain IK, arm servo.
- The moveit messages, moved from srf-engine: `srf/manipulation/msgs.hpp`.
- `srf::manipulation::register_codecs()` (`srf/manipulation/codecs.hpp`): the `move_action` wire codec, moved from srf-engine with the same name and byte layout (a test pins the bytes). `MoveGroup` and the viewer plugin register it on construction.
- `moveit_planner/list_plugins` · `moveit_planner/set_plugin`: the planner that goals without `planner_id` use is switched while the app runs, as in srf-nav.
- `<move_group>/query_planner_interface` (`moveit_msgs/srv/QueryPlannerInterfaces`), answered by the planner's `moveit/query_planner_interface`; planner plugins get `description()`. Wire codec in `register_codecs()`.
- Viewer plugin under `viz/` (moved from srf-viz): Qt `srf::manipulation_viz_qt` (`manipulator` dock).
- Web viewer panels `moveit` and `manipulator` (`srf_manipulation::viz_web`) with their gateway RPCs, and the Qt `moveit` tab, moved from the example apps. The planner list, pose names, joint limits and controllers come from the robot; a button for `look_around`. Qt panels are registered with `register_qt_plugins(registry, ids)` (was `register_qt_plugin(registry)`).
- `srf_moveit/TrajOptPlanner` (off by default, pick it with `planner_id`): trajectory optimisation on OpenCL or the CPU, seeded with straight lines and an RRT path. The path is checked like any other and falls back to the RRT path. Parameters `max_joint_jerk` (not a measured value) and `device`.
- `MoveGroupGoal::goal_orientation_tolerance` (rad, default 0): when the asked pose is blocked or out of reach the planner may change its pitch by up to this much; the fingertip stays where it was.
- `MoveGroupGoal::allowed_touch_objects` (boxes, default none; named after MoveIt's `Pickup`): the hand (the SRDF `end_effector`) may touch what is inside the box, for this goal only. The arm, and everything outside the box with its padding, still block.
- Web panel and Qt tab `moveit`: a field `Pitch ±°` for `goal_orientation_tolerance` (web: kept in the address as `pitch_tolerance`), and the `allowed_touch_objects` of the present goal as see-through boxes (from the field `touch` of `moveit_state`).

### Changed

- The texts of the viewer plugins are in `configs/lang/` (were in `artifacts/lang/`). A plugin gives the folder to the viewer (`add_lang` of srf-viz), so they are read at start and not built in.
- **Breaking** for a program that reads the texts: `moveit_status`, the messages of an action result (`error_msg`) and why a pose is not reachable are in English (were Korean), as the log is. They are keys in `artifacts/lang/` now, and the viewers show them in the language of the reader (needs the srf-engine with `i18n::received`).
- Terminal: a MoveIt goal is an action of `srf_viz::core::ActionService` (needs the srf-viz with `core/services/`); `MoveitActions` is gone. "Cancel" and "Stop the arm" do not wait for goals or calls before them, and a goal or "look around" that was not sent yet when they were pressed is dropped.
- Web: the robot in the MoveIt tab is drawn by `Scene3d` of srf-viz (needs the srf-viz with `Scene3d.primitive`). The boxes of the collision shapes have their upper face filled, as in the 3D view (was: two crossed triangles).
- Web: the panels and the tab are classes, one a file, given as `export default` (`SrfViz.PluginDefinition` of srf-viz). The elements are `<srf-manipulation-moveit>` and `<srf-manipulation-manipulator>` (were `<srf-moveit>`, `<srf-manipulator>`). They look and send as before.
- `moveit/plan` gives a trajectory with `header.stamp` 0, as MoveIt: it begins when it is sent. It was the time of planning, and a controller that reads the stamp would skip the beginning.
- `moveit` (web · Qt): the target is dragged by the handle of srf-viz (ball, arrows, rings, two fingers for the grip; needs the srf-viz with `tip_handle`). The buttons XY · Z · Pitch · Grip of the web and the drags with Shift, Ctrl and Alt are gone. In the web Shift or the right button on an empty place shifts the view.
- Joint values are `srf_manipulation::Joints` (`std::vector<double>`, converts to and from `std::array`) in `ArmChain`, `TrajectoryPoint`, `PlanningRequest`, `PlanGoal` and `PlanResult`, instead of `std::array<double, 4>`: pass a `Joints` where IK writes its answer, and size a `TrajectoryPoint::position` yourself in your own planner plugin.
- A `joint_goal` with a wrong count or a value that is not a number is refused; it was read as a pose goal, or let through.
- The web panels are written in TypeScript with SWC (`viz/web/front/*.ts`) and built into one file, `artifacts/viz/web/srf_manipulation.js`, served as `/srf_manipulation.js` (was `/plugins/manipulator.js`, `moveit.js`, `move_group.js`). They look as before, and need a srf-viz with `srf_viz_web_library`.
- The planner box of the MoveIt screens (web, Qt, terminal) shows and switches the planner the app uses (`moveit_planner/set_plugin`), like srf-nav's; the screens no longer put `planner_id` in their goals. The gateway RPC `moveit/query_planner_interface` gave way to `moveit/list_plugins` · `moveit/set_plugin`, and the `planner` value left the page address.
- The planner, kinematics and controller-manager plugins derive from `srf_engine::Plugin`, and their registries are `srf_engine::PluginRegistry` (needs the srf-engine with `plugin.hpp`). `query_planner_interface` puts the description of the planner in use in `name`, not that of `planner.plugin`. A `planner.plugin` that is not registered no longer keeps `moveit_planner` from starting: goals that name a planner work, and `set_plugin` puts a good one in. Removed: the `…Factory` aliases.
- The texts of the viewer plugins are in `artifacts/lang/`, one file per language, and shown in the language of the viewer (see "Texts in other languages" of srf-engine).
- `moveit_planner` `read_esdf_world` can be switched while the node runs (was read-only). Switched on, it plans only after new `joint_states` and a fresh map have come.
- `unseen_space` is `free` by default (was `blocked`): the arm passes space nobody has seen, only objects the map has seen block it. `blocked` and `swept_free` stay as options. A refusal names where the touched cell is.
- The stop topic is MoveIt's `trajectory_execution_event` (`std_msgs/String`, `"stop"`): `move_group` cancels whatever is being planned or run, whoever sent the goal, and ends `look_around`. It replaces `arm_stop`, `arm_stop_topic` and `enable_arm_stop`, which nothing published and which only ended `look_around`. A stop that comes right after a goal was accepted is not lost.
- **Wire format of the `move_action` goal**: `goal_orientation_tolerance` and `allowed_touch_objects` follow `speed`, and a goal without `speed` is no longer read. Rebuild every app that sends or receives it.
- The tests need [srf-control](https://github.com/dooboostore-robotics/srf-control) (controller manager and controllers, moved out of srf-engine); the library itself does not.
- `MoveGroupNode` creates its plan and execute action clients from the node, so name remapping (`Context::Options::remappings`) covers them and they show up in the node's diagnostics.
- Node classes and their files end in `Node`: `MoveGroup`, `MoveItPlanner`, `MoveItExecutor`, `ArmServo` → `…Node` (`nodes/move_group.hpp` → `nodes/move_group_node.hpp`, …). Node names, topics, services and parameters are unchanged.
- Headers, namespace and CMake target renamed to `srf_manipulation`: `srf_manipulation/...`, `srf_manipulation::` and `srf_manipulation::srf_manipulation`; viewer plugin `srf_manipulation::viz_qt` (were `srf/manipulation/`, `srf::manipulation`, `srf::manipulation_viz_qt`). Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine is fetched from GitHub when it is not next to the repo (`SRF_ENGINE_GIT_TAG`, default `main`); README quick start in one command line.
- Flat public layout: the path is the library is the namespace. Headers moved from `srf/nodes/moveit/…` and `srf/nodes/arm_servo.hpp` to `srf/manipulation/…` (`kinematics/`, `planners/`, `controllers/` kept as sub-folders), sources from `src/nodes/…` and `src/manipulation/` to `src/…`; the messages are `srf/manipulation/msgs.hpp` (was `srf/msgs/moveit_msgs.hpp` in the engine).
- Namespaces `srf::moveit`, `srf::msgs::moveit` and `srf::nodes` (for `ArmServo`) became `srf::manipulation`. Class, message and action names are unchanged (they mirror MoveIt), and so is the wire format.

### Fixed

- Qt: closing the manipulator panel waits for its E-STOP callback that runs (`cancel_and_wait()` of srf-engine). It could use the panel that was gone already.
- Web, Qt: the target that is held in the MoveIt tab while the window or the browser tab is left is not planned when the hand opens: it is again the one before the drag, also for Execute. Web: a target that is taken again right after it was let go is planned when it is let go at last. Qt: it is planned when it is let go, not while it is dragged.
- Web: a joint slider that is still held when another robot is chosen, or when the arm is stopped (Stop arm, E-STOP, torque off), moves nothing until it is taken again. Before, the next small move of the hand sent the arm of the new robot there. A target that is held when the MoveIt tab is left is let go, and nothing is planned.
- Web, Qt: the target typed or dragged in the MoveIt panel for one arm is not sent to the next reference app ★: the values are filled anew with where that arm is, and nothing is planned or run before it has said so.
- Web: "Stop arm", an E-STOP and another reference app also end what the sliders and a pose on its way were doing (was: up to 8 seconds of commands after Stop arm). The sliders wait for the first `joint_states`, and a torque switch-on that is refused is shown with its reason.
- Qt arm panel: torque, the sliders, the poses and the reset do not hold up the window either. One of them at a time: the other buttons wait, "Stop arm" never does and drops what is left. The sliders move the arm once the controller is switched, to the newest position. Another reference app ends what is still being sent to the one before. The torque comes on again after a reset whatever was pressed meanwhile.
- Qt arm panel: an E-STOP ends what the sliders were doing, so releasing it does not send the arm the rest of the way. A torque switch-on that the robot refuses is shown with its reason and no longer as on, and nothing is sent to an arm without torque. When the reference app changes while a slider moves the arm, the angles of the arm before are not sent to the next one.
- Qt: "Stop arm", the named poses, the planners and everything the MoveIt panel asks no longer hold up the window (was: 5 seconds at a time while the ★ App did not answer, and E-STOP waited with it). While the slider of a planned path is dragged one request is on its way, then the newest.
- With two arm apps connected, the Qt planner box read the planner of any of them, and Stop in the terminal's MoveIt screen reached the wrong one. Both now go to the reference app ★.
- The Qt `manipulator` panel makes its pose buttons from the robot's `pose_names`, as the web does. `STOW` and `HOME` were fixed, so a robot without a pose of that name refused the button.
- A goal sent from the web or Qt panels that fails always says why (`move_failure()`): refused, ended without a result, robot gone, or built from another version. The web panels never asked for the result (new gateway RPC `moveit/get_result`), the Qt `moveit` tab overwrote the reason with the last `moveit_status`, and with no `move_group` the Qt buttons let the exception out of their slot. The web shows a request at once, and turns Plan, Execute and the pose buttons off while the arm moves, as Qt does.
- "Stop arm" (was named E-STOP) in the web and Qt `manipulator` panels stops a MoveIt motion (`stop_arm()`: `trajectory_execution_event` "stop", then `arm/stop`). `arm/stop` alone writes the present pose once, and the running trajectory overwrote it. Without an answer from `arm/stop` it is a failure, shown in red: the stop is not confirmed.
- A motion whose controller goal another client cancels ends as `CANCELLED`, not as success.
- A motor error in `arm_status` **during** a motion now stops the arm (`CONTROLLER_FAILED`, "ARM ERR"); before, only the next goal was refused and the motion ran to its end.
- Destroying a node inside a running Context while one of its callbacks was running could touch members already freed: `moveit_planner`, `moveit_executor` now wait for their callbacks first.
