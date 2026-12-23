# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Every topic can be switched off and on while the node runs (`enable_moveit_state`, `enable_command`, …; see srf-engine).
- Arm planning split out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) as its own repository (`srf_manipulation`, CMake target `srf::manipulation`), with its history. Header paths are unchanged (`srf/manipulation/...`, `srf/manipulation/arm_servo.hpp`, `srf/manipulation/arm_chain.hpp`).
- MoveIt-style nodes: `MoveGroup` (`move_action`), `MoveItPlanner` (`moveit/plan`), `MoveItExecutor` (`moveit/execute`).
- Plugins: `ArmChainKinematics`, `CartesianPlanner`, `JointSpacePlanner`, `SimpleControllerManager`.
- `ArmServo`: follows a changing tip or joint target within speed and acceleration limits.
- `ArmChain`: URDF arm chain with FK, IK and trajectory timing.
- Tests (`srf_manipulation_tests`): move_group with plugins, arm chain IK, arm servo.
- The moveit messages, moved from srf-engine: `srf/manipulation/msgs.hpp`.
- `srf::manipulation::register_codecs()` (`srf/manipulation/codecs.hpp`): the `move_action` wire codec, moved from srf-engine with the same name and byte layout (a test pins the bytes). `MoveGroup` and the viewer plugin register it on construction.
- `<move_group>/query_planner_interface` (`moveit_msgs/srv/QueryPlannerInterfaces`), answered by the planner's `moveit/query_planner_interface`; planner plugins get `description()`. Wire codec in `register_codecs()`.
- Viewer plugin under `viz/` (moved from srf-viz): Qt `srf::manipulation_viz_qt` (`manipulator` dock).

### Changed

- The tests need [srf-control](https://github.com/dooboostore-robotics/srf-control) (controller manager and controllers, moved out of srf-engine); the library itself does not.
- `MoveGroupNode` creates its plan and execute action clients from the node, so name remapping (`Context::Options::remappings`) covers them and they show up in the node's diagnostics.
- Node classes and their files end in `Node`: `MoveGroup`, `MoveItPlanner`, `MoveItExecutor`, `ArmServo` → `…Node` (`nodes/move_group.hpp` → `nodes/move_group_node.hpp`, …). Node names, topics, services and parameters are unchanged.
- Headers, namespace and CMake target renamed to `srf_manipulation`: `srf_manipulation/...`, `srf_manipulation::` and `srf_manipulation::srf_manipulation`; viewer plugin `srf_manipulation::viz_qt` (were `srf/manipulation/`, `srf::manipulation`, `srf::manipulation_viz_qt`). Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine is fetched from GitHub when it is not next to the repo (`SRF_ENGINE_GIT_TAG`, default `main`); README quick start in one command line.
- Flat public layout: the path is the library is the namespace. Headers moved from `srf/nodes/moveit/…` and `srf/nodes/arm_servo.hpp` to `srf/manipulation/…` (`kinematics/`, `planners/`, `controllers/` kept as sub-folders), sources from `src/nodes/…` and `src/manipulation/` to `src/…`; the messages are `srf/manipulation/msgs.hpp` (was `srf/msgs/moveit_msgs.hpp` in the engine).
- Namespaces `srf::moveit`, `srf::msgs::moveit` and `srf::nodes` (for `ArmServo`) became `srf::manipulation`. Class, message and action names are unchanged (they mirror MoveIt), and so is the wire format.

### Fixed

- Destroying a node inside a running Context while one of its callbacks was running could touch members already freed: `moveit_planner`, `moveit_executor` now wait for their callbacks first.
