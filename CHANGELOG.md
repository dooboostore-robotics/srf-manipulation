# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Arm planning split out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) as its own repository (`srf_manipulation`, CMake target `srf::manipulation`), with its history. Header paths are unchanged (`srf/nodes/moveit/...`, `srf/nodes/arm_servo.hpp`, `srf/manipulation/arm_chain.hpp`).
- MoveIt-style nodes: `MoveGroup` (`move_action`), `MoveItPlanner` (`moveit/plan`), `MoveItExecutor` (`moveit/execute`).
- Plugins: `ArmChainKinematics`, `CartesianPlanner`, `JointSpacePlanner`, `SimpleControllerManager`.
- `ArmServo`: follows a changing tip or joint target within speed and acceleration limits.
- `ArmChain`: URDF arm chain with FK, IK and trajectory timing.
- Tests (`srf_manipulation_tests`): move_group with plugins, arm chain IK, arm servo.
