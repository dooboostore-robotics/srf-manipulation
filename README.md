# srf-manipulation

Arm planning and control for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework: a scaled-down **MoveIt `move_group`** (IK → trajectory planning → execution on a JointTrajectoryController), an **arm servo** that follows a moving target without replanning, and the **URDF arm chain** (FK, IK, trajectory timing) they share. It is built for 4-axis arms shaped like OpenMANIPULATOR-X.

The messages and action names (`srf/msgs/moveit_msgs.hpp`) live in [srf-engine](https://github.com/dooboostore-robotics/srf-engine), so viewers and remote peers can talk to these nodes without linking this library. Execution goes through srf-engine's [controller manager](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/control/README.md) (JointTrajectoryController, JointStateBroadcaster).

## Nodes and building blocks

| Class | Default name | What it does | Doc |
|---|---|---|---|
| `srf::moveit::MoveGroup` | `move_group` | `move_action`: a tool-tip pose, joint goal or named pose → plan → execute; viewer topics (`moveit_*`) and the `scrub` preview service | [move_group.md](docs/moveit/move_group.md) |
| `srf::moveit::MoveItPlanner` | `moveit_planner` | `moveit/plan`: (goal, start joints) → joint trajectory, through the kinematics and planner plugins | [moveit overview](docs/moveit/README.md) |
| `srf::moveit::MoveItExecutor` | `moveit_executor` | `moveit/execute`: sends a finished trajectory to the trajectory controller through the controller-manager plugin | [controllers.md](docs/moveit/controllers.md) |
| Kinematics plugins | — | `MoveItKinematicsPlugin`; built in: `srf_moveit/ArmChainKinematics` (URDF chain, IK/FK) | [kinematics.md](docs/moveit/kinematics.md) |
| Planner plugins | — | `MoveItPlannerPlugin`; built in: `srf_moveit/CartesianPlanner` (straight line, joint-space fallback), `srf_moveit/JointSpacePlanner` | [planners.md](docs/moveit/planners.md) |
| Controller-manager plugins | — | `MoveItControllerManagerPlugin`; built in: `srf_moveit/SimpleControllerManager` (FollowJointTrajectory) | [controllers.md](docs/moveit/controllers.md) |
| `srf::nodes::ArmServo` | `arm_servo` | MoveIt Servo–style: follows a changing tip or joint target at 100 Hz within speed and acceleration limits; stops publishing when input stops | [`arm_servo.hpp`](include/srf/nodes/arm_servo.hpp) |
| `srf::manipulation::ArmChain` | (struct) | Arm links and joints extracted from a URDF: FK, IK, joint-space and Cartesian trajectory timing | [`arm_chain.hpp`](include/srf/manipulation/arm_chain.hpp) |

## Actions, topics and services

| Name | Kind | Node | Message |
|---|---|---|---|
| `move_action` | action | move_group | `moveit_msgs/MoveGroup` (`srf::msgs::moveit::MoveGroupGoal` …) |
| `moveit/plan` | action | moveit_planner | `srf::msgs::moveit::PlanGoal` … |
| `moveit/execute` | action | moveit_executor | `srf::msgs::moveit::ExecuteGoal` … |
| `robot_description` · `joint_states` · `arm_status` | topics (in) | move_group | `std_msgs/String` · `sensor_msgs/JointState` · `std_msgs/String` |
| `moveit_status` · `moveit_state` · `moveit_arm` · `moveit_path` · `moveit_target_pose` · `arm_stop` | topics (out) | move_group | status text · state string · preview pose · TCP path · target · emergency stop |
| `move_group/scrub` | service | move_group | `std_msgs/String` (point index) → `std_msgs/Bool` |
| `arm_servo/target` · `arm_servo/joint_target` | topics (in) | arm_servo | `std_msgs/String` (JSON `{"x","y","z","pitch"}`) · `sensor_msgs/JointState` |
| `arm_joint_command_servo` | topic (out) | arm_servo | `sensor_msgs/JointState` (to srf-engine's `joint_state_mux`) |

Details, parameters and error codes: [docs/moveit/move_group.md](docs/moveit/move_group.md).

## Requirements

- C++20, CMake ≥ 3.25, Linux or macOS
- [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf::core`)

## Use it in your srf project

Add it next to srf-engine (for example as a git submodule) and pull it in after the engine:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-manipulation.git srf-manipulation
```

```cmake
add_subdirectory(../srf-engine srf_engine_build)
add_subdirectory(../srf-manipulation srf_manipulation_build)
target_link_libraries(my_robot PRIVATE srf::manipulation)
```

Header paths are the same as when these nodes were part of the engine:

```cpp
#include "srf/nodes/moveit/move_group.hpp"
#include "srf/nodes/moveit/moveit_executor.hpp"
#include "srf/nodes/moveit/moveit_planner.hpp"

const std::map<std::string, srf::ParamValue> arm{
    {"base_link", std::string("base_link")},
    {"tip_link", std::string("end_effector_link")},
    {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}}};
srf::moveit::MoveItPlanner planner(context, "moveit_planner", arm);
srf::moveit::MoveItExecutor executor(context, "moveit_executor", arm);
srf::moveit::MoveGroup move_group(context, "move_group", arm);   // now send a move_action goal
```

The same `Context` needs a node that publishes `robot_description` (for example `robot_state_publisher`) and a controller manager with the trajectory controller and joint state broadcaster active. A goal example is in [docs/moveit/move_group.md › Example](docs/moveit/move_group.md#example).

## Build and test on its own

```bash
cmake -S . -B build          # finds srf-engine next to this repo, or -DSRF_ENGINE_DIR=/path/to/srf-engine
cmake --build build -j
ctest --test-dir build       # srf_manipulation_tests
```

`SRF_MANIPULATION_BUILD_TESTS` (default: on when this is the top-level project, otherwise the parent's `SRF_BUILD_TESTS`) turns the tests on or off.

## Layout

```
include/srf/nodes/moveit/   move_group · moveit_planner · moveit_executor · kinematics/ · planners/ · controllers/
include/srf/nodes/          arm_servo.hpp
include/srf/manipulation/   arm_chain.hpp
src/                        implementation, mirroring include/srf/
tests/                      srf_manipulation_tests: test_manipulation.cpp
docs/moveit/                overview · move_group · kinematics · planners · controllers
```

## Documentation

| Document | Contents |
|---|---|
| [moveit overview](docs/moveit/README.md) | Components · big picture · one move_action step by step · choosing plugins · compared with ROS 2 MoveIt |
| [move_group](docs/moveit/move_group.md) | Interface (action, topics, services), parameters, example, caveats |
| [Kinematics](docs/moveit/kinematics.md) · [Planners](docs/moveit/planners.md) · [Controllers](docs/moveit/controllers.md) | Built-in plugins and writing your own |

## License

MIT — see [LICENSE](LICENSE).
