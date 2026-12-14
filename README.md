# srf-manipulation

Arm planning and control for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework: a scaled-down **MoveIt `move_group`** (IK → trajectory planning → execution on a JointTrajectoryController), an **arm servo** that follows a moving target without replanning, and the **URDF arm chain** (FK, IK, trajectory timing) they share. It is built for 4-axis arms shaped like OpenMANIPULATOR-X.

Everything is in the `srf::manipulation` namespace under `srf/manipulation/` — the path is the library is the namespace; class, message and action names stay MoveIt's on purpose. The messages are `srf/manipulation/msgs.hpp`, and `srf::manipulation::register_codecs()` (`srf/manipulation/codecs.hpp`) registers the `move_action` wire codec with srf-engine's peer network — same name and byte layout as before the split, so older peers still talk to newer ones (`tests/test_moveit_codecs.cpp` pins the bytes). `MoveGroup` and the viewer plugin call it themselves; call it yourself in a process that only sends `move_action` goals to another process (e.g. a web gateway). Execution goes through srf-engine's [controller manager](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/control/README.md) (JointTrajectoryController, JointStateBroadcaster).

## Nodes and building blocks

| Class | Default name | What it does | Doc |
|---|---|---|---|
| `srf::manipulation::MoveGroup` | `move_group` | `move_action`: a tool-tip pose, joint goal or named pose → plan → execute; viewer topics (`moveit_*`) and the `scrub` preview service | [move_group.md](docs/moveit/move_group.md) |
| `srf::manipulation::MoveItPlanner` | `moveit_planner` | `moveit/plan`: (goal, start joints) → joint trajectory, through the kinematics and planner plugins | [moveit overview](docs/moveit/README.md) |
| `srf::manipulation::MoveItExecutor` | `moveit_executor` | `moveit/execute`: sends a finished trajectory to the trajectory controller through the controller-manager plugin | [controllers.md](docs/moveit/controllers.md) |
| Kinematics plugins | — | `MoveItKinematicsPlugin`; built in: `srf_moveit/ArmChainKinematics` (URDF chain, IK/FK) | [kinematics.md](docs/moveit/kinematics.md) |
| Planner plugins | — | `MoveItPlannerPlugin`; built in: `srf_moveit/CartesianPlanner` (straight line, joint-space fallback), `srf_moveit/JointSpacePlanner` | [planners.md](docs/moveit/planners.md) |
| Controller-manager plugins | — | `MoveItControllerManagerPlugin`; built in: `srf_moveit/SimpleControllerManager` (FollowJointTrajectory) | [controllers.md](docs/moveit/controllers.md) |
| `srf::manipulation::ArmServo` | `arm_servo` | MoveIt Servo–style: follows a changing tip or joint target at 100 Hz within speed and acceleration limits; stops publishing when input stops | [`arm_servo.hpp`](include/srf/manipulation/arm_servo.hpp) |
| `srf::manipulation::ArmChain` | (struct) | Arm links and joints extracted from a URDF: FK, IK, joint-space and Cartesian trajectory timing | [`arm_chain.hpp`](include/srf/manipulation/arm_chain.hpp) |

## Actions, topics and services

| Name | Kind | Node | Message |
|---|---|---|---|
| `move_action` | action | move_group | `moveit_msgs/MoveGroup` (`srf::manipulation::MoveGroupGoal` …) |
| `moveit/plan` | action | moveit_planner | `srf::manipulation::PlanGoal` … |
| `moveit/execute` | action | moveit_executor | `srf::manipulation::ExecuteGoal` … |
| `robot_description` · `joint_states` · `arm_status` | topics (in) | move_group | `std_msgs/String` · `sensor_msgs/JointState` · `std_msgs/String` |
| `moveit_status` · `moveit_state` · `moveit_arm` · `moveit_path` · `moveit_target_pose` · `arm_stop` | topics (out) | move_group | status text · state string · preview pose · TCP path · target · emergency stop |
| `move_group/scrub` | service | move_group | `std_msgs/String` (point index) → `std_msgs/Bool` |
| `arm_servo/target` · `arm_servo/joint_target` | topics (in) | arm_servo | `std_msgs/String` (JSON `{"x","y","z","pitch"}`) · `sensor_msgs/JointState` |
| `arm_joint_command_servo` | topic (out) | arm_servo | `sensor_msgs/JointState` (to srf-engine's `joint_state_mux`) |

Details, parameters and error codes: [docs/moveit/move_group.md](docs/moveit/move_group.md).

## Quick start

One command line — srf-engine is taken from a checkout next to this repo (`-DSRF_ENGINE_DIR=…`) or, when there is none, fetched from GitHub on the first configure (`-DSRF_ENGINE_GIT_TAG=main`).

```bash
git clone https://github.com/dooboostore-robotics/srf-manipulation.git && cd srf-manipulation
cmake -S . -B build && cmake --build build -j && ctest --test-dir build
```

## Requirements

- C++20, CMake ≥ 3.25, Linux or macOS
- [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf::core`)

## Use it in your srf project

With CMake's FetchContent — nothing to clone by hand (srf-engine comes along unless your project already has `srf::core`):

```cmake
include(FetchContent)
FetchContent_Declare(srf_manipulation GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-manipulation.git GIT_TAG main)
FetchContent_MakeAvailable(srf_manipulation)
target_link_libraries(my_robot PRIVATE srf::manipulation)
```

Or as a git submodule next to srf-engine (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does):

```bash
git submodule add https://github.com/dooboostore-robotics/srf-manipulation.git srf-manipulation
```

```cmake
add_subdirectory(../srf-engine srf_engine_build)
add_subdirectory(../srf-manipulation srf_manipulation_build)
target_link_libraries(my_robot PRIVATE srf::manipulation)
```

```cpp
#include "srf/manipulation/move_group.hpp"
#include "srf/manipulation/moveit_executor.hpp"
#include "srf/manipulation/moveit_planner.hpp"

const std::map<std::string, srf::ParamValue> arm{
    {"base_link", std::string("base_link")},
    {"tip_link", std::string("end_effector_link")},
    {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}}};
srf::manipulation::MoveItPlanner planner(context, "moveit_planner", arm);
srf::manipulation::MoveItExecutor executor(context, "moveit_executor", arm);
srf::manipulation::MoveGroup move_group(context, "move_group", arm);   // now send a move_action goal
```

The same `Context` needs a node that publishes `robot_description` (for example `robot_state_publisher`) and a controller manager with the trajectory controller and joint state broadcaster active. A goal example is in [docs/moveit/move_group.md › Example](docs/moveit/move_group.md#example).

## Viewer plugin

A manipulator panel for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) Qt viewer, under `viz/`: joint sliders, gripper, speed, Torque / STOW / HOME / E-STOP / Reset (sends `move_action` presets).

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `srf::manipulation_viz_qt` (`viz/qt/manipulator_plugin.hpp`) | `srf::manipulation::viz::register_qt_plugin(registry);` | `manipulator` (dock "Manipulator") |

It is built only where `srf::viz` and `srf::manipulation` exist. The viewer apps are built inside the srf-viz build, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/srf-manipulation/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz)
target_link_libraries(my_viz_app PRIVATE srf::manipulation_viz_qt)
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`. Example: srf-examples' `default-ws/viz/qt`.

## Build and test on its own

```bash
cmake -S . -B build          # srf-engine: next to this repo, -DSRF_ENGINE_DIR=/path, or fetched from GitHub (-DSRF_ENGINE_GIT_TAG=main)
cmake --build build -j
ctest --test-dir build       # srf_manipulation_tests
```

`SRF_MANIPULATION_BUILD_TESTS` (default: on when this is the top-level project, otherwise the parent's `SRF_BUILD_TESTS`) turns the tests on or off.

## Layout

```
include/srf/manipulation/   msgs.hpp · codecs.hpp · move_group · moveit_planner · moveit_executor · arm_servo · arm_chain
                            kinematics/ · planners/ · controllers/
src/                        implementation, mirroring include/srf/manipulation/
tests/                      srf_manipulation_tests: test_manipulation.cpp · test_moveit_codecs.cpp
viz/                        viewer plugin: qt/ — see "Viewer plugin"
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
