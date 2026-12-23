English · [한국어](README_KO.md)

# srf-manipulation

Arm planning and control for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework: a scaled-down **MoveIt `move_group`** (IK → trajectory planning → execution on a JointTrajectoryController), an **arm servo** that follows a moving target without replanning, and the **URDF arm chain** (FK, IK, trajectory timing) they share. It is built for 4-axis arms shaped like OpenMANIPULATOR-X.

Everything is in the `srf_manipulation::srf_manipulation` namespace under `srf_manipulation/` — the path is the library is the namespace; class, message and action names stay MoveIt's on purpose. The messages are `srf_manipulation/msgs.hpp`, and `srf_manipulation::register_codecs()` (`srf_manipulation/codecs.hpp`) registers the `move_action` and `arm/reset` wire codecs with srf-engine's peer network — same name and byte layout as before the split, so older peers still talk to newer ones (`tests/test_moveit_codecs.cpp` pins the bytes). `MoveGroupNode` and the viewer plugin call it themselves; call it yourself in a process that only sends `move_action` goals or `arm/reset` calls to another process (e.g. a web gateway). Execution goes through srf-control's [controller manager](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md) (JointTrajectoryController, JointStateBroadcaster).

## Nodes and building blocks

| Class | Default name | What it does | Doc |
|---|---|---|---|
| `srf_manipulation::MoveGroupNode` | `move_group` | `move_action`: a tool-tip pose, joint goal or named pose → plan → execute; viewer topics (`moveit_*`) and the `scrub` preview service | [move_group.md](docs/moveit/move_group.md) |
| `srf_manipulation::MoveItPlannerNode` | `moveit_planner` | `moveit/plan`: (goal, start joints) → joint trajectory, through the kinematics and planner plugins | [moveit overview](docs/moveit/README.md) |
| `srf_manipulation::MoveItExecutorNode` | `moveit_executor` | `moveit/execute`: sends a finished trajectory to the trajectory controller through the controller-manager plugin | [controllers.md](docs/moveit/controllers.md) |
| Kinematics plugins | — | `MoveItKinematicsPlugin`; built in: `srf_moveit/ArmChainKinematics` (URDF chain, IK/FK) | [kinematics.md](docs/moveit/kinematics.md) |
| Planner plugins | — | `MoveItPlannerPlugin`; built in: `srf_moveit/CartesianPlanner` (straight line, joint-space fallback), `srf_moveit/JointSpacePlanner`, `srf_moveit/RRTConnectPlanner` (goes round obstacles in the 3D map) | [planners.md](docs/moveit/planners.md) |
| Controller-manager plugins | — | `MoveItControllerManagerPlugin`; built in: `srf_moveit/SimpleControllerManager` (FollowJointTrajectory) | [controllers.md](docs/moveit/controllers.md) |
| `srf_manipulation::ArmServoNode` | `arm_servo` | MoveIt Servo–style: follows a changing tip or joint target at 100 Hz within speed and acceleration limits; stops publishing when input stops | [`arm_servo_node.hpp`](include/srf_manipulation/nodes/arm_servo_node.hpp) |
| `srf_manipulation::ArmChain` | (struct) | Arm links and joints extracted from a URDF: FK, IK, joint-space and Cartesian trajectory timing | [`arm_chain.hpp`](include/srf_manipulation/arm_chain.hpp) |

## Actions, topics and services

| Name | Kind | Node | Message |
|---|---|---|---|
| `move_action` | action | move_group | `moveit_msgs/MoveGroup` (`srf_manipulation::MoveGroupGoal` …) |
| `moveit/plan` | action | moveit_planner | `srf_manipulation::PlanGoal` … |
| `moveit/execute` | action | moveit_executor | `srf_manipulation::ExecuteGoal` … |
| `robot_description` · `joint_states` · `arm_status` | topics (in) | move_group | `std_msgs/String` · `sensor_msgs/JointState` · `std_msgs/String` |
| `moveit_status` · `moveit_state` · `moveit_arm` · `moveit_path` · `moveit_target_pose` · `arm_stop` | topics (out) | move_group | status text · state string · preview pose · TCP path · target · emergency stop |
| `move_group/look_around` | service | move_group | `std_srvs/SetBool`: sweep the wrist camera around, only when a person calls it (not in MoveIt) |
| `move_group/scrub` | service | move_group | `std_msgs/String` (point index) → `std_msgs/Bool` |
| `arm/reset` | service | provided by the robot app (called by the viewer) | `srf_manipulation::ArmResetRequest` (`all` · joint name · `gripper`) → `ArmResetResponse` |
| `arm_servo/target` · `arm_servo/joint_target` | topics (in) | arm_servo | `std_msgs/String` (JSON `{"x","y","z","pitch"}`) · `sensor_msgs/JointState` |
| `arm_joint_command_servo` | topic (out) | arm_servo | `sensor_msgs/JointState` (to [srf-mux](https://github.com/dooboostore-robotics/srf-mux)'s `joint_state_mux`) |

Details, parameters and error codes: [docs/moveit/move_group.md](docs/moveit/move_group.md).

## Getting started

Copy the blocks in order. Each one was run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib and zstd (for srf-engine) — nothing else.

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh) for CMake:

```bash
xcode-select --install
brew install cmake zstd
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev
```

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04).

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/srf-manipulation.git && cd srf-manipulation
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

The library needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine). If a checkout sits next to this repo (`../srf-engine`, or `-DSRF_ENGINE_DIR=/path`) it is used; otherwise the first configure downloads it from GitHub (`-DSRF_ENGINE_GIT_TAG=main`), so it needs network access. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

`SRF_MANIPULATION_BUILD_TESTS` (default: on when this is the top-level project, otherwise the parent's `SRF_BUILD_TESTS`) turns the tests on or off.

### 4. Build

```bash
cmake --build build -j 4
```

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`srf_manipulation_tests`: move_group with its plugins, the URDF arm chain and its IK, arm servo, the wire codec).

### 6. Try it

```bash
SRF_TEST_FILTER=moveit_move_group ./build/srf_manipulation_tests
```

This brings up a whole arm in one process — a 4-joint URDF arm on mock hardware, a controller manager with the joint state broadcaster and trajectory controller, `MoveItPlannerNode`, `MoveItExecutorNode` and `MoveGroupNode` — and sends a `move_action` joint goal (executed until the mock joints get there) and a plan-only goal, the way an app does. You should see `[ OK ] moveit_move_group_action_with_plugins` and `all tests passed (1 ran)`. The same arm with a viewer panel runs in [srf-examples](https://github.com/dooboostore-robotics/srf-examples#getting-started).

### 7. Use it in your project

With CMake's FetchContent — nothing to clone by hand (srf-engine comes along unless your project already has `srf_engine::srf_engine`):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(srf_manipulation GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-manipulation.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_manipulation)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_manipulation::srf_manipulation)
```

Or as git submodules under `libs/` (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does), engine first:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-manipulation.git libs/srf-manipulation
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-manipulation)
target_link_libraries(my_robot PRIVATE srf_manipulation::srf_manipulation)
```

`GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds. Example code is in the next section.

### 8. Troubleshooting

- **`CMake 3.25 or higher is required`** — your CMake is too old (Ubuntu 22.04 ships 3.22). Install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The first configure hangs or fails at `srf_engine`** — it is cloning srf-engine from GitHub. Check the network/proxy, or clone it yourself next to this repo (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) and configure again.
- **Strange errors after switching compilers or CMake versions** — configure into a new build directory or delete `build/`.
- **The machine slows to a crawl or the compiler gets killed during the build** — with the default Makefile generator, `-j` without a number starts every compile job at once, which is why the build commands here say `-j 4`. Raise the number if you have more cores and RAM (about 1 GB per job), or configure with `-G Ninja`, which picks a sensible number by itself.

## Use it in your srf project

Add the library to your build as in [Getting started › 7](#7-use-it-in-your-project), then create the nodes:

```cpp
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"

const std::map<std::string, srf_engine::ParamValue> arm{
    {"base_link", std::string("base_link")},
    {"tip_link", std::string("end_effector_link")},
    {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}}};
srf_manipulation::MoveItPlannerNode planner(context, "moveit_planner", arm);
srf_manipulation::MoveItExecutorNode executor(context, "moveit_executor", arm);
srf_manipulation::MoveGroupNode move_group(context, "move_group", arm);   // now send a move_action goal
```

The same `Context` needs a node that publishes `robot_description` (for example `robot_state_publisher`) and a controller manager with the trajectory controller and joint state broadcaster active. A goal example is in [docs/moveit/move_group.md › Example](docs/moveit/move_group.md#example).

## Arm servo

`ArmServoNode` subscribes to `robot_description`, `joint_states` and the target topics. A tip target (`{"x","y","z","pitch"}` in `base_link`, pitch = downward angle in rad) goes through IK to a joint target; a joint target (`JointState`, by name or order) is used as is. When IK fails it keeps the previous target. Each joint follows within the speed and acceleration limits, and the gripper is published with its last **commanded** value (the measured one before any command). With no input for `input_timeout` it decelerates, stops and stops publishing. There is no collision or floor check. Empty `lower_limits` / `upper_limits` mean the `ArmChain` defaults, not the URDF values.

| Parameter | Default | |
|---|---|---|
| `base_link` / `tip_link` | `base_link` / `end_effector_link` | read-only |
| `joint_names` | `[joint1, joint2, joint3, joint4]` | read-only |
| `gripper_joint` | `gripper_left_joint` | |
| `lower_limits` / `upper_limits` | `[]` | changeable |
| `max_joint_speed` / `max_joint_accel` | `1.0` rad/s / `4.0` rad/s² | changeable |
| `frequency` | `100.0` Hz | changeable |
| `input_timeout` | `0.5` s | changeable |
| `target_topic` / `joint_target_topic` | `arm_servo/target` / `arm_servo/joint_target` | read-only |
| `joint_states_topic` | `joint_states` | read-only |
| `gripper_command_topic` | `arm_joint_command` | read-only |
| `command_topic` | `arm_joint_command_servo` | |
| `enable_command` | `true` | changeable: publish the command. Switched on again, it starts from the measured pose |

The parameters of `move_group`, `moveit_planner` and `moveit_executor` (including named poses, `pose_names` · `poses.<name>`) are in [move_group.md](docs/moveit/move_group.md#parameters).

## Viewer plugin

A manipulator panel for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) Qt viewer, under `viz/`: joint sliders, gripper, speed, Torque ON/OFF, STOW / HOME / E-STOP (`move_action` presets) and Reset (AR), which calls the `arm/reset` service.

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `srf_manipulation::viz_qt` (`viz/qt/manipulator_plugin.hpp`) | `srf_manipulation::viz::register_qt_plugin(registry);` | `manipulator` (dock "Manipulator") |

It is built only where `srf_viz::qt` and `srf_manipulation::srf_manipulation` exist. The viewer apps are built inside the srf-viz build, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/srf-manipulation/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz)
target_link_libraries(my_viz_app PRIVATE srf_manipulation::viz_qt)
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`. Example: srf-examples' `default-ws/viz/qt`.

## Layout

```
include/srf_manipulation/   msgs.hpp · codecs.hpp · arm_chain.hpp · nodes/ (move_group · moveit_planner · moveit_executor · arm_servo)
                            kinematics/ · planners/ · controllers/
src/                        implementation, mirroring include/srf_manipulation/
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
