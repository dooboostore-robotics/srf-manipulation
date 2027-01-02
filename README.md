English · [한국어](README_KO.md)

# srf-manipulation

**Tell the hand where to be.** Arm planning and control in C++ with the names of MoveIt, for arms of any number of joints: 4 like OpenMANIPULATOR-X, 5, 6, 7. [See it on the site](https://dooboostore-robotics.github.io/package/srf-manipulation).

![A robot arm seen from above, the target for its hand, and the places the hand can reach](docs/images/front/hero.jpg)

*The arm, the target for its hand, and the places it can reach (blue boxes), in the web viewer. Simulation.*

| From a place to a motion | Around things | After a moving target |
|---|---|---|
| Give a position and an angle. It finds the joint angles, plans the motion and runs it. | With a 3D map, a planner can go around obstacles. Off by default; [what was measured](#measured) shows when it refuses. | `arm_servo` follows a target that moves, 100 times a second, within speed limits. |

## Try it: reach a point

The hand should be 20 cm ahead, 5 cm to the left and 10 cm up. The answer: four joint angles and a motion to get there.

```text
joints 0.26 -0.44 0.79 0.15 rad, 68 points, 3.3 s
```

```cpp
#include <cstdio>
#include <fstream>
#include <iterator>
#include "srf_manipulation/arm_chain.hpp"

int main(int, char** argv) {  // argv[1]: open_manipulator_x.urdf
  std::ifstream file(argv[1]);
  const std::string urdf{std::istreambuf_iterator<char>(file), {}};
  std::string error;
  const auto arm = srf_manipulation::ArmChain::from_urdf(
      srf_engine::parse_urdf(urdf), "link1", "end_effector_link",
      {"joint1", "joint2", "joint3", "joint4"}, error);
  srf_manipulation::Joints home{0.0, -1.0, 0.3, 0.7}, q;
  if (!arm || !arm->ik({0.20, 0.05, 0.10}, 0.5, home, q, error)) return 1;
  const auto path = srf_manipulation::plan_trajectory(*arm, home, q, {}, error);
  if (!path) return 1;
  std::printf("joints %.2f %.2f %.2f %.2f rad, %zu points, %.1f s\n",
              q[0], q[1], q[2], q[3], path->points.size(), path->duration);
}
```

Build it with the `CMakeLists.txt` of [Use it in your project](#7-use-it-in-your-project) and give it the arm’s description, for example `data/robots/robotis/open_manipulator_x_description/urdf/open_manipulator_x.urdf` in [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator). It only computes; no arm moves.

## What is inside

Arm planning and control for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework: a scaled-down **MoveIt `move_group`** (IK → trajectory planning → execution on a JointTrajectoryControllerNode), an **arm servo** that follows a moving target without replanning, and the **URDF arm chain** (FK, IK, trajectory timing) they share.

### How many joints

The joints are the ones in `joint_names`, their limits those of the URDF. What a goal pose means depends on what the arm can do:

| Joints | What the tip reaches | IK |
|---|---|---|
| 6, 7 and more | position and orientation | numeric (damped least squares), starting near the present pose |
| 5 | position and where the tip's +x points; the turn about that axis is left to the arm | the same |
| 4 | position and the angle downwards (pitch); the yaw follows from the position | closed form for arms shaped like OpenMANIPULATOR-X, otherwise numeric |

Two arms are two groups: one set of nodes for each arm, with its own names. In the `moveit` panels of the viewers (web · Qt · terminal) you choose roll and yaw too when the arm does not have 4 joints; the drawing of the reachable space is for 4 joints only, and so are the `manipulator` panels. Tested with arms of 5, 6 and 7 joints made up for the tests, not on a real arm.

Everything is in the `srf_manipulation` namespace under `srf_manipulation/` (CMake target `srf_manipulation::srf_manipulation`) — the path is the library is the namespace; class, message and action names stay MoveIt's on purpose. The messages are `srf_manipulation/msgs.hpp`, and `srf_manipulation::register_codecs()` (`srf_manipulation/codecs.hpp`) registers the wire codecs of `move_action`, `arm/reset` and `query_planner_interface` with srf-engine's peer network (`tests/test_moveit_codecs.cpp` pins the bytes; the goal has no version, so rebuild every app that sends or receives it when it changes). `MoveGroupNode` and the viewer plugin call it themselves; call it yourself in a process that only sends `move_action` goals or `arm/reset` calls to another process (e.g. a web gateway). Execution goes through srf-control's [controller manager](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md) (JointTrajectoryControllerNode, JointStateBroadcasterNode).

## Flow

```mermaid
flowchart LR
  A["app · viewer"] -- "move_action" --> M["move_group"]
  M --> P["moveit_planner<br/>IK + path"]
  M --> E["moveit_executor"]
  E --> C["trajectory controller<br/>(srf-control)"]
  C --> R["arm"]
  D["3D map (optional)"] -.-> P
  A -- "moving target" --> S["arm_servo"]
  S -- "through srf-mux" --> R
```

Parts, threads, cancel and failure: [architecture](docs/architecture.md). Every message field: [messages](docs/messages.md). What was measured: [planners](docs/moveit/planners.md#measured).

## Nodes and building blocks

| Class | Default name | What it does | Doc |
|---|---|---|---|
| `srf_manipulation::MoveGroupNode` | `move_group` | `move_action`: a tool-tip pose, joint goal or named pose → plan → execute; viewer topics (`moveit_*`), the `scrub` preview and `look_around` services | [move_group.md](docs/moveit/move_group.md) |
| `srf_manipulation::MoveItPlannerNode` | `moveit_planner` | `moveit/plan`: (goal, start joints) → joint trajectory, through the kinematics and planner plugins | [moveit overview](docs/moveit/README.md) |
| `srf_manipulation::MoveItExecutorNode` | `moveit_executor` | `moveit/execute`: sends a finished trajectory to the trajectory controller through the controller-manager plugin | [controllers.md](docs/moveit/controllers.md) |
| Kinematics plugins | — | `MoveItKinematicsPlugin`; built in: `srf_moveit/ArmChainKinematics` (URDF chain, IK/FK) | [kinematics.md](docs/moveit/kinematics.md) |
| Planner plugins | — | `MoveItPlannerPlugin`; built in: `srf_moveit/CartesianPlanner` (straight line, joint-space fallback), `srf_moveit/JointSpacePlanner`, `srf_moveit/RRTConnectPlanner` (goes round obstacles in the 3D map), `srf_moveit/TrajOptPlanner` (the same with a smooth, optimised path; new) | [planners.md](docs/moveit/planners.md) |
| Controller-manager plugins | — | `MoveItControllerManagerPlugin`; built in: `srf_moveit/SimpleControllerManager` (FollowJointTrajectory) | [controllers.md](docs/moveit/controllers.md) |
| `srf_manipulation::ArmServoNode` | `arm_servo` | MoveIt Servo–style: follows a changing tip or joint target at 100 Hz within speed and acceleration limits; stops publishing when input stops | [`arm_servo_node.hpp`](include/srf_manipulation/nodes/arm_servo_node.hpp) |
| `srf_manipulation::ArmChain` | (struct) | Arm links and joints extracted from a URDF: FK, IK, `nearest()` (the closest pose to one that may be out of reach, for steering by hand), joint-space and Cartesian trajectory timing | [`arm_chain.hpp`](include/srf_manipulation/arm_chain.hpp) |

## Actions, topics and services

| Name | Kind | Node | Message |
|---|---|---|---|
| `move_action` | action | move_group | `moveit_msgs/MoveGroup` (`srf_manipulation::MoveGroupGoal` …) |
| `moveit/plan` | action | moveit_planner | `srf_manipulation::PlanGoal` … |
| `moveit/execute` | action | moveit_executor | `srf_manipulation::ExecuteGoal` … |
| `robot_description` · `joint_states` · `arm_status` | topics (in) | move_group | `std_msgs/String` · `sensor_msgs/JointState` · `std_msgs/String` |
| `moveit_status` · `moveit_state` · `moveit_arm` · `moveit_path` · `moveit_target_pose` | topics (out) | move_group | status text · state string · preview pose · TCP path · target |
| `trajectory_execution_event` | topic (in) | move_group | `std_msgs/String`, `"stop"`: cancels the goal being planned or run, whoever sent it, and ends `look_around` |
| `move_group/look_around` | service | move_group | `std_srvs/SetBool`: sweep the wrist camera around, only when a person calls it (not in MoveIt) |
| `move_group/scrub` | service | move_group | `std_msgs/String` (point index) → `std_msgs/Bool` |
| `move_group/query_planner_interface` | service | move_group | `moveit_msgs/QueryPlannerInterfaces`: the planners a goal can name in `planner_id` |
| `moveit_planner/list_plugins` · `moveit_planner/set_plugin` | service | moveit_planner | `std_msgs/String` → JSON in `std_msgs/String`: the planner of goals without `planner_id`, switched at run time |
| `arm/reset` | service | provided by the robot app (called by the viewer) | `srf_manipulation::ArmResetRequest` (`all` · joint name · `gripper`) → `ArmResetResponse` |
| `arm_servo/target` · `arm_servo/joint_target` | topics (in) | arm_servo | `std_msgs/String` (JSON `{"x","y","z","pitch"}`) · `sensor_msgs/JointState` |
| `arm_joint_command_servo` | topic (out) | arm_servo | `sensor_msgs/JointState` (to [srf-mux](https://github.com/dooboostore-robotics/srf-mux)'s `joint_state_mux`) |

Details, parameters and error codes: [docs/moveit/move_group.md](docs/moveit/move_group.md). Every message field: [docs/messages.md](docs/messages.md).

## Measured

Simulation on a laptop, 2026-12-24: 379 goals on a desk with 3–6 boxes and cans, seen by a wrist depth camera. **Not measured on a real robot yet.** Conditions and more rows: [planners › Measured](docs/moveit/planners.md#measured).

| | Reached | Touched an object / itself | Refused | Planning time, median |
|---|---|---|---|---|
| Default planner, no 3D map | 350 / 379 | 14 / 15 | 0 | 0.4 ms |
| `RRTConnectPlanner` with the 3D map, after looking around (65 arm poses), simulation settings | 326 / 379 | 0 / 0 | 53 | 254 ms |
| the same, with space nobody has seen blocked | 0 / 379 | 0 / 0 | 379 | — |

So the 3D map trades "touches sometimes" for "refuses sometimes", and avoids only what the camera has seen: space nobody has seen is passed (`unseen_space: free`, decided after this table; no row shows it). It is off by default (`read_esdf_world`).

## Getting started

Copy the blocks in order. They were run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines on 2026-12-15, before srf-tf became a dependency.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib, zstd and libsodium (for srf-engine). OpenCL is optional (`TrajOptPlanner` on the GPU).

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh) for CMake:

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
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

The library needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf), and its tests [srf-control](https://github.com/dooboostore-robotics/srf-control). Checkouts next to this repo (`../srf-engine`, `../srf-tf`, `../srf-control`, or `-DSRF_ENGINE_DIR` / `-DSRF_TF_DIR` / `-DSRF_CONTROL_DIR`) are used; what is missing the first configure downloads from GitHub, so it needs network access. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

`SRF_MANIPULATION_BUILD_TESTS` (default: on when this is the top-level project, otherwise the parent's `SRF_BUILD_TESTS`) turns the tests on or off.

### 4. Build

```bash
cmake --build build -j 4
```

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`srf_manipulation_tests`: move_group with its plugins, the URDF arm chain and its IK, arm servo, the wire codecs, the planning scene, `TrajOptPlanner`, arms of 5 – 7 joints).

### 6. Try it

```bash
SRF_TEST_FILTER=moveit_move_group ./build/srf_manipulation_tests
```

This brings up a whole arm in one process — a 4-joint URDF arm on mock hardware, a controller manager with the joint state broadcaster and trajectory controller, `MoveItPlannerNode`, `MoveItExecutorNode` and `MoveGroupNode` — and sends a `move_action` joint goal (executed until the mock joints get there) and a plan-only goal, the way an app does. You should see `[ OK ] moveit_move_group_action_with_plugins` and `all tests passed (1 ran)`. The same arm with a viewer panel runs in [srf-examples](https://github.com/dooboostore-robotics/srf-examples#getting-started).

### 7. Use it in your project

With CMake's FetchContent — nothing to clone by hand (srf-engine and srf-tf come along unless your project already has their targets):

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
git submodule add https://github.com/dooboostore-robotics/srf-tf.git libs/srf-tf
git submodule add https://github.com/dooboostore-robotics/srf-manipulation.git libs/srf-manipulation
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-tf)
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

`ArmServoNode` subscribes to `robot_description`, `joint_states` and the target topics. A tip target (`{"x","y","z","pitch"}` in `base_link`, pitch = downward angle in rad) goes through IK to a joint target (an arm without 4 joints needs the orientation of the tip instead of `pitch`: `"qx","qy","qz","qw"`); a joint target (`JointState`, by name or order) is used as is. When IK fails it keeps the previous target. Each joint follows within the speed and acceleration limits, and the gripper is published with its last **commanded** value (the measured one before any command). With no input for `input_timeout` it decelerates, stops and stops publishing. There is no collision or floor check. Empty `lower_limits` / `upper_limits` mean the `ArmChain` defaults for an arm of 4 joints, not the URDF values; any other arm takes the URDF's.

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

## Viewer plugins

Arm panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers, under `viz/`:

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin ids |
|---|---|---|---|
| Qt | `srf_manipulation::viz_qt` (`viz/qt/srf_manipulation_qt_plugins.hpp`) | `srf_manipulation::viz::register_qt_plugins(registry, options.plugins);` | `moveit` (tab and dock "MoveIt"), `manipulator` (dock "Manipulator") |
| Web | `srf_manipulation::viz_web` (`viz/web/srf_manipulation_web_plugins.hpp`) | `srf_manipulation::viz::register_web_plugins(registry, {"moveit", "manipulator"});` | `moveit`, `manipulator` |
| Terminal | `srf_manipulation::viz_tui` (`viz/tui/moveit_plugin.hpp`; model in `viz/core` = `srf_manipulation::viz_core`) | `registry.add("moveit", [] { return std::make_unique<srf_manipulation::viz::MoveitTuiPlugin>(); });` | `moveit` (target and settings · planner · named pose · plan only · execute · cancel · stop · look around) |

- `moveit`: drag the TCP target, plan, preview the trajectory with the slider, execute, cancel. In the web and in Qt the target is the handle of srf-viz (`srf-viz/tip_handle`, `srf_viz::qt::TipHandle`): the ball moves it, an arrow along one axis, a ring turns it (an arm of 4 joints has only the ring of its pitch), the two orange fingers open the gripper. It is planned when it is let go; when the window is left during a drag, nothing is. The planner box shows the planner the robot uses and switches it (`moveit_planner/list_plugins` · `set_plugin`), as the planner box of srf-nav does: goals carry no `planner_id`, so every goal that names none follows the choice, also those of a mission. A switch made on another screen shows up within a few seconds, and a refused one says why. When the planner reads the 3D map (`read_esdf_world`) a button starts `move_group/look_around` after asking whether the space around the arm is clear.
![The web moveit panel in the simulator: the TCP target dragged away from the arm, with the reachable space](docs/images/moveit-panel.png)

- `moveit` in the terminal: the tab `Arm planning` is the page. `e` target and settings (a form), `c` tool tip as the target, `p` planner, `s` named pose, `l` straight line, `m` plan only, `g` execute, `u` cancel, `x` stop, `w` look around (asks first, shown only when the planner reads the 3D map). The map shows the arm, the planned path and the target; the page's side view draws radius against height in the plane of the target. What the app's 3D map (`map_surface`) has in that plane is drawn in red. The `MoveIt` tabs of the web and the Qt viewer draw the 3D map and the live camera points around the arm, and their 3D views draw the target, the planned path and the planned arm.

- `manipulator`: joint sliders, gripper, speed, torque, poses, stop arm and Reset (AR) (`arm/reset` service). The web panel also has per-joint reset, motor current / temperature / errors, and recording of a hand-moved arm.

The web and Qt panels ask the robot for its pose names, and the web panels also for joint limits and the controllers to switch (`moveit_planner` and `moveit_executor` parameters). What an app has to say goes in `ManipulatorWebOptions`: the topic of the joint sliders, whether the robot has `arm/set_torque_joints` and an `ArmServoNode`, and button texts for the poses. The chosen controller and the switched displays stay in the page address (`controller`, `moveit`, `manipulator`). `configure()` attaches the gateway RPCs `moveit/send_goal`, `moveit/cancel`, `moveit/scrub`, `moveit/list_plugins`, `moveit/set_plugin`, `moveit/look_around`, `arm/set_torque`, `arm/set_torque_joints`, `arm/stop` and `arm/reset`; the beep while recording uses the app's `buzzer` RPC.

Each library is built only where its srf-viz target and `srf_manipulation::srf_manipulation` exist. The viewer apps are built inside the srf-viz build, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/srf-manipulation/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz)
target_link_libraries(my_viz_app PRIVATE srf_manipulation::viz_qt)   # or srf_manipulation::viz_web
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`. Examples: srf-examples' `default-ws/viz/qt` and `default-ws/viz/web`.

## Layout

```
include/srf_manipulation/   msgs.hpp · codecs.hpp · arm_chain.hpp · self_collision.hpp · nodes/ (move_group · moveit_planner · moveit_executor · arm_servo)
                            kinematics/ · planners/ · controllers/
src/                        implementation, mirroring include/srf_manipulation/
tests/                      srf_manipulation_tests: test_manipulation · test_moveit_codecs · test_planning_scene · test_self_collision · test_trajopt
viz/                        viewer plugins: core/ (screen-free model and text rules) tui/ qt/ web/ (TypeScript + SWC, built into artifacts/viz/web/srf_manipulation.js) · tests/ — see "Viewer plugins"
docs/                       architecture · messages
docs/moveit/                overview · move_group · kinematics · planners · controllers
```

## Documentation

| Document | Contents |
|---|---|
| [Architecture](docs/architecture.md) | Parts · threads · cancel and failure · the 3D map check · states |
| [Messages](docs/messages.md) | Every field with type and unit · which ones cross the network |
| [moveit overview](docs/moveit/README.md) | Components · big picture · one move_action step by step · choosing plugins · compared with ROS 2 MoveIt |
| [move_group](docs/moveit/move_group.md) | Interface (action, topics, services), parameters, example, caveats |
| [Kinematics](docs/moveit/kinematics.md) · [Planners](docs/moveit/planners.md) · [Controllers](docs/moveit/controllers.md) | Built-in plugins and writing your own |

## License

MIT — see [LICENSE](LICENSE).
