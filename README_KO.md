[English](README.md) · 한국어

# srf-manipulation

ROS 2 스타일 C++ 로보틱스 프레임워크인 [srf](https://github.com/dooboostore-robotics/srf)용 로봇 팔 planning과 제어입니다. 규모를 줄인 **MoveIt `move_group`**(IK → trajectory planning → JointTrajectoryController에서 실행), 다시 planning하지 않고 움직이는 목표를 따라가는 **arm servo**, 그리고 이 둘이 함께 쓰는 **URDF arm chain**(FK, IK, trajectory 시간 배분)이 들어 있습니다. OpenMANIPULATOR-X 같은 형태의 4축 팔을 대상으로 만들었습니다.

모든 것이 `srf_manipulation/` 아래 `srf_manipulation::srf_manipulation` 네임스페이스에 있습니다 — 경로가 곧 라이브러리이고 곧 네임스페이스입니다. 클래스, 메시지, action 이름은 일부러 MoveIt의 것을 그대로 씁니다. 메시지는 `srf_manipulation/msgs.hpp`에 있고, `srf_manipulation::register_codecs()`(`srf_manipulation/codecs.hpp`)는 `move_action`과 `arm/reset` wire codec을 srf-engine의 peer network에 등록합니다 — 이름과 바이트 배치가 분리 전과 같으므로, 예전 peer도 새 peer와 계속 통신합니다(`tests/test_moveit_codecs.cpp`가 바이트를 고정해 둡니다). `MoveGroupNode`과 뷰어 플러그인은 스스로 호출합니다. `move_action` goal이나 `arm/reset` 호출을 다른 프로세스로 보내기만 하는 프로세스(예: 웹 gateway)에서는 직접 호출하세요. 실행은 srf-control의 [controller manager](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md)(JointTrajectoryController, JointStateBroadcaster)를 거칩니다.

## Node와 구성 요소

| 클래스 | 기본 이름 | 하는 일 | 문서 |
|---|---|---|---|
| `srf_manipulation::MoveGroupNode` | `move_group` | `move_action`: 툴 끝 pose, joint goal 또는 이름 붙은 pose → plan → execute; 뷰어용 topic(`moveit_*`)과 `scrub` 미리보기 service | [move_group.md](docs/moveit/move_group.md) |
| `srf_manipulation::MoveItPlannerNode` | `moveit_planner` | `moveit/plan`: (goal, 시작 joint) → joint trajectory, kinematics와 planner 플러그인을 거침 | [moveit 개요](docs/moveit/README.md) |
| `srf_manipulation::MoveItExecutorNode` | `moveit_executor` | `moveit/execute`: 완성된 trajectory를 controller-manager 플러그인을 통해 trajectory controller로 보냄 | [controllers.md](docs/moveit/controllers.md) |
| Kinematics 플러그인 | — | `MoveItKinematicsPlugin`; 내장: `srf_moveit/ArmChainKinematics`(URDF chain, IK/FK) | [kinematics.md](docs/moveit/kinematics.md) |
| Planner 플러그인 | — | `MoveItPlannerPlugin`; 내장: `srf_moveit/CartesianPlanner`(직선, 실패 시 joint 공간으로 대체), `srf_moveit/JointSpacePlanner`, `srf_moveit/RRTConnectPlanner`(3D 지도의 물체를 돌아간다) | [planners.md](docs/moveit/planners.md) |
| Controller-manager 플러그인 | — | `MoveItControllerManagerPlugin`; 내장: `srf_moveit/SimpleControllerManager`(FollowJointTrajectory) | [controllers.md](docs/moveit/controllers.md) |
| `srf_manipulation::ArmServoNode` | `arm_servo` | MoveIt Servo 방식: 바뀌는 툴 끝 또는 joint 목표를 속도·가속도 제한 안에서 100 Hz로 따라감; 입력이 끊기면 publish를 멈춤 | [`arm_servo_node.hpp`](include/srf_manipulation/nodes/arm_servo_node.hpp) |
| `srf_manipulation::ArmChain` | (struct) | URDF에서 뽑아낸 팔의 link와 joint: FK, IK, joint 공간 및 Cartesian trajectory 시간 배분 | [`arm_chain.hpp`](include/srf_manipulation/arm_chain.hpp) |

## Action, topic, service

| 이름 | 종류 | Node | 메시지 |
|---|---|---|---|
| `move_action` | action | move_group | `moveit_msgs/MoveGroup` (`srf_manipulation::MoveGroupGoal` …) |
| `moveit/plan` | action | moveit_planner | `srf_manipulation::PlanGoal` … |
| `moveit/execute` | action | moveit_executor | `srf_manipulation::ExecuteGoal` … |
| `robot_description` · `joint_states` · `arm_status` | topic (입력) | move_group | `std_msgs/String` · `sensor_msgs/JointState` · `std_msgs/String` |
| `moveit_status` · `moveit_state` · `moveit_arm` · `moveit_path` · `moveit_target_pose` · `arm_stop` | topic (출력) | move_group | 상태 텍스트 · 상태 문자열 · 미리보기 pose · TCP 경로 · 목표 · 비상 정지 |
| `move_group/look_around` | service | move_group | `std_srvs/SetBool`: 손목 카메라로 둘레를 훑는다. 사람이 부를 때만 돈다 (MoveIt 에는 없다) |
| `move_group/scrub` | service | move_group | `std_msgs/String` (점 인덱스) → `std_msgs/Bool` |
| `arm/reset` | service | 로봇 앱이 제공 (뷰어가 호출) | `srf_manipulation::ArmResetRequest` (`all` · joint 이름 · `gripper`) → `ArmResetResponse` |
| `arm_servo/target` · `arm_servo/joint_target` | topic (입력) | arm_servo | `std_msgs/String` (JSON `{"x","y","z","pitch"}`) · `sensor_msgs/JointState` |
| `arm_joint_command_servo` | topic (출력) | arm_servo | `sensor_msgs/JointState` ([srf-mux](https://github.com/dooboostore-robotics/srf-mux)의 `joint_state_mux`로) |

자세한 내용, parameter, 오류 코드: [docs/moveit/move_group.md](docs/moveit/move_group.md).

## 시작하기

블록을 순서대로 복사하세요. 각 블록은 macOS와 깨끗한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 보았습니다.

### 1. 사전 준비

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd(srf-engine용) — 그 외에는 없습니다.

**macOS** — Xcode Command Line Tools(컴파일러, git, zlib)와 CMake용 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev
```

macOS에서는 Apple Clang 21(Xcode 27) + CMake 3.28, GCC 13 + CMake 3.28(Ubuntu 24.04), GCC 15 + CMake 4.2(Ubuntu 26.04)로 테스트했습니다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/srf-manipulation.git && cd srf-manipulation
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

이 라이브러리에는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine)이 필요합니다. 이 저장소 옆에 체크아웃이 있으면(`../srf-engine` 또는 `-DSRF_ENGINE_DIR=/path`) 그것을 쓰고, 없으면 첫 configure 때 GitHub에서 내려받으므로(`-DSRF_ENGINE_GIT_TAG=main`) 네트워크가 필요합니다. 빌드를 빠르게 하려면 `-G Ninja`를 붙이세요(`brew install ninja` / `sudo apt install ninja-build`).

`SRF_MANIPULATION_BUILD_TESTS`(기본값: 이 저장소가 최상위 프로젝트이면 on, 아니면 상위 프로젝트의 `SRF_BUILD_TESTS`)로 테스트를 켜고 끕니다.

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1`이 보여야 합니다(`srf_manipulation_tests`: 플러그인을 붙인 move_group, URDF arm chain과 그 IK, arm servo, wire codec).

### 6. 실행해 보기

```bash
SRF_TEST_FILTER=moveit_move_group ./build/srf_manipulation_tests
```

프로세스 하나에 팔 전체를 띄웁니다 — mock 하드웨어 위의 4-joint URDF 팔, joint state broadcaster와 trajectory controller를 가진 controller manager, `MoveItPlannerNode`, `MoveItExecutorNode`, `MoveGroupNode` — 그리고 앱이 하듯이 `move_action` joint goal(mock joint가 목표에 닿을 때까지 실행)과 plan만 하는 goal을 보냅니다. `[ OK ] moveit_move_group_action_with_plugins`와 `all tests passed (1 ran)`이 보여야 합니다. 같은 팔을 뷰어 패널과 함께 돌리는 예는 [srf-examples](https://github.com/dooboostore-robotics/srf-examples#getting-started)에 있습니다.

### 7. 내 프로젝트에서 쓰기

CMake의 FetchContent를 쓰면 직접 clone할 것이 없습니다(프로젝트에 이미 `srf_engine::srf_engine`이 없으면 srf-engine도 함께 받아집니다):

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

또는 `libs/` 아래에 git submodule로 두는 방법도 있습니다([srf-examples](https://github.com/dooboostore-robotics/srf-examples)가 이렇게 합니다). 엔진을 먼저 추가하세요:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-manipulation.git libs/srf-manipulation
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-manipulation)
target_link_libraries(my_robot PRIVATE srf_manipulation::srf_manipulation)
```

`GIT_TAG main`은 최신 커밋을 따라갑니다. 빌드를 재현 가능하게 하려면 커밋 해시로 고정하세요. 예제 코드는 다음 절에 있습니다.

### 8. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake가 너무 오래되었습니다(Ubuntu 22.04에는 3.22가 들어 있습니다). [Kitware의 APT 저장소](https://apt.kitware.com/)나 `pip install cmake`로 새 버전을 설치하세요.
- **첫 configure가 `srf_engine`에서 멈추거나 실패함** — GitHub에서 srf-engine을 clone하는 중입니다. 네트워크/프록시를 확인하거나, 이 저장소 옆에 직접 clone한 뒤(`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) 다시 configure하세요.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 새 빌드 디렉터리로 configure하거나 `build/`를 지우세요.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile generator에서 숫자 없는 `-j`는 모든 컴파일 작업을 한꺼번에 시작합니다. 그래서 여기 빌드 명령은 `-j 4`를 씁니다. 코어와 RAM이 더 많다면(작업당 약 1 GB) 숫자를 올리거나, 알아서 적당한 숫자를 고르는 `-G Ninja`로 configure하세요.

## srf 프로젝트에서 쓰기

[시작하기 › 7](#7-내-프로젝트에서-쓰기)처럼 라이브러리를 빌드에 추가한 다음 node를 만드세요:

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
srf_manipulation::MoveGroupNode move_group(context, "move_group", arm);   // 이제 move_action goal을 보내면 됩니다
```

같은 `Context`에 `robot_description`을 publish하는 node(예: `robot_state_publisher`)와, trajectory controller와 joint state broadcaster가 활성화된 controller manager가 있어야 합니다. goal 예제는 [docs/moveit/move_group.md › Example](docs/moveit/move_group.md#example)에 있습니다.

## Arm servo

`ArmServoNode` 는 `robot_description`, `joint_states`, 목표 topic 을 구독합니다. 끝점 목표(`{"x","y","z","pitch"}`, `base_link` 기준, pitch 는 아래 방향 rad)는 IK 로 joint 목표가 되고, joint 목표(`JointState`, 이름 또는 순서)는 그대로 씁니다. IK 가 실패하면 하던 목표를 지킵니다. joint 마다 속도 · 가속 한계 안에서 따라가며, 그리퍼는 마지막 **명령** 값(명령을 아직 못 봤으면 잰 값)을 함께 냅니다. `input_timeout` 동안 입력이 없으면 감속해 선 뒤 publish 를 멈춥니다. 충돌 · 바닥 높이 검사는 없습니다. `lower_limits` / `upper_limits` 가 비어 있으면 URDF 값이 아니라 `ArmChain` 기본값을 씁니다.

| Parameter | 기본값 | |
|---|---|---|
| `base_link` / `tip_link` | `base_link` / `end_effector_link` | 읽기 전용 |
| `joint_names` | `[joint1, joint2, joint3, joint4]` | 읽기 전용 |
| `gripper_joint` | `gripper_left_joint` | |
| `lower_limits` / `upper_limits` | `[]` | 실행 중 변경 |
| `max_joint_speed` / `max_joint_accel` | `1.0` rad/s / `4.0` rad/s² | 실행 중 변경 |
| `frequency` | `100.0` Hz | 실행 중 변경 |
| `input_timeout` | `0.5` s | 실행 중 변경 |
| `target_topic` / `joint_target_topic` | `arm_servo/target` / `arm_servo/joint_target` | 읽기 전용 |
| `joint_states_topic` | `joint_states` | 읽기 전용 |
| `gripper_command_topic` | `arm_joint_command` | 읽기 전용 |
| `command_topic` | `arm_joint_command_servo` | |
| `enable_command` | `true` | 실행 중에 바꿀 수 있다: 명령을 낸다. 다시 켜면 그때 잰 자세에서 시작한다 |

`move_group`, `moveit_planner`, `moveit_executor` 의 parameter(이름 붙은 pose `pose_names` · `poses.<이름>` 포함)는 [move_group.md](docs/moveit/move_group.md#parameters) 에 있습니다.

## 뷰어 플러그인

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) Qt 뷰어용 manipulator 패널이며, `viz/` 아래에 있습니다: joint 슬라이더, 그리퍼, 속도, Torque ON/OFF, STOW / HOME / E-STOP(`move_action` 프리셋), Reset (AR)(`arm/reset` 서비스를 호출).

| 뷰어 | 라이브러리 (`viz/`) | 뷰어의 main에서 등록 | 플러그인 id |
|---|---|---|---|
| Qt | `srf_manipulation::viz_qt` (`viz/qt/manipulator_plugin.hpp`) | `srf_manipulation::viz::register_qt_plugin(registry);` | `manipulator` (dock "Manipulator") |

`srf_viz::qt`와 `srf_manipulation::srf_manipulation`이 있는 곳에서만 빌드됩니다. 뷰어 앱은 srf-viz 빌드 안에서 빌드되므로, 앱 뷰어가 직접 `viz/`를 추가합니다 — 여러 번 추가해도 안전합니다:

```cmake
add_subdirectory(<path>/srf-manipulation/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz)
target_link_libraries(my_viz_app PRIVATE srf_manipulation::viz_qt)
```

이 저장소의 `CMakeLists.txt`도 `add_subdirectory(viz)`로 끝납니다. 예: srf-examples의 `default-ws/viz/qt`.

## 디렉터리 구성

```
include/srf_manipulation/   msgs.hpp · codecs.hpp · arm_chain.hpp · nodes/ (move_group · moveit_planner · moveit_executor · arm_servo)
                            kinematics/ · planners/ · controllers/
src/                        implementation, mirroring include/srf_manipulation/
tests/                      srf_manipulation_tests: test_manipulation.cpp · test_moveit_codecs.cpp
viz/                        viewer plugin: qt/ — see "Viewer plugin"
docs/moveit/                overview · move_group · kinematics · planners · controllers
```

## 문서

| 문서 | 내용 |
|---|---|
| [moveit 개요](docs/moveit/README.md) | 구성 요소 · 전체 그림 · move_action 하나를 단계별로 · 플러그인 고르기 · ROS 2 MoveIt과 비교 |
| [move_group](docs/moveit/move_group.md) | 인터페이스(action, topic, service), parameter, 예제, 주의할 점 |
| [Kinematics](docs/moveit/kinematics.md) · [Planner](docs/moveit/planners.md) · [Controller](docs/moveit/controllers.md) | 내장 플러그인과 직접 만들기 |

## 라이선스

MIT — [LICENSE](LICENSE)를 보세요.
