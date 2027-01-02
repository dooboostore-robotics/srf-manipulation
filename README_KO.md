[English](README.md) · 한국어

# srf-manipulation

**손이 갈 곳만 알려 준다.** 로봇 팔의 계획과 제어를 MoveIt과 같은 이름으로, C++로 만들었다. 관절 수는 정해져 있지 않다: OpenMANIPULATOR-X 같은 4개, 5개, 6개, 7개. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-manipulation).

![위에서 본 로봇 팔, 손의 목표, 손이 닿는 자리](docs/images/front/hero.jpg)

*로봇 팔, 손의 목표, 손이 닿는 자리(파란 상자)를 웹 뷰어로 본 것. 시뮬레이션.*

| 자리에서 동작까지 | 물건을 돌아서 | 움직이는 목표를 따라 |
|---|---|---|
| 위치와 각도를 주면 관절 각도를 찾고, 동작을 계획하고, 움직인다. | 3D 지도가 있으면 장애물을 돌아가는 planner를 쓸 수 있다. 기본은 꺼짐이고, 언제 거절하는지는 [잰 값](#잰-값)에 있다. | `arm_servo`가 움직이는 목표를 1초에 100번, 속도 제한 안에서 따라간다. |

## 해 보기: 한 점에 손 뻗기

손이 앞으로 20 cm, 왼쪽으로 5 cm, 위로 10 cm인 자리에 가야 한다. 답은 관절 각도 넷과 거기까지 가는 동작이다.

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

[내 프로젝트에서 쓰기](#7-내-프로젝트에서-쓰기)의 `CMakeLists.txt`로 빌드하고 팔의 설명 파일을 준다. 예: [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator)의 `data/robots/robotis/open_manipulator_x_description/urdf/open_manipulator_x.urdf`. 계산만 하고, 팔은 움직이지 않는다.

## 무엇이 들어 있나

ROS 2 스타일 C++ 로보틱스 프레임워크인 [srf](https://github.com/dooboostore-robotics/srf)용 로봇 팔 planning과 제어다. 규모를 줄인 **MoveIt `move_group`**(IK → trajectory planning → JointTrajectoryController에서 실행), 다시 planning하지 않고 움직이는 목표를 따라가는 **arm servo**, 그리고 이 둘이 함께 쓰는 **URDF arm chain**(FK, IK, trajectory 시간 배분)이 들어 있다.

### 관절이 몇 개든

관절은 `joint_names` 에 적은 것이고, 한계는 URDF 의 것이다. 목표 pose 의 뜻은 팔이 할 수 있는 만큼이다:

| 관절 수 | 손끝이 맞추는 것 | IK |
|---|---|---|
| 6, 7, 그 이상 | 위치와 방향 | 수치 (감쇠 최소 제곱), 지금 자세 가까이에서 시작 |
| 5 | 위치와 손끝의 +x 가 보는 쪽. 그 축으로 도는 각은 팔이 정한다 | 같다 |
| 4 | 위치와 아래로 숙인 각(pitch). 좌우 방향은 위치가 정한다 | OpenMANIPULATOR-X 모양이면 식으로, 아니면 수치로 |

팔이 둘이면 그룹도 둘이다: 팔마다 노드를 한 벌씩, 이름을 따로 준다. 뷰어(웹 · Qt · 터미널)의 `moveit` 패널은 관절이 4 개가 아닌 팔이면 roll 과 yaw 도 고르게 한다. 닿는 공간 그림과 `manipulator` 패널은 4 관절만 된다. 5 · 6 · 7 관절은 시험용으로 지어낸 팔로 확인했고, 진짜 팔에서는 아직이다.

모든 것이 `srf_manipulation/` 아래 `srf_manipulation` 네임스페이스에 있다 (CMake 타깃 `srf_manipulation::srf_manipulation`) — 경로가 곧 라이브러리이고 곧 네임스페이스다. 클래스, 메시지, 액션 이름은 일부러 MoveIt의 것을 그대로 쓴다. 메시지는 `srf_manipulation/msgs.hpp`에 있고, `srf_manipulation::register_codecs()`(`srf_manipulation/codecs.hpp`)는 `move_action`, `arm/reset`, `query_planner_interface`의 wire codec을 srf-engine의 peer network에 등록한다(`tests/test_moveit_codecs.cpp`가 바이트를 고정해 둔다. goal에는 버전이 없으니, 바뀌면 보내고 받는 앱을 모두 다시 빌드해야 한다). `MoveGroupNode`과 뷰어 플러그인은 스스로 호출한다. `move_action` goal이나 `arm/reset` 호출을 다른 프로세스로 보내기만 하는 프로세스(예: 웹 gateway)에서는 직접 호출한다. 실행은 srf-control의 [controller manager](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md)(JointTrajectoryControllerNode, JointStateBroadcasterNode)를 거친다.

## 흐름

```mermaid
flowchart LR
  A["앱 · 뷰어"] -- "move_action" --> M["move_group"]
  M --> P["moveit_planner<br/>IK · 길 찾기"]
  M --> E["moveit_executor"]
  E --> C["궤적 제어기<br/>srf-control"]
  C --> R["팔"]
  D["3D 지도<br/>켤 때만"] -.-> P
  A -- "움직이는 목표" --> S["arm_servo"]
  S -- "srf-mux 를 거쳐" --> R
```

짜임 · 스레드 · 취소와 실패: [architecture](docs/architecture_KO.md). 메시지의 모든 칸: [messages](docs/messages_KO.md). 잰 값: [planners](docs/moveit/planners_KO.md#잰-값).

## 노드와 구성 요소

| 클래스 | 기본 이름 | 하는 일 | 문서 |
|---|---|---|---|
| `srf_manipulation::MoveGroupNode` | `move_group` | `move_action`: 툴 끝 pose, joint goal 또는 이름 붙은 pose → plan → execute; 뷰어용 토픽(`moveit_*`), `scrub` 미리보기와 `look_around` 서비스 | [move_group.md](docs/moveit/move_group_KO.md) |
| `srf_manipulation::MoveItPlannerNode` | `moveit_planner` | `moveit/plan`: (goal, 시작 joint) → joint trajectory, kinematics와 planner 플러그인을 거침 | [moveit 개요](docs/moveit/README_KO.md) |
| `srf_manipulation::MoveItExecutorNode` | `moveit_executor` | `moveit/execute`: 완성된 trajectory를 controller-manager 플러그인을 통해 trajectory controller로 보냄 | [controllers.md](docs/moveit/controllers_KO.md) |
| Kinematics 플러그인 | — | `MoveItKinematicsPlugin`; 내장: `srf_moveit/ArmChainKinematics`(URDF chain, IK/FK) | [kinematics.md](docs/moveit/kinematics_KO.md) |
| Planner 플러그인 | — | `MoveItPlannerPlugin`; 내장: `srf_moveit/CartesianPlanner`(직선, 실패 시 joint 공간으로 대체), `srf_moveit/JointSpacePlanner`, `srf_moveit/RRTConnectPlanner`(3D 지도의 물체를 돌아간다), `srf_moveit/TrajOptPlanner`(같은 일을 매끈하게 최적화한 길로; 새로 넣음) | [planners.md](docs/moveit/planners_KO.md) |
| Controller-manager 플러그인 | — | `MoveItControllerManagerPlugin`; 내장: `srf_moveit/SimpleControllerManager`(FollowJointTrajectory) | [controllers.md](docs/moveit/controllers_KO.md) |
| `srf_manipulation::ArmServoNode` | `arm_servo` | MoveIt Servo 방식: 바뀌는 툴 끝 또는 joint 목표를 속도·가속도 제한 안에서 100 Hz로 따라감; 입력이 끊기면 publish를 멈춤 | [`arm_servo_node.hpp`](include/srf_manipulation/nodes/arm_servo_node.hpp) |
| `srf_manipulation::ArmChain` | (struct) | URDF에서 뽑아낸 팔의 link와 joint: FK, IK, `nearest()` (닿지 않는 자세라도 가장 가까운 데까지, 손으로 끌 때), joint 공간 및 Cartesian trajectory 시간 배분 | [`arm_chain.hpp`](include/srf_manipulation/arm_chain.hpp) |

## 액션, 토픽, 서비스

| 이름 | 종류 | 노드 | 메시지 |
|---|---|---|---|
| `move_action` | 액션 | move_group | `moveit_msgs/MoveGroup` (`srf_manipulation::MoveGroupGoal` …) |
| `moveit/plan` | 액션 | moveit_planner | `srf_manipulation::PlanGoal` … |
| `moveit/execute` | 액션 | moveit_executor | `srf_manipulation::ExecuteGoal` … |
| `robot_description` · `joint_states` · `arm_status` | 토픽 (입력) | move_group | `std_msgs/String` · `sensor_msgs/JointState` · `std_msgs/String` |
| `moveit_status` · `moveit_state` · `moveit_arm` · `moveit_path` · `moveit_target_pose` | 토픽 (출력) | move_group | 상태 텍스트 · 상태 문자열 · 미리보기 pose · TCP 경로 · 목표 |
| `trajectory_execution_event` | 토픽 (입력) | move_group | `std_msgs/String`, `"stop"`: 누가 보낸 goal 이든, 계획 중이든 움직이는 중이든 취소하고 `look_around` 도 끝낸다 |
| `move_group/look_around` | 서비스 | move_group | `std_srvs/SetBool`: 손목 카메라로 둘레를 훑는다. 사람이 부를 때만 돈다 (MoveIt 에는 없다) |
| `move_group/scrub` | 서비스 | move_group | `std_msgs/String` (점 인덱스) → `std_msgs/Bool` |
| `move_group/query_planner_interface` | 서비스 | move_group | `moveit_msgs/QueryPlannerInterfaces`: goal 의 `planner_id` 로 고를 수 있는 planner 목록 |
| `moveit_planner/list_plugins` · `moveit_planner/set_plugin` | 서비스 | moveit_planner | `std_msgs/String` → JSON 이 든 `std_msgs/String`: `planner_id` 를 비운 goal 이 쓰는 planner 를 실행 중에 바꾼다 |
| `arm/reset` | 서비스 | 로봇 앱이 제공 (뷰어가 호출) | `srf_manipulation::ArmResetRequest` (`all` · joint 이름 · `gripper`) → `ArmResetResponse` |
| `arm_servo/target` · `arm_servo/joint_target` | 토픽 (입력) | arm_servo | `std_msgs/String` (JSON `{"x","y","z","pitch"}`) · `sensor_msgs/JointState` |
| `arm_joint_command_servo` | 토픽 (출력) | arm_servo | `sensor_msgs/JointState` ([srf-mux](https://github.com/dooboostore-robotics/srf-mux)의 `joint_state_mux`로) |

자세한 내용, 파라미터, 오류 코드: [docs/moveit/move_group.md](docs/moveit/move_group_KO.md). 메시지의 모든 칸: [docs/messages.md](docs/messages_KO.md).

## 잰 값

노트북의 시뮬레이션, 2026-12-24: 상자 · 캔 3–6 개가 놓인 책상 위 목표 379 개를 손목 깊이 카메라로 보고 풀었다. **진짜 로봇에서는 아직 안 쟀다.** 조건과 나머지 줄: [planners › Measured](docs/moveit/planners_KO.md#잰-값).

| | 닿지 않고 도착 | 물체 / 제 몸에 닿음 | 거절 | 계획 시간, 중앙 |
|---|---|---|---|---|
| 기본 planner, 3D 지도 없이 | 350 / 379 | 14 / 15 | 0 | 0.4 ms |
| `RRTConnectPlanner` + 3D 지도, 둘러본 뒤 (팔 자세 65 개), 시뮬 설정 | 326 / 379 | 0 / 0 | 53 | 254 ms |
| 못 본 곳을 막힘으로 두면 | 0 / 379 | 0 / 0 | 379 | — |

즉 3D 지도는 "가끔 닿는다" 를 "가끔 거절한다" 로 바꾼다. 못 본 곳은 기본으로 지나가므로 (`unseen_space: free`, 이 표 뒤에 정했고 위의 줄에는 없다) 카메라가 본 물체만 피한다. 지도는 기본으로 꺼져 있다 (`read_esdf_world`).

## 시작하기

블록을 순서대로 복사한다. 2026-12-15 에 macOS와 깨끗한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 보았다 (srf-tf 가 필요해지기 전이다).

### 1. 사전 준비

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd · libsodium(srf-engine용). OpenCL 은 있으면 쓴다 (`TrajOptPlanner` 를 GPU 로).

**macOS** — Xcode Command Line Tools(컴파일러, git, zlib)와 CMake용 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

macOS에서는 Apple Clang 21(Xcode 27) + CMake 3.28, GCC 13 + CMake 3.28(Ubuntu 24.04), GCC 15 + CMake 4.2(Ubuntu 26.04)로 테스트했다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/srf-manipulation.git && cd srf-manipulation
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

이 라이브러리에는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine)과 [srf-tf](https://github.com/dooboostore-robotics/srf-tf)가, 테스트에는 [srf-control](https://github.com/dooboostore-robotics/srf-control)이 필요하다. 이 저장소 옆에 체크아웃이 있으면(`../srf-engine`, `../srf-tf`, `../srf-control` 또는 `-DSRF_ENGINE_DIR` / `-DSRF_TF_DIR` / `-DSRF_CONTROL_DIR`) 그것을 쓰고, 없는 것은 첫 configure 때 GitHub에서 내려받으므로 네트워크가 필요하다. 빌드를 빠르게 하려면 `-G Ninja`를 붙인다(`brew install ninja` / `sudo apt install ninja-build`).

`SRF_MANIPULATION_BUILD_TESTS`(기본값: 이 저장소가 최상위 프로젝트이면 on, 아니면 상위 프로젝트의 `SRF_BUILD_TESTS`)로 테스트를 켜고 끈다.

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1`이 보여야 한다(`srf_manipulation_tests`: 플러그인을 붙인 move_group, URDF arm chain과 그 IK, arm servo, wire codec, planning scene, `TrajOptPlanner`, 관절 5 – 7 개인 팔).

### 6. 실행해 보기

```bash
SRF_TEST_FILTER=moveit_move_group ./build/srf_manipulation_tests
```

프로세스 하나에 팔 전체를 띄운다 — mock 하드웨어 위의 4-joint URDF 팔, joint state broadcaster와 trajectory controller를 가진 controller manager, `MoveItPlannerNode`, `MoveItExecutorNode`, `MoveGroupNode` — 그리고 앱이 하듯이 `move_action` joint goal(mock joint가 목표에 닿을 때까지 실행)과 plan만 하는 goal을 보낸다. `[ OK ] moveit_move_group_action_with_plugins`와 `all tests passed (1 ran)`이 보여야 한다. 같은 팔을 뷰어 패널과 함께 돌리는 예는 [srf-examples](https://github.com/dooboostore-robotics/srf-examples/blob/main/README_KO.md#시작하기)에 있다.

### 7. 내 프로젝트에서 쓰기

CMake의 FetchContent를 쓰면 직접 clone할 것이 없다(프로젝트에 이미 그 타깃이 없으면 srf-engine 과 srf-tf 도 함께 받아진다):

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

또는 `libs/` 아래에 git submodule로 두는 방법도 있다([srf-examples](https://github.com/dooboostore-robotics/srf-examples)가 이렇게 한다). 엔진을 먼저 추가한다:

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

`GIT_TAG main`은 최신 커밋을 따라간다. 빌드를 재현 가능하게 하려면 커밋 해시로 고정한다. 예제 코드는 다음 절에 있다.

### 8. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake가 너무 오래되었다(Ubuntu 22.04에는 3.22가 들어 있다). [Kitware의 APT 저장소](https://apt.kitware.com/)나 `pip install cmake`로 새 버전을 설치한다.
- **첫 configure가 `srf_engine`에서 멈추거나 실패함** — GitHub에서 srf-engine을 clone하는 중이다. 네트워크/프록시를 확인하거나, 이 저장소 옆에 직접 clone한 뒤(`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) 다시 configure한다.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 새 빌드 디렉터리로 configure하거나 `build/`를 지운다.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile generator에서 숫자 없는 `-j`는 모든 컴파일 작업을 한꺼번에 시작한다. 그래서 여기 빌드 명령은 `-j 4`를 쓴다. 코어와 RAM이 더 많다면(작업당 약 1 GB) 숫자를 올리거나, 알아서 적당한 숫자를 고르는 `-G Ninja`로 configure한다.

## srf 프로젝트에서 쓰기

[시작하기 › 7](#7-내-프로젝트에서-쓰기)처럼 라이브러리를 빌드에 추가한 다음 노드를 만든다:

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
srf_manipulation::MoveGroupNode move_group(context, "move_group", arm);   // 이제 move_action goal을 보내면 된다
```

같은 `Context`에 `robot_description`을 내는 노드(예: `robot_state_publisher`)와, trajectory controller와 joint state broadcaster가 활성화된 controller manager가 있어야 한다. goal 예제는 [docs/moveit/move_group.md › Example](docs/moveit/move_group_KO.md#예제)에 있다.

## Arm servo

`ArmServoNode` 는 `robot_description`, `joint_states`, 목표 토픽을 구독한다. 끝점 목표(`{"x","y","z","pitch"}`, `base_link` 기준, pitch 는 아래 방향 rad)는 IK 로 joint 목표가 되고(관절이 4 개가 아닌 팔은 `pitch` 대신 손끝의 방향 `"qx","qy","qz","qw"` 를 준다), joint 목표(`JointState`, 이름 또는 순서)는 그대로 쓴다. IK 가 실패하면 하던 목표를 지킨다. joint 마다 속도 · 가속 한계 안에서 따라가며, 그리퍼는 마지막 **명령** 값(명령을 아직 못 봤으면 잰 값)을 함께 낸다. `input_timeout` 동안 입력이 없으면 감속해 선 뒤 publish 를 멈춘다. 충돌 · 바닥 높이 검사는 없다. `lower_limits` / `upper_limits` 가 비어 있으면 4 관절 팔은 URDF 값이 아니라 `ArmChain` 기본값을, 다른 팔은 URDF 값을 쓴다.

| 파라미터 | 기본값 | |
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

`move_group`, `moveit_planner`, `moveit_executor` 의 파라미터(이름 붙은 pose `pose_names` · `poses.<이름>` 포함)는 [move_group.md](docs/moveit/move_group_KO.md#파라미터) 에 있다.

## 뷰어 플러그인

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) 뷰어용 팔 패널이며, `viz/` 아래에 있다:

| 뷰어 | 라이브러리 (`viz/`) | 뷰어의 main에서 등록 | 플러그인 id |
|---|---|---|---|
| Qt | `srf_manipulation::viz_qt` (`viz/qt/srf_manipulation_qt_plugins.hpp`) | `srf_manipulation::viz::register_qt_plugins(registry, options.plugins);` | `moveit` (탭 · dock "MoveIt"), `manipulator` (dock "Manipulator") |
| 웹 | `srf_manipulation::viz_web` (`viz/web/srf_manipulation_web_plugins.hpp`) | `srf_manipulation::viz::register_web_plugins(registry, {"moveit", "manipulator"});` | `moveit`, `manipulator` |
| 터미널 | `srf_manipulation::viz_tui` (`viz/tui/moveit_plugin.hpp`; 모델은 `viz/core` = `srf_manipulation::viz_core`) | `registry.add("moveit", [] { return std::make_unique<srf_manipulation::viz::MoveitTuiPlugin>(); });` | `moveit` (목표 · 설정 · 플래너 · 이름 붙은 자세 · 계획만 · 실행 · 취소 · 정지 · 둘러보기) |

- `moveit`: TCP 목표를 끌고, 계획하고, 막대로 미리 보고, 실행 · 취소한다. 웹과 Qt 에서 목표는 srf-viz 의 손잡이 (`srf-viz/tip_handle`, `srf_viz::qt::TipHandle`) 다: 공은 옮기고, 화살표는 한 축으로만 옮기고, 고리는 돌리고 (관절 4개 팔은 숙임 고리 하나뿐), 주황 손가락 둘은 그리퍼를 벌린다. 놓을 때 계획하고, 끌다가 창을 떠나면 계획하지 않는다. 플래너 상자는 로봇이 지금 쓰는 플래너를 보이고, 고르면 바꾼다 (`moveit_planner/list_plugins` · `set_plugin`). srf-nav 의 경로 계획기 상자와 같다: 화면의 goal 은 `planner_id` 를 적지 않으므로, 미션이 보낸 것까지 플래너를 안 적은 모든 goal 이 고른 것을 따른다. 다른 화면에서 바꾼 것도 몇 초 안에 보이고, 안 되면 까닭을 보인다. 3D 지도를 읽는 플래너 (`read_esdf_world`) 면 `move_group/look_around` 를 시작하는 단추가 보이고, 둘레를 비웠는지 먼저 묻는다.
![시뮬레이터에서 본 웹 moveit 패널: 팔에서 떼어 끌어 둔 TCP 목표와 닿는 공간](docs/images/moveit-panel.png)

- `moveit` 터미널: `팔 계획` 탭이 그 화면이다. `e` 목표 · 설정 (폼), `c` 손끝을 목표로, `p` 플래너, `s` 이름 붙은 자세, `l` 직선, `m` 계획만, `g` 실행, `u` 취소, `x` 정지, `w` 둘러보기 (먼저 묻는다, 3D 지도를 읽는 플래너일 때만 보인다). 지도에는 팔 · 계획 경로 · 목표가 보이고, 화면의 옆면은 목표가 있는 평면에서 반지름 대 높이를 그린다. 그 평면에 걸리는 3D 지도(`map_surface`)는 빨강으로 그린다. 웹과 Qt의 `MoveIt` 탭에는 팔 둘레의 3D 지도와 지금 카메라 점이, 3D 화면에는 목표 · 계획 경로 · 계획한 팔이 함께 보인다.

- `manipulator`: joint 슬라이더, 그리퍼, 속도, 토크, 자세, 팔 멈추기, Reset (AR) (`arm/reset` 서비스). 웹에는 관절마다 reset, 모터 전류 · 온도 · 에러, 손으로 움직인 팔 녹화도 있다.

웹과 Qt 패널은 자세 이름을, 웹 패널은 관절 한계 · 바꿀 컨트롤러도 로봇에게 묻는다 (`moveit_planner` · `moveit_executor` 의 파라미터). App 이 말해 줄 것은 `ManipulatorWebOptions` 에 있다: 슬라이더가 나갈 토픽, 로봇에 `arm/set_torque_joints` 와 `ArmServoNode` 가 있는지, 자세 단추의 글. 고른 컨트롤러와 켠 표시는 주소에 남는다 (`controller` · `moveit` · `manipulator`). `configure()` 가 게이트웨이 RPC `moveit/send_goal` · `moveit/cancel` · `moveit/scrub` · `moveit/list_plugins` · `moveit/set_plugin` · `moveit/look_around` · `arm/set_torque` · `arm/set_torque_joints` · `arm/stop` · `arm/reset` 을 붙인다. 녹화할 때 나는 소리는 App 의 `buzzer` RPC 를 쓴다.

각 라이브러리는 그 srf-viz 대상과 `srf_manipulation::srf_manipulation` 이 있는 곳에서만 빌드된다. 뷰어 앱은 srf-viz 빌드 안에서 빌드되므로, 앱 뷰어가 직접 `viz/` 를 추가한다 — 여러 번 추가해도 안전하다:

```cmake
add_subdirectory(<path>/srf-manipulation/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz)
target_link_libraries(my_viz_app PRIVATE srf_manipulation::viz_qt)   # 또는 srf_manipulation::viz_web
```

이 저장소의 `CMakeLists.txt` 도 `add_subdirectory(viz)` 로 끝난다. 예: srf-examples 의 `default-ws/viz/qt` · `default-ws/viz/web`.

## 디렉터리 구성

```
include/srf_manipulation/   msgs.hpp · codecs.hpp · arm_chain.hpp · self_collision.hpp · nodes/ (move_group · moveit_planner · moveit_executor · arm_servo)
                            kinematics/ · planners/ · controllers/
src/                        implementation, mirroring include/srf_manipulation/
tests/                      srf_manipulation_tests: test_manipulation · test_moveit_codecs · test_planning_scene · test_self_collision · test_trajopt
viz/                        viewer plugins: core/ (화면과 상관없는 모델 · 글 규칙) tui/ qt/ web/ (TypeScript + SWC, artifacts/viz/web/srf_manipulation.js 한 파일로 빌드) · tests/ — see "Viewer plugins"
docs/                       architecture · messages
docs/moveit/                overview · move_group · kinematics · planners · controllers
```

## 문서

| 문서 | 내용 |
|---|---|
| [구조 (Architecture)](docs/architecture_KO.md) | 부품 · 스레드 · 취소와 실패 · 3D 지도 검사 · 상태 |
| [메시지 (Messages)](docs/messages_KO.md) | 모든 칸의 형과 단위 · 네트워크를 건너는 것 |
| [moveit 개요](docs/moveit/README_KO.md) | 구성 요소 · 전체 그림 · move_action 하나를 단계별로 · 플러그인 고르기 · ROS 2 MoveIt과 비교 |
| [move_group](docs/moveit/move_group_KO.md) | 인터페이스(액션, 토픽, 서비스), 파라미터, 예제, 주의할 점 |
| [Kinematics](docs/moveit/kinematics_KO.md) · [Planner](docs/moveit/planners_KO.md) · [Controller](docs/moveit/controllers_KO.md) | 내장 플러그인과 직접 만들기 |

## 라이선스

MIT — [LICENSE](LICENSE)를 본다.
