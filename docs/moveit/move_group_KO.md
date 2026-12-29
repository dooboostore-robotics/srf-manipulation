[English](move_group.md) · 한국어

# move_group — MoveGroup 노드

> **한 줄로**: `robot_description` 으로 팔 chain 을 만들고, `move_action` goal 이 오면 `moveit_planner` (`moveit/plan`: IK → 궤적) 와 `moveit_executor` (`moveit/execute`: controller) 를 차례로 부른다. 뷰어가 볼 상태와 미리보기 토픽도 낸다.

## 언제 쓰나

- 쥐기 · 놓기 같은 상위 노드가 **좌표나 관절 각도로** 팔을 움직여야 할 때. srf-examples 의 `recycling-ws` 에서는 mission manager 가 `move_action` 을 부른다.
- 계획한 궤적을 화면에서 **앞뒤로 훑어보며** 확인하고 싶을 때.

## 흐름 그림

```mermaid
stateDiagram-v2
  state "기다림" as Waiting
  state "준비됨" as Ready
  state "계획 중" as Planning
  state "실행 중" as Executing
  [*] --> Waiting: 만들어짐
  Waiting --> Ready: robot_description 이 옴<br/>→ chain 준비
  Ready --> Ready: joint_states 가 옴 (지금 관절 갱신)
  Ready --> Planning: move_action goal (busy 아님)
  Planning --> Ready: 실패 (INVALID_GOAL / PLANNING_FAILED)<br/>또는 plan_only 끝
  Planning --> Executing: controller 가 goal 을 받음
  Executing --> Ready: controller SUCCESSFUL → NONE
  Executing --> Ready: controller 실패 → CONTROLLER_FAILED
  Executing --> Ready: 취소 → CANCELLED
```

## 어떻게 도나

한 `Context` 안의 노드 셋이 일을 나눈다. `MoveGroupNode` (goal 받기, 상태, 미리보기), `MoveItPlannerNode` (IK 와 궤적, kinematics 와 planner 플러그인), `MoveItExecutorNode` (controller-manager 플러그인) 이다. 셋을 모두 만들고, 팔 파라미터는 똑같이 주어야 한다.

1. **chain 만들기**: `robot_description` (URDF 글) 이 오면 move_group 과 moveit_planner 가 저마다 `base_link` 와 `tip_link` 사이에서 `joint_names` 를 찾아 `ArmChain` 을 만들고, 자기 `lower_limits` / `upper_limits` 가 관절마다 하나씩 있으면 관절 한계를 그것으로 덮어쓴다. planner 는 이때 kinematics 와 planner 플러그인도 만든다. 같은 URDF 가 또 오면 넘어간다.
2. **지금 관절**: `joint_states` 에 `joint_names` 가 모두 있을 때만 쓴다 (아니면 "모름"). `gripper_joint` 도 기억한다.
3. **팔 오류**: `arm_status` 의 `err=a,b,c,d,e;` 부분을 본다. 하나라도 0 보다 크면 "오류" 이다. 그러면 새 goal 은 `INVALID_GOAL` 로 거절하고, executor 도 실행하지 않는다. 움직이는 **동안** 온 오류는 팔을 세운다. executor 가 controller 의 goal 을 취소하고, 결과는 "ARM ERR — …" 가 붙은 `CONTROLLER_FAILED` 이다.
4. **계획**: move_group 이 요청과 지금 관절을 담아 `moveit/plan` 을 보내고 10 s 까지 기다린다. planner 는 목표를 이 차례로 고른다.
   1. `preset` — planner 의 `pose_names` 에 있는 자세 이름 (대소문자 안 가림; 모르는 이름이면 아는 이름들을 적고 실패)
   2. 관절마다 값이 하나인 `joint_goal` — 관절 한계를 확인한다
   3. 아니면 `target_pose` 의 위치와 pitch 를 IK 로 푼다 (`z < min_tcp_z` 면 거절). 달라고 한 yaw 는 팔이 닿는 yaw 와 0.12 rad 안에서 맞아야 하고, pitch 에 못 닿으면 닿는 pitch 를 오류 글로 알려 준다. `goal_orientation_tolerance` 가 0 보다 크면 그만큼까지 5° 씩 다른 pitch (와 다른 쪽 팔꿈치) 를 덜 바뀌는 것부터 해 본다. 달라고 한 자세가 3D 지도에 막혔을 때도 그렇다.
5. **궤적**: `joint_names` + `gripper_joint` 이고 (비어 있으면 뺀다), 모든 점의 gripper 값은 같다: `grip` 을 `gripper_limits` 로 자른 값이다. `grip` 이 아래 한계보다 작으면 (기본 `-1`) 마지막에 명령한 값을 지킨다 (명령한 적이 없으면 잰 값). `speed` (0.1~4.0 으로 자름) 는 모든 속도 · 가속도 한계에 곱한다.
6. **실행** (`plan_only` 가 아니면): move_group 이 `moveit/execute` 를 보낸다. executor 는 궤적 controller 로 바꾸고, 궤적의 시작이 지금 관절과 0.08 rad 넘게 다르면 거절한다. 그다음 controller-manager 플러그인으로 보내고, 10 ms 마다 상태를 보며 0.1 s 마다 feedback 을 낸다.
7. **뷰어 토픽**: 실행 feedback 이 미리보기를 고친다. 1 s 타이머가 상태와 미리보기를 다시 낸다. 목표가 아직 없으면 지금 TCP 가 목표 표시 (`moveit_target_pose`, 뷰어에서 끄는 손잡이) 가 된다.

### 이름 붙은 자세

들어 있는 자세는 없다. `moveit_planner` 에 선언한다: `pose_names` (읽기 전용 목록) 와, 이름마다 `poses.<name>` = `[joint1, joint2, joint3, joint4]` (rad, 도는 중에 바꿀 수 있음).

## 인터페이스

### 액션 (server)

`move_action` — `moveit_msgs/MoveGroup` (SRF 가 줄인 것). **실행 중에는 goal 을 거절한다 (busy).**

| Goal 칸 | 타입 | 쓰임 |
|---|---|---|
| `target_pose` | PoseStamped | 툴 끝 위치 (`base_link` 에서) + pitch 와 yaw (프레임 변환 없음) |
| `joint_goal` | double[] | 관절 목표, 관절마다 하나; 개수가 다르면 거절하고 비어 있으면 안 쓴다 |
| `preset` | string | `pose_names` 의 자세 이름 (가장 먼저 본다) |
| `cartesian` | bool (`true`) | TCP 가 곧게 가는 계획을 달라 |
| `plan_only` | bool (`false`) | 궤적만 돌려주고 실행하지 않는다 |
| `grip` | double (`-1`) | gripper 목표 (m); `gripper_limits` 의 아래 값보다 작으면 마지막에 명령한 값을 지킨다 |
| `speed` | double (`1.0`) | 속도 배수, 0.1~4.0 으로 자른다 |
| `goal_orientation_tolerance` | double (`0`) | `target_pose` 의 pitch 가 얼마까지 달라져도 되나 (rad, π 까지); 0 = 달라고 한 pitch 만. `joint_goal` 이나 `preset` 에는 안 쓴다 |
| `allowed_touch_objects` | CollisionObject[] | 손 (SRDF 의 `end_effector`) 이 닿아도 되는 상자들, 이 goal 에서만. 변마다 0 보다 크고 0.3 m 이하. `read_esdf_world` 일 때만 쓴다 |
| `planner_id` | string | 이 goal 의 planner 플러그인; 비면 지금 고른 것 (켤 때는 `planner.plugin`, 그 뒤는 `moveit_planner/set_plugin`) |
| `controller` | string | 이 goal 의 controller-manager 플러그인; 비면 `controller_manager.plugin` |

| Feedback | 값 |
|---|---|
| `state` | `"executing"` |
| `progress` | 지난 시간 / 궤적의 길이 (0~1) |

| 결과 `error_code` | 값 | 언제 |
|---|---|---|
| `NONE` | 0 | 성공 (plan_only 도) |
| `UNKNOWN` | 1 | joint_states 나 planner 의 URDF chain 을 기다리는 중; planner 가 답하지 않음 |
| `INVALID_GOAL` | 2 | 팔 오류, 모르는 자세, 관절 한계 밖, 바닥 아래, IK 실패, 계획한 뒤 시작 자세가 달라짐 |
| `PLANNING_FAILED` | 3 | planner 실패 |
| `CONTROLLER_FAILED` | 4 | executor 나 controller 가 거절했거나 실패; 이미 실행 중 |
| `CANCELLED` | 5 | 취소됨: 이 goal 이, 또는 controller 의 goal 을 다른 client 가 |

결과의 `trajectory` 에 계획한 `JointTrajectory` 가 들어 있다. `moveit/plan` 과 `moveit/execute` 까지 모든 칸의 타입과 단위: [messages.md](../messages_KO.md).

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `robot_description` | `std_msgs/String` | `QOS_LATCHED` | URDF |
| 입력 | `joint_states` | `sensor_msgs/JointState` | `QOS_DEFAULT` | 지금 관절 |
| 입력 | `arm_status` | `std_msgs/String` | `QOS_DEFAULT` | `err=…;` 부분만 읽는다 (`x` 나 빈칸 = 모름) |
| 출력 | `moveit_status` | `std_msgs/String` | `QOS_DEFAULT` | 사람이 읽는 상태 글 ("Plan OK: 61 pts, 3.00 s, Cartesian [srf_moveit/CartesianPlanner]", "Execute: 40%") |
| 출력 | `moveit_state` | `std_msgs/String` | `QOS_DEFAULT` | `tcp=x,y,z;pitch=deg;[rpy=roll,pitch,yaw;]frame=base_link;grip=mm;points=N;duration=s;index=i;executing=0/1;has_plan=0/1;err=0/1;touch=x,y,z,qx,qy,qz,qw,dx,dy,dz\|…` — `touch`: 지금 또는 마지막 goal 의 `allowed_touch_objects` 상자들, goal 이 왔을 때의 `base_link` 에서, 변의 전체 길이 (m); goal 에 없으면 빔. `rpy` (도): 손끝이 돌아간 각, 관절이 4 개가 아닌 팔만 낸다. `frame`: 파라미터 `base_link` 의 이름 |
| 출력 | `moveit_arm` | `nav_msgs/Path` | `QOS_DEFAULT` | 미리보기 자세의 link 변환 (`base_link` 에서) |
| 출력 | `moveit_path` | `nav_msgs/Path` | `QOS_DEFAULT` | 계획한 TCP 길 (바뀔 때만) |
| 출력 | `moveit_target_pose` | `geometry_msgs/PoseStamped` | `QOS_DEFAULT` | 목표 툴 끝 pose |
| 입력 | `trajectory_execution_event` | `std_msgs/String` | `QOS_DEFAULT` | `"stop"` 이면 계획 중이든 실행 중이든 누가 보낸 goal 이든 `CANCELLED` 로 끝내고, `look_around` 도 자세 사이에서라도 끝낸다. 다른 값은 안 본다. MoveIt 의 이름이고, 바꾸는 파라미터는 없다 |

`moveit_planner` 는 `robot_description` 을 읽고, `read_esdf_world` 면 `joint_states` 와 `tf` 도 읽는다 (몸이 지나온 칸을 알려고). `moveit_executor` 는 `joint_states` 와 `arm_status` 를 읽는다.

### 서비스

| 이름 | 요청 → 응답 | 설명 |
|---|---|---|
| `<node_name>/scrub` (기본 `move_group/scrub`) | `std_msgs/String` (점 번호) → `std_msgs/Bool` | 계획한 궤적의 i 번째 자세를 `moveit_arm` 에 보인다. 실행 중이거나 계획이 없으면 `false` |
| `<node_name>/look_around` (기본 `move_group/look_around`) | `std_srvs/SetBool` → success, message | MoveIt 에는 없다. `true` 면 손목 카메라를 `look_around.*` 자세들로 옮겨 팔 둘레의 3D 지도를 채우고 시작 자세로 돌아온다; `false` 나 `trajectory_execution_event` 의 `"stop"` 이면 바로 끝낸다. **아무도 못 본** 곳을 지나가므로 (본 물체는 그래도 피한다) 저절로 시작하지 않는다: 사람이 둘레를 확인하고 부른다. `read_esdf_world` 가 있어야 한다 |

### 액션 (client) 과 서비스 (client)

| 노드 | 이름 | 종류 |
|---|---|---|
| move_group | `moveit/plan`, `moveit/execute` | 액션 client 둘 |
| moveit_executor | `controller_manager.action` (기본 `joint_trajectory_controller/follow_joint_trajectory`) | 액션 client ([controllers.md](controllers_KO.md)) |
| moveit_executor | `controller_manager.switch_service` | 서비스 client, 실행할 때마다 먼저 부른다 |

planner 는 `moveit/planner_list`, executor 는 `moveit/controller_list` 를 낸다 (`std_msgs/String`, 쉼표로 나눔, latched).

`<move_group>/query_planner_interface` (`moveit_msgs/srv/QueryPlannerInterfaces`) 는 planner 의 `moveit/query_planner_interface` 로 넘긴다. 항목은 하나이고 `name` = 지금 고른 planner 의 `description()`, `pipeline_id` = planner 노드 이름, `planner_ids` = 등록된 planner 타입 (`planner_id` 에 넣을 수 있는 것) 이다. planner 노드가 없으면 빈 목록이다.

| moveit_planner 의 서비스 | 요청 → 답 (`std_msgs/String`) |
|---|---|
| `moveit_planner/list_plugins` | (안 읽는다) → JSON `{"current": id, "loaded": [{"id", "type", "description"}], "available": [{"type", "description"}]}`. 여기서는 type 이 그대로 id 다 |
| `moveit_planner/set_plugin` | planner 타입 → `{"ok": true}` 또는 `{"ok": false, "error": "…"}`. `planner_id` 를 비운 goal 이 다음 계획부터 이것을 쓴다. `robot_description` 이 오기 전에도 되고, 새로 와도 고른 것이 남는다. 계획하는 중에 부르면 바로 답하고 준비는 다음 계획이 한다. 그때 안 되면 그 goal 의 오류로 나온다 |

srf-nav 의 서버들과 같은 서비스다 ([srf-engine 플러그인](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins_KO.md)).

### 파라미터

`move_group`:

| 이름 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `base_link` / `tip_link` | string | `"base_link"` / `"end_effector_link"` | chain 의 두 끝; `base_link` 는 출력의 프레임 (읽기 전용) |
| `joint_names` | string[] | `["joint1","joint2","joint3","joint4"]` | 팔의 관절, 몇 개든 (읽기 전용) |
| `gripper_joint` | string | `"gripper_left_joint"` | 궤적의 끝에 붙는다; 비우면 그리퍼 없음 (읽기 전용) |
| `lower_limits` / `upper_limits` | double[] | `[-π, -2.2, -2.0, -2.0]` / `[π, 2.2, 2.0, 2.2]` | 관절 한계, URDF 를 덮어쓴다; 바꿀 수 있음 |
| `gripper_limits` | double[] | `[0.0, 0.03]` | gripper 범위 [m] |
| `min_tcp_z` | double | `0.02` | 여기 값은 `move_action` 이 안 쓴다; planner 의 값을 따른다 |
| `look_around.pan` / `look_around.tilt` / `look_around.pose` | double[] | `[]` | `look_around` 의 자세들: `tilt` 마다 모든 `pan`, 나머지 관절은 `pose` 대로 (관절마다 값 하나) [rad]. 비면 서비스가 거절한다 |
| `look_around.pan_joint` / `look_around.tilt_joint` | string | `""` | `pan` 과 `tilt` 가 돌리는 관절; 비면 `joint_names` 의 첫째와 마지막 |
| `look_around.settle_time` | double ≥ 0 | `0.5` | 자세마다 멈춰 있는 시간 [s] |
| `enable_moveit_status`, `enable_moveit_state`, `enable_moveit_arm`, `enable_moveit_path`, `enable_moveit_target_pose` | bool | `true` | 그 토픽을 내나; 도는 중에 바꿀 수 있음 |

`moveit_planner` — 같은 `base_link`, `tip_link`, `joint_names`, `gripper_joint`, 한계, `gripper_limits`, `min_tcp_z` 에 더해:

| 이름 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `max_joint_speed` / `max_joint_accel` | double > 0 | `0.35` / `1.0` | rad/s, rad/s² |
| `max_joint_jerk` | double > 0 | `5.0` | rad/s³, `TrajOptPlanner` 만. 잰 값이 아니다 |
| `device` | string | `"auto"` | `TrajOptPlanner` 가 셈하는 곳: `auto`, `cuda`, `gpu`, `mps`, `cpu` (읽기 전용) |
| `cartesian_speed` / `cartesian_accel` | double > 0 | `0.08` / `0.25` | TCP m/s, m/s² |
| `sample_time` | double > 0 | `0.05` | 궤적 점 사이의 시간 [s] |
| `read_esdf_world` | bool | `false` | 모든 길을 3D 지도와 맞춰 본다 ([planners.md](planners_KO.md#3d-지도의-장애물)); 실행 중에 켜고 끌 수 있다. 아래 다섯은 읽기 전용 |
| `esdf_service_name` | string | `"esdf/get_esdf_and_gradient"` | 지도를 받는 곳 |
| `world_frame` | string | `"odom"` | 지도의 프레임 |
| `grid_center_m` / `grid_size_m` | double[3] | `[]` | 달라고 할 상자: `base_link` 에서 본 가운데, 변의 길이. 팔이 닿는 곳을 모두 담아야 한다 |
| `robot_description_semantic` | string | `""` | SRDF 글 |
| `unseen_space` | string | `"free"` | 아무도 못 본 곳을 무엇으로 볼까: `free` (본 물체만 막는다), `swept_free`, `blocked` |
| `collision_padding` | double, 0–0.2 | `0.01` | 물체에서 떨어질 거리 [m], 칸 단위로 올림 |
| `self_collision_padding` | double, 0–0.05 | `0.004` | 로봇의 link 끼리 떨어질 거리 [m], 4 mm 단위로 올림; 0 = 겹칠 때만 친다 (읽기 전용) |
| `self_collision_pairs` | string[] | `[]` | 거리를 따로 두는 link 쌍, `link4/wrist_bracket` 처럼 (읽기 전용) |
| `self_collision_paddings.<pair>` | double, 0–0.05 | `self_collision_padding` | 그 쌍의 거리 [m] (읽기 전용) |
| `esdf_max_age` | double > 0 | `2.0` | 마지막 구름이 이보다 오래된 지도는 거절 [s] |
| `allowed_planning_time` | double, 0–8 | `5.0` | RRTConnect 가 포기하는 시간 [s]; move_group 은 계획을 10 s 기다린다 |
| `kinematics.plugin` | string | `"srf_moveit/ArmChainKinematics"` | 읽기 전용 |
| `planner.plugin` | string | `"srf_moveit/CartesianPlanner"` | 읽기 전용 |
| `pose_names` | string[] | `[]` | 이름 붙은 자세 (읽기 전용) |
| `poses.<name>` | double[4] | — | 그 자세의 관절값 |

`moveit_executor`:

| 이름 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `joint_names` | string[] | `["joint1","joint2","joint3","joint4"]` | 읽기 전용 |
| `controller_manager.plugin` | string | `"srf_moveit/SimpleControllerManager"` | 읽기 전용 |
| `controller_manager.action` | string | `"joint_trajectory_controller/follow_joint_trajectory"` | SimpleControllerManager 가 선언한다 (읽기 전용) |
| `controller_manager.switch_service` | string | `"controller_manager/switch_controller"` | 비면 바꾸지 않는다 |
| `controller_manager.trajectory_controller` | string | `"joint_trajectory_controller"` | 실행하기 전에 켠다 |
| `controller_manager.manual_controller` | string | `"arm_command_controller"` | 실행하기 전에 끈다 |

## 예제

```cpp
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"

const std::map<std::string, srf_engine::ParamValue> arm{
    {"base_link", std::string("base_link")},
    {"tip_link", std::string("end_effector_link")},
    {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}}};
auto planner_parameters = arm;
planner_parameters.emplace("pose_names", std::vector<std::string>{"home"});
planner_parameters.emplace("poses.home", std::vector<double>{0.5, -1.75, 1.35, 0.8});

srf_manipulation::MoveItPlannerNode planner(context, "moveit_planner", planner_parameters);
srf_manipulation::MoveItExecutorNode executor(context, "moveit_executor", arm);
srf_manipulation::MoveGroupNode move_group(context, "move_group", arm);
```

goal 보내기:

```cpp
#include <any>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/math.hpp"
#include "srf_manipulation/msgs.hpp"

srf_engine::ActionClient<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback,
                  srf_manipulation::MoveGroupResult>
    client(context, srf_manipulation::MOVE_ACTION);

srf_manipulation::MoveGroupGoal goal;
goal.target_pose.pose.position = {0.20, 0.0, 0.10};                     // in base_link (m)
goal.target_pose.pose.orientation = srf_engine::math::from_rpy(0.0, 0.5, 0.0);  // pitch_down = rpy.pitch (+ = down) → 0.5 rad down; yaw must match the one the arm reaches
goal.grip = 0.01;
auto result = client.send_goal(goal)->result(20.0);
auto move = std::any_cast<srf_manipulation::MoveGroupResult>(result.result);
// move.error_code == MoveGroupResult::NONE ?
```

같은 `Context` 안에 `robot_description` 을 내는 노드 (robot_state_publisher 등) 와, JTC 와 JSB 가 켜진 [controller_manager](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md) 가 있어야 한다.

## ROS 2 MoveIt 과 견주면

- **같은 점**: 액션 이름 `move_action`, "모델 → IK → 계획 → FollowJointTrajectory 실행" 구조, kinematics · planner · controller manager 를 플러그인으로 뗀 것.
- **다른 점**: [개요의 비교 표](README_KO.md#ros-2-moveit-과-견주면) 를 본다. 큰 것만 적으면: 충돌 검사는 `read_esdf_world` 일 때만 (기본 꺼짐), `planner_id` 와 `controller` 는 goal 마다 플러그인 하나를 고르는 것 (pipeline 없음).

## 주의와 한계

- executor 는 실행할 때마다 먼저 controller 를 바꾼다 (`switch_controller`, 엄격하지 않게). 바꾸기에 실패하면 로그만 남기고, 그때 JTC 가 꺼져 있으면 `CONTROLLER_FAILED` 로 끝난다.
- `moveit_*` 토픽은 출력뿐이다. 토픽 입력 (목표, preset, Plan, Execute) 을 다루는 코드는 소스에 있지만 **구독하지 않는다**. goal 은 `move_action` 이나 서비스로 준다.
- 웹과 Qt `manipulator` 패널의 "팔 멈추기" 는 `"stop"` 을 내고 이어서 로봇의 `arm/stop` 을 부른다 (`srf_manipulation::stop_arm`, `stop_arm.hpp`). `arm/stop` 이 답하지 않으면 멈춘 것이 확인되지 않았다고 패널에 빨갛게 뜬다. 이것이 멈추는 것은 `move_group` 이 돌리는 움직임이다. 다른 길 (관절 명령 토픽, 정책) 로 움직이는 팔은 앱의 `arm/stop` 이 멈춰 줘야 멈춘다. `arm/stop` 이 스스로 `"stop"` 을 낸다면 자기 앱에만 내야 한다 (`net::app_id(context().id())`). 아니면 중계하는 뷰어가 다른 로봇에도 넘긴다. 이것은 E-STOP 이 아니다. E-STOP 은 로봇을 통째로 세우고 뷰어의 App 고르는 창에 있다 ([opencr-srf](https://github.com/dooboostore-robotics/opencr-srf/blob/main/README_KO.md#e-stop)).
- goal 은 한 번에 하나씩 돈다. 실행 중에 온 새 goal 은 거절한다 (끼어들기 없음). 바꾸려면 먼저 취소해야 한다.
- `target_pose.header.frame_id` 는 보지 않는다. 좌표는 늘 `base_link` 로 주어야 한다.

## 함께 볼 문서

- [architecture](../architecture_KO.md) · [messages](../messages_KO.md) · [moveit 개요](README_KO.md) · [kinematics](kinematics_KO.md) · [planners](planners_KO.md) · [controllers](controllers_KO.md)
- [JointTrajectoryController](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md#내장-controller-builtin_controllers) · [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_manipulation/nodes/move_group_node.hpp`](../../include/srf_manipulation/nodes/move_group_node.hpp)
- [`src/nodes/move_group_node.cpp`](../../src/nodes/move_group_node.cpp)
- [`include/srf_manipulation/msgs.hpp`](../../include/srf_manipulation/msgs.hpp)
