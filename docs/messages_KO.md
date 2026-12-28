[English](messages.md) · 한국어

# 메시지

이 저장소가 정한 메시지 타입으로, [`srf_manipulation/msgs.hpp`](../include/srf_manipulation/msgs.hpp) 에 있다. 여기 없는 타입 (`PoseStamped`, `JointTrajectory` 등) 은 srf-engine 의 것이다. 단위: m, rad, s.

```mermaid
classDiagram
  class MoveGroupGoal {
    PoseStamped target_pose
    double[] joint_goal
    string preset
    bool plan_only
    double grip
    double speed
  }
  class CollisionObject {
    string id
    PoseStamped pose
    Vector3 dimensions
  }
  class PlanGoal {
    double[4] start
    double grip
    bool preview
    bool through_unseen
  }
  class PlanResult {
    int error_code
    JointTrajectory trajectory
    double[4] goal_joints
  }
  class ExecuteGoal {
    JointTrajectory trajectory
    string controller
  }
  class MoveGroupResult {
    int error_code
    string error_msg
    JointTrajectory trajectory
  }
  MoveGroupGoal *-- CollisionObject : allowed_touch_objects
  PlanGoal *-- MoveGroupGoal : request
  PlanGoal ..> PlanResult : moveit/plan
  PlanResult ..> ExecuteGoal : trajectory
  MoveGroupGoal ..> MoveGroupResult : move_action
```

## 네트워크를 건너는 것

| 이름 | 앱 사이로 가나? | Wire codec |
|---|---|---|
| `move_action` | 간다 | `register_codecs()`; 바이트는 `tests/test_moveit_codecs.cpp` 가 고정한다 |
| `arm/reset`, `…/query_planner_interface` | 간다 | `register_codecs()` |
| `moveit/plan`, `moveit/execute` | **안 간다**, `Context` 하나 안에서만 | 없음 |

`move_action` 에는 버전 칸이 없다. 칸이 늘면 그것을 보내고 받는 앱을 모두 다시 빌드해야 한다.

## `move_action` — `MoveGroupGoal` · `MoveGroupFeedback` · `MoveGroupResult`

`moveit_msgs/action/MoveGroup` 을 줄인 것이다. 목표는 `preset`, `joint_goal` (값 4 개), `target_pose` 가운데 먼저 채워진 것을 쓴다.

| Goal 칸 | 타입 | 기본값 | 단위 | 뜻 | MoveIt 에서는 |
|---|---|---|---|---|---|
| `target_pose` | `PoseStamped` | — | m | `base_link` 에서 본 툴 끝 pose (`frame_id` 는 안 본다); pitch + = 아래로 | `goal_constraints` |
| `joint_goal` | `double[]` | 빔 | rad | `joint_names` 차례로 관절마다 하나; 수가 다르면 거절한다 | `goal_constraints.joint_constraints` |
| `preset` | `string` | 빔 | — | `pose_names` 에 있는 이름 | named target (`setNamedTarget`) |
| `planner_id` | `string` | 빔 | — | planner 타입; 비면 지금 고른 것 (`moveit_planner/set_plugin`) | `request.planner_id` |
| `controller` | `string` | 빔 | — | controller-manager 플러그인; 비면 executor 자신의 것 | — |
| `cartesian` | `bool` | `true` | — | 툴 끝이 곧은 줄로 가게 해 달라 | `computeCartesianPath` |
| `plan_only` | `bool` | `false` | — | 궤적만 돌려주고 움직이지 않는다 | `planning_options.plan_only` |
| `grip` | `double` | `-1` | m | gripper 목표 (0–0.03); 범위보다 작으면 마지막에 명령한 값을 지킨다 | — |
| `speed` | `double` | `1.0` | × | 속도와 가속도에 곱한다, 0.1–4.0 으로 자른다 | `max_velocity_scaling_factor` |
| `goal_orientation_tolerance` | `double` | `0` | rad | pitch 가 얼마까지 달라져도 되나 | `setGoalOrientationTolerance` |
| `allowed_touch_objects` | `CollisionObject[]` | 빔 | — | 손이 닿아도 되는 상자들, 이 goal 에서만 | `Pickup.allowed_touch_objects` |

| `CollisionObject` 칸 | 타입 | 단위 | 뜻 |
|---|---|---|---|
| `id` | `string` | — | 로그에만 쓴다 |
| `pose` | `PoseStamped` | m | 상자의 가운데; `frame_id` 가 비면 `base_link` |
| `dimensions` | `Vector3` | m | 변의 전체 길이, 저마다 0 보다 크고 0.3 이하 |

| Feedback 칸 | 타입 | 뜻 |
|---|---|---|
| `progress` | `double` | 0–1, 지난 시간 / 궤적의 길이 |
| `state` | `string` | `"executing"` |

| Result 칸 | 타입 | 뜻 |
|---|---|---|
| `error_code` | `int` | `NONE` 0 · `UNKNOWN` 1 · `INVALID_GOAL` 2 · `PLANNING_FAILED` 3 · `CONTROLLER_FAILED` 4 · `CANCELLED` 5 (MoveIt 의 숫자와 다르다) |
| `error_msg` | `string` | 까닭, 한국어로 |
| `trajectory` | `JointTrajectory` | 계획한 궤적 |

## `moveit/plan` — `PlanGoal` · `PlanFeedback` · `PlanResult`

| Goal 칸 | 타입 | 기본값 | 뜻 |
|---|---|---|---|
| `request` | `MoveGroupGoal` | — | 들어온 goal 그대로 |
| `start` | `double[]` | 빔 | 시작할 관절 각도 [rad] |
| `has_start` | `bool` | `false` | `start` 가 채워졌나; 아니면 goal 을 거절한다 |
| `grip` | `double` | `0` | 모든 점에 넣을 gripper 값 [m] |
| `preview` | `bool` | `false` | IK 만 풀고 궤적은 안 만든다 |
| `through_unseen` | `bool` | `false` | 아무도 못 본 곳을 지나도 되나; `look_around` 만 켠다 |

Feedback: `state` (`string`), 지금은 내지 않는다.

| Result 칸 | 타입 | 뜻 |
|---|---|---|
| `error_code` | `int` | `NONE` 0 · `INVALID_GOAL` 1 · `PLANNING_FAILED` 2 · `UNKNOWN` 3 |
| `error_msg` | `string` | 까닭 |
| `trajectory` | `JointTrajectory` | 관절들 + `gripper_joint` (비면 없음), `time_from_start` 는 s |
| `goal_joints` | `double[]` | 계획이 끝나는 자세 [rad] |
| `cartesian` · `fallback` | `bool` | 끝이 곧게 간다 · 곧은 줄을 달라 했지만 joint 공간으로 갔다 |
| `planner_type` | `string` | 이 궤적을 만든 planner |

## `moveit/execute` — `ExecuteGoal` · `ExecuteFeedback` · `ExecuteResult`

| 부분 | 칸 | 타입 | 뜻 |
|---|---|---|---|
| Goal | `trajectory` | `JointTrajectory` | 실행할 것 |
| Goal | `controller` | `string` | controller-manager 플러그인; 비면 노드 자신의 것 |
| Feedback | `progress` · `index` · `state` | `double` · `int` · `string` | 0–1 · 시간으로 본 궤적의 점 번호 · `"executing"` |
| Result | `error_code` | `int` | `NONE` 0 · `INVALID_TRAJECTORY` 1 · `CONTROLLER_FAILED` 2 · `CANCELLED` 3 |
| Result | `error_msg` | `string` | 까닭 |

## 서비스

| 서비스 | 요청 | 응답 | 같은 것 |
|---|---|---|---|
| `arm/reset` (로봇 앱이 답한다) | `ArmResetRequest`: `target` = `all`, 관절 이름 또는 `gripper` | `ArmResetResponse`: `success`, `message` | — (우리 것) |
| `<move_group>/query_planner_interface` | `QueryPlannerInterfacesRequest` (빔) | `QueryPlannerInterfacesResponse`: `name`, `pipeline_id`, `planner_ids[]` 로 된 `planner_interfaces[]` | `moveit_msgs/srv/QueryPlannerInterfaces` |

`scrub` 과 `look_around` 는 srf-engine 의 `std_msgs` / `std_srvs` 타입을 쓴다 ([move_group](moveit/move_group_KO.md#서비스)).
