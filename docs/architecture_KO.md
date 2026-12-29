[English](architecture.md) · 한국어

# 구조

> **한 줄로**: goal 하나를 노드 셋이 나눠 맡는다. `move_group` 이 받고, `moveit_planner` 가 길을 찾고, `moveit_executor` 가 controller 로 보낸다. `arm_servo` 는 움직이는 목표를 따라가는 별도의 길이다. 토픽과 파라미터: [move_group](moveit/move_group_KO.md). 메시지의 칸: [messages](messages_KO.md).

## 부분

```mermaid
flowchart TB
  APP["앱 · 뷰어"] -- "move_action" --> MG
  subgraph lib["srf-manipulation, Context 하나"]
    MG["MoveGroupNode<br/>goal 을 받고 상태를 보인다"]
    PL["MoveItPlannerNode<br/>IK · 길 · 3D 지도 확인"]
    EX["MoveItExecutorNode<br/>궤적을 보낸다"]
    AS["ArmServoNode<br/>움직이는 목표를 따라간다"]
  end
  MG -- "moveit/plan" --> PL
  MG -- "moveit/execute" --> EX
  EX -- "FollowJointTrajectory" --> CTL["srf-control<br/>controller 들"]
  APP -- "arm_servo/target" --> AS
  AS -- "arm_joint_command_servo" --> MUX["srf-mux<br/>joint_state_mux"]
```

- `MoveGroupNode` 는 스스로 계획하지도 실행하지도 않는다. 그래서 계획이 실패한 것과 controller 가 실패한 것이 섞이지 않는다.
- `ArmServoNode` 는 팔로 가는 두 번째 길이다. 계획이 없고 **충돌 검사도 없다**. 팔이 둘 가운데 어느 쪽을 따를지는 mux 가 정한다.
- `ArmChain` (URDF chain, FK, IK, 시간 배분) 은 모두가 쓰는 단순한 struct 이다. `PlanningScene` 은 planner 노드만 쓴다.
- `SelfCollision` (`self_collision.hpp`) 은 앱이 쓰는 것이고, 쓰는 노드는 없다: 로봇이 제 몸에 (로봇의 다른 팔도 제 몸이다) 닿는지를 URDF 로 본다. 갈 길을 미리 보거나 (`along`), 움직이는 동안 자세마다 본다 (`Watch`). 지도가 없다: 사람 · 책상 · 쥔 물체는 모른다. `RobotBody` 를 planner 노드와 같이 쓴다.

## 스레드

| 일 | 도는 곳 |
|---|---|
| 노드의 구독 · 타이머 · 서비스 | Context 의 executor, 노드마다 한 번에 하나씩 |
| 액션 goal 하나 (`move_action`, `moveit/plan`, `moveit/execute`) | goal 이 끝날 때까지 제 스레드 하나 |
| `look_around` | 스레드 하나가 스스로에게 goal 을 차례로 보낸다 |
| `TrajOptPlanner` 의 거리 계산 | OpenCL, 아니면 계획하는 동안 CPU 스레드 8 개까지 |

goal 은 한 번에 하나다. `move_group` 과 executor 는 두 번째 goal 을 거절한다 (`busy`). 계획을 셈하는 동안 planner 노드는 자기 lock 을 쥐고 있어서, 그 노드의 파라미터를 바꾸면 계획이 끝날 때까지 (길어야 `allowed_planning_time`) 기다린다.

## 흐름

goal 하나가 잘 갈 때의 차례는 [moveit 개요](moveit/README_KO.md#move_action-하나의-차례) 에 있다. 잘 안 될 때는 이렇다.

```mermaid
sequenceDiagram
  participant C as client
  participant MG as move_group
  participant PL as moveit_planner
  participant EX as moveit_executor
  participant T as 궤적 controller
  C->>MG: move_action
  MG->>PL: moveit/plan
  alt 길 없음, IK 실패, 지도가 너무 낡음
    PL-->>MG: error_code + 까닭
    MG-->>C: INVALID_GOAL 또는 PLANNING_FAILED
  else 길을 찾음
    PL-->>MG: 궤적
    MG->>EX: moveit/execute
    alt 계획한 뒤 팔이 움직였다 (0.08 rad 넘게)
      EX-->>MG: INVALID_TRAJECTORY
      MG-->>C: INVALID_GOAL
    else client 가 취소
      C->>MG: cancel
      MG->>EX: cancel
      EX->>T: cancel_goal
      MG-->>C: CANCELLED
    else controller 가 실패
      T-->>EX: SUCCESSFUL 이 아님
      MG-->>C: CONTROLLER_FAILED
    end
  end
```

계획을 셈하는 동안 온 취소는 계획이 끝난 뒤에 듣는다. `trajectory_execution_event` 에 `"stop"` 을 보내면 취소와 같은 일을 하며, 누가 보낸 goal 이든 멈춘다. 움직이는 동안 `arm_status` 에 모터 오류가 오면 이때도 controller 의 goal 을 취소하고, 결과는 `CONTROLLER_FAILED` 이다.

### 길을 3D 지도와 맞춰 보기

`read_esdf_world: true` 일 때만 한다 ([planners](moveit/planners_KO.md#3d-지도의-장애물)).

```mermaid
flowchart LR
  ESDF["EsdfNode<br/>팔 둘레의 상자"] --> S["PlanningScene<br/>빔 · 물체 · 못 본 곳"]
  URDF["URDF + SRDF<br/>몸, 건너뛸 쌍"] --> S
  TF["tf · joint_states<br/>몸이 지나온 칸"] --> S
  S --> W{"why_invalid(자세)<br/>0.01 rad 마다"}
  W -- "빈 글" --> OK["길을 내보낸다"]
  W -- "까닭이 있음" --> NO["거절, 까닭은 error_msg 에"]
```

## 상태

arm servo 의 상태다.

```mermaid
stateDiagram-v2
  state "조용함" as Silent
  state "따라감" as Following
  state "멈추는 중" as Stopping
  [*] --> Silent
  Silent --> Following: 새 목표가 왔고 joint_states 를 안다
  Following --> Following: 다음 목표
  Following --> Stopping: input_timeout 동안 목표 없음
  Stopping --> Following: 새 목표
  Stopping --> Silent: 관절이 섰다
  Following --> Silent: enable_command 끔
```

조용할 때는 아무것도 내지 않으므로 mux 가 팔을 원래 주인에게 돌려준다. `move_group` 의 상태는 [move_group](moveit/move_group_KO.md#흐름-그림) 에 있다.

## 메시지

[messages](messages_KO.md): `move_action`, `moveit/plan`, `moveit/execute` 의 goal · feedback · result 와 서비스 `arm/reset`, `query_planner_interface` 이다. 나머지는 모두 srf-engine 의 것이다.
