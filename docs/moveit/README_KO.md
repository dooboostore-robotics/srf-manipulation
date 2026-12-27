[English](README.md) · 한국어

# moveit — 팔의 길 찾기와 실행 (MoveGroup)

> **한 줄로**: MoveIt `move_group` 을 줄인 것이다. `move_action` 으로 "툴 끝을 여기로" 나 "관절을 이 각도로" 를 받으면, URDF 에서 만든 팔 chain 으로 **IK → 궤적 계획 → JointTrajectoryController 에서 실행** 까지 간다.

## 언제 쓰나

- 4 축 팔 (OpenMANIPULATOR-X 같은 구조) 에 **툴 끝 (TCP) 위치와 숙인 각도** 로 목표를 주고 싶을 때.
- 관절 목표나 이름 붙은 자세 (`pose_names`) 까지 **시간이 매겨진 매끈한 궤적** 을 만들어 돌리고 싶을 때.
- 실행하지 않고 **궤적만** 받아 미리 보거나 살펴보고 싶을 때 (`plan_only`).

## 구성 요소 한눈에

| 문서 | 내용 |
|---|---|
| [move_group.md](move_group_KO.md) | `MoveGroupNode` 노드 — `move_action`, 토픽, `scrub` 과 `look_around` 서비스, 노드 셋의 파라미터 |
| [kinematics.md](kinematics_KO.md) | Kinematics 플러그인 — `ArmChainKinematics` (URDF chain, 식으로 푸는 IK 또는 수치 IK, FK) |
| [planners.md](planners_KO.md) | Planner 플러그인 — `CartesianPlanner` (직선, 안 되면 joint 공간), `JointSpacePlanner`, `RRTConnectPlanner` 와 `TrajOptPlanner` (3D 지도의 장애물을 돌아간다); 잰 결과 |
| [controllers.md](controllers_KO.md) | 실행 플러그인 — `SimpleControllerManager` (FollowJointTrajectory 로 보낸다) |

## 큰 그림

```mermaid
flowchart LR
  CLIENT["client"] -- "move_action" --> MG["move_group"]
  MG -- "moveit/plan" --> PL["moveit_planner<br/>kinematics + planner 플러그인"]
  MG -- "moveit/execute" --> EX["moveit_executor<br/>controller_manager 플러그인"]
  EX -- "follow_joint_trajectory" --> JTC["JointTrajectoryController"]
  EX -- "switch_controller" --> CM["controller_manager"]
  JTC -- "위치 명령" --> HW["하드웨어 (Control)"]
  HW --> JSB["JointStateBroadcaster"]
  JSB -- "joint_states" --> MG & EX
  RD[["robot_description"]] --> MG & PL
  AS[["arm_status"]] --> MG & EX
  ESDF[["3D 지도 (EsdfNode)<br/>read_esdf_world 일 때만"]] -.-> PL
  MG -- "moveit_status / moveit_state / moveit_arm<br/>moveit_path / moveit_target_pose" --> VIZ["뷰어"]
  VIZ -- "scrub · look_around" --> MG
```

## move_action 하나의 차례

```mermaid
sequenceDiagram
  autonumber
  participant CL as client
  participant MG as move_group
  participant PL as moveit_planner
  participant EX as moveit_executor
  participant JTC as joint_trajectory_controller

  CL->>MG: move_action (preset / joint_goal / target_pose)
  alt 이미 도는 중 (busy)
    MG-->>CL: goal 거절
  end
  MG->>MG: joint_states 와 팔 오류 확인
  MG->>PL: moveit/plan (요청, 지금 관절)
  PL->>PL: 이름 붙은 자세 / 관절 한계 / IK, 그다음 planner 플러그인
  PL-->>MG: 궤적 (시간이 매겨진 점 + gripper)
  alt plan_only
    MG-->>CL: 결과 NONE + 궤적
  else 실행
    MG->>EX: moveit/execute
    EX->>EX: 궤적 controller 로 바꾸고 시작 자세 확인
    EX->>JTC: follow_joint_trajectory
    EX-->>MG: feedback (진행 0~1)
    MG-->>CL: feedback
    JTC-->>EX: SUCCESSFUL
    EX-->>MG: 결과
    MG-->>CL: 결과 NONE + 궤적
  end
```

## 플러그인 고르기

kinematics 와 planner 플러그인은 `moveit_planner` 의 것이고, controller-manager 플러그인은 `moveit_executor` 의 것이다. 셋 다 **파라미터 문자열 → registry** ([srf-engine 플러그인](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins_KO.md)) 로 고르고, 생성자 인자로 다른 registry 를 끼울 수 있다. planner 는 [`moveit_planner/set_plugin`](move_group_KO.md) 으로 실행 중에도 바꾼다.

| 파라미터 | 기본값 | 기본 registry | 부모 클래스 |
|---|---|---|---|
| `kinematics.plugin` | `srf_moveit/ArmChainKinematics` | `builtin_kinematics()` | `MoveItKinematicsPlugin` |
| `planner.plugin` | `srf_moveit/CartesianPlanner` | `builtin_planners()` | `MoveItPlannerPlugin` |
| `controller_manager.plugin` | `srf_moveit/SimpleControllerManager` | `builtin_controller_managers()` | `MoveItControllerManagerPlugin` |

`moveit_planner` 는 `robot_description` 이 와서 chain 이 만들어진 **뒤에** `initialize(*this, "kinematics" | "planner", …)` 를 부르고, 새로 오면 다시 부른다. executor 는 자기가 만들어질 때 플러그인도 만든다 (`initialize(*this, "controller_manager", …)`).

## ROS 2 MoveIt 과 견주면

| | MoveIt 2 | SRF |
|---|---|---|
| 액션 | `move_action` (`moveit_msgs/MoveGroup`, MotionPlanRequest 전부) | `move_action` — `target_pose`, `joint_goal`, `preset`, `cartesian`, `plan_only`, `grip`, `speed`, `planner_id`, `controller`, `goal_orientation_tolerance`, `allowed_touch_objects` 만 |
| 로봇 모델 | URDF + SRDF, 자유도 상관없음 | URDF 에서 뽑은 **관절 4 개짜리 chain** 만 (+ `gripper_left_joint`) |
| IK | KDL, TRAC-IK 같은 플러그인 | OpenMANIPULATOR-X 모양이면 식으로, 아니면 수치로 — 위치 3 + pitch 1 |
| 계획 | OMPL, Pilz, CHOMP | 기본: TCP 직선 또는 joint 공간 보간 (사다리꼴 속도), 장애물은 안 피한다. 3D 지도가 있으면: `RRTConnectPlanner`, `TrajOptPlanner` |
| 충돌 검사 / planning scene | 있음 | 기본은 꺼짐 (`min_tcp_z` 바닥 높이만 본다). `read_esdf_world: true` 면 모든 길을 3D 지도의 물체 · 제 몸과 맞춰 본다; 이름 붙은 물체와 손에 붙인 물체는 없다 |
| 실행 | MoveItSimpleControllerManager → FollowJointTrajectory | 같은 구조 (`SimpleControllerManager`) |
| 플러그인 불러오기 | pluginlib | 정적 registry; 기본 planner 는 실행 중에 바꿀 수 있다 |

## 함께 볼 문서

- [architecture](../architecture_KO.md) — 부분, 스레드, 취소와 실패, 상태 · [messages](../messages_KO.md) — 모든 칸
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)
- [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md) — JointTrajectoryController, JointStateBroadcaster, controller_manager
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README_KO.md) — 플러그인 구조가 같은 주행 스택

## 소스 위치

- [`include/srf_manipulation/`](../../include/srf_manipulation/) · [`src/`](../../src/)
- [`include/srf_manipulation/arm_chain.hpp`](../../include/srf_manipulation/arm_chain.hpp) · [`src/arm_chain.cpp`](../../src/arm_chain.cpp) — chain, IK, 궤적 셈
- [`include/srf_manipulation/msgs.hpp`](../../include/srf_manipulation/msgs.hpp) — `MoveGroupGoal/Feedback/Result`, `MOVE_ACTION`
- [`tests/test_manipulation.cpp`](../../tests/test_manipulation.cpp) — `moveit_move_group_action_with_plugins`
