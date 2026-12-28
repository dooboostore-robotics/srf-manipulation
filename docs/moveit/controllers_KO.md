[English](controllers.md) · 한국어

# controllers — 궤적 실행 플러그인 (SimpleControllerManager)

> **한 줄로**: `moveit_executor` 의 플러그인이다. `moveit_planner` 가 만든 `JointTrajectory` 를 이름이 정해진 `FollowJointTrajectory` 액션 (기본 `joint_trajectory_controller/follow_joint_trajectory`) 으로 보내고, 취소도 맡는다.

## 언제 쓰나

- MoveGroup 이 계획한 궤적이 [JointTrajectoryController](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md#내장-controller-builtin_controllers) 에서 돌 때 (저절로).
- 궤적을 다른 곳 (시뮬레이터로 바로, 다른 액션 이름, controller 여럿으로 나눠서) 에 보내려면 이 플러그인을 갈아 끼운다.

## 흐름 그림

```mermaid
sequenceDiagram
  participant EX as moveit_executor
  participant SCM as SimpleControllerManager
  participant JTC as joint_trajectory_controller
  EX->>SCM: initialize(node, "controller_manager", joint_names)
  Note over SCM: 파라미터 controller_manager.action 선언<br/>ActionClient 만들기
  EX->>SCM: send(JointTrajectory)
  SCM->>JTC: send_goal(trajectory, goal_time_tolerance=0.5)
  JTC-->>SCM: 받음 / 거절
  SCM-->>EX: ClientGoalHandle (예외면 nullptr)
  EX->>SCM: cancel(handle)  (취소할 때)
  SCM->>JTC: cancel_goal
```

## 어떻게 도나

- `initialize` 는 `<name>.action` 파라미터 (= `controller_manager.action`) 를 읽어 그 이름의 액션 client 를 만든다. 넘겨받은 관절 이름은 갖고만 있고 쓰지 않는다.
- `send` 는 `goal_time_tolerance` 를 **0.5 s 로 고정** 해 goal 을 보낸다 (JTC 는 이 값 대신 자기 파라미터를 쓴다). 보내다 예외가 나면 `nullptr` 을 돌려준다.
- executor 는 handle 의 `accepted()`, `status()`, `result()` 로 진행과 결과를 본다.

## 인터페이스

### 플러그인 약속

```cpp
#include "srf_manipulation/controllers/controller_manager.hpp"  // declares this, in namespace srf_manipulation

class MoveItControllerManagerPlugin {
  virtual bool initialize(srf_engine::Node& node, const std::string& name, const std::vector<std::string>& joints) = 0;
  virtual std::shared_ptr<srf_manipulation::FollowJointTrajectoryHandle> send(const srf_engine::msgs::control::JointTrajectory& trajectory) = 0;
  virtual bool cancel(const std::shared_ptr<srf_manipulation::FollowJointTrajectoryHandle>& handle) = 0;
  virtual std::string type() const = 0;
};
```

### 액션 (client)

| 이름 | 타입 |
|---|---|
| `controller_manager.action` 의 값 | `control_msgs/FollowJointTrajectory` |

### 파라미터 (`moveit_executor` 노드에 선언된다)

| 이름 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `controller_manager.action` | string | `"joint_trajectory_controller/follow_joint_trajectory"` | 보낼 액션 이름 (읽기 전용) |

등록된 이름: `srf_moveit/SimpleControllerManager` (`builtin_controller_managers()`).

## 예제

```cpp
#include "srf_manipulation/nodes/moveit_executor_node.hpp"

srf_manipulation::MoveItExecutorNode executor(context, "moveit_executor",
    {{"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")},
     {"controller_manager.action", std::string("arm_controller/follow_joint_trajectory")}});
```

controller_manager 쪽 JTC 의 이름이 `arm_controller` 이고 `action_name` 이 기본값 (`follow_joint_trajectory`) 이면, 액션 이름은 `arm_controller/follow_joint_trajectory` 이다.

## ROS 2 MoveIt 과 견주면

- **같은 점**: `moveit_simple_controller_manager` 처럼 "정해진 액션 이름으로 FollowJointTrajectory 를 보낸다".
- **다른 점**: YAML 의 controller 목록이나 관절 나누기 (`controller_names`, `joints`) 가 없고 **액션 하나** 만 쓴다. 궤적을 관절별로 여러 controller 에 나누지 않는다. controller 를 바꾸는 일은 플러그인이 아니라 `moveit_executor` 가 보내기 전에 한다.

## 주의와 한계

- planner 는 궤적의 관절 이름을 `joint_names` + `gripper_joint` (기본 `gripper_left_joint`, 비우면 그리퍼 없음) 로 만든다. JTC 의 `joints` 가운데 하나라도 궤적에 없으면 JTC 가 `INVALID_TRAJECTORY` 로 끝낸다 (그래서 gripper 관절도 JTC 에 있어야 한다).
- JTC 가 켜져 있지 않으면 goal 이 거절된다. `moveit_executor` 가 먼저 켜 보려 한다 ([move_group 의 주의](move_group_KO.md#주의와-한계)).

## 함께 볼 문서

- [moveit 개요](README_KO.md) · [move_group](move_group_KO.md)
- [JointTrajectoryController](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md#내장-controller-builtin_controllers) · [control 개요](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_manipulation/controllers/`](../../include/srf_manipulation/controllers/) · [`src/controllers/`](../../src/controllers/)
