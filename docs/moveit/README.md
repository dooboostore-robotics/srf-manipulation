English · [한국어](README_KO.md)

# moveit — arm motion planning and execution (MoveGroup)

> **Summary**: A scaled-down MoveIt `move_group`. Given "move the tool tip here" or "move the joints to these angles" over `move_action`, it uses an arm chain built from the URDF to go all the way from **IK → trajectory planning → execution on JointTrajectoryController**.

## When to use

- When you want to give a 4-axis arm (structured like OpenMANIPULATOR-X) a target as **tool tip (TCP) position and pitch-down angle**.
- When you want to build and run a **smooth, timed trajectory** to joint targets or named poses (`pose_names`).
- When you want **only the trajectory**, without executing it, for preview or inspection (`plan_only`).

## Components at a glance

| Doc | Contents |
|---|---|
| [move_group.md](move_group.md) | `MoveGroupNode` node — `move_action`, topics, `scrub` and `look_around` services, parameters of all three nodes |
| [kinematics.md](kinematics.md) | Kinematics plugin — `ArmChainKinematics` (URDF chain, closed-form or numerical IK, FK) |
| [planners.md](planners.md) | Planner plugins — `CartesianPlanner` (straight line, joint-space fallback on failure), `JointSpacePlanner`, `RRTConnectPlanner` and `TrajOptPlanner` (go round obstacles in the 3D map); measured results |
| [controllers.md](controllers.md) | Execution plugin — `SimpleControllerManager` (sends via FollowJointTrajectory) |

## Big picture

```mermaid
flowchart LR
  CLIENT["client"] -- "move_action" --> MG["move_group"]
  MG -- "moveit/plan" --> PL["moveit_planner<br/>kinematics + planner plugins"]
  MG -- "moveit/execute" --> EX["moveit_executor<br/>controller_manager plugin"]
  EX -- "follow_joint_trajectory" --> JTC["JointTrajectoryController"]
  EX -- "switch_controller" --> CM["controller_manager"]
  JTC -- "position command" --> HW["hardware (Control)"]
  HW --> JSB["JointStateBroadcaster"]
  JSB -- "joint_states" --> MG & EX
  RD[["robot_description"]] --> MG & PL
  AS[["arm_status"]] --> MG & EX
  ESDF[["3D map (EsdfNode)<br/>only with read_esdf_world"]] -.-> PL
  MG -- "moveit_status / moveit_state / moveit_arm<br/>moveit_path / moveit_target_pose" --> VIZ["viewer"]
  VIZ -- "scrub · look_around" --> MG
```

## One move_action, step by step

```mermaid
sequenceDiagram
  autonumber
  participant CL as client
  participant MG as move_group
  participant PL as moveit_planner
  participant EX as moveit_executor
  participant JTC as joint_trajectory_controller

  CL->>MG: move_action (preset / joint_goal / target_pose)
  alt already running (busy)
    MG-->>CL: goal rejected
  end
  MG->>MG: check joint_states and arm errors
  MG->>PL: moveit/plan (request, current joints)
  PL->>PL: named pose / joint limits / IK, then planner plugin
  PL-->>MG: trajectory (timed points + gripper)
  alt plan_only
    MG-->>CL: result NONE + trajectory
  else execute
    MG->>EX: moveit/execute
    EX->>EX: switch to trajectory controller, check start pose
    EX->>JTC: follow_joint_trajectory
    EX-->>MG: feedback (progress 0~1)
    MG-->>CL: feedback
    JTC-->>EX: SUCCESSFUL
    EX-->>MG: result
    MG-->>CL: result NONE + trajectory
  end
```

## Choosing plugins

The kinematics and planner plugins belong to `moveit_planner`, the controller-manager plugin to `moveit_executor`. All three are selected by **parameter string → registry** ([srf-engine plugins](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins.md)), and you can swap in a different registry through a constructor argument. The planner is also switched at run time with [`moveit_planner/set_plugin`](move_group.md).

| Parameter | Default | Default registry | Base class |
|---|---|---|---|
| `kinematics.plugin` | `srf_moveit/ArmChainKinematics` | `builtin_kinematics()` | `MoveItKinematicsPlugin` |
| `planner.plugin` | `srf_moveit/CartesianPlanner` | `builtin_planners()` | `MoveItPlannerPlugin` |
| `controller_manager.plugin` | `srf_moveit/SimpleControllerManager` | `builtin_controller_managers()` | `MoveItControllerManagerPlugin` |

`moveit_planner` calls `initialize(*this, "kinematics" | "planner", …)` **after** `robot_description` arrives and the chain is built, and again when a new one arrives; the executor creates its plugin at construction (`initialize(*this, "controller_manager", …)`).

## Compared with ROS 2 MoveIt

| | MoveIt 2 | SRF |
|---|---|---|
| Action | `move_action` (`moveit_msgs/MoveGroup`, full MotionPlanRequest) | `move_action` — only `target_pose`, `joint_goal`, `preset`, `cartesian`, `plan_only`, `grip`, `speed`, `planner_id`, `controller`, `goal_orientation_tolerance`, `allowed_touch_objects` |
| Robot model | URDF + SRDF, any DOF | One chain from the URDF, any number of joints (+ `gripper_joint`) |
| IK | Plugins such as KDL, TRAC-IK | Closed form for the OpenMANIPULATOR-X geometry, numerical otherwise — 3 position + 1 pitch |
| Planning | OMPL, Pilz, CHOMP | Default: TCP straight-line or joint-space interpolation (trapezoidal velocity), no obstacle avoidance. With the 3D map: `RRTConnectPlanner`, `TrajOptPlanner` |
| Collision checking / planning scene | Yes | Off by default (only a `min_tcp_z` floor height check). `read_esdf_world: true` checks every path against the objects in the 3D map and the arm itself; no objects by name, no attached object |
| Execution | MoveItSimpleControllerManager → FollowJointTrajectory | Same structure (`SimpleControllerManager`) |
| Plugin loading | pluginlib | Static registry; the default planner can be switched at run time |

## Related docs

- [architecture](../architecture.md) — parts, threads, cancel and failure, states · [messages](../messages.md) — every field
- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md)
- [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md) — JointTrajectoryController, JointStateBroadcaster, controller_manager
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) — the driving stack, with the same plugin structure

## Source locations

- [`include/srf_manipulation/`](../../include/srf_manipulation/) · [`src/`](../../src/)
- [`include/srf_manipulation/arm_chain.hpp`](../../include/srf_manipulation/arm_chain.hpp) · [`src/arm_chain.cpp`](../../src/arm_chain.cpp) — the chain, IK, and trajectory computation
- [`include/srf_manipulation/msgs.hpp`](../../include/srf_manipulation/msgs.hpp) — `MoveGroupGoal/Feedback/Result`, `MOVE_ACTION`
- [`tests/test_manipulation.cpp`](../../tests/test_manipulation.cpp) — `moveit_move_group_action_with_plugins`
