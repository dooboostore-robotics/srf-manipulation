English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: Three nodes share one goal — `move_group` takes it, `moveit_planner` finds the path, `moveit_executor` sends it to the controller — and `arm_servo` is a separate way to the arm for moving targets. Topics and parameters: [move_group](moveit/move_group.md). Message fields: [messages](messages.md).

## Parts

```mermaid
flowchart TB
  APP["app · viewer"] -- "move_action" --> MG
  subgraph lib["srf-manipulation, one Context"]
    MG["MoveGroupNode<br/>takes the goal, shows the state"]
    PL["MoveItPlannerNode<br/>IK · path · 3D map check"]
    EX["MoveItExecutorNode<br/>sends the trajectory"]
    AS["ArmServoNode<br/>follows a moving target"]
  end
  MG -- "moveit/plan" --> PL
  MG -- "moveit/execute" --> EX
  EX -- "FollowJointTrajectory" --> CTL["srf-control<br/>controllers"]
  APP -- "arm_servo/target" --> AS
  AS -- "arm_joint_command_servo" --> MUX["srf-mux<br/>joint_state_mux"]
```

- `MoveGroupNode` plans and executes nothing itself. A planning failure and a controller failure therefore never look alike.
- `ArmServoNode` is a second, independent way to the arm: no planning, **no collision check**. The mux decides which of the two the arm follows.
- `ArmChain` (URDF chain, FK, IK, timing) is a plain struct that all of them use. `PlanningScene` is used by the planner node only.
- `SelfCollision` (`self_collision.hpp`) is for an app, no node uses it: it tells from the URDF whether the robot would touch itself, another arm of it included, along a way (`along`) or pose by pose while it moves (`Watch`). No map: people, tables and held objects are not known. It shares `RobotBody` with the planner node.

## Threads

| Work | Runs on |
|---|---|
| Subscriptions, timers and services of a node | The Context's executor, one at a time per node |
| One action goal (`move_action`, `moveit/plan`, `moveit/execute`) | A thread of its own, for as long as the goal lasts |
| `look_around` | One thread that sends itself one goal after another |
| Distance checks of `TrajOptPlanner` | OpenCL, or up to 8 CPU threads while planning |

One goal at a time: `move_group` and the executor refuse a second one (`busy`). While a plan is being computed the planner node holds its lock, so a parameter change to it waits until the plan is done (up to `allowed_planning_time`).

## Flow

The normal order of one goal is in the [moveit overview](moveit/README.md#one-move_action-step-by-step). When it does not go well:

```mermaid
sequenceDiagram
  participant C as client
  participant MG as move_group
  participant PL as moveit_planner
  participant EX as moveit_executor
  participant T as trajectory controller
  C->>MG: move_action
  MG->>PL: moveit/plan
  alt no path, IK fails, map too old
    PL-->>MG: error_code + reason
    MG-->>C: INVALID_GOAL or PLANNING_FAILED
  else path found
    PL-->>MG: trajectory
    MG->>EX: moveit/execute
    alt arm moved since planning (over 0.08 rad)
      EX-->>MG: INVALID_TRAJECTORY
      MG-->>C: INVALID_GOAL
    else client cancels
      C->>MG: cancel
      MG->>EX: cancel
      EX->>T: cancel_goal
      MG-->>C: CANCELLED
    else controller fails
      T-->>EX: not SUCCESSFUL
      MG-->>C: CONTROLLER_FAILED
    end
  end
```

A cancel that comes while the plan is still being computed takes effect after the plan is done. `"stop"` on `trajectory_execution_event` does the same as a cancel, for a goal from any client. A motor error in `arm_status` during the motion also cancels the controller goal; the result is `CONTROLLER_FAILED`.

### Checking a path against the 3D map

Only with `read_esdf_world: true` ([planners](moveit/planners.md#obstacles-from-the-3d-map)).

```mermaid
flowchart LR
  ESDF["EsdfNode<br/>box around the arm"] --> S["PlanningScene<br/>free · object · unseen"]
  URDF["URDF + SRDF<br/>body, pairs to skip"] --> S
  TF["tf · joint_states<br/>cells the body passed"] --> S
  S --> W{"why_invalid(pose)<br/>every 0.01 rad"}
  W -- "empty" --> OK["path goes out"]
  W -- "a reason" --> NO["refused, reason in error_msg"]
```

## States

The arm servo:

```mermaid
stateDiagram-v2
  [*] --> Silent
  Silent --> Following: new target and joint_states known
  Following --> Following: next target
  Following --> Stopping: no target for input_timeout
  Stopping --> Following: new target
  Stopping --> Silent: joints stand still
  Following --> Silent: enable_command off
```

While silent it publishes nothing, so the mux hands the arm back. The states of `move_group` are in [move_group](moveit/move_group.md#flow-diagram).

## Messages

[messages](messages.md): the goals, feedback and results of `move_action`, `moveit/plan` and `moveit/execute`, and the services `arm/reset` and `query_planner_interface`. Everything else is srf-engine's.
