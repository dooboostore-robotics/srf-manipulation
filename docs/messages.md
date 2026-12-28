English · [한국어](messages_KO.md)

# Messages

The message types this repository defines, in [`srf_manipulation/msgs.hpp`](../include/srf_manipulation/msgs.hpp). Types that are not here (`PoseStamped`, `JointTrajectory`, …) are srf-engine's. Units: m, rad, s.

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

## Which ones cross the network

| Name | Between apps? | Wire codec |
|---|---|---|
| `move_action` | yes | `register_codecs()`; the bytes are pinned by `tests/test_moveit_codecs.cpp` |
| `arm/reset`, `…/query_planner_interface` | yes | `register_codecs()` |
| `moveit/plan`, `moveit/execute` | **no**, only inside one `Context` | none |

There is no version field in `move_action`: when a field is added, rebuild every app that sends or receives it.

## `move_action` — `MoveGroupGoal` · `MoveGroupFeedback` · `MoveGroupResult`

A cut-down `moveit_msgs/action/MoveGroup`. The target is the first of `preset`, `joint_goal`, `target_pose`.

| Goal field | Type | Default | Unit | Meaning | In MoveIt |
|---|---|---|---|---|---|
| `target_pose` | `PoseStamped` | — | m | Tool tip pose in `base_link` (`frame_id` is ignored); pitch + = down | `goal_constraints` |
| `joint_goal` | `double[]` | empty | rad | A value for each joint, in `joint_names` order; another count is refused | `goal_constraints.joint_constraints` |
| `preset` | `string` | empty | — | A name in `pose_names` | named target (`setNamedTarget`) |
| `planner_id` | `string` | empty | — | Planner type; empty = the one in use (`moveit_planner/set_plugin`) | `request.planner_id` |
| `controller` | `string` | empty | — | Controller-manager plugin; empty = the executor's own | — |
| `cartesian` | `bool` | `true` | — | Ask for a straight tool-tip line | `computeCartesianPath` |
| `plan_only` | `bool` | `false` | — | Return the trajectory, do not move | `planning_options.plan_only` |
| `grip` | `double` | `-1` | m | Gripper target (0–0.03); below the range = keep the last commanded value | — |
| `speed` | `double` | `1.0` | × | Scales speed and acceleration, clamped to 0.1–4.0 | `max_velocity_scaling_factor` |
| `goal_orientation_tolerance` | `double` | `0` | rad | How far the pitch may change | `setGoalOrientationTolerance` |
| `allowed_touch_objects` | `CollisionObject[]` | empty | — | Boxes the hand may touch, this goal only | `Pickup.allowed_touch_objects` |

| `CollisionObject` field | Type | Unit | Meaning |
|---|---|---|---|
| `id` | `string` | — | Only for logs |
| `pose` | `PoseStamped` | m | Center of the box; empty `frame_id` = `base_link` |
| `dimensions` | `Vector3` | m | Full side lengths, each above 0 and at most 0.3 |

| Feedback field | Type | Meaning |
|---|---|---|
| `progress` | `double` | 0–1, elapsed / trajectory duration |
| `state` | `string` | `"executing"` |

| Result field | Type | Meaning |
|---|---|---|
| `error_code` | `int` | `NONE` 0 · `UNKNOWN` 1 · `INVALID_GOAL` 2 · `PLANNING_FAILED` 3 · `CONTROLLER_FAILED` 4 · `CANCELLED` 5 (not MoveIt's numbers) |
| `error_msg` | `string` | The reason, in Korean |
| `trajectory` | `JointTrajectory` | The plan |

## `moveit/plan` — `PlanGoal` · `PlanFeedback` · `PlanResult`

| Goal field | Type | Default | Meaning |
|---|---|---|---|
| `request` | `MoveGroupGoal` | — | The goal as it came |
| `start` | `double[]` | empty | Joint angles to start from [rad] |
| `has_start` | `bool` | `false` | `start` is filled; otherwise the goal is refused |
| `grip` | `double` | `0` | Gripper value for every point [m] |
| `preview` | `bool` | `false` | Only solve IK, make no trajectory |
| `through_unseen` | `bool` | `false` | May pass through space nobody has seen; only `look_around` sets it |

Feedback: `state` (`string`), not published today.

| Result field | Type | Meaning |
|---|---|---|
| `error_code` | `int` | `NONE` 0 · `INVALID_GOAL` 1 · `PLANNING_FAILED` 2 · `UNKNOWN` 3 |
| `error_msg` | `string` | The reason |
| `trajectory` | `JointTrajectory` | The joints + `gripper_joint` (unless that is empty), `time_from_start` in s |
| `goal_joints` | `double[]` | Where the plan ends [rad] |
| `cartesian` · `fallback` | `bool` | The tip moves straight · a straight line was asked for but joint space was used |
| `planner_type` | `string` | The planner that made it |

## `moveit/execute` — `ExecuteGoal` · `ExecuteFeedback` · `ExecuteResult`

| Part | Field | Type | Meaning |
|---|---|---|---|
| Goal | `trajectory` | `JointTrajectory` | What to run |
| Goal | `controller` | `string` | Controller-manager plugin; empty = the node's own |
| Feedback | `progress` · `index` · `state` | `double` · `int` · `string` | 0–1 · trajectory point by time · `"executing"` |
| Result | `error_code` | `int` | `NONE` 0 · `INVALID_TRAJECTORY` 1 · `CONTROLLER_FAILED` 2 · `CANCELLED` 3 |
| Result | `error_msg` | `string` | The reason |

## Services

| Service | Request | Response | Same as |
|---|---|---|---|
| `arm/reset` (the robot app answers) | `ArmResetRequest`: `target` = `all`, a joint name or `gripper` | `ArmResetResponse`: `success`, `message` | — (ours) |
| `<move_group>/query_planner_interface` | `QueryPlannerInterfacesRequest` (empty) | `QueryPlannerInterfacesResponse`: `planner_interfaces[]` of `name`, `pipeline_id`, `planner_ids[]` | `moveit_msgs/srv/QueryPlannerInterfaces` |

`scrub` and `look_around` use srf-engine's `std_msgs` / `std_srvs` types ([move_group](moveit/move_group.md#services)).
