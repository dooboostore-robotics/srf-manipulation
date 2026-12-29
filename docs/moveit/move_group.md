English · [한국어](move_group_KO.md)

# move_group — MoveGroup node

> **Summary**: Builds an arm chain from `robot_description`, handles `move_action` goals by calling `moveit_planner` (`moveit/plan`: IK → trajectory) and then `moveit_executor` (`moveit/execute`: controller), and publishes status and preview topics for the viewer.

## When to use

- When you need a higher-level node (grasping, placing, etc.) that moves the arm **by coordinates or joint angles**. In srf-examples' `recycling-ws` the mission manager calls `move_action`.
- When you want to **scrub back and forth** through a planned trajectory on screen to check it.

## Flow diagram

```mermaid
stateDiagram-v2
  [*] --> Waiting: created
  Waiting --> Ready: robot_description received<br/>→ chain ready
  Ready --> Ready: joint_states received (update current joints)
  Ready --> Planning: move_action goal (not busy)
  Planning --> Ready: failure (INVALID_GOAL / PLANNING_FAILED)<br/>or plan_only done
  Planning --> Executing: controller accepts goal
  Executing --> Ready: controller SUCCESSFUL → NONE
  Executing --> Ready: controller failure → CONTROLLER_FAILED
  Executing --> Ready: cancel → CANCELLED
```

## How it works

The work is split over three nodes in one `Context`: `MoveGroupNode` (goal intake, state, previews), `MoveItPlannerNode` (IK and trajectory, kinematics and planner plugins) and `MoveItExecutorNode` (controller-manager plugin). All three must be created; give them the same arm parameters.

1. **Build the chain**: when `robot_description` (a URDF string) arrives, move_group and moveit_planner each find the `joint_names` between `base_link` and `tip_link`, build an `ArmChain` and override the joint limits with their own `lower_limits` / `upper_limits` when those have one value per joint. The planner also creates its kinematics and planner plugins. An identical URDF is ignored.
2. **Current joints**: values from `joint_states` are used only when all `joint_names` are present (otherwise "unknown"). `gripper_joint` is remembered too.
3. **Arm errors**: the `err=a,b,c,d,e;` part of `arm_status`; any value above 0 means "in error". New goals are then rejected with `INVALID_GOAL` (the executor also refuses to run). An error that comes **during** a motion stops the arm: the executor cancels the controller goal and the result is `CONTROLLER_FAILED` with "ARM ERR — …".
4. **Plan**: move_group sends `moveit/plan` with the request and the current joints and waits up to 10 s. The planner picks the target in this order:
   1. `preset` — a pose name from the planner's `pose_names` (case-insensitive; an unknown name fails and lists the known ones)
   2. `joint_goal` with one value per joint — checked against the joint limits
   3. otherwise IK for the position and pitch of `target_pose` (rejected if `z < min_tcp_z`). The requested yaw must match the yaw the arm reaches within 0.12 rad; when the pitch is unreachable the error suggests a reachable one. With `goal_orientation_tolerance` above 0 the planner then tries other pitches in 5° steps up to that much (and the other elbow), smallest change first — also when the asked pose is blocked by the 3D map.
5. **Trajectory**: `joint_names` + `gripper_joint` (left out when that is empty); every point carries the same gripper value: `grip` clamped to `gripper_limits`. A `grip` below the lower limit (default `-1`) keeps the last commanded value (before any command, the measured one). `speed` (clamped to 0.1~4.0) scales all speed and acceleration limits.
6. **Execute** (unless `plan_only`): move_group sends `moveit/execute`. The executor switches to the trajectory controller, refuses to run if the trajectory start differs from the current joints by more than 0.08 rad, sends it through the controller-manager plugin, checks status every 10 ms and publishes feedback every 0.1 s.
7. **Viewer topics**: execution feedback updates the preview; a 1 s timer republishes status and previews. With no target yet, the current TCP becomes the target marker (`moveit_target_pose`, a handle to drag in the viewer).

### Named poses

No poses are built in. Declare them on `moveit_planner`: `pose_names` (read-only list) and, for each name, `poses.<name>` = `[joint1, joint2, joint3, joint4]` in rad (changeable at run time).

## Interface

### Actions (server)

`move_action` — `moveit_msgs/MoveGroup` (SRF's reduced version). **Goals are rejected while executing (busy).**

| Goal field | Type | Use |
|---|---|---|
| `target_pose` | PoseStamped | Tool tip position (in `base_link`) + pitch and yaw (no frame transform) |
| `joint_goal` | double[] | Joint target, one value per joint; another count is refused, empty = not used |
| `preset` | string | Pose name from `pose_names` (highest priority) |
| `cartesian` | bool (`true`) | Request a straight-line TCP plan |
| `plan_only` | bool (`false`) | Return the trajectory only, do not execute |
| `grip` | double (`-1`) | Gripper target (m); below the lower `gripper_limits` = keep the last commanded value |
| `speed` | double (`1.0`) | Speed multiplier, clamped to 0.1~4.0 |
| `goal_orientation_tolerance` | double (`0`) | How far the pitch of `target_pose` may change (rad, π at most); 0 = only the asked pitch. Not used with `joint_goal` or `preset` |
| `allowed_touch_objects` | CollisionObject[] | Boxes the hand (the SRDF `end_effector`) may touch, for this goal only. Each side above 0 and at most 0.3 m. Used only with `read_esdf_world` |
| `planner_id` | string | Planner plugin for this goal; empty = the one in use (`planner.plugin` at start, then `moveit_planner/set_plugin`) |
| `controller` | string | Controller-manager plugin for this goal; empty = `controller_manager.plugin` |

| Feedback | Value |
|---|---|
| `state` | `"executing"` |
| `progress` | elapsed / trajectory duration (0~1) |

| Result `error_code` | Value | When |
|---|---|---|
| `NONE` | 0 | Success (including plan_only) |
| `UNKNOWN` | 1 | Waiting for joint_states or the planner's URDF chain; planner not answering |
| `INVALID_GOAL` | 2 | Arm error, unknown pose, outside joint limits, below floor, IK failure, start pose changed since planning |
| `PLANNING_FAILED` | 3 | Planner failure |
| `CONTROLLER_FAILED` | 4 | Executor or controller rejected or failed; already executing |
| `CANCELLED` | 5 | Canceled: this goal, or the controller's goal by another client |

The result's `trajectory` holds the planned `JointTrajectory`. All message fields with types and units, also of `moveit/plan` and `moveit/execute`: [messages.md](../messages.md).

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | `robot_description` | `std_msgs/String` | `QOS_LATCHED` | URDF |
| In | `joint_states` | `sensor_msgs/JointState` | `QOS_DEFAULT` | Current joints |
| In | `arm_status` | `std_msgs/String` | `QOS_DEFAULT` | Only the `err=…;` part is read (`x` or blank = unknown) |
| Out | `moveit_status` | `std_msgs/String` | `QOS_DEFAULT` | Human-readable status text ("Plan OK: 61 pts, 3.00 s, Cartesian [srf_moveit/CartesianPlanner]", "Execute: 40%") |
| Out | `moveit_state` | `std_msgs/String` | `QOS_DEFAULT` | `tcp=x,y,z;pitch=deg;[rpy=roll,pitch,yaw;]frame=base_link;grip=mm;points=N;duration=s;index=i;executing=0/1;has_plan=0/1;err=0/1;touch=x,y,z,qx,qy,qz,qw,dx,dy,dz\|…` — `touch`: the `allowed_touch_objects` boxes of the current or last goal, in `base_link` when the goal came, full lengths in metres; empty when the goal has none. `rpy` (degrees): how the tip is turned, only from an arm that does not have 4 joints. `frame`: the name in the parameter `base_link` |
| Out | `moveit_arm` | `nav_msgs/Path` | `QOS_DEFAULT` | Link transforms of the preview pose (in `base_link`) |
| Out | `moveit_path` | `nav_msgs/Path` | `QOS_DEFAULT` | Planned TCP path (only when it changes) |
| Out | `moveit_target_pose` | `geometry_msgs/PoseStamped` | `QOS_DEFAULT` | Target tool tip pose |
| In | `trajectory_execution_event` | `std_msgs/String` | `QOS_DEFAULT` | `"stop"` ends the goal being planned or run with `CANCELLED`, whoever sent it, and ends `look_around`, also between two poses. Other values are ignored. MoveIt's name; no parameter changes it |

`moveit_planner` reads `robot_description`, and with `read_esdf_world` also `joint_states` and `tf` (which cells the body has passed through). `moveit_executor` reads `joint_states` and `arm_status`.

### Services

| Name | Request → Response | Description |
|---|---|---|
| `<node_name>/scrub` (default `move_group/scrub`) | `std_msgs/String` (point index) → `std_msgs/Bool` | Shows the i-th pose of the planned trajectory on `moveit_arm`. `false` while executing or with no plan |
| `<node_name>/look_around` (default `move_group/look_around`) | `std_srvs/SetBool` → success, message | Not in MoveIt. `true` moves the wrist camera through the `look_around.*` poses so that the 3D map around the arm fills up, then returns to the starting pose; `false` or `"stop"` on `trajectory_execution_event` ends it at once. It passes through space **nobody has seen** (seen objects are still avoided), so it never starts by itself: a person checks the surroundings and calls it. Needs `read_esdf_world` |

### Actions (client) and services (client)

| Node | Name | Kind |
|---|---|---|
| move_group | `moveit/plan`, `moveit/execute` | action clients |
| moveit_executor | `controller_manager.action` (default `joint_trajectory_controller/follow_joint_trajectory`) | action client ([controllers.md](controllers.md)) |
| moveit_executor | `controller_manager.switch_service` | service client, called before every execution |

The planner publishes `moveit/planner_list` and the executor `moveit/controller_list` (`std_msgs/String`, comma-separated, latched).

`<move_group>/query_planner_interface` (`moveit_msgs/srv/QueryPlannerInterfaces`) forwards to the planner's `moveit/query_planner_interface`: one entry with `name` = the `description()` of the planner in use, `pipeline_id` = the planner node name and `planner_ids` = the registered planner types (what `planner_id` accepts). No planner node → empty list.

| Service of moveit_planner | Request → Reply (`std_msgs/String`) |
|---|---|
| `moveit_planner/list_plugins` | (ignored) → JSON `{"current": id, "loaded": [{"id", "type", "description"}], "available": [{"type", "description"}]}`. Here an id is the type itself |
| `moveit_planner/set_plugin` | a planner type → `{"ok": true}` or `{"ok": false, "error": "…"}`. Goals without `planner_id` use it from the next plan on. Works before `robot_description` too, and the choice stays when a new one arrives. Called while a plan is running it answers at once and the planner is prepared by the next plan, whose goal then carries the error if that fails |

Same services as srf-nav's servers ([srf-engine plugins](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins.md)).

### Parameters

`move_group`:

| Name | Type | Default | Description |
|---|---|---|---|
| `base_link` / `tip_link` | string | `"base_link"` / `"end_effector_link"` | Chain ends; `base_link` is the output frame (read-only) |
| `joint_names` | string[] | `["joint1","joint2","joint3","joint4"]` | The joints of the arm, any number (read-only) |
| `gripper_joint` | string | `"gripper_left_joint"` | Added at the end of the trajectory; empty = no gripper (read-only) |
| `lower_limits` / `upper_limits` | double[] | `[-π, -2.2, -2.0, -2.0]` / `[π, 2.2, 2.0, 2.2]` | Joint limits, override the URDF; changeable |
| `gripper_limits` | double[] | `[0.0, 0.03]` | Gripper range [m] |
| `min_tcp_z` | double | `0.02` | Not used by `move_action` here; the planner's own value applies |
| `look_around.pan` / `look_around.tilt` / `look_around.pose` | double[] | `[]` | Poses of `look_around`: every `pan` for every `tilt`, the other joints as in `pose` (one value for each joint) [rad]. Empty = the service refuses |
| `look_around.pan_joint` / `look_around.tilt_joint` | string | `""` | The joints that `pan` and `tilt` turn; empty = the first and the last of `joint_names` |
| `look_around.settle_time` | double ≥ 0 | `0.5` | Pause at each pose [s] |
| `enable_moveit_status`, `enable_moveit_state`, `enable_moveit_arm`, `enable_moveit_path`, `enable_moveit_target_pose` | bool | `true` | Publish that topic; changeable at run time |

`moveit_planner` — the same `base_link`, `tip_link`, `joint_names`, `gripper_joint`, limits, `gripper_limits` and `min_tcp_z`, plus:

| Name | Type | Default | Description |
|---|---|---|---|
| `max_joint_speed` / `max_joint_accel` | double > 0 | `0.35` / `1.0` | rad/s, rad/s² |
| `max_joint_jerk` | double > 0 | `5.0` | rad/s³, only for `TrajOptPlanner`. Not a measured value |
| `device` | string | `"auto"` | Where `TrajOptPlanner` computes: `auto`, `cuda`, `gpu`, `mps` or `cpu` (read-only) |
| `cartesian_speed` / `cartesian_accel` | double > 0 | `0.08` / `0.25` | TCP m/s, m/s² |
| `sample_time` | double > 0 | `0.05` | Trajectory point spacing [s] |
| `read_esdf_world` | bool | `false` | Check every path against the 3D map ([planners.md](planners.md#obstacles-from-the-3d-map)); can be switched while running. The five below are read-only |
| `esdf_service_name` | string | `"esdf/get_esdf_and_gradient"` | Where the map comes from |
| `world_frame` | string | `"odom"` | Frame of the map |
| `grid_center_m` / `grid_size_m` | double[3] | `[]` | Box to ask for: center in `base_link`, edge lengths. Must hold everything the arm can reach |
| `robot_description_semantic` | string | `""` | The SRDF text |
| `unseen_space` | string | `"free"` | What space nobody has seen is: `free` (only seen objects block), `swept_free` or `blocked` |
| `collision_padding` | double, 0–0.2 | `0.01` | Distance to keep from objects [m], rounded up to whole cells |
| `self_collision_padding` | double, 0–0.05 | `0.004` | Distance to keep between the robot's own links [m], rounded up to 4 mm steps; 0 = only an overlap counts (read-only) |
| `self_collision_pairs` | string[] | `[]` | Link pairs with a distance of their own, as `link4/wrist_bracket` (read-only) |
| `self_collision_paddings.<pair>` | double, 0–0.05 | `self_collision_padding` | The distance of that pair [m] (read-only) |
| `esdf_max_age` | double > 0 | `2.0` | Refuse a map whose last cloud is older [s] |
| `allowed_planning_time` | double, 0–8 | `5.0` | RRTConnect gives up after this [s]; move_group waits 10 s for a plan |
| `kinematics.plugin` | string | `"srf_moveit/ArmChainKinematics"` | read-only |
| `planner.plugin` | string | `"srf_moveit/CartesianPlanner"` | read-only |
| `pose_names` | string[] | `[]` | Named poses (read-only) |
| `poses.<name>` | double[4] | — | Joint values of that pose |

`moveit_executor`:

| Name | Type | Default | Description |
|---|---|---|---|
| `joint_names` | string[] | `["joint1","joint2","joint3","joint4"]` | read-only |
| `controller_manager.plugin` | string | `"srf_moveit/SimpleControllerManager"` | read-only |
| `controller_manager.action` | string | `"joint_trajectory_controller/follow_joint_trajectory"` | Declared by SimpleControllerManager (read-only) |
| `controller_manager.switch_service` | string | `"controller_manager/switch_controller"` | Empty = do not switch |
| `controller_manager.trajectory_controller` | string | `"joint_trajectory_controller"` | Started before execution |
| `controller_manager.manual_controller` | string | `"arm_command_controller"` | Stopped before execution |

## Example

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

Sending a goal:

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

The same `Context` must contain a node that publishes `robot_description` (robot_state_publisher, etc.) and a [controller_manager](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md) with JTC and JSB active.

## Compared with ROS 2 MoveIt

- **Same**: the action name `move_action`, the "model → IK → plan → FollowJointTrajectory execution" structure, and kinematics, planner, and controller manager split out into plugins.
- **Different**: see the [comparison table in the overview](README.md#compared-with-ros-2-moveit). Notably: collision checking only with `read_esdf_world` (off by default), `planner_id` and `controller` pick a single plugin per goal (no pipeline).

## Caveats and limitations

- The executor switches controllers (`switch_controller`, non-strict) before every execution; a failed switch is only logged, and an inactive JTC then ends in `CONTROLLER_FAILED`.
- `moveit_*` topics are output only. The handlers for topic input (target, preset, Plan, Execute) are in the source but **not subscribed**. Give goals through `move_action` or the services.
- The stop arm button ("팔 멈추기") of the web and Qt `manipulator` panels publishes `"stop"` and then calls the robot's `arm/stop` (`srf_manipulation::stop_arm`, `stop_arm.hpp`). Without an answer from `arm/stop` the panel shows in red that the stop is not confirmed. It stops what `move_group` runs: an arm driven some other way (a joint command topic, a policy) stops only if the app's `arm/stop` stops it. An `arm/stop` that publishes `"stop"` itself should publish it to its own app only (`net::app_id(context().id())`), or a relaying viewer passes it on to the other robots. It is not the E-STOP: that one stops the whole robot and is in the window of the viewers that chooses the apps ([opencr-srf](https://github.com/dooboostore-robotics/opencr-srf#e-stop)).
- Goals run one at a time. A new goal during execution is rejected (no preemption); cancel first to change it.
- `target_pose.header.frame_id` is ignored. Always give coordinates in `base_link`.

## Related docs

- [architecture](../architecture.md) · [messages](../messages.md) · [moveit overview](README.md) · [kinematics](kinematics.md) · [planners](planners.md) · [controllers](controllers.md)
- [JointTrajectoryController](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md#built-in-controllers-builtin_controllers) · [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md)

## Source locations

- [`include/srf_manipulation/nodes/move_group_node.hpp`](../../include/srf_manipulation/nodes/move_group_node.hpp)
- [`src/nodes/move_group_node.cpp`](../../src/nodes/move_group_node.cpp)
- [`include/srf_manipulation/msgs.hpp`](../../include/srf_manipulation/msgs.hpp)
