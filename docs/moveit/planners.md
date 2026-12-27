English · [한국어](planners_KO.md)

# planners — arm trajectory planners (Cartesian, JointSpace, RRTConnect, TrajOpt)

> **Summary**: A `moveit_planner` plugin that connects start joints to goal joints by a **straight tool-tip line (Cartesian)** or **joint-space interpolation**, and builds a trajectory timed with a trapezoidal velocity profile.

## When to use

| Registered name (`planner.plugin`) | Class | Use when |
|---|---|---|
| `srf_moveit/CartesianPlanner` | `CartesianPlanner` | **Default.** With `cartesian=true` in the goal, for when the tool tip must move straight (grasp approach, lifting). With `cartesian=false`, joint space |
| `srf_moveit/JointSpacePlanner` | `JointSpacePlanner` | **Always joint space**, regardless of the goal (fastest and most reliable; the tool tip path is curved) |
| `srf_moveit/RRTConnectPlanner` | `RRTConnectPlanner` | **Goes round obstacles** seen in the 3D map. Joint space; needs `read_esdf_world` ([below](#obstacles-from-the-3d-map)), otherwise it refuses |
| `srf_moveit/TrajOptPlanner` | `TrajOptPlanner` | The same obstacles, with one smooth path instead of stopping at corners. Needs `read_esdf_world`. **New: compared with the others only in unit tests so far** ([below](#trajectory-optimisation)) |

## Flow diagram

```mermaid
flowchart TD
  R["PlanningRequest<br/>start, goal, cartesian, velocity/accel limits, sample_time"] --> C{"cartesian?"}
  C -- no --> J["Joint-space plan"]
  C -- yes --> K["Cartesian plan<br/>TCP along a straight line, pitch linear too<br/>IK every sample_time (fast, previous solution as seed)"]
  K -- "IK failure · too long (>4000 points)<br/>· still over limits after 6 reductions" --> J2["Fall back to joint space<br/>fallback = true"]
  K -- "joint velocity/accel limit exceeded" --> SL["Reduce TCP velocity/accel and retry (up to 6 times)"]
  SL --> K
  K --> OK["Trajectory (cartesian=true)"]
  J --> OK2["Trajectory (cartesian=false)"]
  J2 --> OK3["Trajectory (fallback=true, note=reason)"]
```

## How it works

- **Joint space**: computes a trapezoidal (accelerate → cruise → decelerate) timing from the change of the joint that moves the most, and interpolates all joints at the same ratio (they start and arrive together). Points come out at `sample_time` intervals, and the last point is exactly the goal. If the resulting max joint velocity exceeds 1.08× the limit, planning fails.
- **Cartesian**: gets two TCP points and two pitch values from FK of the start and goal joints, times "distance + 0.15 × pitch change" with a trapezoid, and runs IK at each point. If joint velocity exceeds 1.05× the limit or acceleration exceeds 1.25×, it lowers TCP velocity and acceleration and resamples.
- A `Trajectory` holds the points (4 joints + time), the TCP path (for the viewer's `moveit_path`), the length, and `cartesian`, `fallback`, and `note`. On fallback, move_group appends "Cartesian 실패 → joint-space 대체" ("Cartesian failed → joint-space fallback") to the status text.

## Obstacles from the 3D map

With `read_esdf_world: true` (default `false`) `moveit_planner` asks `esdf_service_name` (`nvblox_msgs/srv/EsdfAndGradients`, served by `EsdfNode` of srf-point-cloud-reconstruction) for a box around the arm on every plan, and builds a planning scene ([`planning_scene.hpp`](../../include/srf_manipulation/planning_scene.hpp)). In this order a cell is:

1. **free** inside the robot's present body and one cell around it,
2. **blocked** by an object, or within `collision_padding` of one, also where the robot has passed before,
3. **free** when nobody has seen it: only objects the map has seen block the arm (like `allow_unknown: true` of nav2). `unseen_space` can be stricter: `blocked`, or `swept_free` = blocked except where the robot's own body has passed (and one cell around it).

The arm's own links are checked against each other too, keeping `self_collision_padding` (pairs of the SRDF's `disable_collisions` are not). The path of every planner is checked, not only RRTConnect's: a straight path that hits something is refused with the reason in `error_msg`. `read_esdf_world` can be switched while running; each time it is switched on, where the body has passed (`swept_free`) starts out empty. No map, a map older than `esdf_max_age`, or a collision mesh that cannot be read → no plan.

`RRTConnectPlanner` tries the straight joint-space line first, then grows two trees for up to `allowed_planning_time`, shortens the path, and stops at every corner. Poses are checked every 0.01 rad, so between two checked poses the arm can come up to about 5 mm closer than `collision_padding`. The seed is fixed: the same map and goal give the same path.

A wrist camera cannot see all around its own arm. With `unseen_space: free` (the default) the arm moves anyway, so an object the camera has not seen is **not** avoided. With `blocked` most goals are refused, also after [looking around](move_group.md#services).

To grasp, name the object's box in the goal's `allowed_touch_objects`: the hand may then touch what is inside it, for that goal only. Map cells spread up to 2 cm beyond an object (measured in simulation), so give a box 2 cm larger at the sides and top, without the table.

Not covered: an object held in the gripper, and moving obstacles during execution.

## Trajectory optimisation

`TrajOptPlanner` starts from 12 seeds (the straight line, the RRTConnect path, and bent copies of them) and smooths all of them at the same time: cubic B-splines, L-BFGS, a cost for time, speed / acceleration / jerk limits and distance to obstacles. The method follows the cuRobo papers (arXiv 2310.17274, 2603.05493); the code is our own. It runs on OpenCL when srf-engine was built with it, otherwise on the CPU (`device`).

```mermaid
flowchart LR
  S["12 seeds<br/>straight · RRTConnect · bent"] --> O["optimise together<br/>OpenCL or CPU"]
  O --> C{"fastest first:<br/>every point passes<br/>the scene check?"}
  C -- yes --> OK["smooth path"]
  C -- "none passes" --> R{"RRTConnect<br/>found a path?"}
  R -- yes --> P["RRTConnect path"]
  R -- no --> F["refused"]
```

The final check is the same one every planner gets, so a wrong cost can make a path slower or missing, not unchecked.

Eight benches were measured (below). It arrived about as often as RRTConnect, but planning is slower and the motions are not shorter, which is why it is not the default.

## Measured

Simulation on a laptop, 2026-12-24 (`srf-examples/tests/arm-planning`): a TurtleBot3 with OpenMANIPULATOR-X and a wrist depth camera in front of a low desk with 3–6 boxes and cans, simulated depth noise, the robot's position known exactly. 108 scenes, 379 joint goals that have a path; 163 of them only by going round something. "Reached" = MuJoCo saw no contact and the joints ended within 0.05 rad. **Not measured on a real robot yet.**

| Planner and settings | Reached | Touched an object / itself | Refused | Planning time, median / 95 % |
|---|---|---|---|---|
| `CartesianPlanner`, no map (the default) | 350 / 379 | 14 / 15 | 0 | 0.4 / 0.7 ms |
| `RRTConnectPlanner`, after looking around, `swept_free`, `smallest_piece: 10` | 326 / 379 | 0 / 0 | 53 (24 itself, 18 object, 11 unseen) | 254 / 648 ms |
| `RRTConnectPlanner`, after looking around, unseen space blocked, `smallest_piece` off | 0 / 379 | 0 / 0 | 379 (235 unseen, 131 object, 13 itself) | — |

- Planning time includes reading the map, and counts only plans that were found.
- Looking around is 65 arm poses. How long that takes on a real arm has not been measured.
- `smallest_piece` drops small floating pieces of the map. It hides false cells of the depth camera, and could hide a real small thing: do not switch it on for a real robot without measuring that.
- No numbers yet: `swept_free` without `smallest_piece`, and grasping with `allowed_touch_objects`.

An arm fixed to a bench (`srf-examples/tests/manipulator`, simulation, 2026-12-27): 8 benches with different objects, 29 ways, `unseen_space: free`, after looking around from 29 poses. Contact is what MuJoCo saw.

| Planner | Reached | Refused | Missed | Touched | Planning, mean | Motion, mean |
|---|---|---|---|---|---|---|
| `CartesianPlanner`, without the map (30 ways) | 23 | 0 | 7 | 11 | 1 ms | 2.6 s |
| `CartesianPlanner` | 10 | 19 | 0 | 0 | 45 ms | 3.2 s |
| `JointSpacePlanner` | 10 | 19 | 0 | 0 | 45 ms | 2.7 s |
| `RRTConnectPlanner` | 19 | 9 | 1 | 1 | 68 ms | 3.3 s |
| `TrajOptPlanner` | 20 | 9 | 0 | 0 | 453 ms | 3.7 s |

## Interface (plugin contract)

```cpp
#include "srf_manipulation/planners/planner_manager.hpp"  // declares these, in namespace srf_manipulation

struct PlanningRequest {
  std::array<double,4> start{}, goal{};
  bool cartesian = true;
  double max_joint_speed = 0.35, max_joint_accel = 1.0, sample_time = 0.05;
  double max_joint_jerk = 5.0;               // TrajOptPlanner only
  double cartesian_speed = 0.08, cartesian_accel = 0.25;
  std::function<std::string(const std::array<double,4>&)> why_invalid;  // empty text = this pose is fine; unset = no 3D map
  const srf_manipulation::PlanningScene* scene = nullptr;      // the scene behind why_invalid (TrajOptPlanner reads distances from it)
  double allowed_planning_time = 5.0;
};
struct PlanningResult { bool success = false; srf_manipulation::Trajectory trajectory; std::string error;
                        bool checked = false; };  // true: the planner has checked the path with why_invalid itself

class MoveItPlannerPlugin {
  virtual bool initialize(srf_engine::Node& node, const std::string& name, const srf_manipulation::ArmChain& chain,
                          const srf_manipulation::PlanOptions& options);
  virtual PlanningResult plan(const PlanningRequest& request) = 0;
  virtual std::string type() const = 0;
  virtual std::string description() const;  // default: type(); shown by query_planner_interface
 protected:
  PlanningResult run(const PlanningRequest& request, bool cartesian) const;  // default implementation (algorithm above)
};
```

The request's limits are filled from `moveit_planner` parameters (`max_joint_speed`, `max_joint_accel`, `max_joint_jerk`, `sample_time`, `cartesian_speed`, `cartesian_accel`) on every call, scaled by the goal's `speed`; a goal's `planner_id` selects another registered planner ([move_group.md](move_group.md#parameters)). The plugin has no parameters or topics of its own. The rest of `PlanOptions`, such as the TCP straight-line sample spacing, use code defaults.

## Example

```cpp
#include "srf_manipulation/nodes/moveit_planner_node.hpp"

// Always joint space
srf_manipulation::MoveItPlannerNode planner_node(context, "moveit_planner",
                          {{"planner.plugin", std::string("srf_moveit/JointSpacePlanner")}});

// Writing your own: wrap the default run() to slow things down
class SlowPlanner final : public srf_manipulation::MoveItPlannerPlugin {
 public:
  srf_manipulation::PlanningResult plan(const srf_manipulation::PlanningRequest& request) override {
    auto slow = request;
    slow.max_joint_speed *= 0.5;
    return run(slow, request.cartesian);
  }
  std::string type() const override { return "my_pkg/SlowPlanner"; }
};
auto planners = srf_manipulation::builtin_planners();
planners.add("my_pkg/SlowPlanner", [] { return std::make_unique<SlowPlanner>(); });
// MoveItPlannerNode(context, name, params, builtin_kinematics(), planners)
```

## Compared with ROS 2 MoveIt

- **Same**: planners split out into a plugin like `PlannerManager`, the concept of a Cartesian path request (`computeCartesianPath`), and a time-parameterized `JointTrajectory` result.
- **Different**: one sampling-based planner (RRTConnect) instead of OMPL, one optimiser (`TrajOptPlanner`) instead of CHOMP / STOMP. Without `read_esdf_world` obstacles and self-collision are **ignored**. On Cartesian failure it automatically switches to joint space (MoveIt returns the failure).

## Caveats and limitations

- On a joint-space path the tool tip moves along a curve and **can hit objects or the floor**. Without `read_esdf_world` there is no collision checking, so have a higher-level node choose waypoints.
- `success` is true even when a `fallback` occurs. If you need a straight line, check the result's `trajectory.fallback` or the status text (the `move_action` result does not carry this flag).

## Related docs

- [moveit overview](README.md) · [move_group](move_group.md) · [kinematics](kinematics.md) · [controllers](controllers.md)
- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md)

## Source locations

- [`include/srf_manipulation/planners/`](../../include/srf_manipulation/planners/) · [`src/planners/`](../../src/planners/)
- [`src/arm_chain.cpp`](../../src/arm_chain.cpp) — `plan_trajectory`, `plan_joint`, `plan_cartesian`
