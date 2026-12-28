English · [한국어](controllers_KO.md)

# controllers — trajectory execution plugin (SimpleControllerManager)

> **Summary**: A plugin of `moveit_executor` that sends the `JointTrajectory` produced by `moveit_planner` to a `FollowJointTrajectory` action with a fixed name (default `joint_trajectory_controller/follow_joint_trajectory`) and handles cancellation.

## When to use

- When a trajectory planned by MoveGroup runs on [JointTrajectoryController](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md#built-in-controllers-builtin_controllers) (automatic).
- To send trajectories somewhere else (directly to a simulator, a different action name, split across several controllers), replace this plugin.

## Flow diagram

```mermaid
sequenceDiagram
  participant EX as moveit_executor
  participant SCM as SimpleControllerManager
  participant JTC as joint_trajectory_controller
  EX->>SCM: initialize(node, "controller_manager", joint_names)
  Note over SCM: declare parameter controller_manager.action<br/>create ActionClient
  EX->>SCM: send(JointTrajectory)
  SCM->>JTC: send_goal(trajectory, goal_time_tolerance=0.5)
  JTC-->>SCM: accepted / rejected
  SCM-->>EX: ClientGoalHandle (nullptr on exception)
  EX->>SCM: cancel(handle)  (on cancel)
  SCM->>JTC: cancel_goal
```

## How it works

- `initialize` reads the `<name>.action` parameter (= `controller_manager.action`) and creates an action client for that name. The joint names passed in are stored but not used.
- `send` sends the goal with `goal_time_tolerance` **fixed at 0.5 s** (JTC uses its own parameter instead). If sending throws, it returns `nullptr`.
- The executor tracks progress and results through the handle's `accepted()`, `status()`, and `result()`.

## Interface

### Plugin contract

```cpp
#include "srf_manipulation/controllers/controller_manager.hpp"  // declares this, in namespace srf_manipulation

class MoveItControllerManagerPlugin {
  virtual bool initialize(srf_engine::Node& node, const std::string& name, const std::vector<std::string>& joints) = 0;
  virtual std::shared_ptr<srf_manipulation::FollowJointTrajectoryHandle> send(const srf_engine::msgs::control::JointTrajectory& trajectory) = 0;
  virtual bool cancel(const std::shared_ptr<srf_manipulation::FollowJointTrajectoryHandle>& handle) = 0;
  virtual std::string type() const = 0;
};
```

### Actions (client)

| Name | Type |
|---|---|
| value of `controller_manager.action` | `control_msgs/FollowJointTrajectory` |

### Parameters (declared on the `moveit_executor` node)

| Name | Type | Default | Description |
|---|---|---|---|
| `controller_manager.action` | string | `"joint_trajectory_controller/follow_joint_trajectory"` | Action name to send to (read-only) |

Registered name: `srf_moveit/SimpleControllerManager` (`builtin_controller_managers()`).

## Example

```cpp
#include "srf_manipulation/nodes/moveit_executor_node.hpp"

srf_manipulation::MoveItExecutorNode executor(context, "moveit_executor",
    {{"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")},
     {"controller_manager.action", std::string("arm_controller/follow_joint_trajectory")}});
```

If the JTC on the controller_manager side is named `arm_controller` and its `action_name` is the default (`follow_joint_trajectory`), the action name is `arm_controller/follow_joint_trajectory`.

## Compared with ROS 2 MoveIt

- **Same**: like `moveit_simple_controller_manager`, it "sends FollowJointTrajectory to a fixed action name".
- **Different**: there is no YAML controller list or joint mapping (`controller_names`, `joints`); it uses **a single action**. It does not split a trajectory by joint across multiple controllers. The plugin itself does not switch controllers; `moveit_executor` does, before sending.

## Caveats and limitations

- The planner builds the trajectory's joint names from `joint_names` + `gripper_joint` (default `gripper_left_joint`, empty = no gripper). If any joint in the JTC's `joints` is missing from the trajectory, the JTC ends with `INVALID_TRAJECTORY` (which is why the gripper joint must also be in the JTC).
- If the JTC is inactive, the goal is rejected. `moveit_executor` tries to start it first ([move_group caveats](move_group.md#caveats-and-limitations)).

## Related docs

- [moveit overview](README.md) · [move_group](move_group.md)
- [JointTrajectoryController](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md#built-in-controllers-builtin_controllers) · [control overview](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control.md)
- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md)

## Source locations

- [`include/srf_manipulation/controllers/`](../../include/srf_manipulation/controllers/) · [`src/controllers/`](../../src/controllers/)
