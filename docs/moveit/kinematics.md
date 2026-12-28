English · [한국어](kinematics_KO.md)

# kinematics — kinematics plugin (ArmChainKinematics)

> **Summary**: A `moveit_planner` plugin that uses the arm chain extracted from the URDF, with any number of joints, to compute "joint angles → tool tip position (FK)" and "where the tool tip should be → joint angles (IK)".

## When to use

- When `moveit_planner` converts a `target_pose` goal into a joint target (automatic).
- For a different arm structure or an analytic IK, **replace this plugin with your own**.

## Flow diagram

```mermaid
flowchart TD
  Q["KinematicsQuery<br/>target (x,y,z) · pitch_down · seed · fast"] --> G{"OpenMANIPULATOR-X<br/>geometry?"}
  G -- yes --> A["Closed form: up to 4 solutions<br/>(2 base directions × 2 elbows)<br/>checked with FK, nearest to the seed"]
  A --> OUT
  G -- no --> S["Multiple start points<br/>seed, seed + direction estimate, 8 canonical poses"]
  S --> L["Up to 260 iterations per start point<br/>numerical Jacobian (perturb each joint by 1e-6)<br/>damped least squares Δq = (JᵀJ + λ²I)⁻¹ Jᵀe, λ=0.02<br/>max 0.35 rad per step, halved until cost decreases"]
  L --> C{"position error < 0.3 mm<br/>and pitch error < 3e-3 rad?"}
  C -- yes --> R["Solution nearest to the seed"]
  C -- no --> L
  R --> OUT["KinematicsResult<br/>success · solution · error"]
```

## How it works

- **Chain**: `moveit_planner` receives `robot_description`, collects the joints between `base_link` and `tip_link` with `ArmChain::from_urdf(robot, base_link, tip_link, joint_names)`, and uses the joints in `joint_names` as the actuated joints. Joint limits come from the planner's `lower_limits`/`upper_limits` when they have one value per joint, otherwise from the URDF.
- **Target of an arm of 4 joints**: 3 for tool tip position + **pitch_down** (the angle at which the approach axis +x points down; 0 = horizontal, + = down). On a 4-axis arm, yaw is determined by position. Pitch is clamped to ±1.5 rad.
- **Target of other arms**: `orientation` of the tip in `base_link`. 6 joints or more follow all of it, 5 joints the direction of +x, 3 or fewer only the position. Solved numerically, within 0.2 mm and 1e-3 rad.
- **IK, closed form**: used when the chain is `base_link` → `end_effector_link` with `joint1` … `joint4`, joint1 about z, the others about y, and links along x (the check is on the URDF, not on a robot name). At most 4 solutions; one that is up to 0.02 rad outside a joint limit is moved onto the limit when the tip then stays within 2 mm and 0.57°. When this geometry fits but no solution exists, IK fails with the joint and limit in the text; the numerical solver is **not** tried.
- **IK, numerical** (every other 4-joint chain): as shown above, solves with damped least squares (Levenberg–Marquardt family) from several start points, clamping to joint limits on each iteration. A result within 0.8 mm and 8e-3 rad is accepted. With `fast=true`, it returns as soon as a solution near the seed is found (for the planner's straight-line path samples and drag previews).
- **FK**: `get_position_fk(joints)` returns the chain's TCP position (`ArmChain::tcp`).

## Interface (plugin contract)

```cpp
#include "srf_manipulation/kinematics/kinematics_base.hpp"  // declares these, in namespace srf_manipulation

struct KinematicsQuery  { srf_engine::msgs::Vector3 target; double pitch_down = 0.0; srf_manipulation::Joints seed; bool fast = false; };
struct KinematicsResult { bool success = false; srf_manipulation::Joints solution; std::string error; };

class MoveItKinematicsPlugin {
  virtual bool initialize(srf_engine::Node& node, const std::string& name, const srf_manipulation::ArmChain& chain);
  virtual KinematicsResult search_position_ik(const KinematicsQuery& query) const = 0;
  virtual srf_engine::msgs::Vector3 get_position_fk(const srf_manipulation::Joints& joints) const = 0;
  virtual std::string type() const = 0;
};
```

| Registered name | Class | Parameters |
|---|---|---|
| `srf_moveit/ArmChainKinematics` | `ArmChainKinematics` | None (selected via `moveit_planner`'s `kinematics.plugin`) |

There are no topics or services. The `name` passed to `initialize` is `"kinematics"` (declare any parameters as `kinematics.*`).

## Example

```cpp
#include "srf_manipulation/nodes/moveit_planner_node.hpp"

class MyIk final : public srf_manipulation::MoveItKinematicsPlugin {
 public:
  srf_manipulation::KinematicsResult search_position_ik(const srf_manipulation::KinematicsQuery& q) const override {
    srf_manipulation::KinematicsResult r;
    // analytic IK using chain_ (const ArmChain*) …
    r.success = chain_->ik(q.target, q.pitch_down, q.seed, r.solution, r.error, q.fast);
    return r;
  }
  srf_engine::msgs::Vector3 get_position_fk(const srf_manipulation::Joints& j) const override { return chain_->tcp(j); }
  std::string type() const override { return "my_pkg/MyIk"; }
};

auto kinematics = srf_manipulation::builtin_kinematics();
kinematics.add("my_pkg/MyIk", [] { return std::make_unique<MyIk>(); });
srf_manipulation::MoveItPlannerNode planner(context, "moveit_planner", {{"kinematics.plugin", std::string("my_pkg/MyIk")}},
                          kinematics);
```

## Compared with ROS 2 MoveIt

- **Same**: IK/FK split out into a plugin as in `kinematics_base`, with the names `search_position_ik` / `get_position_fk`.
- **Different**: what the target means follows the joint count (4: position + pitch, 5: position + the direction the tip points, 6 or more: the full pose); closed form or our own numerical IK rather than KDL; the chain is passed in from a topic rather than a `robot_description` parameter.

## Caveats and limitations

- An arm of 5 joints reaches few of the directions you can ask for: then IK fails instead of coming close.
- Checked with arms of 5, 6 and 7 joints made up for the tests, not on a real one.
- A pose can have several solutions, and which one comes out depends on the seed. The planner passes the current joints as the seed so the nearest solution is chosen.

## Related docs

- [moveit overview](README.md) · [move_group](move_group.md) · [planners](planners.md)
- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md)

## Source locations

- [`include/srf_manipulation/kinematics/`](../../include/srf_manipulation/kinematics/) · [`src/kinematics/`](../../src/kinematics/)
- [`src/arm_chain.cpp`](../../src/arm_chain.cpp) — `ArmChain::ik` · `fk` · `from_urdf`
