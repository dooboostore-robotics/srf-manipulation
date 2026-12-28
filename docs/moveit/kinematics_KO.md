[English](kinematics.md) · 한국어

# kinematics — kinematics 플러그인 (ArmChainKinematics)

> **한 줄로**: `moveit_planner` 의 플러그인이다. URDF 에서 뽑은 팔 chain (관절 수는 상관없다) 으로 "관절 각도 → 툴 끝 위치 (FK)" 와 "툴 끝이 갈 곳 → 관절 각도 (IK)" 를 셈한다.

## 언제 쓰나

- `moveit_planner` 가 `target_pose` goal 을 관절 목표로 바꿀 때 (저절로).
- 팔의 구조가 다르거나 식으로 푸는 IK 를 따로 쓰려면 **이 플러그인을 자기 것으로 갈아 끼운다**.

## 흐름 그림

```mermaid
flowchart TD
  Q["KinematicsQuery<br/>target (x,y,z) · pitch_down · seed · fast"] --> G{"OpenMANIPULATOR-X<br/>모양인가?"}
  G -- 예 --> A["식으로 푼다: 답은 4 개까지<br/>(몸통 방향 2 × 팔꿈치 2)<br/>FK 로 확인, seed 에 가까운 것"]
  A --> OUT
  G -- 아니오 --> S["시작점 여럿<br/>seed, seed + 방향 어림, 정해 둔 자세 8 개"]
  S --> L["시작점마다 260 번까지<br/>수치 Jacobian (관절마다 1e-6 흔든다)<br/>감쇠 최소제곱 Δq = (JᵀJ + λ²I)⁻¹ Jᵀe, λ=0.02<br/>한 걸음 0.35 rad 까지, 비용이 줄 때까지 반으로"]
  L --> C{"위치 오차 < 0.3 mm<br/>이고 pitch 오차 < 3e-3 rad?"}
  C -- 예 --> R["seed 에 가장 가까운 답"]
  C -- 아니오 --> L
  R --> OUT["KinematicsResult<br/>success · solution · error"]
```

## 어떻게 도나

- **Chain**: `moveit_planner` 가 `robot_description` 을 받아 `ArmChain::from_urdf(robot, base_link, tip_link, joint_names)` 로 `base_link` 와 `tip_link` 사이의 관절을 모으고, `joint_names` 의 관절을 움직이는 관절로 쓴다. 관절 한계는 planner 의 `lower_limits`/`upper_limits` 가 관절마다 하나씩 있으면 그것을, 아니면 URDF 의 것을 쓴다.
- **관절 4 개짜리 팔의 목표**: 툴 끝 위치 3 + **pitch_down** (다가가는 축 +x 가 아래를 보는 각도; 0 = 수평, + = 아래). 4 축 팔에서 yaw 는 위치가 정한다. pitch 는 ±1.5 rad 으로 자른다.
- **다른 팔의 목표**: `base_link` 에서 본 손끝의 `orientation`. 관절이 6 개 이상이면 모두, 5 개면 +x 가 보는 방향만, 3 개 이하면 위치만 따른다. 수치로 풀고 0.2 mm · 1e-3 rad 안이면 답이다.
- **IK, 식으로**: chain 이 `base_link` → `end_effector_link` 이고 관절이 `joint1` … `joint4`, joint1 은 z 둘레, 나머지는 y 둘레, link 는 x 를 따라 놓였을 때 쓴다 (로봇 이름이 아니라 URDF 를 본다). 답은 많아야 4 개다. 관절 한계를 0.02 rad 까지 넘은 답은, 한계 위로 옮겨도 툴 끝이 2 mm 와 0.57° 안에 남으면 옮겨서 쓴다. 모양은 맞는데 답이 없으면 어느 관절이 어느 한계에 걸렸는지 적고 실패한다. 수치로 다시 풀어 보지는 **않는다**.
- **IK, 수치로** (나머지 모든 4 관절 chain): 위 그림처럼 여러 시작점에서 감쇠 최소제곱 (Levenberg–Marquardt 계열) 으로 풀고, 돌 때마다 관절 한계로 자른다. 0.8 mm 와 8e-3 rad 안이면 답으로 받는다. `fast=true` 면 seed 가까이에서 답을 찾는 대로 돌아온다 (planner 의 직선 표본과 끌기 미리보기용).
- **FK**: `get_position_fk(joints)` 는 chain 의 TCP 위치를 돌려준다 (`ArmChain::tcp`).

## 인터페이스 (플러그인 약속)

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

| 등록된 이름 | 클래스 | 파라미터 |
|---|---|---|
| `srf_moveit/ArmChainKinematics` | `ArmChainKinematics` | 없음 (`moveit_planner` 의 `kinematics.plugin` 으로 고른다) |

토픽이나 서비스는 없다. `initialize` 에 넘어가는 `name` 은 `"kinematics"` 이다 (파라미터가 있으면 `kinematics.*` 로 선언한다).

## 예제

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

## ROS 2 MoveIt 과 견주면

- **같은 점**: `kinematics_base` 처럼 IK/FK 를 플러그인으로 떼었고, 이름도 `search_position_ik` / `get_position_fk` 이다.
- **다른 점**: 목표의 뜻이 관절 수를 따른다 (4: 위치 + pitch, 5: 위치 + 손끝이 보는 방향, 6 이상: 자세 전체). KDL 대신 식이나 우리 수치 IK 로 푼다. chain 은 `robot_description` 파라미터가 아니라 토픽에서 받아 넘겨준다.

## 주의와 한계

- 관절 5 개짜리 팔은 시킬 수 있는 방향 가운데 갈 수 있는 것이 적다: 그때는 가까이 가지 않고 IK 가 실패한다.
- 관절 5 · 6 · 7 개는 시험용으로 지어낸 팔로 확인했고, 진짜 팔에서는 아직이다.
- 자세 하나에 답이 여럿일 수 있고, 어느 것이 나오는지는 seed 에 달렸다. planner 는 지금 관절을 seed 로 넘겨 가장 가까운 답이 나오게 한다.

## 함께 볼 문서

- [moveit 개요](README_KO.md) · [move_group](move_group_KO.md) · [planners](planners_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_manipulation/kinematics/`](../../include/srf_manipulation/kinematics/) · [`src/kinematics/`](../../src/kinematics/)
- [`src/arm_chain.cpp`](../../src/arm_chain.cpp) — `ArmChain::ik` · `fk` · `from_urdf`
