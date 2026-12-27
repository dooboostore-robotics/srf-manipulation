[English](planners.md) · 한국어

# planners — 팔 궤적 planner (Cartesian, JointSpace, RRTConnect, TrajOpt)

> **한 줄로**: `moveit_planner` 의 플러그인이다. 시작 관절과 목표 관절을 **툴 끝의 곧은 줄 (Cartesian)** 이나 **joint 공간 보간** 으로 잇고, 사다리꼴 속도로 시간을 매긴 궤적을 만든다.

## 언제 쓰나

| 등록된 이름 (`planner.plugin`) | 클래스 | 이럴 때 |
|---|---|---|
| `srf_moveit/CartesianPlanner` | `CartesianPlanner` | **기본.** goal 의 `cartesian=true` 면 툴 끝이 곧게 가야 할 때 (쥐러 다가가기, 들어 올리기). `cartesian=false` 면 joint 공간 |
| `srf_moveit/JointSpacePlanner` | `JointSpacePlanner` | goal 과 상관없이 **늘 joint 공간** (가장 빠르고 잘 된다; 툴 끝은 휘어서 간다) |
| `srf_moveit/RRTConnectPlanner` | `RRTConnectPlanner` | 3D 지도에서 본 **장애물을 돌아간다**. joint 공간; `read_esdf_world` 가 있어야 하고 ([아래](#3d-지도의-장애물)) 없으면 거절한다 |
| `srf_moveit/TrajOptPlanner` | `TrajOptPlanner` | 같은 장애물을, 모퉁이마다 서지 않고 매끈한 길 하나로. `read_esdf_world` 가 있어야 한다. **새것: 다른 것과는 아직 단위 테스트에서만 견줬다** ([아래](#궤적-최적화)) |

## 흐름 그림

```mermaid
flowchart TD
  R["PlanningRequest<br/>시작, 목표, cartesian, 속도/가속도 한계, sample_time"] --> C{"cartesian?"}
  C -- 아니오 --> J["Joint 공간 계획"]
  C -- 예 --> K["Cartesian 계획<br/>TCP 는 곧은 줄, pitch 도 고르게<br/>sample_time 마다 IK (fast, 앞의 답이 seed)"]
  K -- "IK 실패 · 너무 김 (>4000 점)<br/>· 6 번 줄여도 한계를 넘음" --> J2["joint 공간으로 대체<br/>fallback = true"]
  K -- "관절 속도/가속도 한계를 넘음" --> SL["TCP 속도/가속도를 줄여 다시 (6 번까지)"]
  SL --> K
  K --> OK["궤적 (cartesian=true)"]
  J --> OK2["궤적 (cartesian=false)"]
  J2 --> OK3["궤적 (fallback=true, note=까닭)"]
```

## 어떻게 도나

- **Joint 공간**: 가장 많이 움직이는 관절의 변화로 사다리꼴 시간 (빨라짐 → 고른 속도 → 느려짐) 을 셈하고, 모든 관절을 같은 비율로 보간한다 (함께 떠나 함께 닿는다). 점은 `sample_time` 간격으로 나오고 마지막 점은 정확히 목표다. 관절의 최고 속도가 한계의 1.08 배를 넘으면 실패다.
- **Cartesian**: 시작과 목표 관절의 FK 로 TCP 점 둘과 pitch 둘을 얻고, "거리 + 0.15 × pitch 변화" 에 사다리꼴로 시간을 매긴 뒤 점마다 IK 를 푼다. 관절 속도가 한계의 1.05 배나 가속도가 1.25 배를 넘으면 TCP 속도와 가속도를 낮춰 다시 뽑는다.
- `Trajectory` 에는 점 (관절 4 + 시간), TCP 길 (뷰어의 `moveit_path` 용), 길이, 그리고 `cartesian`, `fallback`, `note` 가 들어 있다. 대체했을 때는 move_group 이 상태 글에 "Cartesian 실패 → joint-space 대체" 를 붙인다.

## 3D 지도의 장애물

`read_esdf_world: true` (기본 `false`) 면 `moveit_planner` 가 계획할 때마다 `esdf_service_name` (`nvblox_msgs/srv/EsdfAndGradients`, srf-point-cloud-reconstruction 의 `EsdfNode` 가 답한다) 에 팔 둘레의 상자를 달라고 해서 planning scene 을 만든다 ([`planning_scene.hpp`](../../include/srf_manipulation/planning_scene.hpp)). 칸은 이 차례로 정해진다.

1. 로봇의 지금 몸 안과 그 둘레 한 칸은 **비었다**.
2. 물체이거나 물체에서 `collision_padding` 안이면 **막혔다**. 로봇이 지나온 자리라도 그렇다.
3. 아무도 못 본 곳은 **비었다**: 팔을 막는 것은 지도가 본 물체뿐이다 (nav2 의 `allow_unknown: true` 처럼). `unseen_space` 로 더 엄하게 할 수 있다: `blocked` 는 막힘, `swept_free` 는 로봇의 몸이 지나온 칸 (과 그 둘레 한 칸) 만 빼고 막힘.

팔의 link 끼리도 `self_collision_padding` 만큼 떨어지는지 본다 (SRDF 의 `disable_collisions` 쌍은 뺀다). RRTConnect 뿐 아니라 모든 planner 의 길을 확인하므로, 곧은 길이 무엇에 닿으면 까닭을 `error_msg` 에 적고 거절한다. `read_esdf_world` 는 실행 중에 켜고 끌 수 있고, 켤 때마다 지나온 칸은 빈 채로 시작한다. 지도가 없거나, `esdf_max_age` 보다 낡았거나, 충돌 mesh 를 못 읽으면 계획하지 않는다.

`RRTConnectPlanner` 는 joint 공간의 곧은 줄을 먼저 해 보고, 안 되면 `allowed_planning_time` 까지 나무 둘을 키운 뒤 길을 줄이고 모퉁이마다 선다. 자세는 0.01 rad 마다 확인하므로, 확인한 두 자세 사이에서는 팔이 `collision_padding` 보다 5 mm 쯤 더 가까워질 수 있다. seed 가 고정이라 지도와 goal 이 같으면 길도 같다.

손목 카메라는 제 팔 둘레를 다 볼 수 없다. `unseen_space: free` (기본) 면 그래도 움직이므로, 카메라가 못 본 물체는 **피하지 않는다**. `blocked` 면 [둘러본](move_group_KO.md#서비스) 뒤에도 goal 을 거의 다 거절한다.

쥐려면 goal 의 `allowed_touch_objects` 에 그 물체의 상자를 적는다. 그 goal 에서만 손이 상자 안의 것에 닿아도 된다. 지도의 칸은 물체 밖으로 2 cm 까지 번지므로 (시뮬에서 잰 값) 상자를 옆과 위로 2 cm 크게 주고, 책상은 넣지 않는다.

다루지 않는 것: gripper 에 쥔 물체, 실행 중에 움직이는 장애물.

## 궤적 최적화

`TrajOptPlanner` 는 seed 12 개 (곧은 줄, RRTConnect 의 길, 그것들을 휜 것) 에서 시작해 모두를 한꺼번에 매끈하게 다듬는다. 3 차 B-spline 과 L-BFGS 를 쓰고, 시간 · 속도 / 가속도 / jerk 한계 · 장애물까지의 거리를 비용으로 둔다. 방법은 cuRobo 논문 (arXiv 2310.17274, 2603.05493) 을 따랐고 코드는 우리 것이다. srf-engine 이 OpenCL 과 함께 빌드됐으면 OpenCL 에서, 아니면 CPU 에서 돈다 (`device`).

```mermaid
flowchart LR
  S["seed 12 개<br/>곧은 것 · RRTConnect · 휜 것"] --> O["한꺼번에 다듬기<br/>OpenCL 또는 CPU"]
  O --> C{"빠른 것부터:<br/>모든 점이<br/>scene 확인을 통과?"}
  C -- 예 --> OK["매끈한 길"]
  C -- "통과한 것이 없음" --> R{"RRTConnect 가<br/>길을 찾았나?"}
  R -- 예 --> P["RRTConnect 의 길"]
  R -- 아니오 --> F["거절"]
```

마지막 확인은 모든 planner 가 받는 것과 같다. 그래서 비용이 잘못되면 길이 느려지거나 없어질 수는 있어도, 확인 안 된 길이 나가지는 않는다.

작업대 여덟 개에서 잰 값은 아래에 있다. RRTConnect 와 비슷하게 도착했지만 계획이 느리고 움직임이 짧아지지도 않아서 기본이 아니다.

## 잰 값

노트북의 시뮬레이션, 2026-12-24 (`srf-examples/tests/arm-planning`): OpenMANIPULATOR-X 와 손목 깊이 카메라를 단 TurtleBot3 앞의 낮은 책상에 상자와 캔 3–6 개, 깊이 잡음은 시뮬, 로봇의 위치는 정확히 안다. 장면 108 개, 길이 있는 관절 목표 379 개이고 그 가운데 163 개는 무엇인가를 돌아가야만 한다. "도착" = MuJoCo 가 닿음을 못 봤고 관절이 0.05 rad 안에서 끝났다. **진짜 로봇에서는 아직 안 쟀다.**

| Planner 와 설정 | 도착 | 물체 / 제 몸에 닿음 | 거절 | 계획 시간, 중앙 / 95 % |
|---|---|---|---|---|
| `CartesianPlanner`, 지도 없이 (기본) | 350 / 379 | 14 / 15 | 0 | 0.4 / 0.7 ms |
| `RRTConnectPlanner`, 둘러본 뒤, `swept_free`, `smallest_piece: 10` | 326 / 379 | 0 / 0 | 53 (제 몸 24, 물체 18, 못 본 곳 11) | 254 / 648 ms |
| `RRTConnectPlanner`, 둘러본 뒤, 못 본 곳은 막힘, `smallest_piece` 끔 | 0 / 379 | 0 / 0 | 379 (못 본 곳 235, 물체 131, 제 몸 13) | — |

- 계획 시간은 지도 읽기를 넣은 것이고, 찾은 계획만 셌다.
- 둘러보기는 팔 자세 65 개다. 진짜 팔에서 얼마나 걸리는지는 안 쟀다.
- `smallest_piece` 는 지도에서 떠 있는 작은 조각을 버린다. 깊이 카메라의 가짜 칸을 가려 주지만, 진짜 작은 물건도 가릴 수 있다. 진짜 로봇에서는 그것을 재 보지 않고 켜면 안 된다.
- 아직 숫자가 없는 것: `smallest_piece` 없는 `swept_free`, `allowed_touch_objects` 로 쥐기.

작업대에 고정된 팔 (`srf-examples/tests/manipulator`, 시뮬, 2026-12-27): 물건이 다른 작업대 8 개, 길 29 개, `unseen_space: free`, 둘러보기 29 자세 뒤. 닿음은 MuJoCo 가 본 것이다.

| Planner | 도착 | 거절 | 못 감 | 닿음 | 계획 시간, 평균 | 움직인 시간, 평균 |
|---|---|---|---|---|---|---|
| `CartesianPlanner`, 지도 없이 (길 30 개) | 23 | 0 | 7 | 11 | 1 ms | 2.6 s |
| `CartesianPlanner` | 10 | 19 | 0 | 0 | 45 ms | 3.2 s |
| `JointSpacePlanner` | 10 | 19 | 0 | 0 | 45 ms | 2.7 s |
| `RRTConnectPlanner` | 19 | 9 | 1 | 1 | 68 ms | 3.3 s |
| `TrajOptPlanner` | 20 | 9 | 0 | 0 | 453 ms | 3.7 s |

## 인터페이스 (플러그인 약속)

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

요청의 한계는 부를 때마다 `moveit_planner` 의 파라미터 (`max_joint_speed`, `max_joint_accel`, `max_joint_jerk`, `sample_time`, `cartesian_speed`, `cartesian_accel`) 로 채우고 goal 의 `speed` 를 곱한다. goal 의 `planner_id` 는 등록된 다른 planner 를 고른다 ([move_group.md](move_group_KO.md#파라미터)). 플러그인 자신의 파라미터 나 토픽은 없다. TCP 직선의 표본 간격 같은 `PlanOptions` 의 나머지는 코드의 기본값을 쓴다.

## 예제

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

## ROS 2 MoveIt 과 견주면

- **같은 점**: `PlannerManager` 처럼 planner 를 플러그인으로 뗀 것, Cartesian 길을 달라고 하는 개념 (`computeCartesianPath`), 시간이 매겨진 `JointTrajectory` 결과.
- **다른 점**: OMPL 대신 표본으로 찾는 planner 하나 (RRTConnect), CHOMP / STOMP 대신 최적화 planner 하나 (`TrajOptPlanner`). `read_esdf_world` 가 없으면 장애물과 제 몸 충돌을 **보지 않는다**. Cartesian 이 실패하면 저절로 joint 공간으로 바꾼다 (MoveIt 은 실패를 돌려준다).

## 주의와 한계

- joint 공간의 길에서는 툴 끝이 휘어서 가므로 **물체나 바닥에 부딪힐 수 있다**. `read_esdf_world` 가 없으면 충돌 검사가 없으니, 상위 노드가 거쳐 갈 점을 고르게 해야 한다.
- `fallback` 이 일어나도 `success` 는 true 이다. 꼭 곧은 줄이어야 하면 결과의 `trajectory.fallback` 이나 상태 글을 확인해야 한다 (`move_action` 의 결과에는 이 표시가 없다).

## 함께 볼 문서

- [moveit 개요](README_KO.md) · [move_group](move_group_KO.md) · [kinematics](kinematics_KO.md) · [controllers](controllers_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_manipulation/planners/`](../../include/srf_manipulation/planners/) · [`src/planners/`](../../src/planners/)
- [`src/arm_chain.cpp`](../../src/arm_chain.cpp) — `plan_trajectory`, `plan_joint`, `plan_cartesian`
