#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_manipulation/joints.hpp"

// MoveIt-lite의 핵심: URDF 체인에서 팔 링크/관절을 뽑아 FK/IK를 계산하고,
// 관절공간/Cartesian 궤적을 시간 파라미터화한다. ROS나 MoveIt 패키지에 의존하지 않는다.
namespace srf_manipulation {

struct ArmChainSegment {
  std::string joint;
  std::string child_link;
  std::string type;
  srf_engine::msgs::Transform origin;  // 부모 링크 기준 관절 원점
  srf_engine::msgs::Vector3 axis{1.0, 0.0, 0.0};
  bool movable = false;
  bool prismatic = false;
  int joint_index = -1;
};

struct ArmChain {
  std::string base_link;
  std::string tip_link;
  std::vector<std::string> joint_names;
  Joints lower{-3.141592653589793, -1.5, -1.5, -1.7};  // 관절 4 개인 팔의 URDF 에 한계가 없을 때
  Joints upper{3.141592653589793, 1.5, 1.4, 1.97};
  std::vector<ArmChainSegment> segments;

  // IK 초기해(q1)를 계산하기 위한 첫 movable 관절의 부모 링크/원점.
  srf_engine::msgs::Transform base_to_proximal{};
  srf_engine::msgs::Transform proximal_joint_origin{};

  [[nodiscard]] static std::optional<ArmChain> from_urdf(const srf_engine::UrdfRobot& robot,
                                                         const std::string& base_link,
                                                         const std::string& tip_link,
                                                         const std::vector<std::string>& joint_names,
                                                         std::string& error);

  [[nodiscard]] bool valid() const { return !joint_names.empty() && lower.size() == joint_names.size() && upper.size() == joint_names.size() && segments.size() >= 2; }

  // q는 joint_names 순서(rad). 반환값은 base_link 기준 tip_link 변환.
  [[nodiscard]] srf_engine::msgs::Transform fk(const Joints& q) const;
  [[nodiscard]] std::vector<std::pair<std::string, srf_engine::msgs::Transform>> link_transforms(
      const Joints& q) const;
  [[nodiscard]] srf_engine::msgs::Vector3 tcp(const Joints& q) const;
  // 접근축(+x)이 아래를 보는 각도 [rad]. 0=수평, +면 아래.
  [[nodiscard]] double pitch_down(const Joints& q) const;
  [[nodiscard]] double tool_yaw(const Joints& q) const;

  // target은 base_link 기준 TCP 위치, pitch_down은 접근축 하향 각도(rad).
  // seed에서 시작해 관절한계를 지키는 해를 찾는다.
  // fast=true면 seed에서 가까운 해가 나오는 즉시 반환한다 (드래그 preview용).
  // 관절 4개인 팔 (base yaw + pitch 셋) 만. 다른 팔은 아래의 것을 쓴다.
  [[nodiscard]] bool ik(const srf_engine::msgs::Vector3& target, double pitch_down,
                        const Joints& seed, Joints& solution,
                        std::string& error, bool fast = false) const;

  // target은 base_link 기준 tip_link의 자세. 관절이 6개 이상이면 위치와 방향을 다, 5개면 위치와 tip의 +x가 보는 쪽을
  // (그 축으로 도는 각은 팔이 정한다), 3개 이하면 위치만 맞춘다. 4개면 위의 것 (위치와 하향 각도).
  // seed에서 가까운 해를 찾는다. fast=true면 seed에서만 시작한다.
  [[nodiscard]] bool ik(const srf_engine::msgs::Transform& target, const Joints& seed, Joints& solution, std::string& error,
                        bool fast = false) const;

  // 닿지 않는 자세라도 seed 에서 가장 가까이 간 데까지 (MoveIt 의 return_approximate_solution). 손을 이어서 끌 때 쓴다.
  // turn_weight: 방향 1 rad 를 몇 m 로 세는가. 크면 방향을 먼저 맞추고 위치가 물러난다. seed 는 관절 수와 같아야 한다
  [[nodiscard]] Joints nearest(const srf_engine::msgs::Transform& target, const Joints& seed, double turn_weight) const;
};

struct TrajectoryPoint {
  Joints position{};
  double time = 0.0;
};

struct Trajectory {
  std::vector<TrajectoryPoint> points;
  std::vector<srf_engine::msgs::Vector3> tcp_path;
  double duration = 0.0;
  bool cartesian = false;
  bool fallback = false;
  std::string note;
};

struct PlanOptions {
  double max_joint_speed = 0.6;    // rad/s
  double max_joint_accel = 1.5;    // rad/s^2
  double max_joint_jerk = 5.0;     // rad/s^3 — 재 본 값이 아니다 (TrajOptPlanner 만 쓴다)
  std::string device = "auto";     // TrajOptPlanner 의 계산 장치: auto | cuda | gpu | mps | cpu
  bool rrt_seed = true;            // TrajOptPlanner 가 RRTConnect 의 길도 씨로 쓰고, 다 막히면 그것을 낸다
  double sample_time = 0.05;       // s (20 Hz)
  bool cartesian = true;           // TCP 직선 보간, 실패하면 joint-space로 자동 전환
  double cartesian_speed = 0.08;   // m/s
  double cartesian_accel = 0.25;   // m/s^2
  double cartesian_step = 0.004;   // m
};

// start/goal은 joint_names 순서(rad). Cartesian을 요청했는데 경로 IK가 실패하면
// joint-space 계획으로 자동 대체하고 fallback=true를 채운다.
[[nodiscard]] std::optional<Trajectory> plan_trajectory(const ArmChain& chain,
                                                        const Joints& start,
                                                        const Joints& goal,
                                                        const PlanOptions& options,
                                                        std::string& error);

}  // namespace srf_manipulation
