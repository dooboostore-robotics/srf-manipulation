#pragma once

#include <array>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_manipulation/joints.hpp"

// moveit_msgs/action/MoveGroup의 축소판. MoveIt의 실제 메시지는 MotionPlanRequest 전체를 담지만,
// srf에서는 target_pose / joint_goal / planner_id / controller / plan_only만 쓴다.
namespace srf_manipulation {

// moveit_msgs/CollisionObject 의 축소판: 상자 하나
struct CollisionObject {
  std::string id;                        // 로그에만 쓴다
  srf_engine::msgs::PoseStamped pose;    // 상자의 가운데. frame_id 가 비었으면 base_link
  srf_engine::msgs::Vector3 dimensions;  // 상자의 온 길이 (m)
};

struct MoveGroupGoal {
  srf_engine::msgs::PoseStamped target_pose;
  std::vector<double> joint_goal;
  std::string planner_id;
  std::string controller;
  bool cartesian = true;
  bool plan_only = false;
  // <0이면 현재 그리퍼 위치 유지. 단위 m (0~0.03).
  double grip = -1.0;
  // 계획 속도 배율 (1.0=기본). 0.1~4.0으로 제한한다.
  double speed = 1.0;
  // 자세 이름 (moveit_planner 파라미터 pose_names · poses.<이름>) | 빈 문자열. preset이 있으면 target_pose/joint_goal보다 우선한다.
  std::string preset;
  // target_pose 의 숙인 각 (pitch) 을 이만큼 (rad) 까지 달리해도 된다 (MoveIt 의 setGoalOrientationTolerance). 손끝 자리는 그대로다.
  //   0 이면 말한 각 그대로만. 막혔을 때만 달리하고, 가장 조금 바꾼 것을 고른다. joint_goal · preset 에는 안 쓰인다
  double goal_orientation_tolerance = 0.0;
  // 이 목표에서만 손 (SRDF 의 end_effector) 이 닿아도 되는 물체 (moveit_msgs/action/Pickup 의 allowed_touch_objects). 지도에는 물체의 이름이 없어 상자로 말한다:
  //   손은 상자 안의 칸에 닿아도 되고, 팔 · 카메라는 그대로 막힌다. 상자 밖은 (옆 물체의 여유까지) 손도 막힌다. 지도의 칸은 물건 겉에서 2 cm 까지 번지니 (시뮬에서 잰 것) 옆 · 위로 2 cm 씩 크게, 책상은 안 들게 준다
  std::vector<CollisionObject> allowed_touch_objects;
};

struct MoveGroupFeedback {
  double progress = 0.0;
  std::string state;
};

struct MoveGroupResult {
  static constexpr int NONE = 0;
  static constexpr int UNKNOWN = 1;
  static constexpr int INVALID_GOAL = 2;
  static constexpr int PLANNING_FAILED = 3;
  static constexpr int CONTROLLER_FAILED = 4;
  static constexpr int CANCELLED = 5;

  int error_code = NONE;
  std::string error_msg;
  srf_engine::msgs::control::JointTrajectory trajectory;
};

inline constexpr const char* MOVE_ACTION = "move_action";

//---------------------------------------------------------------------------
// planning / execution 분리 (nav2의 planner_server / controller_server 대응)
//   moveit/plan    : 목표 자세 → 관절 궤적. 컨트롤러를 건드리지 않는다.
//   moveit/execute : 완성된 궤적 → joint_trajectory_controller. IK/planning을 하지 않는다.
//---------------------------------------------------------------------------

struct PlanGoal {
  MoveGroupGoal request;
  Joints start{};
  bool has_start = false;
  // 궤적에 넣을 그리퍼 위치 [m]. MoveGroupNode이 현재 값을 채워 보낸다.
  double grip = 0.0;
  // true면 IK 해만 돌려주고 궤적은 만들지 않는다 (드래그 미리보기).
  bool preview = false;
  // 못 본 곳을 지나도 된다 (본 물체는 그대로 피한다). 둘러보기만 켠다 — 밖에서 오는 MoveGroupGoal 에는 없다
  bool through_unseen = false;
};

struct PlanFeedback {
  std::string state;
};

struct PlanResult {
  static constexpr int NONE = 0;
  static constexpr int INVALID_GOAL = 1;
  static constexpr int PLANNING_FAILED = 2;
  static constexpr int UNKNOWN = 3;

  int error_code = NONE;
  std::string error_msg;
  srf_engine::msgs::control::JointTrajectory trajectory;
  Joints goal_joints{};
  bool cartesian = false;
  bool fallback = false;
  std::string planner_type;
};

inline constexpr const char* PLAN_ACTION = "moveit/plan";

struct ExecuteGoal {
  srf_engine::msgs::control::JointTrajectory trajectory;
  // controller_manager 플러그인 타입. 비우면 실행 노드 기본값.
  std::string controller;
};

struct ExecuteFeedback {
  double progress = 0.0;
  int index = 0;
  std::string state;
};

struct ExecuteResult {
  static constexpr int NONE = 0;
  static constexpr int INVALID_TRAJECTORY = 1;
  static constexpr int CONTROLLER_FAILED = 2;
  static constexpr int CANCELLED = 3;

  int error_code = NONE;
  std::string error_msg;
};

inline constexpr const char* EXECUTE_ACTION = "moveit/execute";

// arm/reset 서비스: 팔 관절 구동기를 다시 켜서 Hardware Error 를 푼다. target = "all" | 관절 이름 | "gripper".
// 서비스는 로봇 앱이 연다 (예: OpenCR 의 AR 명령으로 DYNAMIXEL 재부팅).
// moveit_msgs/srv/QueryPlannerInterfaces: 쓸 수 있는 planner 플러그인 목록.
//   move_group 이 "<move_group>/query_planner_interface" 로 열고, 계획 노드의 "moveit/query_planner_interface" 에 묻는다.
//   name = 플러그인 description(), pipeline_id = 계획 노드 이름, planner_ids = goal.planner_id 로 고를 수 있는 플러그인 타입.
inline constexpr const char* QUERY_PLANNERS_SERVICE = "query_planner_interface";
inline constexpr const char* PLANNER_QUERY_SERVICE = "moveit/query_planner_interface";

struct PlannerInterfaceDescription {
  std::string name;
  std::string pipeline_id;
  std::vector<std::string> planner_ids;
};
struct QueryPlannerInterfacesRequest {};
struct QueryPlannerInterfacesResponse {
  std::vector<PlannerInterfaceDescription> planner_interfaces;
};

inline constexpr const char* ARM_RESET_SERVICE = "arm/reset";

struct ArmResetRequest {
  std::string target;
};
struct ArmResetResponse {
  bool success = false;
  std::string message;
};

}  // namespace srf_manipulation

SRF_MESSAGE_NAME(srf_manipulation::ArmResetRequest, "srf_manipulation/srv/ArmReset_Request")
SRF_MESSAGE_NAME(srf_manipulation::ArmResetResponse, "srf_manipulation/srv/ArmReset_Response")
SRF_MESSAGE_NAME(srf_manipulation::QueryPlannerInterfacesRequest, "moveit_msgs/srv/QueryPlannerInterfaces_Request")
SRF_MESSAGE_NAME(srf_manipulation::QueryPlannerInterfacesResponse, "moveit_msgs/srv/QueryPlannerInterfaces_Response")
