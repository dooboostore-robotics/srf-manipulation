#include "srf_manipulation/nodes/move_group_node.hpp"

#include "srf_manipulation/codecs.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <thread>
#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/strings.hpp"

namespace srf_manipulation {

namespace {

constexpr double kPi = 3.14159265358979323846;

// 켤 때 정하는 배선 (링크 · 관절 이름 · 플러그인) 은 읽기 전용 (ROS 2 read_only)
const srf_engine::msgs::rcl_interfaces::ParameterDescriptor kReadOnly{.read_only = true};

// lower_limits · upper_limits 를 체인에 쓴다 — URDF 를 받을 때와 서비스로 바꿀 때. 관절 수와 다르면 URDF 의 한계 그대로
void apply_limits(srf_manipulation::ArmChain& chain, const std::vector<double>& lower, const std::vector<double>& upper) {
  if (lower.size() == chain.joint_names.size()) chain.lower.assign(lower.begin(), lower.end());
  if (upper.size() == chain.joint_names.size()) chain.upper.assign(upper.begin(), upper.end());
}

bool parse_double(const std::string& text, double& value) {
  try {
    std::size_t used = 0;
    const double parsed = std::stod(srf_engine::strings::trim(text), &used);
    if (!std::isfinite(parsed)) {
      return false;
    }
    value = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

srf_engine::msgs::PoseStamped make_pose(const std::string& frame, const srf_engine::msgs::Transform& transform, double stamp) {
  srf_engine::msgs::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = frame;
  pose.pose.position = {transform.translation.x, transform.translation.y, transform.translation.z};
  pose.pose.orientation = transform.rotation;
  return pose;
}

srf_engine::msgs::Path make_path(const std::string& frame,
                     const std::vector<std::pair<std::string, srf_engine::msgs::Transform>>& transforms,
                     double stamp) {
  srf_engine::msgs::Path path;
  path.header.stamp = stamp;
  path.header.frame_id = frame;
  path.poses.reserve(transforms.size());
  for (const auto& item : transforms) {
    path.poses.push_back(make_pose(frame, item.second, stamp));
  }
  return path;
}

int move_error_from_plan(int code) {
  switch (code) {
    case srf_manipulation::PlanResult::NONE:
      return srf_manipulation::MoveGroupResult::NONE;
    case srf_manipulation::PlanResult::INVALID_GOAL:
      return srf_manipulation::MoveGroupResult::INVALID_GOAL;
    case srf_manipulation::PlanResult::PLANNING_FAILED:
      return srf_manipulation::MoveGroupResult::PLANNING_FAILED;
    default:
      return srf_manipulation::MoveGroupResult::UNKNOWN;
  }
}

}  // namespace

MoveGroupNode::MoveGroupNode(srf_engine::Context& context, std::string name,
                     std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      base_link_(declare_parameter<std::string>("base_link", "base_link", kReadOnly)),
      tip_link_(declare_parameter<std::string>("tip_link", "end_effector_link", kReadOnly)),
      joint_names_(declare_parameter<std::vector<std::string>>(
          "joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}, kReadOnly)),
      // 관절 한계는 서비스로 바꾸면 지금 체인에 바로 쓴다
      lower_limits_(declare_parameter<std::vector<double>>(
          "lower_limits", std::vector<double>{-3.141592653589793, -2.20, -2.00, -2.00}, nullptr,
          [this](const std::vector<double>&) { on_limits(); })),
      upper_limits_(declare_parameter<std::vector<double>>(
          "upper_limits", std::vector<double>{3.141592653589793, 2.20, 2.00, 2.20}, nullptr,
          [this](const std::vector<double>&) { on_limits(); })),
      gripper_joint_(declare_parameter<std::string>("gripper_joint", "gripper_left_joint", kReadOnly)),
      // 그리퍼 관절 범위 [하한, 상한] (m). 하한보다 작은 grip 요청은 "지금 그대로" (기본 -1)
      gripper_limits_(declare_parameter<std::vector<double>>("gripper_limits", std::vector<double>{0.0, 0.03})),
      min_tcp_z_(declare_parameter<double>("min_tcp_z", 0.02)),
      look_joint1_(declare_parameter<std::vector<double>>("look_around.joint1", {})),
      look_joint4_(declare_parameter<std::vector<double>>("look_around.joint4", {})),
      look_shape_(declare_parameter<std::vector<double>>("look_around.joint2_joint3", {})),
      look_settle_time_(declare_parameter<double>("look_around.settle_time", 0.5, [](double value) { return value >= 0.0; })) {
  for (const char* topic : {"moveit_status", "moveit_state", "moveit_arm", "moveit_path", "moveit_target_pose"}) switch_topic(topic);
  register_codecs();  // so remote peers can send these goals / calls
  if (joint_names_.value().empty()) logger().error("MoveGroup: joint_names is empty");
  else if (lower_limits_.value().size() != joint_names_.value().size() || upper_limits_.value().size() != joint_names_.value().size())
    logger().info("MoveGroup: %zu joints with the limits of the URDF (lower_limits / upper_limits have another count)", joint_names_.value().size());
  tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
  plan_client_ = std::make_unique<PlanClient>(*this, srf_manipulation::PLAN_ACTION);
  execute_client_ = std::make_unique<ExecuteClient>(*this, srf_manipulation::EXECUTE_ACTION);
  robot_description_subscription_ = subscribe<srf_engine::msgs::String>(
      "robot_description", [this](const srf_engine::msgs::String& message) { on_robot_description(message); },
      srf_engine::QOS_LATCHED);
  joint_states_subscription_ = subscribe<srf_engine::msgs::JointState>(
      "joint_states", [this](const srf_engine::msgs::JointState& message) { on_joint_states(message); },
      srf_engine::QOS_DEFAULT);
  arm_status_subscription_ = subscribe<srf_engine::msgs::String>(
      "arm_status", [this](const srf_engine::msgs::String& message) { on_arm_status(message); }, srf_engine::QOS_DEFAULT);
  create_service<srf_engine::msgs::String, srf_engine::msgs::Bool>(
      Node::name() + "/scrub",
      [this](const srf_engine::msgs::String& message) { return srf_engine::msgs::Bool{on_scrub(message)}; });
  create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      Node::name() + "/look_around", [this](const srf_engine::msgs::SetBoolRequest& request) { return on_look_around(request); });
  // MoveIt query_planners capability: 계획 노드에 묻는다. 계획 노드가 없으면 빈 목록
  create_service<srf_manipulation::QueryPlannerInterfacesRequest, srf_manipulation::QueryPlannerInterfacesResponse>(
      Node::name() + "/" + srf_manipulation::QUERY_PLANNERS_SERVICE,
      [this](const srf_manipulation::QueryPlannerInterfacesRequest& request) {
        try {
          return call_service<srf_manipulation::QueryPlannerInterfacesRequest,
                              srf_manipulation::QueryPlannerInterfacesResponse>(srf_manipulation::PLANNER_QUERY_SERVICE, request);
        } catch (const srf_engine::ServiceNotFoundError&) {
          return srf_manipulation::QueryPlannerInterfacesResponse{};
        }
      });
  action_ = std::make_unique<srf_engine::ActionServer<srf_manipulation::MoveGroupGoal,
                                          srf_manipulation::MoveGroupFeedback,
                                          srf_manipulation::MoveGroupResult>>(
      *this, srf_manipulation::MOVE_ACTION,
      [this](MoveHandle& handle) { return execute_move(handle.goal(), &handle); },
      [this](const srf_manipulation::MoveGroupGoal&) { return !busy_.load(); });
  // MoveIt 의 정지 토픽: "stop" 이면 받아 둔 goal 을 모두 취소한다 (누가 보냈든, 아직 시작하지 않았어도). 둘러보기도 끝낸다
  subscribe<srf_engine::msgs::String>("trajectory_execution_event", [this](const srf_engine::msgs::String& event) {
    if (event.data != "stop") return;
    stop_looking_.store(true);
    (void)this->context().services().call<srf_engine::CancelGoalRequest, srf_engine::CancelGoalResponse>(action_->name() + "/cancel_goal", {});
  }, srf_engine::QOS_DEFAULT);
  tick_timer_ = create_timer(0.05, [this] { tick(); });
  status_timer_ = create_timer(1.0, [this] { heartbeat(); });
  logger().info("MoveGroup: base=%s tip=%s joints=%zu planner=%s executor=%s",
                base_link_.value().c_str(), tip_link_.value().c_str(),
                joint_names_.value().size(), srf_manipulation::PLAN_ACTION,
                srf_manipulation::EXECUTE_ACTION);
}

MoveGroupNode::~MoveGroupNode() {
  shutdown();  // 타이머 콜백이 멤버를 만지기 전에 멈춘다
  stop_looking_.store(true);
  cancel_requested_.store(true);
  if (look_thread_.joinable()) look_thread_.join();
  if (action_) {
    action_->shutdown();
  }
  std::shared_ptr<ExecuteHandle> execute;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    execute = execute_handle_;
    execute_handle_.reset();
  }
  if (execute) {
    execute->cancel();
  }
}

void MoveGroupNode::on_robot_description(const srf_engine::msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (message.data.empty() || message.data == robot_description_) {
    return;
  }
  robot_description_ = message.data;
  std::string error;
  if (!rebuild_chain(error)) {
    logger().error("MoveGroup: %s", error.c_str());
    status_text_ = "MoveGroup: " + error;
  } else {
    status_text_ = "MoveIt: planner/executor ready";
  }
  publish_state_locked();
}

void MoveGroupNode::on_limits() {
  std::lock_guard<std::mutex> lock(mutex_);
  apply_limits(chain_, lower_limits_.value(), upper_limits_.value());
}

bool MoveGroupNode::rebuild_chain(std::string& error) {
  chain_ready_ = false;
  try {
    const srf_engine::UrdfRobot robot = srf_engine::parse_urdf(robot_description_);
    auto chain = srf_manipulation::ArmChain::from_urdf(robot, base_link_.value(), tip_link_.value(),
                                                   joint_names_.value(), error);
    if (!chain) {
      return false;
    }
    apply_limits(*chain, lower_limits_.value(), upper_limits_.value());
    chain_ = std::move(*chain);
    chain_ready_ = true;
    logger().info("MoveGroup: URDF 체인 준비 (segments=%zu)", chain_.segments.size());
    return true;
  } catch (const std::exception& exception) {
    error = std::string("URDF: ") + exception.what();
    return false;
  }
}

void MoveGroupNode::on_joint_states(const srf_engine::msgs::JointState& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, double> values;
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
    values[message.name[i]] = message.position[i];
  }
  Joints joints(joint_names_.value().size());
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const auto found = values.find(joint_names_.value()[i]);
    if (found == values.end()) {
      current_.reset();
      return;
    }
    joints[i] = found->second;
  }
  current_ = joints;
  const auto gripper = values.find(gripper_joint_.value());
  if (gripper != values.end()) {
    gripper_ = gripper->second;
  }
}

void MoveGroupNode::on_arm_status(const srf_engine::msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::string& text = message.data;
  const std::size_t start = text.find("err=");
  if (start == std::string::npos) {
    return;
  }
  const std::size_t end = text.find(';', start);
  const std::string list =
      text.substr(start + 4, end == std::string::npos ? std::string::npos : end - start - 4);
  std::stringstream stream(list);
  std::string token;
  std::vector<int> errors;
  while (std::getline(stream, token, ',')) {
    token = srf_engine::strings::trim(token);
    int code = -1;
    if (token != "x" && !token.empty()) {
      try {
        code = std::stoi(token);
      } catch (...) {
      }
    }
    errors.push_back(code);
  }
  arm_errors_ = errors;
}

bool MoveGroupNode::parse_target(const std::string& text, Target& target, std::string& error) const {
  std::vector<std::string> fields;
  std::stringstream stream(text);
  std::string token;
  while (std::getline(stream, token, ',')) {
    fields.push_back(srf_engine::strings::trim(token));
  }
  if (fields.size() < 5) {
    error = "moveit_target 형식: x,y,z,pitch_deg,grip_mm[,cartesian]";
    return false;
  }
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double pitch_deg = 0.0;
  double grip_mm = 0.0;
  if (!parse_double(fields[0], x) || !parse_double(fields[1], y) || !parse_double(fields[2], z) ||
      !parse_double(fields[3], pitch_deg) || !parse_double(fields[4], grip_mm)) {
    error = "moveit_target 숫자를 읽을 수 없다";
    return false;
  }
  target.x = x;
  target.y = y;
  target.z = z;
  target.pitch = pitch_deg * kPi / 180.0;
  target.grip = grip_of(grip_mm / 1000.0);
  target.cartesian = true;
  if (fields.size() >= 6) {
    target.cartesian = fields[5] != "0" && fields[5] != "false";
  }
  target.preview = false;
  if (fields.size() >= 7) {
    target.preview = fields[6] != "0" && fields[6] != "false";
  }
  return true;
}

bool MoveGroupNode::current_joints(Joints& joints) const {
  if (!current_) {
    return false;
  }
  joints = *current_;
  return true;
}

bool MoveGroupNode::has_arm_error_locked() const {
  for (int error : arm_errors_) {
    if (error > 0) {
      return true;
    }
  }
  return false;
}

std::vector<int> MoveGroupNode::arm_errors_locked() const { return arm_errors_; }

void MoveGroupNode::sync_request_locked(const srf_manipulation::MoveGroupGoal& request) {
  // move_action은 moveit_target 토픽을 거치지 않는다. goal을 UI 목표 상태로 옮겨야
  // Plan 실패 후 target 마커가 옛 위치/자세로 되돌아가지 않는다.
  target_.reset();
  joint_goal_.reset();
  preset_.clear();
  touch_ = touch_text(request.allowed_touch_objects);
  if (!request.preset.empty()) {
    preset_ = request.preset;
    return;
  }
  if (!request.joint_goal.empty()) {
    joint_goal_ = Joints(request.joint_goal.begin(), request.joint_goal.end());
    return;
  }
  const auto& position = request.target_pose.pose.position;
  if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
    return;
  }
  Target target;
  target.x = position.x;
  target.y = position.y;
  target.z = position.z;
  target.pitch = srf_engine::math::to_rpy(request.target_pose.pose.orientation).pitch;
  if (joint_names_.value().size() != 4) target.orientation = request.target_pose.pose.orientation;
  target.grip = grip_of(request.grip);
  target.cartesian = request.cartesian;
  target.preview = false;
  target_ = target;
}

bool MoveGroupNode::build_plan_goal_locked(const srf_manipulation::MoveGroupGoal& request, bool preview,
                                       srf_manipulation::PlanGoal& goal, std::string& error) const {
  if (!current_) {
    error = "joint_states가 없다";
    return false;
  }
  goal.request = request;
  goal.start = *current_;
  goal.has_start = true;
  goal.preview = preview;
  goal.grip = grip_of(request.grip);
  return true;
}

srf_manipulation::PlanResult MoveGroupNode::plan_request(const srf_manipulation::MoveGroupGoal& request,
                                                 bool preview, bool through_unseen) {
  srf_manipulation::PlanResult result;
  srf_manipulation::PlanGoal goal;
  goal.through_unseen = through_unseen;
  std::string error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!build_plan_goal_locked(request, preview, goal, error)) {
      result.error_code = srf_manipulation::PlanResult::INVALID_GOAL;
      result.error_msg = error;
      return result;
    }
  }
  try {
    auto handle = plan_client_->send_goal(goal);
    if (!handle || handle->status() == srf_engine::GoalStatus::Rejected) {
      result.error_code = srf_manipulation::PlanResult::UNKNOWN;
      result.error_msg = "planner가 goal을 거부했다";
      return result;
    }
    const srf_engine::ActionResult action = handle->result(10.0);
    if (!action.result.has_value()) {
      result.error_code = action.status == srf_engine::GoalStatus::Succeeded
                              ? srf_manipulation::PlanResult::UNKNOWN
                              : srf_manipulation::PlanResult::PLANNING_FAILED;
      result.error_msg = "planner 응답이 없다";
      return result;
    }
    auto planned = std::any_cast<srf_manipulation::PlanResult>(action.result);
    const std::size_t joints = joint_names_.value().size();
    const auto& points = planned.trajectory.points;
    if (planned.error_code == srf_manipulation::PlanResult::NONE &&
        (planned.goal_joints.size() != joints || std::any_of(points.begin(), points.end(), [&](const auto& point) { return point.positions.size() < joints; }))) {
      result.error_code = srf_manipulation::PlanResult::UNKNOWN;
      result.error_msg = "the plan has another number of joints than joint_names of this node";
      return result;
    }
    return planned;
  } catch (const std::exception& exception) {
    result.error_code = srf_manipulation::PlanResult::UNKNOWN;
    result.error_msg = std::string("planner 호출 실패: ") + exception.what();
    return result;
  }
}

bool MoveGroupNode::plan_current(bool preview, std::string& error) {
  srf_manipulation::MoveGroupGoal request;
  bool preview_flag = preview;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!preset_.empty()) {
      request.preset = preset_;
    } else if (target_) {
      request.cartesian = target_->cartesian;
      request.grip = target_->grip;
      const srf_engine::msgs::Vector3 point{target_->x, target_->y, target_->z};
      const srf_engine::msgs::Vector3 proximal =
          srf_engine::math::apply(srf_engine::math::inverse(chain_.base_to_proximal), point);
      const double yaw =
          std::atan2(proximal.y, proximal.x - chain_.proximal_joint_origin.translation.x);
      request.target_pose.header = srf_engine::msgs::Header{now(), base_link_.value()};
      request.target_pose.pose.position = {target_->x, target_->y, target_->z};
      request.target_pose.pose.orientation = target_->orientation.value_or(srf_engine::math::from_rpy(0.0, target_->pitch, yaw));
    } else if (joint_goal_) {
      request.joint_goal.assign(joint_goal_->begin(), joint_goal_->end());
      request.cartesian = false;
      preview_flag = false;
    } else {
      publish_status_locked("Plan 실패: moveit_target/moveit_preset이 없다");
      publish_state_locked();
      error = "moveit_target/moveit_preset이 없다";
      return false;
    }
    if (!target_ && preset_.empty() && !joint_goal_) {
      publish_status_locked("Plan 실패: 목표가 없다");
      publish_state_locked();
      error = "목표가 없다";
      return false;
    }
  }
  const auto plan = plan_request(request, preview_flag);
  if (plan.error_code != srf_manipulation::PlanResult::NONE) {
    std::lock_guard<std::mutex> lock(mutex_);
    trajectory_.reset();
    plan_message_.reset();
    goal_.reset();
    preview_path_.clear();
    preview_index_ = 0;
    error = plan.error_msg;
    publish_path_locked("moveit_path", {});  // 실패한 목표에 옛 궤적이 남지 않게
    publish_status_locked("Plan 실패: " + error);
    publish_target_pose_locked();
    publish_state_locked();
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  apply_plan_locked(plan);
  return true;
}

void MoveGroupNode::apply_plan_locked(const srf_manipulation::PlanResult& plan) {
  goal_ = plan.goal_joints;
  if (plan.trajectory.points.empty()) {
    trajectory_.reset();
    plan_message_.reset();
    preview_path_.clear();
    if (chain_ready_ && current_) {
      const srf_engine::msgs::Vector3 start_tcp = chain_.tcp(*current_);
      const srf_engine::msgs::Vector3 goal_tcp = chain_.tcp(plan.goal_joints);
      constexpr int kPreviewPoints = 16;
      for (int i = 0; i <= kPreviewPoints; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(kPreviewPoints);
        preview_path_.push_back({start_tcp.x + (goal_tcp.x - start_tcp.x) * t,
                                 start_tcp.y + (goal_tcp.y - start_tcp.y) * t,
                                 start_tcp.z + (goal_tcp.z - start_tcp.z) * t});
      }
    }
    preview_index_ = 0;
    publish_preview_locked(0, false);
    publish_state_locked();
    publish_status_locked("Preview: IK ok — Plan을 누르면 궤적을 계산한다");
    return;
  }
  plan_message_ = plan.trajectory;
  srf_manipulation::Trajectory trajectory;
  trajectory.cartesian = plan.cartesian;
  trajectory.fallback = plan.fallback;
  trajectory.points.reserve(plan.trajectory.points.size());
  for (const auto& point : plan.trajectory.points) {
    srf_manipulation::TrajectoryPoint target;
    target.position.assign(point.positions.begin(), point.positions.begin() + static_cast<std::ptrdiff_t>(joint_names_.value().size()));  // 뒤는 그리퍼
    target.time = point.time_from_start;
    trajectory.tcp_path.push_back(chain_.tcp(target.position));
    trajectory.points.push_back(target);
  }
  trajectory.duration = trajectory.points.empty() ? 0.0 : trajectory.points.back().time;
  trajectory_ = std::move(trajectory);
  preview_path_.clear();
  preview_index_ = static_cast<int>(trajectory_->points.size()) - 1;
  publish_preview_locked(preview_index_);
  publish_state_locked();
  std::ostringstream status;
  status << "Plan OK: " << trajectory_->points.size() << " pts, " << std::fixed;
  status.precision(2);
  status << trajectory_->duration << " s, "
         << (trajectory_->cartesian ? "Cartesian" : "joint-space");
  if (trajectory_->fallback) {
    status << "\nCartesian 실패 → joint-space 대체";
  }
  if (!plan.planner_type.empty()) {
    status << " [" << plan.planner_type << "]";
  }
  publish_status_locked(status.str());
}

void MoveGroupNode::publish_status_locked(const std::string& text) {
  status_text_ = text;
  publish("moveit_status", srf_engine::msgs::String{text}, srf_engine::QOS_DEFAULT);
}

// x,y,z,qx,qy,qz,qw,dx,dy,dz|… : 목표를 받은 때의 base_link 기준, 온 길이 (m). 화면에 그리는 데만 쓴다. 허락은 계획 노드가 제 TF 로 한다
std::string MoveGroupNode::touch_text(const std::vector<srf_manipulation::CollisionObject>& objects) {
  std::string text;
  for (const auto& object : objects) {
    const auto &frame = object.pose.header.frame_id, &base = base_link_.value();
    const auto& pose = object.pose.pose;
    srf_engine::msgs::Transform at{{pose.position.x, pose.position.y, pose.position.z}, pose.orientation};
    try {
      if (!frame.empty() && frame != base) at = srf_engine::math::compose(tf_buffer_.lookup_transform(base, frame).transform, at);
    } catch (const std::exception& e) {
      logger().warn("MoveGroup: allowed_touch_objects %s 를 화면에 못 보인다: %s", object.id.c_str(), e.what());
      continue;
    }
    const auto &p = at.translation, &d = object.dimensions;
    const auto& q = at.rotation;
    char box[256];
    std::snprintf(box, sizeof(box), "%s%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f", text.empty() ? "" : "|", p.x, p.y, p.z, q.x, q.y, q.z, q.w, d.x, d.y, d.z);
    text += box;
  }
  return text;
}

void MoveGroupNode::publish_state_locked() {
  std::ostringstream stream;
  stream.precision(4);
  stream << std::fixed;
  if (chain_ready_ && current_) {
    const srf_engine::msgs::Vector3 tcp = chain_.tcp(*current_);
    stream << "tcp=" << tcp.x << "," << tcp.y << "," << tcp.z;
    stream << ";pitch=" << chain_.pitch_down(*current_) * 180.0 / kPi;
  } else {
    stream << "tcp=nan,nan,nan;pitch=nan";
  }
  stream << ";grip=" << gripper_ * 1000.0;
  const std::size_t points = trajectory_ ? trajectory_->points.size() : 0;
  const double duration = trajectory_ ? trajectory_->duration : 0.0;
  stream << ";points=" << points << ";duration=" << duration << ";index=" << preview_index_;
  stream << ";executing=" << (executing_ ? 1 : 0)
         << ";has_plan=" << (trajectory_.has_value() ? 1 : 0);
  stream << ";err=" << (has_arm_error_locked() ? 1 : 0) << ";touch=" << touch_;
  publish("moveit_state", srf_engine::msgs::String{stream.str()}, srf_engine::QOS_DEFAULT);
  last_state_ = now();
}

void MoveGroupNode::publish_target_pose_locked() {
  if (!chain_ready_ || !target_ || !publishes("moveit_target_pose")) {
    return;
  }
  srf_engine::msgs::Transform transform{};
  if (goal_) {
    transform = chain_.fk(*goal_);
  } else {
    const srf_engine::msgs::Vector3 point{target_->x, target_->y, target_->z};
    const srf_engine::msgs::Vector3 proximal = srf_engine::math::apply(srf_engine::math::inverse(chain_.base_to_proximal), point);
    const double yaw =
        std::atan2(proximal.y, proximal.x - chain_.proximal_joint_origin.translation.x);
    transform = {{target_->x, target_->y, target_->z},
                 target_->orientation.value_or(srf_engine::math::from_rpy(0.0, target_->pitch, yaw))};
  }
  publish("moveit_target_pose", make_pose(base_link_.value(), transform, now()), srf_engine::QOS_DEFAULT);
}

void MoveGroupNode::publish_path_locked(
    const std::string& topic,
    const std::vector<std::pair<std::string, srf_engine::msgs::Transform>>& links) {
  publish(topic, make_path(base_link_.value(), links, now()), srf_engine::QOS_DEFAULT);
}

void MoveGroupNode::publish_preview_locked(int index, bool include_planned_path) {
  if (!chain_ready_) {
    return;
  }
  Joints joints;
  bool have = false;
  if (trajectory_ && !trajectory_->points.empty()) {
    index = std::clamp(index, 0, static_cast<int>(trajectory_->points.size()) - 1);
    joints = trajectory_->points[static_cast<std::size_t>(index)].position;
    have = true;
  } else if (goal_) {
    joints = *goal_;
    have = true;
  } else if (current_) {
    joints = *current_;
    have = true;
  }
  if (have) {
    publish_path_locked("moveit_arm", chain_.link_transforms(joints));
  }
  if (trajectory_ && !trajectory_->tcp_path.empty()) {
    if (include_planned_path) {
      std::vector<std::pair<std::string, srf_engine::msgs::Transform>> points;
      points.reserve(trajectory_->tcp_path.size());
      for (const auto& point : trajectory_->tcp_path) {
        points.emplace_back("tcp", srf_engine::msgs::Transform{point, {}});
      }
      publish_path_locked("moveit_path", points);
    }
  } else if (!preview_path_.empty()) {
    std::vector<std::pair<std::string, srf_engine::msgs::Transform>> points;
    points.reserve(preview_path_.size());
    for (const auto& point : preview_path_) {
      points.emplace_back("tcp", srf_engine::msgs::Transform{point, {}});
    }
    publish_path_locked("moveit_path", points);
  }
  publish_target_pose_locked();
}

void MoveGroupNode::on_target(const srf_engine::msgs::String& message) {
  Target target;
  std::string error;
  // moveit_target 에는 숙인 각만 있다: 관절이 넷이 아닌 팔은 방향까지 있어야 한다
  if (joint_names_.value().size() != 4) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("moveit_target is for an arm of 4 joints: send move_action with target_pose");
    return;
  }
  if (!parse_target(message.data, target, error)) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Target 오류: " + error);
    return;
  }
  if (target.z < min_tcp_z_.value()) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Target 거부: 바닥/작업영역보다 낮다 (z=" +
                          std::to_string(target.z) + ")");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_ || busy_.load()) {
      publish_status_locked("Target 거부: Execute 중이다");
      return;
    }
    target_ = target;
    joint_goal_.reset();
    preset_.clear();
    goal_.reset();
    trajectory_.reset();
    plan_message_.reset();
    preview_path_.clear();
    preview_index_ = 0;
  }
  (void)plan_current(target.preview, error);
}

void MoveGroupNode::on_preset(const srf_engine::msgs::String& message) {
  if (srf_engine::strings::trim(message.data).empty()) {  // 이름이 있는지는 planner 가 본다 (pose_names — "자세 없음: …")
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Preset 오류: 자세 이름이 없다");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_ || busy_.load()) {
      publish_status_locked("Preset 거부: Execute 중이다");
      return;
    }
    std::string mode = srf_engine::strings::trim(message.data);
    for (char& character : mode) {
      character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
    }
    preset_ = std::move(mode);
    target_.reset();
    joint_goal_.reset();
    goal_.reset();
    trajectory_.reset();
    plan_message_.reset();
    preview_path_.clear();
    preview_index_ = 0;
  }
  std::string error;
  (void)plan_current(false, error);
}

void MoveGroupNode::on_plan(const srf_engine::msgs::Empty&) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_ || busy_.load()) {
      publish_status_locked("Plan 거부: Execute 중이다");
      return;
    }
    if (target_) {
      target_->preview = false;
    }
  }
  std::string error;
  (void)plan_current(false, error);
}

bool MoveGroupNode::send_execute(const srf_engine::msgs::control::JointTrajectory& trajectory,
                             const std::string& controller, bool action_owned,
                             std::string& error) {
  try {
    auto handle = execute_client_->send_goal(
        srf_manipulation::ExecuteGoal{trajectory, controller},
        [this](const srf_manipulation::ExecuteFeedback& feedback) { on_execute_feedback(feedback); });
    if (!handle || handle->status() == srf_engine::GoalStatus::Rejected) {
      error = "executor가 goal을 거부했다";
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    execute_handle_ = handle;
    executing_ = true;
    action_owned_ = action_owned;
    execute_progress_ = 0.0;
    preview_index_ = 0;
    publish_status_locked("Execute 시작");
    publish_state_locked();
    return true;
  } catch (const std::exception& exception) {
    error = std::string("executor 호출 실패: ") + exception.what();
    return false;
  }
}

void MoveGroupNode::on_execute_feedback(const srf_manipulation::ExecuteFeedback& feedback) {
  std::lock_guard<std::mutex> lock(mutex_);
  execute_progress_ = feedback.progress;
  preview_index_ = feedback.index;
  publish_preview_locked(feedback.index, false);
  if (now() - last_state_ >= 0.2) {
    publish_state_locked();
  }
  if (now() - last_status_ >= 0.2) {
    std::ostringstream status;
    status << "Execute: " << std::fixed;
    status.precision(0);
    status << (feedback.progress * 100.0) << "%";
    publish_status_locked(status.str());
    last_status_ = now();
  }
}

void MoveGroupNode::finish_execution_locked(const srf_manipulation::ExecuteResult& result) {
  executing_ = false;
  execute_handle_.reset();
  busy_.store(false);
  if (result.error_code == srf_manipulation::ExecuteResult::NONE) {
    publish_status_locked("Execute 완료");
  } else if (result.error_code == srf_manipulation::ExecuteResult::CANCELLED) {
    publish_status_locked("Cancel: 정지, 다시 Plan 필요");
  } else {
    publish_status_locked("Execute 실패: " +
                          (result.error_msg.empty() ? std::string("controller 오류")
                                                    : result.error_msg));
  }
  publish_state_locked();
}

void MoveGroupNode::on_execute(const srf_engine::msgs::Empty&) {
  if (busy_.exchange(true)) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Execute: 이미 실행 중");
    return;
  }
  std::optional<srf_engine::msgs::control::JointTrajectory> message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executing_) {
      busy_.store(false);
      publish_status_locked("Execute: 이미 실행 중");
      return;
    }
    if (!plan_message_) {
      busy_.store(false);
      publish_status_locked("Execute 실패: 계획이 없다");
      return;
    }
    if (!current_) {
      busy_.store(false);
      publish_status_locked("Execute 실패: joint_states가 없다");
      return;
    }
    if (has_arm_error_locked()) {
      busy_.store(false);
      publish_status_locked("Execute 실패: ARM ERR — 먼저 Reset (AR)");
      return;
    }
    message = *plan_message_;
  }
  cancel_requested_.store(false);
  std::string error;
  if (!send_execute(*message, "", false, error)) {
    busy_.store(false);
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Execute 실패: " + error);
  }
}

srf_engine::msgs::SetBoolResponse MoveGroupNode::on_look_around(const srf_engine::msgs::SetBoolRequest& request) {
  if (!request.data) {
    stop_looking_.store(true);
    return {true, looking_.load() ? "둘러보기를 멈춘다" : "둘러보는 중이 아니다"};
  }
  const auto &pan = look_joint1_.value(), &tilt = look_joint4_.value(), &shape = look_shape_.value();
  if (joint_names_.value().size() != 4) return {false, "look_around is for an arm of 4 joints"};
  if (pan.empty() || tilt.empty() || shape.size() != 2) return {false, "설정에 look_around.joint1 · joint4 · joint2_joint3 가 없다"};
  std::lock_guard<std::mutex> lock(look_mutex_);
  if (looking_.exchange(true)) return {false, "이미 둘러보는 중이다"};
  if (look_thread_.joinable()) look_thread_.join();
  std::vector<Joints> views;
  for (std::size_t t = 0; t < tilt.size(); ++t)  // 층마다 왔다 갔다
    for (std::size_t p = 0; p < pan.size(); ++p) views.push_back({pan[t % 2 == 0 ? p : pan.size() - 1 - p], shape[0], shape[1], tilt[t]});
  stop_looking_.store(false);
  look_thread_ = std::thread([this, views = std::move(views)]() mutable { look_around(std::move(views)); });
  return {true, "둘러보기 시작: " + std::to_string(pan.size() * tilt.size()) + " 자세"};
}

void MoveGroupNode::look_around(std::vector<Joints> views) {
  const auto say = [this](const std::string& text) {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked(text);
  };
  std::optional<Joints> home;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    home = current_;
  }
  if (home) views.push_back(*home);  // 끝나면 시작한 자세로
  std::size_t seen = 0, skipped = 0;
  std::string failed = home ? "" : "joint_states 대기 중";
  for (std::size_t i = 0; i < views.size() && failed.empty() && !stop_looking_.load(); ++i) {
    srf_manipulation::MoveGroupGoal goal;
    goal.joint_goal.assign(views[i].begin(), views[i].end());
    goal.cartesian = false;
    const auto result = execute_move(goal, nullptr, true);
    if (result.error_code == srf_manipulation::MoveGroupResult::PLANNING_FAILED) {
      ++skipped;  // 본 물체 · 제 몸에 닿는 자세
      if (skipped > 3 && seen == 0) failed = result.error_msg;
      continue;
    }
    if (result.error_code != srf_manipulation::MoveGroupResult::NONE) {
      failed = result.error_msg.empty() ? "실행 실패" : result.error_msg;
      break;
    }
    ++seen;
    for (double waited = 0.0; waited < look_settle_time_.value() && !stop_looking_.load(); waited += 0.05) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (i % 5 == 0) say("둘러보기 " + std::to_string(i + 1) + " / " + std::to_string(views.size()));
  }
  say((stop_looking_.load() ? "둘러보기 멈춤: " : failed.empty() ? "둘러보기 끝: " : "둘러보기 실패 (" + failed + "): ") + std::to_string(seen) + " 자세, 건너뜀 " + std::to_string(skipped));
  looking_.store(false);
}

bool MoveGroupNode::on_scrub(const srf_engine::msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (executing_ || busy_.load()) {
    publish_status_locked("Preview: Execute 중에는 scrub할 수 없다");
    return false;
  }
  if (!trajectory_ || trajectory_->points.empty()) {
    publish_status_locked("Preview: 계획이 없다");
    return false;
  }
  int index = 0;
  try {
    index = std::stoi(srf_engine::strings::trim(message.data));
  } catch (...) {
    publish_status_locked("Preview: index를 읽을 수 없다");
    return false;
  }
  index = std::clamp(index, 0, static_cast<int>(trajectory_->points.size()) - 1);
  preview_index_ = index;
  publish_preview_locked(index);
  publish_state_locked();
  std::ostringstream status;
  status << "Preview " << (index + 1) << " / " << trajectory_->points.size() << "  t=";
  status.precision(2);
  status << std::fixed << trajectory_->points[static_cast<std::size_t>(index)].time << " s";
  publish_status_locked(status.str());
  return true;
}

void MoveGroupNode::tick() {
  std::shared_ptr<ExecuteHandle> finished;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!action_owned_ && execute_handle_ &&
        execute_handle_->status() != srf_engine::GoalStatus::Accepted) {
      finished = execute_handle_;
    } else if (executing_ && now() - last_state_ >= 0.5) {
      publish_state_locked();
    }
  }
  if (!finished) {
    return;
  }
  const srf_engine::ActionResult action = finished->result(1.0);
  srf_manipulation::ExecuteResult result;
  if (action.result.has_value()) {
    try {
      result = std::any_cast<srf_manipulation::ExecuteResult>(action.result);
    } catch (const std::bad_any_cast&) {
      result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
      result.error_msg = "executor 결과 형식 오류";
    }
  } else {
    result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = "executor 응답이 없다";
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (execute_handle_ == finished) {
    finish_execution_locked(result);
  }
}

void MoveGroupNode::heartbeat() {
  std::lock_guard<std::mutex> lock(mutex_);
  publish_state_locked();
  publish_status_locked(status_text_);
  last_status_ = now();
  last_preview_ = now();
  // 아직 목표가 없으면 현재 TCP로 목표 마커를 초기화한다.
  // (안 하면 moveit_target_pose가 발행되지 않아 Viz에서 TCP 원반이 없어 드래그를 시작할 수 없다)
  if (!target_ && !joint_goal_ && preset_.empty() && chain_ready_ && current_) {
    Target target;
    const srf_engine::msgs::Vector3 tcp = chain_.tcp(*current_);
    target.x = tcp.x;
    target.y = tcp.y;
    target.z = tcp.z;
    target.pitch = chain_.pitch_down(*current_);
    if (joint_names_.value().size() != 4) target.orientation = chain_.fk(*current_).rotation;
    target.grip = keep_grip();
    target.cartesian = true;
    target.preview = false;
    target_ = target;
  }
  if ((trajectory_ && !trajectory_->points.empty()) || goal_ || !preview_path_.empty()) {
    publish_preview_locked(preview_index_, false);
  } else {
    publish_target_pose_locked();
  }
}

srf_manipulation::MoveGroupResult MoveGroupNode::execute_move(const srf_manipulation::MoveGroupGoal& request,
                                                      MoveHandle* handle, bool through_unseen) {
  srf_manipulation::MoveGroupResult result;
  if (busy_.exchange(true)) {
    result.error_code = srf_manipulation::MoveGroupResult::CONTROLLER_FAILED;
    result.error_msg = "이미 실행 중이다";
    return result;
  }
  cancel_requested_.store(false);
  const auto stopped = [&] {
    return cancel_requested_.load() || (handle != nullptr && handle->is_cancel_requested()) || (through_unseen && stop_looking_.load());
  };
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!current_) {
      busy_.store(false);
      result.error_code = srf_manipulation::MoveGroupResult::UNKNOWN;
      result.error_msg = "joint_states 대기 중";
      publish_status_locked("Move: " + result.error_msg);
      return result;
    }
    if (has_arm_error_locked()) {
      busy_.store(false);
      result.error_code = srf_manipulation::MoveGroupResult::INVALID_GOAL;
      result.error_msg = "ARM ERR — 먼저 Reset (AR)";
      publish_status_locked("Move: " + result.error_msg);
      return result;
    }
    sync_request_locked(request);
  }
  const auto plan = plan_request(request, false, through_unseen);
  if (plan.error_code != srf_manipulation::PlanResult::NONE) {
    busy_.store(false);
    result.error_code = move_error_from_plan(plan.error_code);
    result.error_msg = plan.error_msg;
    std::lock_guard<std::mutex> lock(mutex_);
    trajectory_.reset();
    plan_message_.reset();
    goal_.reset();
    preview_path_.clear();
    preview_index_ = 0;
    publish_path_locked("moveit_path", {});
    publish_status_locked("Move 실패: " + result.error_msg);
    publish_target_pose_locked();
    publish_state_locked();
    return result;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    apply_plan_locked(plan);
    result.trajectory = plan.trajectory;
  }
  if (request.plan_only) {
    busy_.store(false);
    return result;
  }
  if (stopped()) {
    busy_.store(false);
    result.error_code = srf_manipulation::MoveGroupResult::CANCELLED;
    result.error_msg = "취소";
    return result;
  }
  std::string error;
  if (!send_execute(plan.trajectory, request.controller, true, error)) {
    busy_.store(false);
    result.error_code = srf_manipulation::MoveGroupResult::CONTROLLER_FAILED;
    result.error_msg = error;
    std::lock_guard<std::mutex> lock(mutex_);
    publish_status_locked("Move 실패: " + error);
    return result;
  }
  double last_feedback = -1e18;
  for (;;) {
    if (stopped()) {
      std::shared_ptr<ExecuteHandle> executing;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        executing = execute_handle_;
      }
      if (executing) {
        (void)executing->cancel();
      }
    }
    std::shared_ptr<ExecuteHandle> executing;
    double progress = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      executing = execute_handle_;
      progress = execute_progress_;
    }
    if (!executing || executing->status() != srf_engine::GoalStatus::Accepted) {
      break;
    }
    if (handle != nullptr && now() - last_feedback >= 0.1) {
      last_feedback = now();
      srf_manipulation::MoveGroupFeedback feedback;
      feedback.state = "executing";
      feedback.progress = progress;
      handle->publish_feedback(feedback);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::shared_ptr<ExecuteHandle> executing;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    executing = execute_handle_;
  }
  srf_manipulation::ExecuteResult execute_result;
  if (executing) {
    const srf_engine::ActionResult action = executing->result(1.0);
    if (action.result.has_value()) {
      try {
        execute_result = std::any_cast<srf_manipulation::ExecuteResult>(action.result);
      } catch (const std::bad_any_cast&) {
        execute_result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
        execute_result.error_msg = "executor 결과 형식 오류";
      }
    } else {
      execute_result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
      execute_result.error_msg = "executor 응답이 없다";
    }
  } else {
    execute_result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
    execute_result.error_msg = "executor goal이 사라졌다";
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    finish_execution_locked(execute_result);
  }
  switch (execute_result.error_code) {
    case srf_manipulation::ExecuteResult::NONE:
      result.error_code = srf_manipulation::MoveGroupResult::NONE;
      break;
    case srf_manipulation::ExecuteResult::CANCELLED:
      result.error_code = srf_manipulation::MoveGroupResult::CANCELLED;
      result.error_msg = "취소";
      break;
    case srf_manipulation::ExecuteResult::INVALID_TRAJECTORY:
      result.error_code = srf_manipulation::MoveGroupResult::INVALID_GOAL;
      result.error_msg = execute_result.error_msg;
      break;
    default:
      result.error_code = srf_manipulation::MoveGroupResult::CONTROLLER_FAILED;
      result.error_msg = execute_result.error_msg;
      break;
  }
  return result;
}

}  // namespace srf_manipulation
