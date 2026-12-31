#include "srf_manipulation/nodes/moveit_planner_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs/srf_msgs.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/i18n/text.hpp"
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

std::string preset_key(const std::string& text) {
  std::string mode = srf_engine::strings::trim(text);
  for (char& character : mode) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  return mode;
}

}  // namespace

MoveItPlannerNode::MoveItPlannerNode(srf_engine::Context& context, std::string name,
                             std::map<std::string, srf_engine::ParamValue> parameters,
                             KinematicsRegistry kinematics, PlannerRegistry planners)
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
      gripper_joint_(declare_parameter<std::string>("gripper_joint", "gripper_left_joint", kReadOnly)),  // 비면 궤적에 그리퍼를 넣지 않는다
      // 그리퍼 관절 범위 [하한, 상한] (m). 하한보다 작은 grip 요청은 "지금 그대로" (기본 -1)
      gripper_limits_(declare_parameter<std::vector<double>>("gripper_limits", std::vector<double>{0.0, 0.03})),
      max_joint_speed_(declare_parameter<double>("max_joint_speed", 0.35,
                                                 [](double value) { return value > 0.0; })),
      max_joint_accel_(declare_parameter<double>("max_joint_accel", 1.0,
                                                 [](double value) { return value > 0.0; })),
      max_joint_jerk_(declare_parameter<double>("max_joint_jerk", 5.0,  // rad/s³, 재 본 값이 아니다. TrajOptPlanner 만 쓴다
                                                [](double value) { return value > 0.0; })),
      device_(declare_parameter<std::string>("device", "auto", kReadOnly)),  // TrajOptPlanner 의 계산 장치: auto | cuda | gpu | mps | cpu
      cartesian_speed_(declare_parameter<double>("cartesian_speed", 0.08,
                                                 [](double value) { return value > 0.0; })),
      cartesian_accel_(declare_parameter<double>("cartesian_accel", 0.25,
                                                 [](double value) { return value > 0.0; })),
      sample_time_(declare_parameter<double>(
          "sample_time", 0.05, [](double value) { return value > 0.0; })),
      min_tcp_z_(declare_parameter<double>("min_tcp_z", 0.02)),
      kinematics_plugin_(declare_parameter<std::string>("kinematics.plugin",
                                                        "srf_moveit/ArmChainKinematics", kReadOnly)),
      planner_plugin_(declare_parameter<std::string>("planner.plugin",
                                                     "srf_moveit/CartesianPlanner", kReadOnly)),
      kinematics_registry_(std::move(kinematics)),
      planner_registry_(std::move(planners)),
      // 이름은 cuMotion (read_esdf_world · esdf_service_name · grid_*_m) 과 MoveIt (robot_description_semantic · allowed_planning_time)
      read_esdf_world_(declare_parameter<bool>("read_esdf_world", false, nullptr, [this](const bool&) { on_read_esdf_world(); })),
      esdf_service_name_(declare_parameter<std::string>("esdf_service_name", "esdf/get_esdf_and_gradient", kReadOnly)),
      world_frame_(declare_parameter<std::string>("world_frame", "odom", kReadOnly)),
      robot_description_semantic_(declare_parameter<std::string>("robot_description_semantic", "", kReadOnly)),  // SRDF 의 글
      unseen_space_(declare_parameter<std::string>("unseen_space", "free", kReadOnly, [](const std::string& v) { return v == "free" || v == "swept_free" || v == "blocked"; })),  // free = nav2 의 allow_unknown: true
      grid_center_m_(declare_parameter<std::vector<double>>("grid_center_m", {}, kReadOnly)),  // base_link 에서 본 상자 가운데 (어깨)
      grid_size_m_(declare_parameter<std::vector<double>>("grid_size_m", {}, kReadOnly)),
      collision_padding_(declare_parameter<double>("collision_padding", 0.01, [](double v) { return v >= 0.0 && v <= 0.2; })),
      esdf_max_age_(declare_parameter<double>("esdf_max_age", 2.0, [](double v) { return v > 0.0; })),
      allowed_planning_time_(declare_parameter<double>("allowed_planning_time", 5.0, [](double v) { return v > 0.0 && v <= 8.0; })) {
  // self_collision_pairs 는 어떤 self_collision_paddings.* 가 있는지 정한다 (pose_names · poses.<이름> 처럼). 모두 읽기 전용
  self_padding_.all = declare_parameter<double>("self_collision_padding", 0.004, kReadOnly).value();
  for (const auto& pair : declare_parameter<std::vector<std::string>>("self_collision_pairs", {}, kReadOnly).value())
    self_padding_.pairs[{pair.substr(0, pair.find('/')), pair.substr(std::min(pair.size(), pair.find('/') + 1))}] = declare_parameter<double>("self_collision_paddings." + pair, self_padding_.all, kReadOnly).value();
  // pose_names 는 어떤 poses.* 가 있는지 정해 읽기 전용, poses.<이름> 은 서비스로 바꾸면 바로
  for (const auto& pose : declare_parameter<std::vector<std::string>>("pose_names", {}, kReadOnly).value()) {
    store_pose(pose, declare_parameter<std::vector<double>>("poses." + pose, {}, nullptr,
                                                            [this, pose](const std::vector<double>& joints) { store_pose(pose, joints); })
                         .value());
  }
  if (joint_names_.value().empty()) logger().error("MoveItPlanner: joint_names is empty");
  else if (lower_limits_.value().size() != joint_names_.value().size() || upper_limits_.value().size() != joint_names_.value().size())
    logger().info("MoveItPlanner: %zu joints with the limits of the URDF (lower_limits / upper_limits have another count)", joint_names_.value().size());
  if (read_esdf_world_.value()) on_read_esdf_world();
  if (planner_registry_.contains(planner_plugin_.value())) planners_.load(planner_plugin_.value(), planner_plugin_.value());  // latched URDF 는 구독하자마자 온다
  robot_description_subscription_ = subscribe<srf_engine::msgs::String>(
      "robot_description",
      [this](const srf_engine::msgs::String& message) { on_robot_description(message); }, srf_engine::QOS_LATCHED);
  action_ = std::make_unique<srf_engine::ActionServer<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback,
                                          srf_manipulation::PlanResult>>(
      *this, srf_manipulation::PLAN_ACTION,
      [this](PlanHandle& handle) { return plan(handle.goal(), &handle); });
  {
    std::string list;
    for (const auto& item : planner_registry_.names()) {
      if (!list.empty()) list += ",";
      list += item;
    }
    switch_topic("moveit/planner_list");
    publish("moveit/planner_list", srf_engine::msgs::String{list}, srf_engine::QOS_LATCHED);
  }
  planners_.serve();
  // name = 지금 고른 것의 설명 (MoveIt PlannerManager::getDescription)
  create_service<srf_manipulation::QueryPlannerInterfacesRequest, srf_manipulation::QueryPlannerInterfacesResponse>(
      srf_manipulation::PLANNER_QUERY_SERVICE, [this](const srf_manipulation::QueryPlannerInterfacesRequest&) {
        srf_manipulation::PlannerInterfaceDescription description;
        const auto* plugin = planners_.find();
        description.name = plugin != nullptr ? plugin->description() : planner_plugin_.value();
        description.pipeline_id = Node::name();
        description.planner_ids = planner_registry_.names();
        return srf_manipulation::QueryPlannerInterfacesResponse{{std::move(description)}};
      });
  logger().info("MoveItPlanner: base=%s tip=%s joints=%zu kinematics=%s planner=%s",
                base_link_.value().c_str(), tip_link_.value().c_str(),
                joint_names_.value().size(), kinematics_plugin_.value().c_str(),
                planner_plugin_.value().c_str());
}

MoveItPlannerNode::~MoveItPlannerNode() {
  if (action_) {
    action_->shutdown();
  }
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

void MoveItPlannerNode::on_robot_description(const srf_engine::msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (message.data.empty() || message.data == robot_description_) {
    return;
  }
  robot_description_ = message.data;
  std::string error;
  if (!rebuild_chain(error)) {
    chain_ready_ = false;
    logger().error("MoveItPlanner: %s", error.c_str());
  }
}

// 관절 수가 안 맞으면 그 자세는 없다 (시작할 때와 같다)
void MoveItPlannerNode::store_pose(const std::string& pose, const std::vector<double>& joints) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (joints.size() != joint_names_.value().size()) {
    logger().error("MoveItPlanner: poses.%s has %zu values for %zu joints", pose.c_str(), joints.size(), joint_names_.value().size());
    poses_.erase(preset_key(pose));
    return;
  }
  poses_[preset_key(pose)] = Joints(joints.begin(), joints.end());
}

// kinematics · planner 플러그인은 chain_ 을 가리키므로 제자리에서 바꾸면 다음 계획부터 쓴다
void MoveItPlannerNode::on_limits() {
  std::lock_guard<std::mutex> lock(mutex_);
  apply_limits(chain_, lower_limits_.value(), upper_limits_.value());
}

// 켜면 몸의 모양을 만들고 지나온 곳을 적기 시작한다. 끄면 다 버린다
void MoveItPlannerNode::on_read_esdf_world() {
  const bool on = read_esdf_world_.value();
  std::lock_guard<std::mutex> lock(mutex_);
  {
    std::lock_guard<std::mutex> scene_lock(scene_mutex_);
    body_.reset(), joints_now_.clear(), marked_.reset();
    swept_ = on ? std::make_unique<SweptCells>(0.01) : nullptr;
  }
  if (on) {
    if (grid_center_m_.value().size() != 3 || grid_size_m_.value().size() != 3 || robot_description_semantic_.value().empty())
      logger().error("MoveItPlanner: read_esdf_world needs grid_center_m and grid_size_m (3 values each) and robot_description_semantic (the SRDF text)");
    if (!tf_listener_) {
      tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
      subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& m) { on_joint_states(m); }, srf_engine::QOS_DEFAULT);
    }
    logger().info("MoveItPlanner: 3D map %s, unseen_space %s, padding %.3f m", esdf_service_name_.value().c_str(), unseen_space_.value().c_str(), collision_padding_.value());
  } else {
    logger().info("MoveItPlanner: the 3D map is not used (read_esdf_world)");
  }
  std::string error;
  if (!robot_description_.empty() && !rebuild_chain(error)) logger().error("MoveItPlanner: %s", error.c_str());
}

bool MoveItPlannerNode::rebuild_chain(std::string& error) {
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
    kinematics_ = kinematics_registry_.create(kinematics_plugin_.value());
    prepared_.clear();
    if (!kinematics_) {
      error = std::string(srf_engine::i18n::english("srf-manipulation.planner.no_such_moveit_plugin")) + ": kinematics=" + kinematics_plugin_.value();
      return false;
    }
    options_.max_joint_speed = max_joint_speed_.value();
    options_.max_joint_accel = max_joint_accel_.value();
    options_.max_joint_jerk = max_joint_jerk_.value();
    options_.device = device_.value();
    options_.sample_time = sample_time_.value();
    options_.cartesian_speed = cartesian_speed_.value();
    options_.cartesian_accel = cartesian_accel_.value();
    kinematics_->initialize(*this, "kinematics", chain_);
    if (read_esdf_world_.value()) {
      std::string warnings;
      auto body = std::make_shared<const RobotBody>(robot, context().packages(), robot_description_semantic_.value(), joint_names_.value(), warnings, self_padding_);
      if (!warnings.empty()) {  // 모양이 빠진 몸으로는 부딪히는지 알 수 없다
        error = warnings;
        return false;
      }
      std::lock_guard<std::mutex> lock(scene_mutex_);
      body_ = std::move(body);
    }
    chain_ready_ = true;
    logger().info("MoveItPlanner: the URDF chain is ready (segments=%zu)", chain_.segments.size());
    // 미리 해 둔다 (첫 계획이 늦지 않게). 안 돼도 체인은 쓴다: 다른 계획기를 고르면 된다
    try {
      if (auto* planner = planners_.find()) prepare_planner_locked(*planner);
      else logger().error("MoveItPlanner: no planner plugin %s", planner_plugin_.value().c_str());
    } catch (const std::exception& exception) {
      logger().error("MoveItPlanner: %s", exception.what());
    }
    return true;
  } catch (const std::exception& exception) {
    error = std::string("URDF: ") + exception.what();
    return false;
  }
}

void MoveItPlannerNode::prepare_planner_locked(MoveItPlannerPlugin& plugin) {
  if (prepared_.count(&plugin) != 0) return;
  if (!plugin.initialize(*this, "planner", chain_, options_)) throw srf_engine::i18n::Error("srf-manipulation.moveit_planner.planner_did_not_start", plugin.type());
  prepared_.insert(&plugin);
}

bool MoveItPlannerNode::solve_ik_locked(const srf_engine::msgs::Vector3& target, double pitch,
                                    const srf_engine::msgs::Quaternion& orientation, const Joints& seed,
                                    Joints& goal, std::string& error) const {
  if (!kinematics_) {
    error = srf_engine::i18n::english("srf-manipulation.planner.no_kinematics");
    return false;
  }
  KinematicsQuery query;
  query.target = target;
  query.pitch_down = pitch;
  query.orientation = orientation;
  query.seed = seed;
  query.fast = false;
  const auto result = kinematics_->search_position_ik(query);
  if (!result.success) {
    error = result.error;
    return false;
  }
  goal = result.solution;
  return true;
}

bool MoveItPlannerNode::goal_from_request_locked(const srf_manipulation::PlanGoal& goal,
                                             Joints& joints,
                                             std::string& error, bool with_hint) const {
  const auto& request = goal.request;
  if (!srf_engine::strings::trim(request.preset).empty()) {
    if (const auto it = poses_.find(preset_key(request.preset)); it != poses_.end()) {
      joints = it->second;
      return true;
    }
    std::string have;
    for (const auto& [name, q] : poses_) have += (have.empty() ? "" : ", ") + name;
    error = std::string(srf_engine::i18n::english("srf-manipulation.planner.no_such_pose")) + ": " + srf_engine::strings::trim(request.preset) + " (" + srf_engine::i18n::english("srf-manipulation.planner.there_are") + ": " + (have.empty() ? srf_engine::i18n::english("srf-manipulation.planner.none") : have) + ")";
    return false;
  }
  if (!request.joint_goal.empty()) {
    if (request.joint_goal.size() != chain_.joint_names.size()) {
      error = "joint_goal has " + std::to_string(request.joint_goal.size()) + " values, the arm " + std::to_string(chain_.joint_names.size()) + " joints";
      return false;
    }
    for (std::size_t i = 0; i < request.joint_goal.size(); ++i) {
      if (!(request.joint_goal[i] >= chain_.lower[i] - 1e-6 && request.joint_goal[i] <= chain_.upper[i] + 1e-6)) {
        error = srf_engine::i18n::english("srf-manipulation.planner.joint_goal_outside");
        return false;
      }
    }
    joints.assign(request.joint_goal.begin(), request.joint_goal.end());
    return true;
  }
  const double z = request.target_pose.pose.position.z;
  if (z < min_tcp_z_.value()) {
    error = srf_engine::i18n::english("srf-manipulation.planner.z_too_low");
    return false;
  }
  const auto rpy = srf_engine::math::to_rpy(request.target_pose.pose.orientation);
  // pitch_down 규약: +가 아래. orientation의 rpy.pitch와 같은 부호다.
  const double pitch = rpy.pitch;
  const double yaw = rpy.yaw;
  const srf_engine::msgs::Vector3 target{request.target_pose.pose.position.x,
                             request.target_pose.pose.position.y, z};
  const auto& orientation = request.target_pose.pose.orientation;
  if (chain_.joint_names.size() != 4) return solve_ik_locked(target, pitch, orientation, goal.start, joints, error);
  const auto yaw_error = [this, yaw](const Joints& solution) {
    double difference = chain_.tool_yaw(solution) - yaw;
    while (difference > kPi) difference -= 2.0 * kPi;
    while (difference < -kPi) difference += 2.0 * kPi;
    return difference;
  };
  if (solve_ik_locked(target, pitch, orientation, goal.start, joints, error)) {
    if (std::abs(yaw_error(joints)) <= 0.12) {
      return true;
    }
    // seed가 반대쪽 팔꿈치/베이스를 골랐을 수 있다. 목표 yaw를 seed로 한 번 더.
    if (yaw >= chain_.lower[0] && yaw <= chain_.upper[0]) {
      Joints retry_seed = goal.start;
      retry_seed[0] = yaw;
      Joints retry;
      std::string retry_error;
      if (solve_ik_locked(target, pitch, orientation, retry_seed, retry, retry_error) &&
          std::abs(yaw_error(retry)) <= 0.12) {
        joints = retry;
        return true;
      }
    }
    char message[192];
    std::snprintf(message, sizeof(message),
                  "%s (tool yaw %.0f° ≠ %.0f°: %s)", srf_engine::i18n::english("srf-manipulation.ik.out_of_reach"),
                  chain_.tool_yaw(joints) * 180.0 / kPi, yaw * 180.0 / kPi, srf_engine::i18n::english("srf-manipulation.ik.limit_of_the_approach"));
    error = message;
    return false;
  }
  std::string hint;
  if (with_hint && nearest_pitch_hint_locked(goal, pitch, hint)) {
    error += " — " + hint;
  }
  return false;
}

bool MoveItPlannerNode::nearest_pitch_hint_locked(const srf_manipulation::PlanGoal& goal,
                                              double requested_pitch,
                                              std::string& hint) const {
  const auto& position = goal.request.target_pose.pose.position;
  const srf_engine::msgs::Vector3 target{position.x, position.y, position.z};
  const double yaw = srf_engine::math::to_rpy(goal.request.target_pose.pose.orientation).yaw;
  const double base = std::clamp(requested_pitch, -1.5, 1.5);
  const auto reachable = [this, &target, &yaw, &goal](double candidate) {
    Joints solution;
    std::string ignored;
    if (!solve_ik_locked(target, candidate, goal.request.target_pose.pose.orientation, goal.start, solution, ignored)) {
      return false;
    }
    double difference = chain_.tool_yaw(solution) - yaw;
    while (difference > kPi) difference -= 2.0 * kPi;
    while (difference < -kPi) difference += 2.0 * kPi;
    return std::abs(difference) <= 0.12;
  };
  double nearest = std::numeric_limits<double>::quiet_NaN();
  for (int step = 1; step <= 85 && !std::isfinite(nearest); ++step) {
    for (const double sign : {-1.0, 1.0}) {
      const double candidate = std::clamp(base + sign * step * kPi / 180.0, -1.5, 1.5);
      if (std::abs(candidate - base) < 1e-9) {
        continue;
      }
      if (reachable(candidate)) {
        nearest = candidate;
        break;
      }
    }
  }
  if (!std::isfinite(nearest)) {
    return false;
  }
  // 반대 부호도 가능하면 같이 알려준다. (아래/위를 반대로 잡은 경우)
  double mirror = -base;
  bool have_mirror = false;
  if (std::abs(mirror - base) > 0.02 && std::abs(mirror - nearest) > 0.02 &&
      reachable(mirror)) {
    have_mirror = true;
  }
  char message[128];
  if (have_mirror) {
    std::snprintf(message, sizeof(message), "%s: %.0f° / %.0f°", srf_engine::i18n::english("srf-manipulation.ik.other_pitch"),
                  nearest * 180.0 / kPi, mirror * 180.0 / kPi);
  } else {
    std::snprintf(message, sizeof(message), "%s: %.0f°", srf_engine::i18n::english("srf-manipulation.ik.other_pitch"),
                  nearest * 180.0 / kPi);
  }
  hint = message;
  return true;
}

void MoveItPlannerNode::on_joint_states(const srf_engine::msgs::JointState& message) {
  std::lock_guard<std::mutex> lock(scene_mutex_);
  if (!swept_) return;  // 꺼져 있다
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) joints_now_[message.name[i]] = message.position[i];
  if (!body_ || unseen_space_.value() != "swept_free") return;
  srf_engine::msgs::Transform root;
  try {
    root = tf_buffer_.lookup_transform(world_frame_.value(), body_->root()).transform;
  } catch (const std::exception&) {
    return;  // 어디 있는지 모르는 동안은 적지 않는다 (못 본 곳으로 남는다)
  }
  auto values = body_->values(joints_now_);
  const auto& t = root.translation;
  if (marked_) {
    const auto& [was, before] = *marked_;
    const double moved = std::hypot(t.x - was.translation.x, t.y - was.translation.y, t.z - was.translation.z);
    const double turned = 2.0 * std::acos(std::min(1.0, std::abs(root.rotation.x * was.rotation.x + root.rotation.y * was.rotation.y + root.rotation.z * was.rotation.z + root.rotation.w * was.rotation.w)));
    double joint = 0.0;
    for (std::size_t i = 0; i < values.size(); ++i) joint = std::max(joint, std::abs(values[i] - before[i]));
    if (moved < 0.004 && turned < 0.01 && joint < 0.01) return;
    if (moved > 0.5) {
      logger().warn("MoveItPlanner: the pose of %s jumped by more than 0.5 m, forgetting where it has been", world_frame_.value().c_str());
      swept_->clear();
    }
  }
  body_->each(body_->place(root, values), false, [this](const std::array<double, 3>& p, std::size_t) { return swept_->add(p), true; });
  marked_.emplace(root, std::move(values));
  if (swept_->size() > 400000) swept_->forget_beyond({t.x, t.y, t.z}, 1.5);
}

// 지금의 지도 · 몸 · 지나온 곳으로 계획 장면을 만든다. 하나라도 모르면 nullptr 과 까닭
std::unique_ptr<PlanningScene> MoveItPlannerNode::planning_scene(const srf_manipulation::PlanGoal& goal, std::string& error) {
  namespace srf_msgs = srf_engine::msgs::srf_msgs;
  const auto &center = grid_center_m_.value(), &size = grid_size_m_.value();
  if (center.size() != 3 || size.size() != 3) return error = srf_engine::i18n::english("srf-manipulation.planner.no_grid"), nullptr;
  try {
    const auto middle = srf_engine::math::apply(tf_buffer_.lookup_transform(world_frame_.value(), base_link_.value()).transform, srf_engine::msgs::Vector3{center[0], center[1], center[2]});
    srf_msgs::EsdfAndGradientsRequest request;
    request.frame_id = world_frame_.value();
    request.aabb_min_m = {middle.x - size[0] / 2, middle.y - size[1] / 2, middle.z - size[2] / 2};
    request.aabb_size_m = {size[0], size[1], size[2]};
    const auto esdf = call_service<srf_msgs::EsdfAndGradientsRequest, srf_msgs::EsdfAndGradientsResponse>(esdf_service_name_.value(), request);
    const auto& array = esdf.esdf_and_gradients;
    if (!esdf.success || array.dim.size() != 3) return error = srf_engine::i18n::english("srf-manipulation.planner.no_3d_map_yet"), nullptr;
    if (now() - esdf.header.stamp > esdf_max_age_.value()) return error = std::string(srf_engine::i18n::english("srf-manipulation.planner.old_3d_map")) + " (esdf_max_age)", nullptr;
    PlanningScene::Map map;
    map.voxel_size = static_cast<double>(esdf.voxel_size_m);
    const std::size_t nx = array.dim[0].size, ny = array.dim[1].size, nz = array.dim[2].size;
    map.size = {static_cast<int>(nx), static_cast<int>(ny), static_cast<int>(nz)};
    map.low = {static_cast<int>(std::lround(esdf.origin_m.x / map.voxel_size)), static_cast<int>(std::lround(esdf.origin_m.y / map.voxel_size)), static_cast<int>(std::lround(esdf.origin_m.z / map.voxel_size))};
    if (array.data.size() != nx * ny * nz) return error = srf_engine::i18n::english("srf-manipulation.planner.size_of_the_3d_map"), nullptr;
    map.cells.resize(array.data.size());
    std::size_t at = 0;
    for (std::size_t x = 0; x < nx; ++x)
      for (std::size_t y = 0; y < ny; ++y)
        for (std::size_t z = 0; z < nz; ++z, ++at) {
          const float d = array.data[at];
          map.cells[x + nx * (y + ny * z)] = d < -100.0F ? PlanningScene::Cell::kUnseen : d <= 0.0F ? PlanningScene::Cell::kOccupied : PlanningScene::Cell::kFree;  // 못 본 칸 = nvblox 의 -1000
        }
    std::lock_guard<std::mutex> lock(scene_mutex_);
    if (!body_ || joints_now_.empty()) return error = srf_engine::i18n::english("srf-manipulation.planner.waiting_for_the_body"), nullptr;
    if (std::abs(map.voxel_size - swept_->voxel_size()) > 1e-6) swept_ = std::make_unique<SweptCells>(map.voxel_size), marked_.reset();
    auto values = body_->values(joints_now_);
    body_->set_arm(values, goal.start);
    std::vector<PlanningScene::Box> allowed;
    for (const auto& object : goal.request.allowed_touch_objects) {
      const auto& frame = object.pose.header.frame_id;
      const auto& at = object.pose.pose;
      allowed.push_back({srf_engine::math::compose(tf_buffer_.lookup_transform(world_frame_.value(), frame.empty() ? base_link_.value() : frame).transform, srf_engine::msgs::Transform{{at.position.x, at.position.y, at.position.z}, at.orientation}), {object.dimensions.x, object.dimensions.y, object.dimensions.z}});
    }
    if (!allowed.empty() && !body_->has_hand()) return error = std::string("allowed_touch_objects: ") + srf_engine::i18n::english("srf-manipulation.planner.no_end_effector"), nullptr;
    const auto unseen = goal.through_unseen || unseen_space_.value() == "free" ? PlanningScene::Unseen::kFree : unseen_space_.value() == "swept_free" ? PlanningScene::Unseen::kSweptFree : PlanningScene::Unseen::kBlocked;
    return std::make_unique<PlanningScene>(body_, map, *swept_, tf_buffer_.lookup_transform(world_frame_.value(), body_->root()).transform, std::move(values), unseen, collision_padding_.value(), allowed);
  } catch (const std::exception& e) {
    error = std::string(srf_engine::i18n::english("srf-manipulation.planner.cannot_read_the_3d_map")) + ": " + e.what();
    return nullptr;
  }
}

srf_manipulation::PlanResult MoveItPlannerNode::plan(const srf_manipulation::PlanGoal& goal,
                                             PlanHandle* handle) {
  (void)handle;
  srf_manipulation::PlanResult result;
  std::lock_guard<std::mutex> lock(mutex_);
  const bool read_world = read_esdf_world_.value();  // 도중에 바뀌어도 이 계획은 처음 값으로
  if (!chain_ready_) {
    result.error_code = srf_manipulation::PlanResult::UNKNOWN;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.planner.waiting_for_the_chain");
    return result;
  }
  if (!goal.has_start) {
    result.error_code = srf_manipulation::PlanResult::INVALID_GOAL;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.planner.no_start");
    return result;
  }
  if (goal.start.size() != chain_.joint_names.size()) {
    result.error_code = srf_manipulation::PlanResult::INVALID_GOAL;
    result.error_msg = "the start has " + std::to_string(goal.start.size()) + " values, the arm " + std::to_string(chain_.joint_names.size()) + " joints";
    return result;
  }
  for (const auto& object : goal.request.allowed_touch_objects) {
    const auto& d = object.dimensions;
    const auto& p = object.pose.pose.position;
    const auto& q = object.pose.pose.orientation;
    // 한 변 30 cm 까지: 그보다 크면 집을 물건이 아니다 (mm 로 준 값이 손의 물체 검사를 통째로 끄지 않게)
    const bool sound = d.x > 0 && d.y > 0 && d.z > 0 && std::max({d.x, d.y, d.z}) <= 0.3 && std::isfinite(p.x + p.y + p.z) && std::abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) < 0.01;
    if (sound) continue;
    result.error_code = srf_manipulation::PlanResult::INVALID_GOAL;
    result.error_msg = "allowed_touch_objects: " + object.id + ": " + srf_engine::i18n::english("srf-manipulation.planner.bad_box");
    return result;
  }
  Joints joints;
  bool reachable = goal_from_request_locked(goal, joints, result.error_msg);
  const bool pose_goal = srf_engine::strings::trim(goal.request.preset).empty() && goal.request.joint_goal.empty();
  const double tolerance = pose_goal ? std::max(0.0, goal.request.goal_orientation_tolerance) : 0.0;
  const auto look_nearby = [&](const std::function<std::string(const Joints&)>& why_invalid) {
    const auto rpy = srf_engine::math::to_rpy(goal.request.target_pose.pose.orientation);
    const auto found = nearby_goal([&](double change, const Joints& seed, Joints& q) {
      if (std::abs(rpy.pitch + change) > 1.5) return false;
      auto other = goal;
      other.start = seed, other.request.target_pose.pose.orientation = srf_engine::math::from_rpy(rpy.roll, rpy.pitch + change, rpy.yaw);
      std::string ignored;
      return goal_from_request_locked(other, q, ignored, false);
    }, goal.start, tolerance, why_invalid);
    if (!found) return;
    joints = found->joints, reachable = true, result.error_msg.clear();
    logger().info("MoveItPlanner: the pose of the goal is blocked, its pitch is changed by %+.0f° (goal_orientation_tolerance %.0f°)", found->pitch_change * 180.0 / kPi, tolerance * 180.0 / kPi);
  };
  if (!reachable && tolerance > 0.0 && (goal.preview || !read_world)) look_nearby({});
  if (!reachable && (tolerance <= 0.0 || goal.preview || !read_world)) {
    result.error_code = srf_manipulation::PlanResult::INVALID_GOAL;
    return result;
  }
  result.goal_joints = joints;
  if (goal.preview) {
    return result;
  }
  MoveItPlannerPlugin* selected = planners_.find(goal.request.planner_id);
  std::unique_ptr<MoveItPlannerPlugin> selected_owned;
  if (selected != nullptr) {
    try {
      prepare_planner_locked(*selected);
    } catch (const std::exception& error) {
      result.error_code = srf_manipulation::PlanResult::UNKNOWN;
      result.error_msg = error.what();
      return result;
    }
  } else if (goal.request.planner_id.empty()) {
    result.error_code = srf_manipulation::PlanResult::UNKNOWN;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.planner.no_planner");
    return result;
  } else {  // 불러 두지 않은 것: 이 goal 에만 만들어 쓴다
    selected_owned = planner_registry_.create(goal.request.planner_id);
    if (!selected_owned) {
      result.error_code = srf_manipulation::PlanResult::INVALID_GOAL;
      result.error_msg = srf_engine::i18n::english("srf-manipulation.planner.no_such_planner") + (": " + goal.request.planner_id);
      return result;
    }
    selected_owned->initialize(*this, "planner", chain_, options_);
    selected = selected_owned.get();
  }
  PlanningRequest request;
  request.start = goal.start;
  request.goal = joints;
  request.cartesian = goal.request.cartesian;
  // 사용자가 UI에서 지정한 속도 배율. 1.0=기본, 2.0=두 배.
  const double speed = std::clamp(goal.request.speed, 0.1, 4.0);
  request.max_joint_speed = max_joint_speed_.value() * speed;
  request.max_joint_accel = max_joint_accel_.value() * speed;
  request.max_joint_jerk = max_joint_jerk_.value() * speed;
  request.sample_time = sample_time_.value();
  request.cartesian_speed = cartesian_speed_.value() * speed;
  request.cartesian_accel = cartesian_accel_.value() * speed;
  request.allowed_planning_time = allowed_planning_time_.value();
  std::unique_ptr<PlanningScene> scene;
  if (read_world) {
    scene = planning_scene(goal, result.error_msg);
    if (!scene) {
      result.error_code = srf_manipulation::PlanResult::PLANNING_FAILED;
      return result;
    }
    request.scene = scene.get();
    request.why_invalid = [&scene](const Joints& q) { return scene->why_invalid(q); };
    if (pose_goal && (!reachable || !request.why_invalid(joints).empty())) {
      look_nearby(request.why_invalid);
      if (!reachable) {  // 허용한 각 안의 어느 자세도 못 가거나 막혔다. 말한 각이 안 닿는 까닭은 error_msg 에 있다
        result.error_code = srf_manipulation::PlanResult::INVALID_GOAL;
        return result;
      }
      result.goal_joints = request.goal = joints;
    }
  } else if (goal.through_unseen) {  // 지도 없이 둘러보면 본 물체에서도 못 멈춘다
    result.error_code = srf_manipulation::PlanResult::PLANNING_FAILED;
    result.error_msg = std::string(srf_engine::i18n::english("srf-manipulation.planner.look_around_needs")) + " (read_esdf_world)";
    return result;
  }
  auto planned = selected->plan(request);
  if (!planned.success) {
    result.error_code = srf_manipulation::PlanResult::PLANNING_FAILED;
    result.error_msg = planned.error;
    return result;
  }
  if (scene && !planned.checked) {  // 지도를 모르는 계획기의 길은 내보내기 전에 끝까지 대 본다
    const auto& points = planned.trajectory.points;
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto why = first_invalid(points[i > 0 ? i - 1 : 0].position, points[i].position, request.why_invalid);
      if (why.empty()) continue;
      result.error_code = srf_manipulation::PlanResult::PLANNING_FAILED;
      result.error_msg = srf_engine::i18n::english("srf-manipulation.planner.on_the_way") + (": " + why);
      return result;
    }
  }
  result.cartesian = planned.trajectory.cartesian;
  result.fallback = planned.trajectory.fallback;
  result.planner_type = selected->type();
  result.trajectory.header = srf_engine::msgs::Header{0.0, base_link_.value()};  // 0: 보내는 때 시작 (MoveIt 도 그렇다). 계획한 시각을 적으면 제어기가 지난 점을 건너뛴다
  result.trajectory.joint_names = joint_names_.value();
  const bool with_gripper = !gripper_joint_.value().empty();
  if (with_gripper) result.trajectory.joint_names.push_back(gripper_joint_.value());
  const auto& range = gripper_limits_.value();
  const double grip = range.size() == 2 ? std::clamp(goal.grip, range[0], range[1]) : std::clamp(goal.grip, 0.0, 0.03);
  result.trajectory.points.reserve(planned.trajectory.points.size());
  for (const auto& point : planned.trajectory.points) {
    srf_engine::msgs::control::JointTrajectoryPoint target;
    target.positions.assign(point.position.begin(), point.position.end());
    if (with_gripper) target.positions.push_back(grip);
    target.time_from_start = point.time;
    result.trajectory.points.push_back(std::move(target));
  }
  if (result.trajectory.points.empty()) {
    result.error_code = srf_manipulation::PlanResult::PLANNING_FAILED;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.executor.empty_trajectory");
  }
  return result;
}

}  // namespace srf_manipulation
