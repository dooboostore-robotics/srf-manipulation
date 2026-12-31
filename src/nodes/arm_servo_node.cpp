#include "srf_manipulation/nodes/arm_servo_node.hpp"

#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_manipulation {

namespace {
bool positive(double value) { return value > 0.0; }
// 켤 때 정하는 배선 (토픽 · 링크 · 관절 이름) 은 읽기 전용 (ROS 2 read_only)
const srf_engine::msgs::rcl_interfaces::ParameterDescriptor kReadOnly{.read_only = true};
}  // namespace

ArmServoNode::ArmServoNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      base_link_(declare_parameter<std::string>("base_link", "base_link", kReadOnly)),
      tip_link_(declare_parameter<std::string>("tip_link", "end_effector_link", kReadOnly)),
      joint_names_(declare_parameter<std::vector<std::string>>(
          "joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}, kReadOnly,
          [](const std::vector<std::string>& value) { return !value.empty(); })),
      gripper_joint_(declare_parameter<std::string>("gripper_joint", "gripper_left_joint")),
      // 비면 URDF 체인 기본값. 서비스로 바꾸면 바로 (apply_limits)
      lower_limits_(declare_parameter<std::vector<double>>("lower_limits", std::vector<double>{}, nullptr,
                                                           [this](const std::vector<double>&) { apply_limits(); })),
      upper_limits_(declare_parameter<std::vector<double>>("upper_limits", std::vector<double>{}, nullptr,
                                                           [this](const std::vector<double>&) { apply_limits(); })),
      max_joint_speed_(declare_parameter<double>("max_joint_speed", 1.0, positive)),
      max_joint_accel_(declare_parameter<double>("max_joint_accel", 4.0, positive)),
      // 서비스로 바꾸면 타이머를 그 주기로 다시 만든다
      frequency_(declare_parameter<double>("frequency", 100.0, positive, [this](double hz) {
        timer_.cancel();
        timer_ = create_timer(1.0 / hz, [this] { tick(); });
      })),
      input_timeout_(declare_parameter<double>("input_timeout", 0.5, positive)),
      target_topic_(declare_parameter<std::string>("target_topic", "arm_servo/target", kReadOnly)),
      joint_target_topic_(declare_parameter<std::string>("joint_target_topic", "arm_servo/joint_target", kReadOnly)),
      joint_states_topic_(declare_parameter<std::string>("joint_states_topic", "joint_states", kReadOnly)),
      gripper_command_topic_(declare_parameter<std::string>("gripper_command_topic", "arm_joint_command", kReadOnly)),  // mux 출력: 그리퍼 마지막 명령값
      command_topic_(declare_parameter<std::string>("command_topic", "arm_joint_command_servo")) {
  switch_topic(command_topic_.value(), {.parameter = "enable_command", .warning = "the arm does not follow the target"});
  apply_limits();
  robot_description_subscription_ = subscribe<srf_engine::msgs::String>(
      "robot_description", [this](const srf_engine::msgs::String& message) { on_robot_description(message); }, srf_engine::QOS_LATCHED);
  joint_states_subscription_ = subscribe<srf_engine::msgs::JointState>(
      joint_states_topic_.value(), [this](const srf_engine::msgs::JointState& message) { on_joint_states(message); });
  gripper_command_subscription_ = subscribe<srf_engine::msgs::JointState>(
      gripper_command_topic_.value(), [this](const srf_engine::msgs::JointState& message) { on_gripper_command(message); }, srf_engine::QOS_COMMAND);
  target_subscription_ = subscribe<srf_engine::msgs::String>(
      target_topic_.value(), [this](const srf_engine::msgs::String& message) { on_target(message); }, srf_engine::QOS_COMMAND);
  joint_target_subscription_ = subscribe<srf_engine::msgs::JointState>(
      joint_target_topic_.value(), [this](const srf_engine::msgs::JointState& message) { on_joint_target(message); }, srf_engine::QOS_COMMAND);
  timer_ = create_timer(1.0 / frequency_.value(), [this] { tick(); });
  logger().info("ArmServo: target=%s joint_target=%s out=%s speed=%.2f accel=%.2f", target_topic_.value().c_str(),
                joint_target_topic_.value().c_str(), command_topic_.value().c_str(), max_joint_speed_.value(),
                max_joint_accel_.value());
}

ArmServoNode::~ArmServoNode() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

// lower_limits · upper_limits → lower_/upper_, 체인이 있으면 체인에도. 관절 수와 다르면: 넷이면 ArmChain 기본값, 아니면 URDF 의 한계
void ArmServoNode::apply_limits() {
  std::lock_guard<std::mutex> lock(mutex_);
  apply_limits_locked();
}

void ArmServoNode::apply_limits_locked() {
  const auto lower = lower_limits_.value();
  const auto upper = upper_limits_.value();
  const std::size_t joints = joint_names_.value().size();
  const srf_manipulation::ArmChain defaults;
  const auto pick = [joints](const std::vector<double>& set, const Joints& four, const Joints& urdf) {
    return set.size() == joints ? Joints(set.begin(), set.end()) : joints == 4 ? four : urdf;
  };
  lower_ = pick(lower, defaults.lower, urdf_lower_);
  upper_ = pick(upper, defaults.upper, urdf_upper_);
  if (chain_) {
    chain_->lower = lower_;
    chain_->upper = upper_;
  }
}

void ArmServoNode::on_robot_description(const srf_engine::msgs::String& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (message.data.empty() || message.data == robot_description_) return;
  robot_description_ = message.data;
  std::string error;
  try {
    chain_ = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(robot_description_), base_link_.value(), tip_link_.value(),
                                               joint_names_.value(), error);
  } catch (const std::exception& exception) {
    chain_.reset();
    error = std::string("URDF: ") + exception.what();
  }
  if (!chain_) {
    logger().error("ArmServo: %s", error.c_str());
    return;
  }
  urdf_lower_ = chain_->lower;
  urdf_upper_ = chain_->upper;
  apply_limits_locked();
}

void ArmServoNode::on_joint_states(const srf_engine::msgs::JointState& message) {
  Joints joints(joint_names_.value().size());
  std::size_t found = 0;
  std::optional<double> gripper;
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
    for (std::size_t j = 0; j < joints.size(); ++j) {
      if (message.name[i] == joint_names_.value()[j]) joints[j] = message.position[i], ++found;
    }
    if (message.name[i] == gripper_joint_.value()) gripper = message.position[i];
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (found == joints.size()) measured_ = joints;
  if (!gripper_ && gripper) gripper_ = gripper;  // 명령을 아직 못 봤으면 잰 값
}

void ArmServoNode::on_gripper_command(const srf_engine::msgs::JointState& message) {
  // 잰 값이 아니라 명령값을 지킨다 — 물건을 쥔 그리퍼는 덜 닫힌 채로 재여서 잰 값을 내면 놓친다
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
    if (message.name[i] != gripper_joint_.value()) continue;
    std::lock_guard<std::mutex> lock(mutex_);
    gripper_ = message.position[i];
  }
}

Joints ArmServoNode::seed_locked() const {
  if (!active_) return measured_ ? *measured_ : Joints(joint_names_.value().size());
  Joints seed;
  for (const auto& axis : output_) seed.push_back(axis.position);
  return seed;
}

void ArmServoNode::set_goal_locked(const Joints& goal) {
  goal_ = goal;
  for (std::size_t i = 0; i < goal_.size(); ++i) goal_[i] = std::clamp(goal_[i], lower_[i], upper_[i]);
  last_input_ = now();
  stopping_ = false;
}

void ArmServoNode::warn_throttled(const char* format, const std::string& text) {
  if (now() - last_warn_ < 1.0) return;
  last_warn_ = now();
  logger().warn(format, text.c_str());
}

void ArmServoNode::on_target(const srf_engine::msgs::String& message) {
  const auto json = srf_engine::Json::parse(message.data);
  if (!json || !json->is_object() || !json->contains("x") || !json->contains("y") || !json->contains("z")) {
    std::lock_guard<std::mutex> lock(mutex_);
    warn_throttled("ArmServo: not a target JSON ({\"x\",\"y\",\"z\",\"pitch\"}): %s", message.data);
    return;
  }
  const srf_engine::msgs::Vector3 point{(*json)["x"].as_double(), (*json)["y"].as_double(), (*json)["z"].as_double()};
  const double pitch = (*json)["pitch"].as_double();
  const bool turned = json->contains("qx") && json->contains("qy") && json->contains("qz") && json->contains("qw");
  std::lock_guard<std::mutex> lock(mutex_);
  if (!measured_) return;  // joint_states 전에는 시작점을 모른다
  if (!chain_) {
    warn_throttled("ArmServo: %s", "there is no URDF chain yet (robot_description)");
    return;
  }
  const auto seed = seed_locked();
  Joints solution;
  std::string why;
  if (!(turned ? chain_->ik({point, {(*json)["qx"].as_double(), (*json)["qy"].as_double(), (*json)["qz"].as_double(), (*json)["qw"].as_double()}}, seed, solution, why, true)
               : chain_->ik(point, pitch, seed, solution, why, true))) {
    warn_throttled("ArmServo: no IK, holding the place: %s", why);
    set_goal_locked(active_ ? goal_ : seed);  // 하던 목표 (처음이면 지금 자세) 를 지킨다
    return;
  }
  set_goal_locked(solution);
}

void ArmServoNode::on_joint_target(const srf_engine::msgs::JointState& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!measured_) return;
  if (lower_.size() != measured_->size() || upper_.size() != measured_->size()) {
    warn_throttled("ArmServo: %s", "no joint limits yet (robot_description)");
    return;
  }
  Joints goal = seed_locked();
  std::size_t found = 0;
  for (std::size_t i = 0; i < message.position.size(); ++i) {
    if (message.name.empty()) {
      if (i < goal.size()) goal[i] = message.position[i], ++found;
      continue;
    }
    for (std::size_t j = 0; j < goal.size() && i < message.name.size(); ++j) {
      if (message.name[i] == joint_names_.value()[j]) goal[j] = message.position[i], ++found;
    }
  }
  if (found == 0) return;
  set_goal_locked(goal);
}

void ArmServoNode::tick() {
  const double current = now();
  double dt = last_tick_ < 0.0 ? 1.0 / frequency_.value() : current - last_tick_;
  last_tick_ = current;
  dt = std::clamp(dt, 0.0, 0.2);

  std::lock_guard<std::mutex> lock(mutex_);
  const bool fresh = current - last_input_ <= input_timeout_.value();
  if (!publishes(command_topic_.value())) {  // 꺼졌다: 다시 켜면 그때 잰 자세에서 새로 시작한다 (꺼진 동안 나아간 자세로 튀지 않게)
    active_ = stopping_ = false;
    return;
  }
  if (measured_ && (lower_.size() != measured_->size() || upper_.size() != measured_->size())) {  // 움직이는 중에 한계 파라미터의 개수가 틀리게 바뀌었다
    active_ = stopping_ = false;
    return;
  }
  if (!active_) {
    if (!fresh || !measured_) return;
    output_.resize(measured_->size());
    for (std::size_t i = 0; i < output_.size(); ++i) output_[i] = {std::clamp((*measured_)[i], lower_[i], upper_[i]), 0.0};  // 잰 자세에서 시작 — 튀지 않게
    active_ = true;
  }
  const double accel = max_joint_accel_.value();
  if (!fresh && !stopping_) {
    // 끊겼다: 지금 속도로 설 수 있는 곳 (v·|v| / 2a) 을 목표로 감속
    for (std::size_t i = 0; i < output_.size(); ++i) {
      const double v = output_[i].velocity;
      goal_[i] = std::clamp(output_[i].position + v * std::abs(v) / (2.0 * accel), lower_[i], upper_[i]);
    }
    stopping_ = true;
  }
  bool moving = false;
  srf_engine::msgs::JointState command;
  command.header.stamp = current;
  for (std::size_t i = 0; i < output_.size(); ++i) {
    output_[i] = servo_step(output_[i], goal_[i], dt, max_joint_speed_.value(), accel);
    if (output_[i].position < lower_[i] || output_[i].position > upper_[i]) {
      output_[i] = {std::clamp(output_[i].position, lower_[i], upper_[i]), 0.0};
    }
    moving = moving || output_[i].velocity != 0.0 || output_[i].position != goal_[i];
    command.name.push_back(joint_names_.value()[i]);
    command.position.push_back(output_[i].position);
  }
  if (gripper_) {
    command.name.push_back(gripper_joint_.value());
    command.position.push_back(*gripper_);
  }
  publish(command_topic_.value(), command, srf_engine::QOS_COMMAND);
  if (stopping_ && !moving) active_ = stopping_ = false;  // 섰다 — 내기를 멈춰 mux 가 아래 (MoveIt) 로 넘긴다
}

}  // namespace srf_manipulation
