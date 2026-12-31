#include "srf_manipulation/nodes/moveit_executor_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>
#include <utility>

#include "srf_engine/msgs/controller_manager_msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/i18n/text.hpp"
#include "srf_engine/util/strings.hpp"

namespace srf_manipulation {

MoveItExecutorNode::MoveItExecutorNode(srf_engine::Context& context, std::string name,
                               std::map<std::string, srf_engine::ParamValue> parameters,
                               ControllerManagerRegistry controllers)
    : Node(context, std::move(name), std::move(parameters)),
      // 관절 목록 · 컨트롤러 플러그인은 켤 때 정해 읽기 전용 (ROS 2 read_only). switch_service 등은 쓸 때 읽는다
      joint_names_(declare_parameter<std::vector<std::string>>(
          "joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"},
          srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      controller_manager_plugin_(declare_parameter<std::string>(
          "controller_manager.plugin", "srf_moveit/SimpleControllerManager",
          srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      switch_service_(declare_parameter<std::string>(
          "controller_manager.switch_service", "controller_manager/switch_controller")),
      trajectory_controller_(declare_parameter<std::string>(
          "controller_manager.trajectory_controller", "joint_trajectory_controller")),
      manual_controller_(declare_parameter<std::string>(
          "controller_manager.manual_controller", "arm_command_controller")),
      controller_registry_(std::move(controllers)) {
  controller_manager_ = controller_registry_.create(controller_manager_plugin_.value());
  if (!controller_manager_) {
    logger().error("MoveItExecutor: no such controller_manager plugin: %s",
                   controller_manager_plugin_.value().c_str());
  } else {
    controller_manager_->initialize(*this, "controller_manager", joint_names_.value());
  }
  joint_states_subscription_ = subscribe<srf_engine::msgs::JointState>(
      "joint_states", [this](const srf_engine::msgs::JointState& message) { on_joint_states(message); },
      srf_engine::QOS_DEFAULT);
  arm_status_subscription_ = subscribe<srf_engine::msgs::String>(
      "arm_status", [this](const srf_engine::msgs::String& message) { on_arm_status(message); }, srf_engine::QOS_DEFAULT);
  {
    std::string list;
    for (const auto& item : controller_registry_.names()) {
      if (!list.empty()) list += ",";
      list += item;
    }
    switch_topic("moveit/controller_list");
    publish("moveit/controller_list", srf_engine::msgs::String{list}, srf_engine::QOS_LATCHED);
  }
  action_ = std::make_unique<srf_engine::ActionServer<srf_manipulation::ExecuteGoal, srf_manipulation::ExecuteFeedback,
                                          srf_manipulation::ExecuteResult>>(
      *this, srf_manipulation::EXECUTE_ACTION,
      [this](ExecuteHandle& handle) { return execute(handle.goal(), &handle); },
      [this](const srf_manipulation::ExecuteGoal&) { return !busy_.load(); });
  logger().info("MoveItExecutor: controller=%s switch=%s trajectory=%s",
                controller_manager_plugin_.value().c_str(), switch_service_.value().c_str(),
                trajectory_controller_.value().c_str());
}

MoveItExecutorNode::~MoveItExecutorNode() {
  if (action_) {
    action_->shutdown();
  }
  std::shared_ptr<FollowJointTrajectoryHandle> follow;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    follow = follow_;
    follow_.reset();
  }
  if (follow && controller_manager_) {
    (void)controller_manager_->cancel(follow);
  }
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

void MoveItExecutorNode::on_joint_states(const srf_engine::msgs::JointState& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  Joints joints(joint_names_.value().size());
  if (joints.empty()) return;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    bool found = false;
    for (std::size_t j = 0; j < message.name.size() && j < message.position.size(); ++j) {
      if (message.name[j] == joint_names_.value()[i]) {
        joints[i] = message.position[j];
        found = true;
        break;
      }
    }
    if (!found) {
      current_.reset();
      return;
    }
  }
  current_ = joints;
}

void MoveItExecutorNode::on_arm_status(const srf_engine::msgs::String& message) {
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
  bool error = false;
  while (std::getline(stream, token, ',')) {
    token = srf_engine::strings::trim(token);
    if (token.empty() || token == "x") {
      continue;
    }
    try {
      if (std::stoi(token) > 0) {
        error = true;
      }
    } catch (...) {
    }
  }
  arm_error_ = error;
}

void MoveItExecutorNode::ensure_trajectory_controller() {
  if (switch_service_.value().empty() || trajectory_controller_.value().empty()) {
    return;
  }
  srf_engine::msgs::controller_manager_msgs::SwitchControllerRequest request;
  request.start_controllers.push_back(trajectory_controller_.value());
  if (!manual_controller_.value().empty()) {
    request.stop_controllers.push_back(manual_controller_.value());
  }
  request.strictness = 0;  // STOW/HOME 뒤 manual controller 가 없어도 실패하지 않게
  try {
    const auto response =
        call_service<srf_engine::msgs::controller_manager_msgs::SwitchControllerRequest, srf_engine::msgs::controller_manager_msgs::SwitchControllerResponse>(
            switch_service_.value(), request);
    if (!response.ok) {
      logger().warn("MoveItExecutor: %s was not activated: %s", trajectory_controller_.value().c_str(),
                    response.message.c_str());
    }
  } catch (const std::exception& error) {
    logger().warn("MoveItExecutor: switching the controllers failed: %s", error.what());
  }
}

srf_manipulation::ExecuteResult MoveItExecutorNode::execute(const srf_manipulation::ExecuteGoal& goal,
                                                    ExecuteHandle* handle) {
  srf_manipulation::ExecuteResult result;
  if (busy_.exchange(true)) {
    result.error_code = srf_manipulation::ExecuteResult::INVALID_TRAJECTORY;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.move_group.already_moving");
    return result;
  }
  // controller_manager 서비스는 노드 mutex 밖에서 호출한다 (joint_states 발행과 락 순서 역전 방지).
  ensure_trajectory_controller();
  const auto& trajectory = goal.trajectory;
  Joints start;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!current_) {
      busy_.store(false);
      result.error_code = srf_manipulation::ExecuteResult::INVALID_TRAJECTORY;
      result.error_msg = srf_engine::i18n::english("srf-manipulation.move_group.no_joint_states");
      return result;
    }
    if (arm_error_) {
      busy_.store(false);
      result.error_code = srf_manipulation::ExecuteResult::INVALID_TRAJECTORY;
      result.error_msg = srf_engine::i18n::english("srf-manipulation.move_group.reset_first");
      return result;
    }
    start = *current_;
  }
  if (trajectory.points.empty()) {
    busy_.store(false);
    result.error_code = srf_manipulation::ExecuteResult::INVALID_TRAJECTORY;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.executor.empty_trajectory");
    return result;
  }
  const auto& mine = joint_names_.value();
  if (trajectory.joint_names.size() < mine.size() || !std::equal(mine.begin(), mine.end(), trajectory.joint_names.begin())) {
    busy_.store(false);
    result.error_code = srf_manipulation::ExecuteResult::INVALID_TRAJECTORY;
    result.error_msg = "the trajectory is for other joints than joint_names of this node";
    return result;
  }
  for (const auto& point : trajectory.points) {
    if (point.positions.size() < start.size()) {
      busy_.store(false);
      result.error_code = srf_manipulation::ExecuteResult::INVALID_TRAJECTORY;
      result.error_msg = "the trajectory has " + std::to_string(point.positions.size()) + " values a point, the arm " + std::to_string(start.size()) + " joints";
      return result;
    }
  }
  double difference = 0.0;
  for (std::size_t i = 0; i < start.size(); ++i) {
    difference = std::max(difference, std::abs(trajectory.points.front().positions[i] - start[i]));
  }
  if (difference > 0.08) {
    busy_.store(false);
    result.error_code = srf_manipulation::ExecuteResult::INVALID_TRAJECTORY;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.executor.not_at_the_start");
    return result;
  }
  MoveItControllerManagerPlugin* manager = controller_manager_.get();
  std::unique_ptr<MoveItControllerManagerPlugin> selected_owned;
  if (!goal.controller.empty() && goal.controller != controller_manager_plugin_.value()) {
    selected_owned = controller_registry_.create(goal.controller);
    if (!selected_owned) {
      busy_.store(false);
      result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
      result.error_msg = srf_engine::i18n::english("srf-manipulation.executor.no_such_controller_manager") + (": " + goal.controller);
      return result;
    }
    selected_owned->initialize(*this, "controller_manager", joint_names_.value());
    manager = selected_owned.get();
  }
  if (!manager) {
    busy_.store(false);
    result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.executor.no_controller_manager");
    return result;
  }
  auto follow = manager->send(trajectory);
  if (!follow || !follow->accepted()) {
    busy_.store(false);
    result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = srf_engine::i18n::english("srf-manipulation.executor.controller_refused");
    return result;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    follow_ = follow;
  }
  const double started = now();
  const double duration = trajectory.points.back().time_from_start;
  double last_feedback = -1e18;
  for (;;) {
    if (handle != nullptr && handle->is_cancel_requested()) {
      (void)manager->cancel(follow);
      std::lock_guard<std::mutex> lock(mutex_);
      follow_.reset();
      busy_.store(false);
      result.error_code = srf_manipulation::ExecuteResult::CANCELLED;
      result.error_msg = srf_engine::i18n::english("srf-manipulation.move_group.canceled");
      return result;
    }
    bool arm_error = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      arm_error = arm_error_;
    }
    if (arm_error) {
      (void)manager->cancel(follow);
      std::lock_guard<std::mutex> lock(mutex_);
      follow_.reset();
      busy_.store(false);
      result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
      result.error_msg = srf_engine::i18n::english("srf-manipulation.executor.stopped_with_an_error");
      return result;
    }
    if (follow->status() != srf_engine::GoalStatus::Accepted) {
      break;
    }
    if (handle != nullptr && now() - last_feedback >= 0.1) {
      last_feedback = now();
      const double elapsed = std::clamp(now() - started, 0.0, duration);
      std::size_t index = 0;
      while (index + 1 < trajectory.points.size() &&
             trajectory.points[index + 1].time_from_start <= elapsed) {
        ++index;
      }
      srf_manipulation::ExecuteFeedback feedback;
      feedback.progress =
          duration > 1e-9 ? std::clamp(elapsed / duration, 0.0, 1.0) : 1.0;
      feedback.index = static_cast<int>(index);
      feedback.state = "executing";
      handle->publish_feedback(feedback);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    follow_.reset();
    busy_.store(false);
  }
  const srf_engine::ActionResult action_result = follow->result(1.0);
  const bool canceled = action_result.status == srf_engine::GoalStatus::Canceled;  // 다른 쪽이 controller 의 goal 을 취소했다. 시작 전이면 결과가 없다
  int code = canceled ? srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL : srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL;
  std::string message;
  if (action_result.result.has_value()) {
    try {
      const auto controller_result =
          std::any_cast<srf_engine::msgs::control::FollowJointTrajectoryResult>(action_result.result);
      code = controller_result.error_code;
      message = controller_result.error_string;
    } catch (const std::bad_any_cast&) {
    }
  }
  if (code == srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL) {
    result.error_code = canceled ? srf_manipulation::ExecuteResult::CANCELLED : srf_manipulation::ExecuteResult::NONE;
    if (canceled) result.error_msg = srf_engine::i18n::english("srf-manipulation.move_group.canceled");
  } else {  // controller 가 꺼져서 취소된 것도 여기다: 까닭이 error_string 에 있다
    result.error_code = srf_manipulation::ExecuteResult::CONTROLLER_FAILED;
    result.error_msg = message.empty() ? srf_engine::i18n::english("srf-manipulation.executor.controller_failed") : message;
  }
  return result;
}

}  // namespace srf_manipulation
