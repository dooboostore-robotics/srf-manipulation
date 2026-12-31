// Arm planning (MoveGroupNode with kinematics / planner plugins), the analytic ArmChain IK and ArmServoNode.
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/context.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
#include "srf_manipulation/nodes/arm_servo_node.hpp"
#include "srf_manipulation/stop_arm.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/urdf.hpp"

#include "test_framework.hpp"
namespace {

using srf_engine::ParamValue;

const char* kArmUrdf = R"(
<robot name="test_arm">
  <link name="base_link"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="link1"/>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0.1 0 0" rpy="0 1.5707963 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="link2"/>
  <joint name="joint3" type="revolute">
    <parent link="link2"/><child link="link3"/>
    <origin xyz="0 0 0.1" rpy="0 -1.5707963 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="link3"/>
  <joint name="joint4" type="revolute">
    <parent link="link3"/><child link="end_effector_link"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="end_effector_link"/>
</robot>
)";

const std::vector<std::string>& arm_joints() {
  static const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4",
                                               "gripper_left_joint"};
  return joints;
}

class MockArmSystem final : public srf_engine::device::Control {
 public:
  MockArmSystem() {
    for (const auto& joint : arm_joints()) {
      state_[joint] = std::make_shared<srf_engine::device::StateInterface>(joint + "/position");
      command_[joint] = std::make_shared<srf_engine::device::CommandInterface>(joint + "/position");
    }
    wheel_left_ = std::make_shared<srf_engine::device::StateInterface>("wheel_left_joint/position");
    wheel_right_ = std::make_shared<srf_engine::device::StateInterface>("wheel_right_joint/position");
    wheel_left_velocity_ =
        std::make_shared<srf_engine::device::StateInterface>("wheel_left_joint/velocity");
    wheel_right_velocity_ =
        std::make_shared<srf_engine::device::StateInterface>("wheel_right_joint/velocity");
    wheel_left_command_ =
        std::make_shared<srf_engine::device::CommandInterface>("wheel_left_joint/velocity");
    wheel_right_command_ =
        std::make_shared<srf_engine::device::CommandInterface>("wheel_right_joint/velocity");
  }

  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> export_state_interfaces() override {
    std::vector<std::shared_ptr<srf_engine::device::StateInterface>> result;
    for (const auto& [joint, state] : state_) {
      (void)joint;
      result.push_back(state);
    }
    result.push_back(wheel_left_);
    result.push_back(wheel_right_);
    result.push_back(wheel_left_velocity_);
    result.push_back(wheel_right_velocity_);
    return result;
  }

  std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> export_command_interfaces() override {
    std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> result;
    for (const auto& [joint, command] : command_) {
      (void)joint;
      result.push_back(command);
    }
    result.push_back(wheel_left_command_);
    result.push_back(wheel_right_command_);
    return result;
  }

  bool read(double time, double period) override {
    (void)time;
    left_angle_ += wheel_left_command_->get() * period;
    right_angle_ += wheel_right_command_->get() * period;
    // 실기 엔코더처럼 바퀴 위치가 제어 주기보다 드물게 바뀔 수 있다 (encoder_every 주기마다)
    if (++reads_ % encoder_every.load() == 0) {
      wheel_left_->set(left_angle_);
      wheel_right_->set(right_angle_);
    }
    wheel_left_velocity_->set(wheel_left_command_->get());
    wheel_right_velocity_->set(wheel_right_command_->get());
    for (const auto& [joint, command] : command_) {
      state_[joint]->set(command->get());
    }
    return true;
  }

  bool write(double time, double period) override {
    (void)time;
    (void)period;
    return true;
  }

  [[nodiscard]] double command(const std::string& joint) const {
    const auto it = command_.find(joint);
    return it == command_.end() ? 0.0 : it->second->get();
  }
  [[nodiscard]] double wheel_command(const std::string& joint) const {
    if (joint == "left") return wheel_left_command_->get();
    if (joint == "right") return wheel_right_command_->get();
    return 0.0;
  }

 private:
  std::map<std::string, std::shared_ptr<srf_engine::device::StateInterface>> state_;
  std::map<std::string, std::shared_ptr<srf_engine::device::CommandInterface>> command_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_left_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_right_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_left_velocity_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_right_velocity_;
  std::shared_ptr<srf_engine::device::CommandInterface> wheel_left_command_;
  std::shared_ptr<srf_engine::device::CommandInterface> wheel_right_command_;
  double left_angle_ = 0.0;
  double right_angle_ = 0.0;
  long reads_ = 0;

 public:
  std::atomic<int> encoder_every{1};

 private:
};

class FakeKinematics final : public srf_manipulation::MoveItKinematicsPlugin {
 public:
  srf_manipulation::KinematicsResult search_position_ik(
      const srf_manipulation::KinematicsQuery& query) const override {
    (void)query;
    srf_manipulation::KinematicsResult result;
    result.success = true;
    result.solution = {0.1, 0.2, 0.3, 0.4};
    return result;
  }
  srf_engine::msgs::Vector3 get_position_fk(const srf_manipulation::Joints& joints) const override {
    (void)joints;
    return {};
  }
  [[nodiscard]] std::string type() const override { return "test/FakeKinematics"; }
};

class FakePlanner final : public srf_manipulation::MoveItPlannerPlugin {
 public:
  srf_manipulation::PlanningResult plan(const srf_manipulation::PlanningRequest& request) override {
    srf_manipulation::PlanningResult result;
    result.success = true;
    constexpr int kPoints = 5;
    std::this_thread::sleep_for(std::chrono::duration<double>(delay.load()));
    for (int index = 0; index < kPoints; ++index) {
      const double t = static_cast<double>(index) / (kPoints - 1);
      srf_manipulation::TrajectoryPoint point;
      for (std::size_t joint = 0; joint < request.start.size(); ++joint) {
        point.position.push_back(request.start[joint] + (request.goal[joint] - request.start[joint]) * t);
      }
      point.time = seconds.load() * t;
      result.trajectory.points.push_back(point);
    }
    result.trajectory.duration = seconds.load();
    return result;
  }
  [[nodiscard]] std::string type() const override { return "test/FakePlanner"; }
  static inline std::atomic<double> seconds{0.2}, delay{0.0};  // 궤적 길이 · 계획에 걸리는 시간 (s)
};

template <class Predicate>
bool wait_until(Predicate predicate, double seconds = 3.0) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                            std::chrono::duration<double>(seconds));
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

}  // namespace

// quit: 팔이 움직이는 중에 App 이 끝나는 것만 본다 (Context 를 먼저 닫고 노드를 거꾸로 지운다). 닫은 때를 적는다
static void run_moveit_move_group_action_with_plugins(std::vector<srf_engine::Remapping> remappings = {}, std::chrono::steady_clock::time_point* quit = nullptr) {
  srf_engine::Context::Options options;
  options.remappings = std::move(remappings);
  srf_engine::Context context(options);
  MockArmSystem* hardware = nullptr;
  srf_engine::device::ControlRegistry hardware_registry;
  hardware_registry.add("test/MockArmSystem", [&hardware] {
    auto system = std::make_unique<MockArmSystem>();
    hardware = system.get();
    return system;
  });
  srf_control::ControllerManagerNode manager(
      context, "controller_manager",
      {{"update_rate", 50.0},
       {"hardware.plugin", std::string("test/MockArmSystem")},
       {"controller_plugins",
        std::vector<std::string>{"joint_state_broadcaster", "joint_trajectory_controller"}},
       {"joint_state_broadcaster.type",
        std::string("joint_state_broadcaster/JointStateBroadcaster")},
       {"joint_trajectory_controller.type",
        std::string("joint_trajectory_controller/JointTrajectoryController")},
       {"joint_trajectory_controller.joints",
        std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}}},
      hardware_registry);

  srf_manipulation::KinematicsRegistry kinematics;
  kinematics.add("test/FakeKinematics", [] { return std::make_unique<FakeKinematics>(); });
  srf_manipulation::PlannerRegistry planners;
  planners.add("test/FakePlanner", [] { return std::make_unique<FakePlanner>(); });
  const std::map<std::string, ParamValue> moveit_parameters{
      {"base_link", std::string("base_link")},
      {"tip_link", std::string("end_effector_link")},
      {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
      {"lower_limits", std::vector<double>{-3.14, -3.14, -3.14, -3.14}},
      {"upper_limits", std::vector<double>{3.14, 3.14, 3.14, 3.14}},
      {"kinematics.plugin", std::string("test/FakeKinematics")},
      {"planner.plugin", std::string("test/FakePlanner")},
      {"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")},
      {"controller_manager.action",
       std::string("joint_trajectory_controller/follow_joint_trajectory")}};
  srf_manipulation::MoveItPlannerNode planner(context, "moveit_planner", moveit_parameters, kinematics,
                                     planners);
  srf_manipulation::MoveItExecutorNode executor(context, "moveit_executor", moveit_parameters);
  srf_manipulation::MoveGroupNode move(context, "move_group", moveit_parameters);

  srf_engine::Node sim(context, "sim");
  std::atomic<int> state_messages{0};
  std::atomic<int> joint_states{0};
  std::mutex state_mutex;
  std::string state;
  sim.subscribe<srf_engine::msgs::String>("moveit_state", [&](const srf_engine::msgs::String& message) {
    std::lock_guard<std::mutex> lock(state_mutex);
    state = message.data, state_messages.fetch_add(1);
  });
  const auto touch = [&] {
    std::lock_guard<std::mutex> lock(state_mutex);
    const auto at = state.find(";touch=");
    return at == std::string::npos ? std::string("?") : state.substr(at + 7);
  };
  sim.subscribe<srf_engine::msgs::JointState>(
      "joint_states", [&](const srf_engine::msgs::JointState& message) {
        joint_states.store(static_cast<int>(message.name.size()));
      });
  sim.publish("robot_description", srf_engine::msgs::String{kArmUrdf}, srf_engine::QOS_LATCHED);
  CHECK(wait_until([&] { return state_messages.load() > 0 && joint_states.load() >= 4; }, 2.0));

  srf_engine::ActionClient<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback,
                      srf_manipulation::MoveGroupResult>
      client(context, srf_manipulation::MOVE_ACTION);
  srf_manipulation::MoveGroupGoal goal;
  goal.joint_goal = {0.1, 0.2, 0.3, 0.4};
  goal.cartesian = false;
  const auto handle = client.send_goal(goal);
  const auto action_result = handle->result(5.0);
  CHECK(action_result.status == srf_engine::GoalStatus::Succeeded);
  CHECK(action_result.result.has_value());
  const auto move_result = std::any_cast<srf_manipulation::MoveGroupResult>(action_result.result);
  CHECK_EQ(srf_manipulation::MoveGroupResult::NONE, move_result.error_code);
  CHECK_EQ(5u, move_result.trajectory.points.size());
  CHECK(wait_until([&] { return std::abs(hardware->command("joint4") - 0.4) < 1e-6; }, 2.0));
  if (quit) {
    FakePlanner::seconds.store(3.0);
    goal.joint_goal[3] = 1.4;
    (void)client.send_goal(goal);
    CHECK(wait_until([&] { return hardware->command("joint4") > 0.45; }, 2.0));
    FakePlanner::seconds.store(0.2);
    *quit = std::chrono::steady_clock::now();
    context.shutdown();
    return;
  }

  // plan_only는 컨트롤러를 움직이지 않고 궤적만 돌려준다.
  srf_manipulation::MoveGroupGoal plan_only;
  plan_only.joint_goal = {0.0, 0.0, 0.0, 0.0};
  plan_only.plan_only = true;
  const auto plan_handle = client.send_goal(plan_only);
  const auto plan_result = plan_handle->result(5.0);
  CHECK(plan_result.status == srf_engine::GoalStatus::Succeeded);
  CHECK_EQ(srf_manipulation::MoveGroupResult::NONE,
           std::any_cast<srf_manipulation::MoveGroupResult>(plan_result.result).error_code);

  // 손이 닿아도 되는 상자는 moveit_state 로 화면에: base_link 로 바꿔서, 다음 목표에는 남지 않는다
  CHECK_EQ(std::string(), touch());
  srf_tf::StaticTransformBroadcaster tf(sim);
  tf.send_transform(std::vector<srf_engine::msgs::TransformStamped>{{{0.0, "odom"}, "base_link", {{1.0, 0.0, 0.0}, {0.0, 0.0, 1.0, 0.0}}}});
  auto pick = plan_only;
  pick.allowed_touch_objects.resize(2);
  pick.allowed_touch_objects[0].pose.pose.position = {0.2, 0.0, 0.1}, pick.allowed_touch_objects[0].dimensions = {0.07, 0.08, 0.15};
  pick.allowed_touch_objects[1] = pick.allowed_touch_objects[0], pick.allowed_touch_objects[1].pose.header.frame_id = "odom";  // 180 도 돌아 1 m 앞에 선 로봇: 0.8 m 앞
  const std::string near_box = "0.2000,0.0000,0.1000,0.0000,0.0000,0.0000,1.0000,0.0700,0.0800,0.1500|0.8000,";
  CHECK(wait_until([&] { return client.send_goal(pick)->result(5.0).status == srf_engine::GoalStatus::Succeeded && touch().rfind(near_box, 0) == 0; }, 5.0));
  (void)client.send_goal(plan_only)->result(5.0);
  CHECK(wait_until([&] { return touch().empty(); }, 2.0));

  // 움직이는 중에 멈추기: 명령이 목표에 닿기 전에 서고, 그대로 있고, 까닭이 결과에 적힌다
  FakePlanner::seconds.store(3.0);
  const auto joint4 = [&] { return hardware->command("joint4"); };
  const auto stands = [&](double target) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    const double at = joint4();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    return at == joint4() && std::abs(at - target) > 0.1;
  };
  const auto stop_moving = [&](auto stop, bool while_planning = false) {
    const double from = joint4();
    srf_manipulation::MoveGroupGoal far;
    far.joint_goal = {0.0, 0.0, 0.0, from + 1.0};
    far.cartesian = false;
    const auto moving = client.send_goal(far);
    if (while_planning) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    else CHECK(wait_until([&] { return joint4() > from + 0.05; }, 2.0));
    stop(*moving);
    const auto done = moving->result(5.0);
    CHECK(done.result.has_value());
    CHECK(stands(from + 1.0));
    if (while_planning) CHECK_EQ(from, joint4());
    return done.result.has_value() ? std::any_cast<srf_manipulation::MoveGroupResult>(done.result) : srf_manipulation::MoveGroupResult{};
  };
  const auto stop_event = [&] { sim.publish("trajectory_execution_event", srf_engine::msgs::String{"stop"}); };
  // 액션 취소
  CHECK_EQ(srf_manipulation::MoveGroupResult::CANCELLED, stop_moving([](auto& moving) { CHECK(moving.cancel()); }).error_code);
  // 팔 멈추기 단추의 길: arm/stop 이 없는 로봇도, 자세를 한 번 쓸 뿐인 로봇도 (recycling-ws 처럼) 멈춘다. 답이 없으면 성공이라 하지 않는다
  CHECK_EQ(srf_manipulation::MoveGroupResult::CANCELLED, stop_moving([&](auto&) { CHECK(!srf_manipulation::stop_arm(context).success); }).error_code);
  {
    srf_engine::Context alone;  // 로봇이 없다
    const auto unheard = srf_manipulation::stop_arm(alone);
    CHECK(!unheard.success);
    CHECK(unheard.message.find("not known if the arm stopped") != std::string::npos);
  }
  {
    const auto held = sim.create_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("arm/stop", [](const srf_engine::msgs::TriggerRequest&) { return srf_engine::msgs::TriggerResponse{true, "현재 자세 유지"}; });
    CHECK_EQ(srf_manipulation::MoveGroupResult::CANCELLED, stop_moving([&](auto&) { CHECK_EQ(std::string("현재 자세 유지"), srf_manipulation::stop_arm(context).message); }).error_code);
  }
  // 정지 토픽: 누가 보낸 goal 이든, 계획하는 중이어도
  CHECK_EQ(srf_manipulation::MoveGroupResult::CANCELLED, stop_moving([&](auto&) { stop_event(); }).error_code);
  FakePlanner::delay.store(0.4);
  CHECK_EQ(srf_manipulation::MoveGroupResult::CANCELLED, stop_moving([&](auto&) { stop_event(); }, true).error_code);
  FakePlanner::delay.store(0.0);
  // 받자마자 온 정지: 실행 스레드가 시작하기 전이어도 놓치지 않는다
  for (int i = 0; i < 30; ++i) {
    const double from = joint4();
    srf_manipulation::MoveGroupGoal far;
    far.joint_goal = {0.0, 0.0, 0.0, from + 1.0};
    far.cartesian = false;
    const auto moving = client.send_goal(far);
    stop_event();
    const bool cancelled = moving->result(5.0).status == srf_engine::GoalStatus::Canceled;
    CHECK(cancelled);
    CHECK(std::abs(joint4() - from) < 0.05);
    if (!cancelled) break;
  }
  // 다른 쪽이 controller 의 goal 을 취소했다: 성공이 아니라 취소. 움직이는 중에 controller 가 꺼진 것은 취소가 아니라 실패다
  srf_engine::ActionClient<srf_engine::msgs::control::FollowJointTrajectoryGoal, srf_engine::msgs::control::FollowJointTrajectoryFeedback, srf_engine::msgs::control::FollowJointTrajectoryResult>
      controller(context, "joint_trajectory_controller/follow_joint_trajectory");
  CHECK_EQ(srf_manipulation::MoveGroupResult::CANCELLED, stop_moving([&](auto&) { CHECK(controller.cancel_all_goals()); }).error_code);
  CHECK_EQ(srf_manipulation::MoveGroupResult::CONTROLLER_FAILED, stop_moving([&](auto&) { CHECK(manager.switch_controller({}, {"joint_trajectory_controller"}, 1)); }).error_code);
  // 모터 오류
  const auto error = stop_moving([&](auto&) { sim.publish("arm_status", srf_engine::msgs::String{"err=0,0,1,0,0;"}); });
  CHECK_EQ(srf_manipulation::MoveGroupResult::CONTROLLER_FAILED, error.error_code);
  CHECK(error.error_msg.find("ARM ERR") != std::string::npos);
  FakePlanner::seconds.store(0.2);
}

SRF_TEST(moveit_move_group_action_with_plugins) { run_moveit_move_group_action_with_plugins(); }
SRF_TEST(moving_arm_does_not_hold_up_shutdown) {
  std::chrono::steady_clock::time_point quit;
  run_moveit_move_group_action_with_plugins({}, &quit);
  CHECK(std::chrono::steady_clock::now() - quit < std::chrono::seconds(1));
}
// 로봇의 arm/stop 이 다시 내는 stop 은 제 App 안에만 간다: 중계 (relay) 를 켠 viz 를 거쳐 다른 로봇까지 세우지 않는다
SRF_TEST(arm_stop_stays_in_its_own_robot) {
  const auto options = [](const std::string& name, std::uint16_t port) {
    srf_engine::Context::Options o;
    o.name = name, o.network.name = name, o.network.host = "127.0.0.1", o.network.port = port, o.network.announce = false;
    return o;
  };
  srf_engine::Context a(options("a", 9583)), b(options("b", 9584));
  auto with_relay = options("viz", 9585);
  with_relay.network.relay.enabled = true, with_relay.network.add_server("127.0.0.1", 9583), with_relay.network.add_server("127.0.0.1", 9584);
  srf_engine::Context viz(with_relay);
  srf_engine::Node status(a, "robot_status"), other(b, "other");
  std::atomic<int> heard_a{0}, heard_b{0};
  status.subscribe<srf_engine::msgs::String>("trajectory_execution_event", [&](const srf_engine::msgs::String&) { ++heard_a; });
  other.subscribe<srf_engine::msgs::String>("trajectory_execution_event", [&](const srf_engine::msgs::String&) { ++heard_b; });
  const auto stop = status.create_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("arm/stop", [&](const srf_engine::msgs::TriggerRequest&) {
    status.publish("trajectory_execution_event", srf_engine::msgs::String{"stop"}, srf_engine::QOS_DEFAULT, srf_engine::net::app_id(a.id()));
    return srf_engine::msgs::TriggerResponse{true, ""};
  });
  // 길이 이어졌나: 대상 없이 낸 것은 둘 다 받는다
  CHECK(wait_until([&] { viz.topics().publish("trajectory_execution_event", srf_engine::msgs::String{"ping"}); return heard_a > 0 && heard_b > 0; }, 5.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  heard_a = heard_b = 0;
  {
    const srf_engine::net::detail::PublishTargetScope watched(srf_engine::net::app_named("a"));  // 단추: 보는 로봇에게
    CHECK(srf_manipulation::stop_arm(viz).success);
  }
  CHECK(wait_until([&] { return heard_a == 2; }, 2.0));  // 단추가 낸 것 + arm/stop 이 낸 것
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK_EQ(0, heard_b.load());
}
// 둘러보기는 움직이는 중에도, 자세 사이에 쉬는 중에도 정지 토픽에 끝난다 (계획 · 실행 노드는 흉내: 둘러보기는 3D 지도가 있어야 계획한다)
SRF_TEST(look_around_ends_at_the_stop_event) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  std::atomic<bool> instant{false};
  std::atomic<int> executed{0}, cancelled{0};
  srf_engine::ActionServer<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback, srf_manipulation::PlanResult> planner(sim, srf_manipulation::PLAN_ACTION, [](auto& handle) {
    srf_manipulation::PlanResult result;
    result.trajectory.points.resize(2);
    result.trajectory.points[0].positions.assign(4, 0.0);
    result.goal_joints = srf_manipulation::Joints(4);
    result.trajectory.points[1].positions = {handle.goal().request.joint_goal.begin(), handle.goal().request.joint_goal.end()};
    return result;
  });
  srf_engine::ActionServer<srf_manipulation::ExecuteGoal, srf_manipulation::ExecuteFeedback, srf_manipulation::ExecuteResult> executor(sim, srf_manipulation::EXECUTE_ACTION, [&](auto& handle) {
    ++executed;
    srf_manipulation::ExecuteResult result;
    if (!instant && wait_until([&] { return handle.is_cancel_requested(); }, 3.0)) ++cancelled, result.error_code = srf_manipulation::ExecuteResult::CANCELLED;
    return result;
  });
  srf_manipulation::MoveGroupNode move(context, "move_group", {{"look_around.pan", std::vector<double>{0.5, -0.5}}, {"look_around.tilt", std::vector<double>{1.0}},
                                                               {"look_around.pose", std::vector<double>(4, 0.0)}, {"look_around.settle_time", 5.0}});
  std::atomic<int> stopped{0};
  sim.subscribe<srf_engine::msgs::String>("moveit_status", [&](const srf_engine::msgs::String& message) {
    if (message.data.find("Look around stopped") != std::string::npos) ++stopped;
  });
  sim.publish("robot_description", srf_engine::msgs::String{kArmUrdf}, srf_engine::QOS_LATCHED);
  srf_engine::msgs::JointState joints;
  joints.name = {"joint1", "joint2", "joint3", "joint4"}, joints.position = {0.0, 0.0, 0.0, 0.0};
  sim.publish("joint_states", joints);
  for (const bool resting : {false, true}) {
    instant = resting, executed = 0, stopped = 0;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK((sim.call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("move_group/look_around", {true}).success));
    CHECK(wait_until([&] { return executed == 1; }, 2.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));  // resting: 첫 자세 뒤 5 s 쉬는 중
    sim.publish("trajectory_execution_event", srf_engine::msgs::String{"stop"});
    CHECK(wait_until([&] { return stopped > 0; }, 1.5));
    CHECK_EQ(1, executed.load());
  }
  CHECK_EQ(1, cancelled.load());
}
// 노드의 액션 이름을 바꿔도 서버 · 클라이언트가 같이 바뀌어 그대로 돈다 (Context::Options::remappings)
SRF_TEST(moveit_move_group_action_with_plugins_remapped) {
  run_moveit_move_group_action_with_plugins({{srf_manipulation::PLAN_ACTION, "robot1/plan"}, {srf_manipulation::EXECUTE_ACTION, "robot1/execute"}});
}

namespace {

// OpenMANIPULATOR-X (turtlebot3_manipulation)의 실제 체인과 같은 기하.
const char* kOpenManipulatorUrdf = R"(
<robot name="open_manipulator_x_test">
  <link name="base_link"/>
  <joint name="base_fixed" type="fixed">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="-0.092 0 0.091" rpy="0 0 0"/>
  </joint>
  <link name="link1"/>
  <joint name="joint1" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0.012 0 0.017" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-2.827433388230814" upper="2.827433388230814" effort="1" velocity="4.8"/>
  </joint>
  <link name="link2"/>
  <joint name="joint2" type="revolute">
    <parent link="link2"/><child link="link3"/>
    <origin xyz="0 0 0.0595" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-1.790707812546182" upper="1.5707963267948966" effort="1" velocity="4.8"/>
  </joint>
  <link name="link3"/>
  <joint name="joint3" type="revolute">
    <parent link="link3"/><child link="link4"/>
    <origin xyz="0.024 0 0.128" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-0.9424777960769379" upper="1.382300767579509" effort="1" velocity="4.8"/>
  </joint>
  <link name="link4"/>
  <joint name="joint4" type="revolute">
    <parent link="link4"/><child link="link5"/>
    <origin xyz="0.124 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-1.790707812546182" upper="2.0420352248333655" effort="1" velocity="4.8"/>
  </joint>
  <link name="link5"/>
  <joint name="end_effector_joint" type="fixed">
    <parent link="link5"/><child link="end_effector_link"/>
    <origin xyz="0.126 0 0" rpy="0 0 0"/>
  </joint>
  <link name="end_effector_link"/>
</robot>
)";

}  // namespace

SRF_TEST(arm_chain_analytic_ik_roundtrip) {
  const auto robot = srf_engine::parse_urdf(kOpenManipulatorUrdf);
  std::string error;
  auto chain = srf_manipulation::ArmChain::from_urdf(
      robot, "base_link", "end_effector_link", {"joint1", "joint2", "joint3", "joint4"}, error);
  CHECK(chain.has_value());
  if (!chain) {
    return;
  }
  const auto zero = chain->fk({0.0, 0.0, 0.0, 0.0});
  CHECK_NEAR(0.194, zero.translation.x, 1e-9);
  CHECK_NEAR(0.0, zero.translation.y, 1e-9);
  CHECK_NEAR(0.2955, zero.translation.z, 1e-9);

  const std::array<std::array<double, 4>, 5> samples{{
      {0.0, 0.0, 0.0, 0.0},
      {0.5, -1.2, 1.0, 0.5},
      {0.0, -0.4, 1.0, 0.4},   // 접힌 자세: radial < 0
      {-1.0, 0.3, -0.5, 0.6},
      {2.5, -0.9, 0.4, 0.9},   // q1 > 90°
  }};
  for (const auto& q : samples) {
    const double pitch = q[1] + q[2] + q[3];
    const auto target = chain->tcp(q);
    srf_manipulation::Joints solution;
    std::string why;
    CHECK(chain->ik(target, pitch, {0.0, 0.0, 0.0, 0.0}, solution, why));
    if (!why.empty()) {
      continue;
    }
    const auto tip = chain->fk(solution);
    CHECK_NEAR(target.x, tip.translation.x, 1e-6);
    CHECK_NEAR(target.y, tip.translation.y, 1e-6);
    CHECK_NEAR(target.z, tip.translation.z, 1e-6);
    CHECK_NEAR(pitch, chain->pitch_down(solution), 1e-6);
  }

  srf_manipulation::Joints solution;
  std::string why;
  CHECK(!chain->ik({0.6, 0.0, 0.4}, 0.6, {0.0, 0.0, 0.0, 0.0}, solution, why));
  CHECK(why.find("workspace") != std::string::npos);

  // 2026-11 재현 타겟: 위치는 workspace 안이지만 wrist(q4) 한계를 넘는다.
  CHECK(!chain->ik({-0.1466, 0.0048, 0.2003}, 82.88 * 3.14159265358979323846 / 180.0,
                   {0.0, 0.0, 0.0, 0.0}, solution, why));
  CHECK(why.find("joint4") != std::string::npos);

  // joint3 한계를 0.4° 넘는 목표: 한계로 스냅하되 2 mm / 0.57° 안이면 받는다.
  const srf_engine::msgs::Vector3 edge{0.1851, 0.0594, 0.325};
  const double edge_pitch = -78.18 * 3.14159265358979323846 / 180.0;
  CHECK(chain->ik(edge, edge_pitch, {0.0, 0.0, 0.0, 0.0}, solution, why));
  const auto edge_tip = chain->fk(solution);
  CHECK_NEAR(edge.x, edge_tip.translation.x, 2e-3);
  CHECK_NEAR(edge.y, edge_tip.translation.y, 2e-3);
  CHECK_NEAR(edge.z, edge_tip.translation.z, 2e-3);
  CHECK_NEAR(edge_pitch, chain->pitch_down(solution), 1e-2);
  for (std::size_t i = 0; i < 4; ++i) {
    CHECK(solution[i] >= chain->lower[i] - 1e-9);
    CHECK(solution[i] <= chain->upper[i] + 1e-9);
  }
}

// arm_servo 의 한 걸음: 속도·가속 한계를 지키고, 넘어가지 않고 목표에 서며, 반대로 바뀐 목표에는 감속 뒤 돌아선다
SRF_TEST(arm_servo_step_limits) {
  const double dt = 0.01, vmax = 1.0, amax = 4.0;
  srf_manipulation::ServoAxis axis;
  int steps = 0;
  for (; steps < 1000 && (axis.position != 1.0 || axis.velocity != 0.0); ++steps) {
    const auto next = srf_manipulation::servo_step(axis, 1.0, dt, vmax, amax);
    CHECK(std::abs(next.velocity) <= vmax + 1e-9);
    CHECK(std::abs(next.velocity - axis.velocity) <= 2.0 * amax * dt + 1e-9);  // 마지막 붙임만 2·a·dt 까지
    CHECK(next.position <= 1.0 + 1e-12);
    axis = next;
  }
  CHECK_NEAR(1.0, axis.position, 0.0);
  CHECK_NEAR(0.0, axis.velocity, 0.0);
  CHECK(steps < 150);  // 이론값 1.25 s (가속 0.25 · 등속 0.75 · 감속 0.25)

  // 최고속으로 + 쪽에 가다가 목표가 뒤로 바뀌면: 한 걸음에 a·dt 만 줄인다
  axis = {0.0, vmax};
  const auto turn = srf_manipulation::servo_step(axis, -1.0, dt, vmax, amax);
  CHECK_NEAR(vmax - amax * dt, turn.velocity, 1e-9);
  for (int i = 0; i < 1000; ++i) axis = srf_manipulation::servo_step(axis, -1.0, dt, vmax, amax);
  CHECK_NEAR(-1.0, axis.position, 0.0);
  CHECK_NEAR(0.0, axis.velocity, 0.0);
}

// arm_servo 노드: 잰 자세에서 시작 (튀지 않음) · 그리퍼 유지 · 끝점 목표는 IK · 입력이 끊기면 서고 내기를 멈춘다
SRF_TEST(arm_servo_follows_and_releases) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  srf_manipulation::ArmServoNode servo(context, "arm_servo");
  srf_engine::Node io(context, "arm_servo_io");
  std::vector<srf_engine::msgs::JointState> out;
  auto sub = io.subscribe<srf_engine::msgs::JointState>("arm_joint_command_servo", [&](const srf_engine::msgs::JointState& m) { out.push_back(m); });
  srf_engine::msgs::String description;
  description.data = kOpenManipulatorUrdf;
  io.publish("robot_description", description, srf_engine::QOS_LATCHED);
  srf_engine::msgs::JointState measured;
  measured.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  measured.position = {0.2, 0.0, 0.0, 0.0, 0.01};
  io.publish("joint_states", measured);
  srf_engine::msgs::JointState target;
  target.position = {0.7, 0.0, 0.0, 0.0};
  double t = 0.0;
  for (; t < 1.5; t += 0.01) {
    if (t < 1.0) io.publish("arm_servo/joint_target", target);
    time_source->set(t + 0.01);
  }
  CHECK(!out.empty());
  if (out.empty()) return;
  CHECK_NEAR(0.2, out.front().position[0], 1e-3);  // 잰 자세에서 시작
  CHECK_EQ(std::size_t{5}, out.front().position.size());
  CHECK_NEAR(0.01, out.front().position[4], 1e-12);  // 그리퍼 유지
  CHECK_NEAR(0.7, out.back().position[0], 1e-9);
  const std::size_t count = out.size();
  t += 1.0;
  time_source->set(t);
  CHECK_EQ(count, out.size());  // 섰다 → 내지 않는다 (mux 가 MoveIt 으로)

  // 끝점 목표: FK 로 만든 점을 따라가 그 자세에 닿는다
  std::string error;
  const auto chain = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(kOpenManipulatorUrdf), "base_link", "end_effector_link",
                                                            {"joint1", "joint2", "joint3", "joint4"}, error);
  CHECK(chain.has_value());
  if (!chain) return;
  const std::array<double, 4> q{0.3, -0.4, 0.6, 0.5};
  const auto tip = chain->tcp(q);
  srf_engine::msgs::String point;
  point.data = "{\"x\":" + std::to_string(tip.x) + ",\"y\":" + std::to_string(tip.y) + ",\"z\":" + std::to_string(tip.z) +
               ",\"pitch\":" + std::to_string(q[1] + q[2] + q[3]) + "}";
  for (double end = t + 3.0; t < end; t += 0.01) {
    io.publish("arm_servo/target", point);
    time_source->set(t + 0.01);
  }
  const auto& last = out.back().position;
  const auto reached = chain->tcp({last[0], last[1], last[2], last[3]});
  CHECK_NEAR(tip.x, reached.x, 1e-4);
  CHECK_NEAR(tip.y, reached.y, 1e-4);
  CHECK_NEAR(tip.z, reached.z, 1e-4);
}

// 명령 토픽을 껐다 켜면, 그 사이 (손으로) 옮겨진 자세에서 새로 시작한다
SRF_TEST(arm_servo_command_can_be_switched_off) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  srf_manipulation::ArmServoNode servo(context, "arm_servo");
  srf_engine::Node io(context, "arm_servo_io");
  std::vector<double> out;
  auto sub = io.subscribe<srf_engine::msgs::JointState>("arm_joint_command_servo", [&](const srf_engine::msgs::JointState& m) { out.push_back(m.position[0]); });
  srf_engine::msgs::JointState measured, target;
  measured.name = {"joint1", "joint2", "joint3", "joint4"};
  measured.position = {0.2, 0.0, 0.0, 0.0};
  target.position = {0.7, 0.0, 0.0, 0.0};
  double t = 0.0;
  const auto follow = [&](int steps) {
    for (int i = 0; i < steps; ++i) io.publish("joint_states", measured), io.publish("arm_servo/joint_target", target), time_source->set(t += 0.01);
  };
  follow(20);
  CHECK(!out.empty());
  servo.set_parameter("enable_command", false);
  out.clear();
  follow(50);
  CHECK(out.empty());
  measured.position[0] = -0.3;
  follow(1);
  servo.set_parameter("enable_command", true);
  follow(5);
  CHECK(!out.empty());
  if (!out.empty()) CHECK_NEAR(-0.3, out.front(), 1e-2);
  // move_group 의 스위치는 처음부터 목록에 있다
  srf_manipulation::MoveGroupNode group(context, "move_group");
  const auto declared = context.parameters().declared("move_group");
  for (const char* name : {"enable_moveit_status", "enable_moveit_state", "enable_moveit_arm", "enable_moveit_path", "enable_moveit_target_pose"}) CHECK(declared.count(name) == 1);
}

// joint1 원점을 z축 180° 돌린 팔 (q1 = 0 이 몸 뒤를 본다 — recycling-ws 2026-12-09): 폐형해가 그대로 쓰이고 FK 와 맞는다
SRF_TEST(arm_chain_ik_rotated_joint1_origin) {
  std::string urdf = kOpenManipulatorUrdf;
  const std::string from = R"(<origin xyz="0.012 0 0.017" rpy="0 0 0"/><axis xyz="0 0 1"/>)";
  const auto at = urdf.find(from);
  CHECK(at != std::string::npos);
  if (at == std::string::npos) {
    return;
  }
  urdf.replace(at, from.size(), R"(<origin xyz="0.012 0 0.017" rpy="0 0 3.141592653589793"/><axis xyz="0 0 1"/>)");
  std::string error;
  auto chain = srf_manipulation::ArmChain::from_urdf(
      srf_engine::parse_urdf(urdf), "base_link", "end_effector_link", {"joint1", "joint2", "joint3", "joint4"}, error);
  CHECK(chain.has_value());
  if (!chain) {
    return;
  }
  CHECK(chain->fk({0.0, 0.0, 0.0, 0.0}).translation.x < 0.0);  // q1 = 0 → 뒤
  const std::array<std::array<double, 4>, 4> samples{{
      {0.0, -1.0, 0.3, 0.7},
      {0.5, -1.2, 1.0, 0.5},
      {-1.0, 0.3, -0.5, 0.6},
      {2.5, -0.9, 0.4, 0.9},  // 앞쪽 왼편
  }};
  for (const auto& q : samples) {
    const double pitch = q[1] + q[2] + q[3];
    const auto target = chain->tcp(q);
    srf_manipulation::Joints solution;
    std::string why;
    CHECK(chain->ik(target, pitch, {0.0, 0.0, 0.0, 0.0}, solution, why));
    const auto tip = chain->fk(solution);
    CHECK_NEAR(target.x, tip.translation.x, 1e-6);
    CHECK_NEAR(target.y, tip.translation.y, 1e-6);
    CHECK_NEAR(target.z, tip.translation.z, 1e-6);
    CHECK_NEAR(pitch, chain->pitch_down(solution), 1e-6);
  }
}

namespace {

namespace rcl = srf_engine::msgs::rcl_interfaces;

// <node>/set_parameters 로 하나를 바꾸고 결과를 돌려준다
rcl::SetParametersResult set_remote(srf_engine::Node& client, const std::string& node, const std::string& name, rcl::ParameterValue value) {
  rcl::SetParametersRequest request;
  rcl::Parameter parameter;
  parameter.name = name;
  parameter.value = std::move(value);
  request.parameters.push_back(parameter);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>(node + "/set_parameters", request);
  return response.results.empty() ? rcl::SetParametersResult{} : response.results[0];
}

rcl::ParameterValue double_value(double value) {
  rcl::ParameterValue out;
  out.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  out.double_value = value;
  return out;
}

rcl::ParameterValue doubles_value(std::vector<double> value) {
  rcl::ParameterValue out;
  out.type = static_cast<std::uint8_t>(rcl::ParameterType::DoubleArray);
  out.double_array_value = std::move(value);
  return out;
}

rcl::ParameterValue string_value(std::string value) {
  rcl::ParameterValue out;
  out.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  out.string_value = std::move(value);
  return out;
}

}  // namespace

// arm_servo: frequency 는 타이머를 다시 만들고 관절 한계는 바로 먹는다, 토픽은 읽기 전용
SRF_TEST(arm_servo_parameters_live_and_read_only) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  srf_manipulation::ArmServoNode servo(context, "arm_servo");
  srf_engine::Node io(context, "arm_servo_io");

  CHECK(set_remote(io, "arm_servo", "frequency", double_value(50.0)).successful);
  bool found = false;
  for (const auto& timer : context.timers().stats())
    if (timer.name == "arm_servo" && std::abs(timer.period - 0.02) < 1e-9) found = true;
  CHECK(found);

  CHECK(set_remote(io, "arm_servo", "upper_limits", doubles_value({0.5, 1.5, 1.5, 2.0})).successful);
  const auto rejected = set_remote(io, "arm_servo", "target_topic", string_value("other"));
  CHECK(!rejected.successful);
  CHECK(rejected.reason.find("read-only") != std::string::npos);

  std::vector<srf_engine::msgs::JointState> out;
  auto sub = io.subscribe<srf_engine::msgs::JointState>("arm_joint_command_servo", [&](const srf_engine::msgs::JointState& m) { out.push_back(m); });
  srf_engine::msgs::JointState measured;
  measured.name = {"joint1", "joint2", "joint3", "joint4"};
  measured.position = {0.2, 0.0, 0.0, 0.0};
  io.publish("joint_states", measured);
  srf_engine::msgs::JointState target;
  target.position = {0.7, 0.0, 0.0, 0.0};
  for (double t = 0.0; t < 1.5; t += 0.01) {
    io.publish("arm_servo/joint_target", target);
    time_source->set(t + 0.01);
  }
  CHECK(!out.empty());
  if (!out.empty()) CHECK_NEAR(0.5, out.back().position[0], 1e-9);  // 새 상한에서 선다
}

// moveit_planner: 관절 한계 · poses.* 는 서비스로 바꾸면 다음 계획부터, 플러그인 · pose_names 는 읽기 전용
SRF_TEST(moveit_planner_parameters_live_and_read_only) {
  srf_engine::Context context;
  srf_manipulation::KinematicsRegistry kinematics;
  kinematics.add("test/FakeKinematics", [] { return std::make_unique<FakeKinematics>(); });
  srf_manipulation::PlannerRegistry planners;
  planners.add("test/FakePlanner", [] { return std::make_unique<FakePlanner>(); });
  srf_manipulation::MoveItPlannerNode planner(context, "moveit_planner",
                                              {{"kinematics.plugin", std::string("test/FakeKinematics")},
                                               {"planner.plugin", std::string("test/FakePlanner")},
                                               {"pose_names", std::vector<std::string>{"home"}},
                                               {"poses.home", std::vector<double>{0.0, 0.0, 0.0, 0.0}}},
                                              kinematics, planners);
  srf_engine::Node io(context, "moveit_planner_io");
  io.publish("robot_description", srf_engine::msgs::String{kArmUrdf}, srf_engine::QOS_LATCHED);
  srf_engine::ActionClient<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback, srf_manipulation::PlanResult> client(
      context, srf_manipulation::PLAN_ACTION);
  const auto plan = [&](const srf_manipulation::PlanGoal& goal) {
    const auto result = client.send_goal(goal)->result(5.0);
    return result.result.has_value() ? std::any_cast<srf_manipulation::PlanResult>(result.result) : srf_manipulation::PlanResult{};
  };
  srf_manipulation::PlanGoal joint_goal;
  joint_goal.start = {0.0, 0.0, 0.0, 0.0};
  joint_goal.has_start = true;
  joint_goal.preview = true;
  joint_goal.request.joint_goal = {0.0, 0.5, 0.0, 0.0};
  CHECK(wait_until([&] { return plan(joint_goal).error_code == srf_manipulation::PlanResult::NONE; }, 2.0));

  CHECK(set_remote(io, "moveit_planner", "upper_limits", doubles_value({3.0, 0.4, 2.0, 2.2})).successful);
  CHECK_EQ(srf_manipulation::PlanResult::INVALID_GOAL, plan(joint_goal).error_code);  // joint2 0.5 > 새 상한 0.4

  CHECK(set_remote(io, "moveit_planner", "poses.home", doubles_value({0.1, 0.2, 0.3, 0.4})).successful);
  srf_manipulation::PlanGoal preset = joint_goal;
  preset.request.joint_goal.clear();
  preset.request.preset = "home";
  const auto home = plan(preset);
  CHECK_EQ(srf_manipulation::PlanResult::NONE, home.error_code);
  CHECK_NEAR(0.3, home.goal_joints[2], 1e-12);

  CHECK(!set_remote(io, "moveit_planner", "kinematics.plugin", string_value("x")).successful);
  CHECK(!set_remote(io, "moveit_planner", "tip_link", string_value("x")).successful);
}

// move_group/query_planner_interface (moveit_msgs/srv/QueryPlannerInterfaces): 계획 노드의 레지스트리 · planner.plugin 을 돌려준다
SRF_TEST(moveit_query_planner_interface) {
  srf_engine::Context context;
  srf_manipulation::MoveGroupNode move(context, "move_group");
  srf_engine::Node io(context, "query_io");
  const auto query = [&] {
    return io.call_service<srf_manipulation::QueryPlannerInterfacesRequest, srf_manipulation::QueryPlannerInterfacesResponse>(
        "move_group/query_planner_interface", {});
  };
  CHECK(query().planner_interfaces.empty());  // 계획 노드가 없으면 빈 목록

  srf_manipulation::KinematicsRegistry kinematics;
  kinematics.add("test/FakeKinematics", [] { return std::make_unique<FakeKinematics>(); });
  srf_manipulation::PlannerRegistry planners = srf_manipulation::builtin_planners();
  planners.add("test/FakePlanner", [] { return std::make_unique<FakePlanner>(); });
  srf_manipulation::MoveItPlannerNode planner(context, "moveit_planner",
                                              {{"kinematics.plugin", std::string("test/FakeKinematics")},
                                               {"planner.plugin", std::string("srf_moveit/CartesianPlanner")}},
                                              kinematics, planners);
  const auto response = query();  // URDF 전에도 답한다
  CHECK_EQ(1u, response.planner_interfaces.size());
  if (response.planner_interfaces.size() != 1) return;
  const auto& item = response.planner_interfaces[0];
  CHECK_EQ(std::string("Straight line of the TCP, in joint space when that fails"), item.name);
  CHECK_EQ(std::string("moveit_planner"), item.pipeline_id);
  CHECK(item.planner_ids == (std::vector<std::string>{"srf_moveit/CartesianPlanner", "srf_moveit/JointSpacePlanner", "srf_moveit/RRTConnectPlanner", "srf_moveit/TrajOptPlanner", "test/FakePlanner"}));
}

// moveit_planner/set_plugin · list_plugins: planner_id 를 안 적은 goal 이 쓰는 계획기를 실행 중에 바꾼다 (nav 의 planner_server 와 같은 서비스)
namespace {
struct NamedPlanner final : srf_manipulation::MoveItPlannerPlugin {
  explicit NamedPlanner(std::string type) : type_(std::move(type)) {}
  bool initialize(srf_engine::Node& node, const std::string& name, const srf_manipulation::ArmChain& chain, const srf_manipulation::PlanOptions& options) override {
    ++prepared;
    return type_ != "test/Broken" && MoveItPlannerPlugin::initialize(node, name, chain, options);
  }
  srf_manipulation::PlanningResult plan(const srf_manipulation::PlanningRequest& request) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    srf_manipulation::PlanningResult result;
    result.success = !chain_->segments.empty();
    result.trajectory.points.push_back({request.goal, 0.1});
    return result;
  }
  [[nodiscard]] std::string type() const override { return type_; }
  [[nodiscard]] std::string description() const override { return "about " + type_; }
  static inline std::atomic<int> prepared{0};
  std::string type_;
};

struct SwitchedPlanner {
  explicit SwitchedPlanner(const std::string& first) : node(context, "moveit_planner", {{"kinematics.plugin", std::string("test/FakeKinematics")}, {"planner.plugin", first}}, kinematics(), planners()) {}
  static srf_manipulation::KinematicsRegistry kinematics() {
    srf_manipulation::KinematicsRegistry registry;
    registry.add("test/FakeKinematics", [] { return std::make_unique<FakeKinematics>(); });
    return registry;
  }
  static srf_manipulation::PlannerRegistry planners() {
    srf_manipulation::PlannerRegistry registry;
    for (const std::string type : {"test/One", "test/Two", "test/Three", "test/Broken"}) registry.add(type, [type] { return std::make_unique<NamedPlanner>(type); });
    return registry;
  }
  srf_engine::Json ask(const std::string& service, const std::string& text = {}) {
    return srf_engine::Json::parse(io.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("moveit_planner/" + service, {text}).data).value_or(srf_engine::Json::object());
  }
  void urdf(const std::string& note) { io.publish("robot_description", srf_engine::msgs::String{kArmUrdf + note}, srf_engine::QOS_LATCHED); }
  srf_manipulation::PlanResult plan(const std::string& planner_id = {}) {
    srf_manipulation::PlanGoal goal;
    goal.request.joint_goal = {0.1, 0.2, 0.3, 0.4}, goal.request.planner_id = planner_id, goal.start = {0.0, 0.0, 0.0, 0.0}, goal.has_start = true;
    return std::any_cast<srf_manipulation::PlanResult>(client.send_goal(goal)->result(10.0).result);
  }
  bool ready() { return wait_until([&] { return plan("test/One").error_code == srf_manipulation::PlanResult::NONE; }); }

  srf_engine::Context context;
  srf_manipulation::MoveItPlannerNode node;
  srf_engine::Node io{context, "io"};
  srf_engine::ActionClient<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback, srf_manipulation::PlanResult> client{context, srf_manipulation::PLAN_ACTION};
};
}  // namespace

SRF_TEST(moveit_planner_is_switched_by_service) {
  SwitchedPlanner arm("test/One");
  const auto current = [&] { return arm.ask("list_plugins")["current"].as_string(); };
  // URDF 전: 이름만 보고 기억한다
  CHECK_EQ(std::string("test/One"), current());
  const auto refused = arm.ask("set_plugin", "test/Nope");
  CHECK(!refused["ok"].as_bool());
  CHECK_EQ(std::string("unknown plugin: test/Nope"), refused["error"].as_string());
  CHECK(arm.ask("set_plugin", "test/Two")["ok"].as_bool());
  CHECK_EQ(std::string("test/Two"), current());
  CHECK_EQ(4u, arm.ask("list_plugins")["available"].as_array().size());

  arm.urdf("");
  CHECK(arm.ready());
  CHECK_EQ(std::string("test/Two"), arm.plan().planner_type);
  CHECK_EQ(std::string("test/One"), arm.plan("test/One").planner_type);      // 적은 goal 은 그것으로
  CHECK_EQ(std::string("test/Three"), arm.plan("test/Three").planner_type);  // 안 불러온 것도
  CHECK_EQ(srf_manipulation::PlanResult::INVALID_GOAL, arm.plan("test/Nope").error_code);
  CHECK_EQ(std::string("test/Two"), current());
  const auto query = arm.io.call_service<srf_manipulation::QueryPlannerInterfacesRequest, srf_manipulation::QueryPlannerInterfacesResponse>(srf_manipulation::PLANNER_QUERY_SERVICE, {});
  CHECK_EQ(std::string("about test/Two"), query.planner_interfaces.at(0).name);  // planner.plugin 이 아니라 지금 고른 것

  const auto broken = arm.ask("set_plugin", "test/Broken");  // 준비가 안 되면 지금 것이 남는다
  CHECK(!broken["ok"].as_bool());
  CHECK_EQ(std::string("planner test/Broken did not start"), broken["error"].as_string());
  CHECK_EQ(std::string("test/Two"), arm.plan().planner_type);

  const int before = NamedPlanner::prepared;
  arm.urdf("<!-- again -->");  // 체인이 새로 서도 고른 것이 남고, 새 체인으로 다시 준비한다
  CHECK(wait_until([&] { return NamedPlanner::prepared > before; }));
  CHECK_EQ(std::string("test/Two"), arm.plan().planner_type);
}

SRF_TEST(moveit_planner_wrong_at_start_can_be_replaced) {
  SwitchedPlanner arm("test/Nope");
  arm.urdf("");
  CHECK(arm.ready());  // planner_id 를 적은 goal 은 된다
  CHECK(arm.plan().error_code != srf_manipulation::PlanResult::NONE);
  CHECK(arm.ask("set_plugin", "test/One")["ok"].as_bool());
  CHECK_EQ(std::string("test/One"), arm.plan().planner_type);
}

// 계획은 액션 스레드에서 돈다. TSan 으로도 돈다
SRF_TEST(moveit_planner_is_switched_while_it_plans) {
  SwitchedPlanner arm("test/One");
  arm.urdf("");
  CHECK(arm.ready());
  std::atomic<bool> stop{false};
  std::atomic<int> wrong{0}, changes{0};
  std::thread person([&] {
    for (int i = 0; !stop; ++i) {
      for (const char* wanted : {"test/Two", "test/Three", "test/One"}) if (!arm.ask("set_plugin", wanted)["ok"].as_bool()) ++wrong;
      (void)arm.ask("list_plugins");
      if (i % 20 == 0) arm.urdf("<!-- " + std::to_string(i) + " -->");
      ++changes;
    }
  });
  for (int i = 0; i < 100; ++i) if (arm.plan().error_code != srf_manipulation::PlanResult::NONE) ++wrong;
  stop = true;
  person.join();
  CHECK_EQ(0, wrong.load());
  CHECK(changes > 0);
}
