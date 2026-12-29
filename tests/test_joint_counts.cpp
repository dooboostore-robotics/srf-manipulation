// Arms of 5, 6 and 7 joints: limits from the URDF, IK for the pose of the tip, trajectories, and the nodes with 7 joints.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_manipulation/nodes/arm_servo_node.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
#include "test_framework.hpp"

namespace {

namespace math = srf_engine::math;
using srf_manipulation::ArmChain;
using srf_manipulation::Joints;

std::vector<std::string> names(std::size_t n) {
  std::vector<std::string> out;
  for (std::size_t i = 1; i <= n; ++i) out.push_back("j" + std::to_string(i));
  return out;
}

// yaw 와 pitch 가 번갈아: 7 이면 사람 팔 같은 배치, 끝에서 +x 가 앞. 5 는 yaw · pitch 셋 · roll (흔한 5 관절 팔)
std::string arm(std::size_t n) {
  const std::vector<std::string> axes = n == 5 ? std::vector<std::string>{"0 0 1", "0 1 0", "0 1 0", "0 1 0", "1 0 0"}
                                               : std::vector<std::string>{"0 0 1", "0 1 0", "1 0 0", "0 1 0", "1 0 0", "0 1 0", "1 0 0"};
  std::string urdf = "<robot name=\"arm\"><link name=\"base\"/>";
  std::string parent = "base";
  for (std::size_t i = 0; i < n; ++i) {
    const std::string link = "l" + std::to_string(i + 1);
    urdf += "<link name=\"" + link + "\"/><joint name=\"j" + std::to_string(i + 1) + "\" type=\"revolute\"><parent link=\"" + parent + "\"/><child link=\"" + link +
            "\"/><origin xyz=\"" + (i == 0 ? "0 0 0.1" : "0.12 0 0") + "\" rpy=\"0 0 0\"/><axis xyz=\"" + axes[i] + "\"/><limit lower=\"-1.9\" upper=\"2.1\" effort=\"1\" velocity=\"1\"/></joint>";
    parent = link;
  }
  return urdf + "<link name=\"tip\"/><joint name=\"to_tip\" type=\"fixed\"><parent link=\"" + parent + "\"/><child link=\"tip\"/><origin xyz=\"0.1 0 0\" rpy=\"0 0 0\"/></joint></robot>";
}

ArmChain chain_of(std::size_t n) {
  std::string error;
  auto chain = ArmChain::from_urdf(srf_engine::parse_urdf(arm(n)), "base", "tip", names(n), error);
  CHECK(chain.has_value());
  return chain ? *chain : ArmChain{};
}

double distance(const srf_engine::msgs::Vector3& a, const srf_engine::msgs::Vector3& b) { return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z); }
double angle(const srf_engine::msgs::Quaternion& a, const srf_engine::msgs::Quaternion& b) {
  return 2.0 * std::acos(std::min(1.0, std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)));
}

template <class Predicate>
bool wait_until(Predicate predicate) {
  for (int i = 0; i < 300 && !predicate(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  return predicate();
}

}  // namespace

SRF_TEST(joint_counts_ik_reaches_the_pose) {
  for (const std::size_t n : {5, 6, 7}) {
    const auto chain = chain_of(n);
    CHECK(chain.valid());
    if (!chain.valid()) continue;
    CHECK_NEAR(-1.9, chain.lower[n - 1], 1e-12);
    std::mt19937 rng(static_cast<unsigned>(n));
    std::uniform_real_distribution<double> any(-1.2, 1.4), near(-0.4, 0.4);
    int reached = 0;
    for (int i = 0; i < 100; ++i) {
      Joints q(n), seed(n), solution;
      for (std::size_t k = 0; k < n; ++k) q[k] = any(rng), seed[k] = q[k] + near(rng);
      const auto target = chain.fk(q);
      std::string error;
      if (!chain.ik(target, seed, solution, error)) continue;
      ++reached;
      const auto tip = chain.fk(solution);
      CHECK(distance(tip.translation, target.translation) < 3e-4);
      if (n >= 6) {
        CHECK(angle(tip.rotation, target.rotation) < 2e-3);
      } else {
        CHECK(distance(math::rotate(tip.rotation, {1, 0, 0}), math::rotate(target.rotation, {1, 0, 0})) < 2e-3);
      }
      for (std::size_t k = 0; k < n; ++k) CHECK(solution[k] >= chain.lower[k] && solution[k] <= chain.upper[k]);
    }
    CHECK(reached >= 97);
    Joints solution;
    std::string error;
    CHECK(!chain.ik({{3.0, 0.0, 0.0}, {}}, Joints(n), solution, error));
    CHECK(error.find("out of reach") != std::string::npos);
    CHECK(!chain.ik({{std::nan(""), 0.0, 0.0}, {}}, Joints(n), solution, error));
    CHECK(!chain.ik({{0.3, 0.0, 0.1}, {}}, Joints(n - 1), solution, error));
    CHECK(!chain.ik(srf_engine::msgs::Vector3{0.3, 0.0, 0.1}, 0.0, Joints(n), solution, error));  // 숙인 각만으로는 못 정한다
  }
}

SRF_TEST(joint_counts_nearest_goes_as_far_as_it_can) {
  const auto chain = chain_of(7);
  const Joints seed{0.2, 0.4, 0.1, 0.6, -0.2, 0.5, 0.0}, there{0.3, 0.5, 0.0, 0.7, -0.1, 0.4, 0.2};
  const auto reachable = chain.fk(there), got = chain.fk(chain.nearest(reachable, seed, 0.3));
  CHECK(distance(got.translation, reachable.translation) < 1e-3 && angle(got.rotation, reachable.rotation) < 3e-3);
  const srf_engine::msgs::Transform far{{3.0, 0.0, 0.1}, {0.0, 0.0, 0.0, 1.0}};
  const auto stretched = chain.nearest(far, seed, 0.3);
  CHECK(distance(chain.fk(stretched).translation, far.translation) < distance(chain.fk(seed).translation, far.translation) - 0.05);
  for (std::size_t k = 0; k < 7; ++k) CHECK(stretched[k] >= chain.lower[k] && stretched[k] <= chain.upper[k]);
  // 방향을 무겁게 치면 닿지 않는 자리 때문에 방향이 틀어지지 않는다
  const auto begin = chain.fk(seed);
  const srf_engine::msgs::Transform turned{begin.translation, math::multiply(math::from_axis_angle({0.0, 0.0, 1.0}, 0.8), begin.rotation)};
  CHECK(angle(chain.fk(chain.nearest(turned, seed, 3.0)).rotation, turned.rotation) < 0.02);
}

SRF_TEST(joint_counts_trajectories) {
  for (const std::size_t n : {5, 6, 7}) {
    const auto chain = chain_of(n);
    if (!chain.valid()) continue;
    Joints start(n), goal;
    for (std::size_t k = 0; k < n; ++k) start[k] = k % 2 == 1 ? 0.5 : 0.1;
    auto to = chain.fk(start);
    if (n >= 6) {
      to.translation.x -= 0.05, to.translation.y += 0.08;
    } else {  // 관절 5 개로는 아무 자세나 못 간다: 갈 수 있는 자세를 만든다
      to = chain.fk({0.1, 0.8, -0.3, 0.7, 0.4});
    }
    std::string error;
    CHECK(chain.ik(to, start, goal, error));
    if (goal.size() != n) continue;
    srf_manipulation::PlanOptions options;
    for (const bool cartesian : {false, true}) {
      options.cartesian = cartesian;
      const auto plan = srf_manipulation::plan_trajectory(chain, start, goal, options, error);
      CHECK(plan.has_value());
      if (!plan) continue;
      CHECK_EQ(cartesian, plan->cartesian);
      CHECK(distance(plan->tcp_path.back(), to.translation) < 1e-3);
      const auto& points = plan->points;
      for (std::size_t i = 1; i < points.size(); ++i)
        for (std::size_t k = 0; k < n; ++k) CHECK(std::abs(points[i].position[k] - points[i - 1].position[k]) <= options.max_joint_speed * (points[i].time - points[i - 1].time) * 1.05 + 1e-9);
      if (!cartesian) continue;
      const auto from = chain.tcp(start);  // 곧은 길에서 벗어나지 않는다
      const double length = distance(from, to.translation);
      for (const auto& p : plan->tcp_path) CHECK(distance(from, p) + distance(p, to.translation) < length + 1e-3);
    }
    // 느리게 가면 가속 한계도 작아진다: 점마다의 IK 가 들쭉날쭉하면 곧은 길이 안 나온다
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> near(-0.06, 0.06);
    int straight = 0, tried = 0;
    for (int i = 0; n >= 6 && i < 20; ++i) {
      auto there = chain.fk(start);
      there.translation.x -= std::abs(near(rng)), there.translation.y += near(rng), there.translation.z += near(rng);
      if (!chain.ik(there, start, goal, error)) continue;
      auto slow = options;
      slow.cartesian = true, slow.max_joint_speed *= 0.2, slow.max_joint_accel *= 0.2, slow.cartesian_speed *= 0.2, slow.cartesian_accel *= 0.2;
      const auto plan = srf_manipulation::plan_trajectory(chain, start, goal, slow, error);
      ++tried, straight += plan && plan->cartesian;
    }
    std::printf("       %zu joints: %d of %d slow straight lines\n", n, straight, tried);
    CHECK(n < 6 || tried > 10);
    CHECK(straight == tried);
    CHECK(!srf_manipulation::plan_trajectory(chain, start, Joints(n - 1), options, error).has_value());
  }
}

SRF_TEST(joint_counts_nodes_with_seven) {
  srf_engine::Context context;
  using Follow = srf_engine::ActionServer<srf_engine::msgs::control::FollowJointTrajectoryGoal, srf_engine::msgs::control::FollowJointTrajectoryFeedback, srf_engine::msgs::control::FollowJointTrajectoryResult>;
  srf_engine::Node io(context, "io");
  std::mutex mutex;
  srf_engine::msgs::control::JointTrajectory sent;
  Follow controller(io, "arm/follow_joint_trajectory", [&](auto& handle) {
    std::lock_guard<std::mutex> lock(mutex);
    sent = handle.goal().trajectory;
    return srf_engine::msgs::control::FollowJointTrajectoryResult{};
  });
  const std::map<std::string, srf_engine::ParamValue> parameters{{"base_link", std::string("base")}, {"tip_link", std::string("tip")}, {"joint_names", names(7)}, {"gripper_joint", std::string()}, {"min_tcp_z", -1.0}, {"controller_manager.action", std::string("arm/follow_joint_trajectory")}, {"controller_manager.switch_service", std::string()}};
  srf_manipulation::MoveItPlannerNode planner(context, "moveit_planner", parameters);
  srf_manipulation::MoveItExecutorNode executor(context, "moveit_executor", parameters);
  srf_manipulation::MoveGroupNode group(context, "move_group", parameters);
  std::string state;
  auto states = io.subscribe<srf_engine::msgs::String>("moveit_state", [&](const srf_engine::msgs::String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    state = m.data;
  });
  const auto chain = chain_of(7);
  const Joints start{0.1, 0.5, 0.1, 0.6, 0.1, 0.4, 0.1};
  io.publish("robot_description", srf_engine::msgs::String{arm(7)}, srf_engine::QOS_LATCHED);
  srf_engine::msgs::JointState now;
  now.name = names(7), now.position.assign(start.begin(), start.end());
  io.publish("joint_states", now);
  CHECK(wait_until([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return state.rfind("tcp=", 0) == 0 && state.rfind("tcp=nan", 0) != 0;
  }));

  using Result = srf_manipulation::MoveGroupResult;
  srf_engine::ActionClient<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback, Result> client(context, srf_manipulation::MOVE_ACTION);
  const auto move = [&](const srf_manipulation::MoveGroupGoal& goal) {
    const auto done = client.send_goal(goal)->result(10.0);
    return done.result.has_value() ? std::any_cast<Result>(done.result) : Result{};
  };
  auto to = chain.fk(start);
  to.translation.y += 0.06;
  to.rotation = math::multiply(math::from_rpy(0.0, 0.0, 0.2), to.rotation);
  srf_manipulation::MoveGroupGoal goal;
  goal.target_pose.header.frame_id = "base";
  goal.target_pose.pose.position = {to.translation.x, to.translation.y, to.translation.z};
  goal.target_pose.pose.orientation = to.rotation;
  const auto result = move(goal);
  CHECK_EQ(Result::NONE, result.error_code);
  {
    std::lock_guard<std::mutex> lock(mutex);
    CHECK_EQ(std::size_t{7}, sent.joint_names.size());  // gripper_joint 가 비었다
    CHECK(!sent.points.empty());
    if (!sent.points.empty()) {
      const auto& last = sent.points.back().positions;
      CHECK_EQ(std::size_t{7}, last.size());
      const auto tip = chain.fk(Joints(last.begin(), last.end()));
      CHECK(distance(tip.translation, to.translation) < 1e-3);
      CHECK(angle(tip.rotation, to.rotation) < 5e-3);
    }
  }
  goal.plan_only = true;
  for (const auto& bad : {std::vector<double>{0, 0, 0, 0}, std::vector<double>{0, 0, 0, 0, 0, 0, 3.0}, std::vector<double>{0, 0, 0, 0, 0, 0, std::nan("")}}) {
    goal.joint_goal = bad;
    CHECK_EQ(Result::INVALID_GOAL, move(goal).error_code);
  }
  goal.joint_goal = {0, 0, 0, 0, 0, 0, 0.3};
  CHECK_EQ(Result::NONE, move(goal).error_code);
}

SRF_TEST(joint_counts_servo_with_seven) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  srf_manipulation::ArmServoNode servo(context, "arm_servo", {{"base_link", std::string("base")}, {"tip_link", std::string("tip")}, {"joint_names", names(7)}, {"gripper_joint", std::string()}});
  srf_engine::Node io(context, "io");
  std::vector<std::vector<double>> out;
  auto sub = io.subscribe<srf_engine::msgs::JointState>("arm_joint_command_servo", [&](const srf_engine::msgs::JointState& m) { out.push_back(m.position); });
  srf_engine::msgs::JointState now, wanted;
  now.name = names(7), now.position = {0.1, 0.5, 0.1, 0.6, 0.1, 0.4, 0.1};
  wanted.position = {0.1, 0.5, 0.1, 0.6, 0.1, 0.4, 9.0};
  io.publish("joint_states", now);
  io.publish("arm_servo/joint_target", wanted);
  time_source->set(0.01);
  CHECK(out.empty());  // 한계를 모르면 안 움직인다
  io.publish("robot_description", srf_engine::msgs::String{arm(7)}, srf_engine::QOS_LATCHED);
  double t = 0.01;
  for (; t < 4.0; t += 0.01) io.publish("arm_servo/joint_target", wanted), time_source->set(t + 0.01);
  CHECK(!out.empty());
  if (out.empty()) return;
  CHECK_EQ(std::size_t{7}, out.back().size());
  CHECK_NEAR(2.1, out.back()[6], 1e-9);  // URDF 의 한계에서 선다

  const auto chain = chain_of(7);
  auto to = chain.fk({0.2, 0.4, 0.0, 0.7, 0.1, 0.4, 1.0});
  srf_engine::msgs::String target;
  const auto &p = to.translation;
  const auto &q = to.rotation;
  target.data = "{\"x\":" + std::to_string(p.x) + ",\"y\":" + std::to_string(p.y) + ",\"z\":" + std::to_string(p.z) + ",\"qx\":" + std::to_string(q.x) + ",\"qy\":" + std::to_string(q.y) + ",\"qz\":" + std::to_string(q.z) + ",\"qw\":" + std::to_string(q.w) + "}";
  for (const double end = t + 4.0; t < end; t += 0.01) io.publish("arm_servo/target", target), time_source->set(t + 0.01);
  const auto tip = chain.fk(Joints(out.back().begin(), out.back().end()));
  CHECK(distance(tip.translation, to.translation) < 1e-3);
  CHECK(angle(tip.rotation, to.rotation) < 5e-3);
}

// A row of pan for each tilt, back and forth, the other joints as in pose; then back to where it started
SRF_TEST(joint_counts_look_around_with_seven) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  std::mutex mutex;
  std::vector<std::vector<double>> went;
  std::string state;  // before the nodes: they still publish while they end
  srf_engine::ActionServer<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback, srf_manipulation::PlanResult> planner(sim, srf_manipulation::PLAN_ACTION, [&](auto& handle) {
    const auto& to = handle.goal().request.joint_goal;
    std::lock_guard<std::mutex> lock(mutex);
    went.emplace_back(to.begin(), to.end());
    srf_manipulation::PlanResult result;
    result.trajectory.points.resize(2);
    result.trajectory.points[0].positions.assign(7, 0.0);
    result.trajectory.points[1].positions = went.back();
    result.goal_joints = Joints(to.begin(), to.end());
    return result;
  });
  srf_engine::ActionServer<srf_manipulation::ExecuteGoal, srf_manipulation::ExecuteFeedback, srf_manipulation::ExecuteResult> executor(sim, srf_manipulation::EXECUTE_ACTION, [](auto&) { return srf_manipulation::ExecuteResult{}; });
  using Values = std::vector<double>;
  srf_manipulation::MoveGroupNode group(context, "move_group", {{"base_link", std::string("base")}, {"tip_link", std::string("tip")}, {"joint_names", names(7)}, {"gripper_joint", std::string()},
                                                                {"look_around.tilt_joint", std::string("j6")}, {"look_around.pan", Values{0.5, -0.5}}, {"look_around.tilt", Values{0.2, 0.4}},
                                                                {"look_around.pose", Values{0, 0.1, 0, 0.3, 0, 0, 0.7}}, {"look_around.settle_time", 0.0}});
  auto states = sim.subscribe<srf_engine::msgs::String>("moveit_state", [&](const srf_engine::msgs::String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    state = m.data;
  });
  sim.publish("robot_description", srf_engine::msgs::String{arm(7)}, srf_engine::QOS_LATCHED);
  srf_engine::msgs::JointState now;
  now.name = names(7), now.position = {0.2, 0.4, 0.3, 0.7, 0.1, 0.4, 1.0};
  sim.publish("joint_states", now);
  const auto says = [&] {  // the pitch alone does not say how this tip is turned
    const auto want = math::to_rpy(chain_of(7).fk(Joints(now.position.begin(), now.position.end())).rotation);
    std::lock_guard<std::mutex> lock(mutex);
    const auto at = state.find(";rpy=");
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    return at != std::string::npos && std::sscanf(state.c_str() + at, ";rpy=%lf,%lf,%lf;", &roll, &pitch, &yaw) == 3 &&
           std::hypot(roll * M_PI / 180 - want.roll, pitch * M_PI / 180 - want.pitch, yaw * M_PI / 180 - want.yaw) < 1e-3;
  };
  CHECK(wait_until(says));
  now.position.assign(7, 0.0);
  sim.publish("joint_states", now);
  CHECK(wait_until(says));
  const auto call = [&] { return sim.call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("move_group/look_around", {true}); };
  CHECK(call().success);
  CHECK(wait_until([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return went.size() == 5;
  }));
  std::lock_guard<std::mutex> lock(mutex);
  const std::vector<Values> wanted{{0.5, 0.1, 0, 0.3, 0, 0.2, 0.7}, {-0.5, 0.1, 0, 0.3, 0, 0.2, 0.7}, {-0.5, 0.1, 0, 0.3, 0, 0.4, 0.7}, {0.5, 0.1, 0, 0.3, 0, 0.4, 0.7}, Values(7, 0.0)};
  CHECK(went == wanted);
}

SRF_TEST(joint_counts_look_around_says_what_is_missing) {
  using Values = std::vector<double>;
  const auto answer = [&](std::map<std::string, srf_engine::ParamValue> parameters) {
    parameters.insert({{"joint_names", names(7)}, {"look_around.pan", Values{0.5}}, {"look_around.tilt", Values{0.2}}});
    srf_engine::Context context;
    srf_engine::Node sim(context, "sim");
    srf_manipulation::MoveGroupNode group(context, "move_group", parameters);
    return sim.call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("move_group/look_around", {true}).success;
  };
  CHECK(!answer({{"look_around.pose", Values(4, 0.0)}}));                                                  // 7 joints
  CHECK(!answer({{"look_around.pose", Values(7, 0.0)}, {"look_around.tilt_joint", std::string("j1")}}));   // the pan joint
  CHECK(!answer({{"look_around.pose", Values(7, 0.0)}, {"look_around.tilt_joint", std::string("no")}}));
}
