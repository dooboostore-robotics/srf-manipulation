// 계획 장면: 칸을 가르는 차례 · 제 몸 · RRTConnect 가 벽을 돌아가나 · 계획 노드가 지도 없이는 움직이지 않나
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs/srf_msgs.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
#include "srf_manipulation/planning_scene.hpp"
#include "test_framework.hpp"

namespace {
using srf_manipulation::PlanningScene;
using srf_manipulation::RobotBody;
using srf_manipulation::SweptCells;
using Cell = PlanningScene::Cell;
using Q = srf_manipulation::Joints;

// 20 cm 높이의 어깨 · 15 cm 마디 둘 (수평으로 뻗는다) · 10 cm 손
const std::string kUrdf = R"(<robot name="arm">
  <link name="base"/>
  <link name="base_link"><collision><origin xyz="0 0 0.05"/><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="l1"/><link name="l2"><collision><origin xyz="0.075 0 0"/><geometry><box size="0.13 0.024 0.024"/></geometry></collision></link>
  <link name="l3"><collision><origin xyz="0.075 0 0"/><geometry><box size="0.13 0.024 0.024"/></geometry></collision></link>
  <link name="l4"><collision><origin xyz="0.05 0 0"/><geometry><box size="0.08 0.024 0.024"/></geometry></collision></link><link name="tip"/>
  <joint name="b" type="fixed"><parent link="base"/><child link="base_link"/></joint>
  <joint name="j1" type="revolute"><parent link="base_link"/><child link="l1"/><origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="l3"/><origin xyz="0.15 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3"/></joint>
  <joint name="j4" type="revolute"><parent link="l3"/><child link="l4"/><origin xyz="0.15 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
  <joint name="t" type="fixed"><parent link="l4"/><child link="tip"/><origin xyz="0.1 0 0"/></joint></robot>)";
const std::string kSrdf = R"(<robot name="arm"><disable_collisions link1="l2" link2="l3" reason="Adjacent"/><disable_collisions link1="l3" link2="l4" reason="Adjacent"/>
  <group name="hand"><!-- <link name="l3"/> --><joint name="j4"/></group><end_effector name="tip" parent_link="tip" group="hand"/></robot>)";
const std::vector<std::string> kJoints{"j1", "j2", "j3", "j4"};

std::shared_ptr<const RobotBody> body() {
  std::string warnings;
  auto b = std::make_shared<const RobotBody>(srf_engine::parse_urdf(kUrdf), std::map<std::string, std::string>{}, kSrdf, kJoints, warnings);
  CHECK(warnings.empty());
  return b;
}
PlanningScene::Map space(Cell fill) {
  PlanningScene::Map map;
  map.low = {-50, -50, -30}, map.size = {100, 100, 100}, map.voxel_size = 0.01;
  map.cells.assign(1000000, fill);
  return map;
}
// 세계 좌표의 상자를 채운다
void put(PlanningScene::Map& map, std::array<double, 3> low, std::array<double, 3> high, Cell c) {
  for (int z = 0; z < 100; ++z)
    for (int y = 0; y < 100; ++y)
      for (int x = 0; x < 100; ++x) {
        const double p[3] = {(x - 49.5) * 0.01, (y - 49.5) * 0.01, (z - 29.5) * 0.01};
        if (p[0] > low[0] && p[1] > low[1] && p[2] > low[2] && p[0] < high[0] && p[1] < high[1] && p[2] < high[2]) map.cells[static_cast<std::size_t>(x + 100 * (y + 100 * z))] = c;
      }
}
std::string why(const std::shared_ptr<const RobotBody>& b, const PlanningScene::Map& map, const SweptCells& swept, PlanningScene::Unseen unseen, const Q& q, double padding = 0.01) {
  return PlanningScene(b, map, swept, {}, b->values({}), unseen, padding).why_invalid(q);
}
bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }
}  // namespace

SRF_TEST(planning_scene_cells_follow_the_measured_order) {
  const auto b = body();
  const SweptCells none(0.01);
  SweptCells swept(0.01);
  const Q start(4), side{0.8, 0, 0, 0};
  for (double a = 0.0; a <= 0.8; a += 0.01) {
    auto values = b->values({{"j1", a}});
    b->each(b->place({}, values), false, [&](const std::array<double, 3>& p, std::size_t) { return swept.add(p), true; });
  }
  const auto unseen = space(Cell::kUnseen);
  using U = PlanningScene::Unseen;
  CHECK_EQ(std::string(), why(b, unseen, none, U::kBlocked, start));  // 지금 몸은 못 본 곳에 있어도 된다
  CHECK(has(why(b, unseen, none, U::kBlocked, side), "not seen yet"));
  CHECK(has(why(b, unseen, swept, U::kBlocked, side), "not seen yet"));   // 진짜 로봇: 지나온 곳도 막힘
  CHECK_EQ(std::string(), why(b, unseen, swept, U::kSweptFree, side));  // 시뮬: 지나온 곳은 빈 것
  CHECK_EQ(std::string(), why(b, unseen, none, U::kFree, side));        // 기본: 막는 것은 본 물체뿐
  auto cup = unseen;
  const double c = std::cos(0.8), s = std::sin(0.8);
  put(cup, {0.3 * c - 0.02, 0.3 * s - 0.02, 0.15}, {0.3 * c + 0.02, 0.3 * s + 0.02, 0.25}, Cell::kOccupied);
  for (const auto u : {U::kBlocked, U::kSweptFree, U::kFree}) CHECK(!why(b, cup, swept, u, side).empty());
  CHECK(has(why(b, cup, swept, U::kSweptFree, side), "touches an object"));  // 지나온 곳이어도 본 물체가 이긴다
  CHECK(has(why(b, cup, swept, U::kFree, side), "touches an object"));
  // 여유 1 cm: 팔 아래 8 mm 떨어진 판은 막히고, 여유가 0 이면 지난다
  auto shelf = space(Cell::kFree);
  put(shelf, {-0.5, 0.1, 0.1}, {0.5, 0.5, 0.18}, Cell::kOccupied);
  CHECK(has(why(b, shelf, none, U::kBlocked, side), "touches an object"));
  CHECK_EQ(std::string(), why(b, shelf, none, U::kBlocked, side, 0.0));
}

SRF_TEST(planning_scene_sees_the_arm_fold_into_its_base) {
  const auto b = body();
  const auto open = space(Cell::kFree);
  CHECK_EQ(std::string(), why(b, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, {0, 0.6, 0, 0}));
  CHECK(has(why(b, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, {0, 1.2, 2.2, 0.3}), "touches itself"));  // 팔꿈치를 접어 손이 받침 속으로
}

SRF_TEST(planning_scene_keeps_a_gap_to_its_own_body_but_can_start_inside_it) {
  const auto b = body();
  const auto open = space(Cell::kFree);
  const auto fold = [](double t) { return Q{0, 0.6 + 0.6 * t, 2.2 * t, 0.3 * t}; };  // 1 이면 손이 받침 속
  const auto at = [&](const Q& q) { auto v = b->values({}); return b->set_arm(v, q), v; };
  double t = 0.0;
  while (t < 1.0 && b->self_contacts(b->place({}, at(fold(t))), true).empty()) t += 0.001;
  CHECK(t > 0.0 && t < 1.0);
  CHECK(b->self_contacts(b->place({}, at(fold(t))), false).empty());  // 틈 안이지만 아직 안 닿았다
  const auto from = [&](const Q& start) { return PlanningScene(b, open, SweptCells(0.01), {}, at(start), PlanningScene::Unseen::kBlocked, 0.01); };
  CHECK(has(from(fold(0)).why_invalid(fold(t)), "touches itself"));
  const auto close = from(fold(t));
  CHECK_EQ(std::string(), close.why_invalid(fold(t)));  // 틈 안에서 시작하면 나올 수 있다
  CHECK_EQ(std::string(), close.why_invalid(fold(0)));
  CHECK(has(close.why_invalid(fold(1)), "touches itself"));      // 그래도 닿는 것은 안 된다
  // 그 쌍만 틈을 0 으로 (이름 차례는 거꾸로): 틈 안은 되고 겹치면 안 된다. 다른 쌍의 틈은 그대로
  const auto pair = b->self_contacts(b->place({}, at(fold(t))), true).front();
  const auto with = [](const srf_manipulation::SelfPadding& padding) {
    std::string warnings;
    return std::make_shared<const RobotBody>(srf_engine::parse_urdf(kUrdf), std::map<std::string, std::string>{}, kSrdf, kJoints, warnings, padding);
  };
  const auto own = with({0.004, {{{b->link_name(pair.second), b->link_name(pair.first)}, 0.0}}}), other = with({0.004, {{{"l2", "l4"}, 0.0}}});
  CHECK_EQ(std::string(), why(own, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, fold(t)));
  CHECK(has(why(own, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, fold(1)), "touches itself"));
  CHECK(has(why(other, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, fold(t)), "touches itself"));
  bool thrown = false;
  try { with({0.004, {{{"l2", "nobody"}, 0.0}}}); } catch (const std::invalid_argument&) { thrown = true; }
  CHECK(thrown);
}

namespace {
struct Rig {  // 지도 서비스 · TF · joint_states 를 흉내낸 계획 노드
  srf_engine::Context context;
  srf_engine::Node world{context, "world"};
  PlanningScene::Map map = space(Cell::kFree);
  double stamp_offset = 0.0;
  std::unique_ptr<srf_manipulation::MoveItPlannerNode> planner;
  explicit Rig(std::map<std::string, srf_engine::ParamValue> more = {}) {
    namespace srf_msgs = srf_engine::msgs::srf_msgs;
    world.create_service<srf_msgs::EsdfAndGradientsRequest, srf_msgs::EsdfAndGradientsResponse>("esdf/get_esdf_and_gradient", [this](const srf_msgs::EsdfAndGradientsRequest& request) {
      srf_msgs::EsdfAndGradientsResponse out;
      out.header = {world.now() + stamp_offset, request.frame_id};
      out.origin_m = {-0.5, -0.5, -0.3}, out.voxel_size_m = 0.01F, out.success = true;
      out.esdf_and_gradients.dim = {{"x", 100, 1000000}, {"y", 100, 10000}, {"z", 100, 100}};
      for (std::size_t x = 0; x < 100; ++x)
        for (std::size_t y = 0; y < 100; ++y)
          for (std::size_t z = 0; z < 100; ++z) {
            const auto c = map.cells[x + 100 * (y + 100 * z)];
            out.esdf_and_gradients.data.push_back(c == Cell::kUnseen ? -1000.0F : c == Cell::kOccupied ? -0.005F : 0.1F);
          }
      return out;
    });
    std::map<std::string, srf_engine::ParamValue> parameters{{"tip_link", std::string("tip")}, {"joint_names", kJoints}, {"lower_limits", std::vector<double>{-3, -1.5, -3, -2}}, {"upper_limits", std::vector<double>{3, 1.5, 3, 2}},
        {"planner.plugin", std::string("srf_moveit/RRTConnectPlanner")}, {"read_esdf_world", true}, {"robot_description_semantic", kSrdf}, {"grid_center_m", std::vector<double>{0, 0, 0.2}}, {"grid_size_m", std::vector<double>{1, 1, 1}}};
    for (auto& [k, v] : more) parameters[k] = v;
    planner = std::make_unique<srf_manipulation::MoveItPlannerNode>(context, "moveit_planner", parameters);
    world.publish("robot_description", srf_engine::msgs::String{kUrdf}, srf_engine::QOS_LATCHED);
    srf_tf::StaticTransformBroadcaster tf(world);
    tf.send_transform(std::vector<srf_engine::msgs::TransformStamped>{{{0.0, "odom"}, "base", {}}, {{0.0, "base"}, "base_link", {}}});
    for (int i = 0; i < 20; ++i) {
      srf_engine::msgs::JointState joints;
      joints.name = kJoints, joints.position = {0, 0, 0, 0};
      world.publish("joint_states", joints, srf_engine::QOS_DEFAULT);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  srf_manipulation::PlanResult plan(const Q& to, bool through_unseen = false, const std::string& planner_id = "", const Q& from = Q(4)) {
    srf_manipulation::PlanGoal goal;
    goal.start = from;
    goal.request.joint_goal.assign(to.begin(), to.end()), goal.request.cartesian = false, goal.request.planner_id = planner_id;
    goal.has_start = true, goal.through_unseen = through_unseen;
    srf_engine::ActionClient<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback, srf_manipulation::PlanResult> client(world, srf_manipulation::PLAN_ACTION);
    return std::any_cast<srf_manipulation::PlanResult>(client.send_goal(goal)->result(10.0).result);
  }
};
}  // namespace

SRF_TEST(planner_node_goes_round_a_wall_it_has_seen) {
  Rig rig;
  put(rig.map, {0.1, 0.1, -0.3}, {0.5, 0.16, 0.3}, Cell::kOccupied);  // 옆의 벽
  const Q over{1.2, 0, 0, 0};
  const auto direct = rig.plan(over, false, "srf_moveit/JointSpacePlanner");  // 지도를 모르는 계획기의 길도 걸러진다
  CHECK_EQ(srf_manipulation::PlanResult::PLANNING_FAILED, direct.error_code);
  CHECK(has(direct.error_msg, "touches an object"));
  const auto round = rig.plan(over);
  CHECK_EQ(std::string(), round.error_msg);
  CHECK_EQ(srf_manipulation::PlanResult::NONE, round.error_code);
  const auto b = body();
  const PlanningScene scene(b, rig.map, SweptCells(0.01), {}, b->values({}), PlanningScene::Unseen::kBlocked, 0.0);
  double last = -1.0;
  for (const auto& p : round.trajectory.points) {
    CHECK_EQ(std::string(), scene.why_invalid({p.positions[0], p.positions[1], p.positions[2], p.positions[3]}));
    CHECK(p.time_from_start > last);
    last = p.time_from_start;
  }
  CHECK(!round.trajectory.points.empty() && std::abs(round.trajectory.points.back().positions[0] - 1.2) < 1e-9);
}

SRF_TEST(planner_node_leaves_a_pose_outside_the_limits_but_cannot_go_back) {
  const Q folded{0, -1.8, 0, 0};  // 한계 (-1.5) 밖: 순정 한계의 수납 자세
  Rig rig;
  CHECK_EQ(std::string(), rig.plan({0, 0, 0, 0}, false, "", folded).error_msg);
  CHECK_EQ(srf_manipulation::PlanResult::INVALID_GOAL, rig.plan(folded).error_code);
  Rig wide({{"lower_limits", std::vector<double>{-3, -3, -3, -2}}});
  CHECK_EQ(std::string(), wide.plan(folded).error_msg);
}

SRF_TEST(nearby_goal_ends_for_any_tolerance) {
  for (const double tolerance : {1e7, std::numeric_limits<double>::infinity()}) {
    int tried = 0;
    const auto never = [&](double, const Q&, Q&) { return ++tried > 1000 ? throw std::runtime_error("끝나지 않는다") : false; };
    CHECK(!srf_manipulation::nearby_goal(never, Q(4), tolerance, {}));
    CHECK_EQ(37 * 2 * 3, tried);  // 0 – 180 도를 5 도씩, 양쪽, 씨앗 셋
  }
}

SRF_TEST(planner_node_bends_the_goal_only_as_far_as_the_caller_allows) {
  Rig rig;
  srf_manipulation::PlanGoal goal;
  goal.request.target_pose.pose.position = {0.30, 0, 0.12}, goal.start = Q(4), goal.has_start = true, goal.request.cartesian = false;
  const auto plan = [&](double pitch, double tolerance) {
    goal.request.target_pose.pose.orientation = srf_engine::math::from_rpy(0, pitch, 0), goal.request.goal_orientation_tolerance = tolerance;
    srf_engine::ActionClient<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback, srf_manipulation::PlanResult> client(rig.world, srf_manipulation::PLAN_ACTION);
    return std::any_cast<srf_manipulation::PlanResult>(client.send_goal(goal)->result(20.0).result);
  };
  const auto pitch_of = [](const srf_manipulation::PlanResult& r) { return r.goal_joints[1] + r.goal_joints[2] + r.goal_joints[3]; };
  const auto free = plan(1.2, 0.6);
  CHECK_EQ(std::string(), free.error_msg);
  CHECK_NEAR(1.2, pitch_of(free), 0.02);  // 갈 수 있으면 허용해도 안 바꾼다
  // 팔꿈치 자리의 위 · 아래 선반: 어느 쪽으로 굽혀도 걸리고, 더 숙여 팔을 펴면 사이로 지난다
  put(rig.map, {0.08, -0.1, 0.27}, {0.20, 0.1, 0.32}, Cell::kOccupied), put(rig.map, {0.08, -0.1, 0.05}, {0.20, 0.1, 0.14}, Cell::kOccupied);
  CHECK_EQ(srf_manipulation::PlanResult::PLANNING_FAILED, plan(1.2, 0.0).error_code);
  CHECK_EQ(srf_manipulation::PlanResult::PLANNING_FAILED, plan(1.2, 0.09).error_code);  // 5 도로는 모자란다
  const auto bent = plan(1.2, 1.5);
  CHECK_EQ(std::string(), bent.error_msg);
  CHECK(std::abs(pitch_of(bent) - 1.2) > 0.09);
  const auto q = bent.goal_joints;  // 손끝은 그대로
  const double a = q[1], c = a + q[2], d = c + q[3];
  CHECK_NEAR(0.30, 0.15 * std::cos(a) + 0.15 * std::cos(c) + 0.1 * std::cos(d), 2e-3);
  CHECK_NEAR(0.12, 0.2 - 0.15 * std::sin(a) - 0.15 * std::sin(c) - 0.1 * std::sin(d), 2e-3);
  // joint_goal 은 허용값이 있어도 안 바꾼다
  goal.request.joint_goal.assign(free.goal_joints.begin(), free.goal_joints.end());
  CHECK_EQ(srf_manipulation::PlanResult::PLANNING_FAILED, plan(1.2, 1.5).error_code);
}

SRF_TEST(planning_scene_lets_only_the_hand_touch_only_the_allowed_box) {
  const auto b = body();
  const SweptCells none(0.01);
  using U = PlanningScene::Unseen;
  const PlanningScene::Box can{{{0.40, 0, 0.15}, {}}, {0.06, 0.06, 0.10}};  // 손 (x 0.31 – 0.39) 앞 끝을 덮는다
  const Q down{0, 0.3, 0, 0};  // 손이 그리로 내려간다
  const auto at = [&](const PlanningScene::Map& map, const std::vector<PlanningScene::Box>& allowed, const Q& q) { return PlanningScene(b, map, none, {}, b->values({{"j2", -1.0}}), U::kBlocked, 0.01, allowed).why_invalid(q); };
  auto map = space(Cell::kFree);
  put(map, {0.37, -0.03, 0.05}, {0.43, 0.03, 0.15}, Cell::kOccupied);
  const PlanningScene::Box here{{{0.40, 0, 0.10}, {}}, {0.06, 0.06, 0.10}};
  CHECK(has(at(map, {}, down), "l4: it touches an object"));
  CHECK_EQ(std::string(), at(map, {here}, down));
  CHECK(has(at(map, {can}, down), "touches an object"));  // 상자가 덮지 못한 아래쪽 칸은 그대로 막는다
  auto hidden = map;                          // 겉만 보인 물건: 속은 못 본 칸
  put(hidden, {0.38, -0.02, 0.06}, {0.42, 0.02, 0.14}, Cell::kUnseen);
  CHECK_EQ(std::string(), at(hidden, {here}, down));
  // 옆 물체: 상자 밖 1 칸에 서 있으면 그 여유가 상자 안까지 막는다
  auto lone = space(Cell::kFree);
  put(lone, {0.37, -0.03, 0.05}, {0.43, 0.02, 0.15}, Cell::kOccupied);
  auto crowded = lone;
  put(crowded, {0.37, 0.02, 0.05}, {0.43, 0.05, 0.15}, Cell::kOccupied);
  const PlanningScene::Box slim{{{0.39, -0.005, 0.10}, {}}, {0.10, 0.05, 0.12}};
  CHECK_EQ(std::string(), at(lone, {slim}, down));
  CHECK(has(at(crowded, {slim}, down), "l4: it touches an object"));
  // 팔 (l3) 은 허락한 상자에도 못 닿는다
  auto low = space(Cell::kFree);
  put(low, {0.20, -0.03, 0.05}, {0.26, 0.03, 0.15}, Cell::kOccupied);
  CHECK(has(at(low, {{{{0.23, 0, 0.10}, {}}, {0.08, 0.08, 0.12}}}, {0, 0.4, 0, 0}), "l3: it touches an object"));
  // 돌린 상자: 45 도면 모서리의 칸은 밖이다
  CHECK(has(at(map, {{{{0.40, 0, 0.10}, srf_engine::math::from_rpy(0, 0, 0.785)}, {0.05, 0.05, 0.12}}}, down), "touches an object"));
  // 궤적 최적화가 보는 거리장도 손과 팔이 다르다
  const auto model = PlanningScene(b, map, none, {}, b->values({}), U::kBlocked, 0.01, {here}).collision_model();
  const auto cell = static_cast<std::size_t>(90 + 100 * (50 + 100 * 40));
  CHECK(model.distances[cell] < 0.0F && model.distances[1000000 + cell] > 0.0F);
  bool arm = false, hand = false;
  for (std::size_t i = 0; i < model.pairs.size(); i += 4) arm = arm || model.pairs[i + 1] == 0.0F, hand = hand || model.pairs[i + 1] == 1.0F;
  CHECK(arm && hand);
}

SRF_TEST(planner_node_touches_the_object_only_for_the_goal_that_allows_it) {
  Rig rig;
  put(rig.map, {0.05, 0.33, 0.13}, {0.11, 0.40, 0.27}, Cell::kOccupied);  // 집을 물건: 1.3 rad 돌린 손끝 자리
  const Q grasp{1.35, 0, 0, 0};
  const auto plan = [&](std::vector<srf_manipulation::CollisionObject> allowed, const std::string& planner = "") {
    srf_manipulation::PlanGoal goal;
    goal.request.joint_goal.assign(grasp.begin(), grasp.end()), goal.start = Q(4), goal.has_start = true, goal.request.planner_id = planner, goal.request.allowed_touch_objects = std::move(allowed);
    srf_engine::ActionClient<srf_manipulation::PlanGoal, srf_manipulation::PlanFeedback, srf_manipulation::PlanResult> client(rig.world, srf_manipulation::PLAN_ACTION);
    return std::any_cast<srf_manipulation::PlanResult>(client.send_goal(goal)->result(20.0).result);
  };
  srf_manipulation::CollisionObject can{"can", {}, {0.08, 0.09, 0.16}};
  can.pose.pose.position = {0.08, 0.365, 0.20};
  CHECK(has(plan({}).error_msg, "touches an object"));
  for (const auto* planner : {"", "srf_moveit/TrajOptPlanner"}) {
    const auto touched = plan({can}, planner);
    CHECK_EQ(std::string(), touched.error_msg);
    CHECK(!touched.trajectory.points.empty() && std::abs(touched.trajectory.points.back().positions[0] - 1.35) < 1e-6);
  }
  CHECK(has(plan({}).error_msg, "touches an object"));  // 다음 목표에는 남지 않는다
  put(rig.map, {-0.01, 0.30, 0.13}, {0.045, 0.40, 0.27}, Cell::kOccupied);  // 옆 물체가 붙었다: 허락한 것은 can 뿐
  put(rig.map, {0.05, 0.25, 0.13}, {0.12, 0.32, 0.27}, Cell::kOccupied);
  CHECK(has(plan({can}).error_msg, "touches an object"));
  auto wrong = can;
  wrong.dimensions = {80, 90, 160};  // mm 로 준 값
  CHECK_EQ(srf_manipulation::PlanResult::INVALID_GOAL, plan({wrong}).error_code);
  wrong = can, wrong.pose.header.frame_id = "nowhere";
  CHECK_EQ(srf_manipulation::PlanResult::PLANNING_FAILED, plan({wrong}).error_code);
}

SRF_TEST(planner_node_starts_and_stops_reading_the_map_while_running) {
  Rig rig({{"read_esdf_world", false}});
  put(rig.map, {0.1, 0.1, -0.3}, {0.5, 0.16, 0.3}, Cell::kOccupied);
  const Q over{1.2, 0, 0, 0};
  const auto direct = [&] { return rig.plan(over, false, "srf_moveit/JointSpacePlanner"); };
  CHECK_EQ(std::string(), direct().error_msg);
  auto& parameters = rig.context.parameters();
  parameters.set("moveit_planner", "read_esdf_world", true);
  CHECK(has(direct().error_msg, "joint_states"));  // 켠 뒤의 관절값이 올 때까지 안 움직인다
  srf_engine::msgs::JointState joints;
  joints.name = kJoints, joints.position = {0, 0, 0, 0};
  for (int i = 0; i < 20; ++i) rig.world.publish("joint_states", joints, srf_engine::QOS_DEFAULT), std::this_thread::sleep_for(std::chrono::milliseconds(10));
  CHECK(has(direct().error_msg, "touches an object"));
  CHECK_EQ(std::string(), rig.plan(over).error_msg);
  parameters.set("moveit_planner", "read_esdf_world", false);
  CHECK_EQ(std::string(), direct().error_msg);
  CHECK(has(rig.plan(over).error_msg, "read_esdf_world"));  // RRTConnect 는 지도 없이 안 한다
}

SRF_TEST(planner_node_passes_unseen_space_but_not_an_object_it_has_seen) {
  const Q side{1.0, 0, 0, 0};
  Rig rig;
  rig.map = space(Cell::kUnseen);
  for (const auto* planner : {"", "srf_moveit/JointSpacePlanner", "srf_moveit/TrajOptPlanner"}) CHECK_EQ(std::string(), rig.plan(side, false, planner).error_msg);
  put(rig.map, {0.1, 0.1, -0.3}, {0.5, 0.16, 0.3}, Cell::kOccupied);  // 가는 길의 벽: 목표 자세는 비었다
  const Q over{1.2, 0, 0, 0};
  const auto direct = rig.plan(over, false, "srf_moveit/JointSpacePlanner");
  CHECK(has(direct.error_msg, "on the way") && has(direct.error_msg, "touches an object (base"));  // 어디인지도 말한다
  CHECK_EQ(std::string(), rig.plan(over).error_msg);  // RRTConnect 는 못 본 곳으로 돌아간다
  rig.map = space(Cell::kUnseen), rig.stamp_offset = -10.0;  // 죽은 지도는 못 본 곳이 아니다
  CHECK(has(rig.plan(side).error_msg, "is old"));
}

SRF_TEST(planner_node_refuses_what_it_does_not_know) {
  const Q side{1.0, 0, 0, 0};
  Rig rig({{"unseen_space", std::string("blocked")}});
  put(rig.map, {-0.5, 0.05, -0.3}, {0.5, 0.5, 0.7}, Cell::kUnseen);
  CHECK(has(rig.plan(side).error_msg, "from another side"));
  CHECK_EQ(srf_manipulation::PlanResult::NONE, rig.plan(side, true).error_code);  // 둘러보기만 지난다
  rig.map = space(Cell::kFree);
  rig.stamp_offset = -10.0;
  CHECK(has(rig.plan(side).error_msg, "is old"));
  Rig blind({{"read_esdf_world", false}});
  CHECK_EQ(srf_manipulation::PlanResult::PLANNING_FAILED, blind.plan(side, true).error_code);  // 지도가 없으면 둘러보지 않는다
  CHECK_EQ(srf_manipulation::PlanResult::NONE, blind.plan(side, false, "srf_moveit/JointSpacePlanner").error_code);  // 끄면 전과 같다
}
