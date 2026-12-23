// 계획 장면: 칸을 가르는 차례 · 제 몸 · RRTConnect 가 벽을 돌아가나 · 계획 노드가 지도 없이는 움직이지 않나
#include <chrono>
#include <cmath>
#include <thread>

#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs/nvblox_msgs.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
#include "srf_manipulation/planning_scene.hpp"
#include "test_framework.hpp"

namespace {
using srf_manipulation::PlanningScene;
using srf_manipulation::RobotBody;
using srf_manipulation::SweptCells;
using Cell = PlanningScene::Cell;
using Q = std::array<double, 4>;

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
const std::string kSrdf = R"(<robot name="arm"><disable_collisions link1="l2" link2="l3" reason="Adjacent"/><disable_collisions link1="l3" link2="l4" reason="Adjacent"/></robot>)";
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
  const Q start{}, side{0.8, 0, 0, 0};
  for (double a = 0.0; a <= 0.8; a += 0.01) {
    auto values = b->values({{"j1", a}});
    b->each(b->place({}, values), false, [&](const std::array<double, 3>& p, std::size_t) { return swept.add(p), true; });
  }
  const auto unseen = space(Cell::kUnseen);
  using U = PlanningScene::Unseen;
  CHECK_EQ(std::string(), why(b, unseen, none, U::kBlocked, start));  // 지금 몸은 못 본 곳에 있어도 된다
  CHECK(has(why(b, unseen, none, U::kBlocked, side), "못 본 곳"));
  CHECK(has(why(b, unseen, swept, U::kBlocked, side), "못 본 곳"));   // 진짜 로봇: 지나온 곳도 막힘
  CHECK_EQ(std::string(), why(b, unseen, swept, U::kSweptFree, side));  // 시뮬: 지나온 곳은 빈 것
  CHECK_EQ(std::string(), why(b, unseen, none, U::kIgnored, side));     // 둘러보기
  auto cup = unseen;
  const double c = std::cos(0.8), s = std::sin(0.8);
  put(cup, {0.3 * c - 0.02, 0.3 * s - 0.02, 0.15}, {0.3 * c + 0.02, 0.3 * s + 0.02, 0.25}, Cell::kOccupied);
  for (const auto u : {U::kBlocked, U::kSweptFree, U::kIgnored}) CHECK(!why(b, cup, swept, u, side).empty());
  CHECK(has(why(b, cup, swept, U::kSweptFree, side), "물체"));  // 지나온 곳이어도 본 물체가 이긴다
  CHECK(has(why(b, cup, swept, U::kIgnored, side), "물체"));
  // 여유 1 cm: 팔 아래 8 mm 떨어진 판은 막히고, 여유가 0 이면 지난다
  auto shelf = space(Cell::kFree);
  put(shelf, {-0.5, 0.1, 0.1}, {0.5, 0.5, 0.18}, Cell::kOccupied);
  CHECK(has(why(b, shelf, none, U::kBlocked, side), "물체"));
  CHECK_EQ(std::string(), why(b, shelf, none, U::kBlocked, side, 0.0));
}

SRF_TEST(planning_scene_sees_the_arm_fold_into_its_base) {
  const auto b = body();
  const auto open = space(Cell::kFree);
  CHECK_EQ(std::string(), why(b, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, {0, 0.6, 0, 0}));
  CHECK(has(why(b, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, {0, 1.2, 2.2, 0.3}), "제 몸"));  // 팔꿈치를 접어 손이 받침 속으로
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
  CHECK(has(from(fold(0)).why_invalid(fold(t)), "제 몸"));
  const auto close = from(fold(t));
  CHECK_EQ(std::string(), close.why_invalid(fold(t)));  // 틈 안에서 시작하면 나올 수 있다
  CHECK_EQ(std::string(), close.why_invalid(fold(0)));
  CHECK(has(close.why_invalid(fold(1)), "제 몸"));      // 그래도 닿는 것은 안 된다
  // 그 쌍만 틈을 0 으로 (이름 차례는 거꾸로): 틈 안은 되고 겹치면 안 된다. 다른 쌍의 틈은 그대로
  const auto pair = b->self_contacts(b->place({}, at(fold(t))), true).front();
  const auto with = [](const srf_manipulation::SelfPadding& padding) {
    std::string warnings;
    return std::make_shared<const RobotBody>(srf_engine::parse_urdf(kUrdf), std::map<std::string, std::string>{}, kSrdf, kJoints, warnings, padding);
  };
  const auto own = with({0.004, {{{b->link_name(pair.second), b->link_name(pair.first)}, 0.0}}}), other = with({0.004, {{{"l2", "l4"}, 0.0}}});
  CHECK_EQ(std::string(), why(own, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, fold(t)));
  CHECK(has(why(own, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, fold(1)), "제 몸"));
  CHECK(has(why(other, open, SweptCells(0.01), PlanningScene::Unseen::kBlocked, fold(t)), "제 몸"));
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
    namespace nvblox = srf_engine::msgs::nvblox_msgs;
    world.create_service<nvblox::EsdfAndGradientsRequest, nvblox::EsdfAndGradientsResponse>("esdf/get_esdf_and_gradient", [this](const nvblox::EsdfAndGradientsRequest& request) {
      nvblox::EsdfAndGradientsResponse out;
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
  srf_manipulation::PlanResult plan(const Q& to, bool through_unseen = false, const std::string& planner_id = "") {
    srf_manipulation::PlanGoal goal;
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
  CHECK(has(direct.error_msg, "물체"));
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

SRF_TEST(planner_node_refuses_what_it_does_not_know) {
  const Q side{1.0, 0, 0, 0};
  Rig rig;
  put(rig.map, {-0.5, 0.05, -0.3}, {0.5, 0.5, 0.7}, Cell::kUnseen);
  CHECK(has(rig.plan(side).error_msg, "다른 각도에서"));
  CHECK_EQ(srf_manipulation::PlanResult::NONE, rig.plan(side, true).error_code);  // 둘러보기만 지난다
  rig.map = space(Cell::kFree);
  rig.stamp_offset = -10.0;
  CHECK(has(rig.plan(side).error_msg, "오래됐다"));
  Rig blind({{"read_esdf_world", false}});
  CHECK_EQ(srf_manipulation::PlanResult::PLANNING_FAILED, blind.plan(side, true).error_code);  // 지도가 없으면 둘러보지 않는다
  CHECK_EQ(srf_manipulation::PlanResult::NONE, blind.plan(side, false, "srf_moveit/JointSpacePlanner").error_code);  // 끄면 전과 같다
}
