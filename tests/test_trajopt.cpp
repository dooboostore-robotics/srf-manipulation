// 궤적 최적화: 거리장 · 기울기 (유한 차분) · GPU 와 cpu 가 같은지 · 벽을 돌아가고 한계를 지키는지
#include <chrono>
#include <cstdio>
#include <random>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_manipulation/planners/trajopt_planner.hpp"
#include "srf_manipulation/planning_scene.hpp"
#include "test_framework.hpp"
#include "trajopt_backend.hpp"
#include "trajopt_cost.hpp"

namespace {
using namespace srf_manipulation;
using Cell = PlanningScene::Cell;
using Q = Joints;

// 20 cm 높이의 어깨 · 15 cm 마디 둘 · 10 cm 손 (test_planning_scene 의 팔)
const std::string kUrdf4 = R"(<robot name="arm">
  <link name="base_link"><collision><origin xyz="0 0 0.05"/><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="l1"/><link name="l2"><collision><origin xyz="0.075 0 0"/><geometry><box size="0.13 0.024 0.024"/></geometry></collision></link>
  <link name="l3"><collision><origin xyz="0.075 0 0"/><geometry><box size="0.13 0.024 0.024"/></geometry></collision></link>
  <link name="l4"><collision><origin xyz="0.05 0 0"/><geometry><box size="0.08 0.024 0.024"/></geometry></collision></link><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="base_link"/><child link="l1"/><origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="l3"/><origin xyz="0.15 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3"/></joint>
  <joint name="j4" type="revolute"><parent link="l3"/><child link="l4"/><origin xyz="0.15 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
  <joint name="t" type="fixed"><parent link="l4"/><child link="tip"/><origin xyz="0.1 0 0"/></joint></robot>)";
const std::string kSrdf4 = R"(<robot name="arm"><disable_collisions link1="l2" link2="l3"/><disable_collisions link1="l3" link2="l4"/></robot>)";
struct Arm {
  std::string urdf, srdf;
  std::vector<std::string> joints;
  Q lower, upper;
};
const Arm kFour{kUrdf4, kSrdf4, {"j1", "j2", "j3", "j4"}, {-3, -1.5, -3, -2}, {3, 1.5, 3, 2}};
// 같은 높이의 어깨에서 7 cm 마디로 7 관절: yaw · pitch · (roll · pitch) x 2 · roll
Arm seven() {
  const char* axes[] = {"0 0 1", "0 1 0", "1 0 0", "0 1 0", "1 0 0", "0 1 0", "1 0 0"};
  Arm arm{R"(<robot name="arm"><link name="base_link"><collision><origin xyz="0 0 0.05"/><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link><link name="l1"/>)", "<robot name=\"arm\">", {}, Q(7, -2.5), Q(7, 2.5)};
  std::string parent = "base_link";
  for (int i = 0; i < 7; ++i) {
    const std::string link = "l" + std::to_string(i + 1);
    if (i > 0) arm.urdf += "<link name=\"" + link + R"("><collision><origin xyz="0.035 0 0"/><geometry><box size="0.05 0.024 0.024"/></geometry></collision></link>)";
    if (i > 1) arm.srdf += "<disable_collisions link1=\"" + parent + "\" link2=\"" + link + "\"/>";
    arm.joints.push_back("j" + std::to_string(i + 1));
    arm.urdf += "<joint name=\"" + arm.joints.back() + "\" type=\"revolute\"><parent link=\"" + parent + "\"/><child link=\"" + link + "\"/><origin xyz=\"" + (i == 0 ? "0 0 0.2" : i == 1 ? "0 0 0" : "0.07 0 0") +
                "\"/><axis xyz=\"" + axes[i] + "\"/><limit lower=\"-2.5\" upper=\"2.5\"/></joint>";
    parent = link;
  }
  arm.urdf += R"(<link name="tip"/><joint name="t" type="fixed"><parent link="l7"/><child link="tip"/><origin xyz="0.07 0 0"/></joint></robot>)", arm.srdf += "</robot>";
  return arm;
}

struct Scene {
  Arm arm;
  std::shared_ptr<const RobotBody> body;
  PlanningScene::Map map;
  explicit Scene(Arm which = kFour) : arm(std::move(which)) {
    std::string warnings;
    body = std::make_shared<const RobotBody>(srf_engine::parse_urdf(arm.urdf), std::map<std::string, std::string>{}, arm.srdf, arm.joints, warnings);
    map.low = {-50, -50, -10}, map.size = {100, 100, 70}, map.voxel_size = 0.01;
    map.cells.assign(700000, Cell::kFree);
  }
  void put(std::array<double, 3> low, std::array<double, 3> high) {
    for (int i = 0; i < 700000; ++i) {
      const double p[3] = {(i % 100 - 49.5) * 0.01, (i / 100 % 100 - 49.5) * 0.01, (i / 10000 - 9.5) * 0.01};
      if (p[0] > low[0] && p[1] > low[1] && p[2] > low[2] && p[0] < high[0] && p[1] < high[1] && p[2] < high[2]) map.cells[static_cast<std::size_t>(i)] = Cell::kOccupied;
    }
  }
  [[nodiscard]] PlanningScene planning(double padding = 0.01, const Q& start = {}) const {
    auto values = body->values({});
    body->set_arm(values, start.empty() ? Q(arm.joints.size()) : start);
    return {body, map, SweptCells(0.01), {}, values, PlanningScene::Unseen::kBlocked, padding};
  }
};
Q random_pose(const Arm& arm, std::mt19937& rng) {
  Q q(arm.joints.size());
  for (std::size_t k = 0; k < q.size(); ++k) q[k] = std::uniform_real_distribution<double>(arm.lower[k], arm.upper[k])(rng);
  return q;
}
std::vector<double> doubles(const std::vector<float>& v) { return {v.begin(), v.end()}; }
}  // namespace

SRF_TEST(trajopt_distance_field_is_exact) {
  Scene scene;
  scene.put({0.30, -0.10, 0.0}, {0.36, 0.05, 0.12}), scene.put({0.1, 0.3, 0.3}, {0.12, 0.32, 0.32});
  const auto model = scene.planning(0.0).collision_model();
  std::vector<std::array<int, 3>> blocked;
  const auto cell = [](int i) { return std::array<int, 3>{i % 100, i / 100 % 100, i / 10000}; };
  for (int i = 0; i < 700000; ++i)
    if (model.distances[static_cast<std::size_t>(i)] < 0) blocked.push_back(cell(i));
  CHECK_EQ(std::size_t{6 * 15 * 12 + 8}, blocked.size());
  double worst = 0.0;
  std::mt19937 rng(3);
  for (int n = 0; n < 2000; ++n) {
    const int i = static_cast<int>(rng() % 700000U);
    const auto c = cell(i);
    double least = std::min({c[0], c[1], c[2], 99 - c[0], 99 - c[1], 69 - c[2]}) + 1.0;  // 상자 밖도 막힘
    for (const auto& b : blocked) least = std::min(least, std::hypot(b[0] - c[0], b[1] - c[1], b[2] - c[2]));
    const double here = static_cast<double>(model.distances[static_cast<std::size_t>(i)]);
    if (here > 0) worst = std::max(worst, std::abs((least - 0.5) * 0.01 - here));
  }
  CHECK(worst < 1e-6);
}

SRF_TEST(trajopt_slopes_match_finite_differences) {
  for (const auto& arm : {kFour, seven()}) {
  const std::size_t joints_of = arm.joints.size();
  Scene scene(arm);
  scene.put({0.15, 0.1, 0.0}, {0.4, 0.2, 0.3});
  const auto model = scene.planning().collision_model();
  const auto joints = doubles(model.joints), spheres = doubles(model.spheres), grids = doubles(model.grids), distances = doubles(model.distances), pairs = doubles(model.pairs);
  const auto collide = [&](const double* q, double* out) { trajopt::Math<double>::collide(joints, spheres, grids, distances, pairs, q, out); };
  std::mt19937 rng(7);
  int touched = 0;
  std::vector<double> errors;
  for (int n = 0; n < 60; ++n) {
    const Q q = random_pose(arm, rng);
    double here[8];
    collide(q.data(), here);
    if (here[0] < 1e-3) continue;
    ++touched;
    for (std::size_t k = 0; k < joints_of; ++k) {
      Q a = q, b = q;
      a[k] -= 1e-6, b[k] += 1e-6;
      double low[8], high[8];
      collide(a.data(), low), collide(b.data(), high);
      errors.push_back(std::abs((high[0] - low[0]) / 2e-6 - here[1 + k]) / std::max(1.0, std::abs(here[1 + k])));
    }
  }
  std::sort(errors.begin(), errors.end());
  std::printf("       자세 %d, 어긋남 중앙 %.1e · 95%% %.1e\n", touched, errors[errors.size() / 2], errors[errors.size() * 95 / 100]);
  CHECK(touched > 20);
  CHECK(errors[errors.size() * 95 / 100] < 1e-4);  // 칸의 경계를 걸친 몇은 꺾인다

  // 궤적 전체: 길이로 무게 준 충돌 · 한계 · 매끈함 · 시간
  Q goal{1.2, 0.3, -0.4, 0.5};
  goal.resize(joints_of, 0.2);
  const trajopt::Problem problem{Q(joints_of), goal, arm.lower, arm.upper, {0.35, 1.0, 5.0}};
  const auto cost = [&](const trajopt::X& x) {
    std::vector<double> poses, hits(trajopt::kSamples * (joints_of + 1));
    const auto c = trajopt::controls(problem, x);
    for (std::size_t s = 0; s < trajopt::kSamples; ++s)
      for (const double v : trajopt::at(c, static_cast<double>(s) / trajopt::kPer)) poses.push_back(v);
    for (std::size_t s = 0; s < trajopt::kSamples; ++s) collide(poses.data() + joints_of * s, hits.data() + (joints_of + 1) * s);
    return trajopt::value_of(problem, x, poses.data(), hits.data());
  };
  trajopt::X x(trajopt::kControls * joints_of + 1);
  for (std::size_t i = 0; i + 1 < x.size(); ++i) x[i] = problem.goal[i % joints_of] * static_cast<double>(i / joints_of + 1) / 13.0 + std::normal_distribution<double>(0.0, 0.05)(rng);
  x.back() = std::log(0.25);  // 빠르다: 한계 벌이 켜진다
  const auto here = cost(x);
  double worst = 0.0;
  for (std::size_t i = 0; i < x.size(); ++i) {
    auto a = x, b = x;
    a[i] -= 1e-6, b[i] += 1e-6;
    worst = std::max(worst, std::abs((cost(b).cost - cost(a).cost) / 2e-6 - here.slope[i]) / std::max(1.0, std::abs(here.slope[i])));
  }
  std::printf("       %zu 관절, 궤적 전체의 어긋남 %.1e\n", joints_of, worst);
  CHECK(worst < 1e-3);
  }
}

#ifdef SRF_ENGINE_HAS_OPENCL
SRF_TEST(trajopt_gpu_matches_cpu) {
  for (const auto& arm : {kFour, seven()}) {
  std::string log;
  const auto gpu = trajopt::make_opencl_backend("auto", arm.joints.size(), log);
  std::printf("       장치: %s\n", gpu ? gpu->name().c_str() : log.c_str());
  CHECK(gpu || log.find("clBuildProgram") == std::string::npos);  // 장치가 없으면 건너뛰지만, 있는데 커널이 안 지어지면 실패다
  if (!gpu) return;
  const auto cpu = trajopt::make_cpu_backend();
  std::mt19937 rng(5);
  for (const double wall : {0.1, 0.02}) {
    Scene scene(arm);
    scene.put({0.15, wall, 0.0}, {0.4, 0.2, 0.3});
    const auto model = scene.planning().collision_model();
    std::vector<float> q, a, b;
    for (int i = 0; i < 3000; ++i)
      for (const double v : random_pose(arm, rng)) q.push_back(static_cast<float>(v));
    cpu->load(model), gpu->load(model);
    double ms[2]{};
    for (int side = 0; side < 2; ++side) {
      (side ? gpu : cpu)->collide(q, side ? b : a);
      const auto t = std::chrono::steady_clock::now();
      for (int i = 0; i < 5; ++i) (side ? gpu : cpu)->collide(q, side ? b : a);
      ms[side] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count() / 5;
    }
    float most = 0.0F, worst = 0.0F;
    std::vector<float> slopes;  // 칸 경계에서는 마지막 자리 반올림이 옆 칸의 기울기를 고를 수 있다
    for (std::size_t i = 0; i < a.size(); ++i) {
      const float off = std::abs(a[i] - b[i]) / std::max(1.0F, std::abs(a[i]));
      if (i % (arm.joints.size() + 1) == 0) most = std::max(most, a[i]), worst = std::max(worst, off);
      else slopes.push_back(off);
    }
    std::sort(slopes.begin(), slopes.end());
    std::printf("       볼 것 %zu, 자세 3000: cpu %.1f ms · gpu %.1f ms, 가장 큰 비용 %.2f, 어긋남 비용 %.1e · 기울기 99%% %.1e · 최대 %.1e\n", model.pairs.size() / 4, ms[0], ms[1], static_cast<double>(most), static_cast<double>(worst), static_cast<double>(slopes[slopes.size() * 99 / 100]), static_cast<double>(slopes.back()));
    CHECK(most > 0.1F);
    CHECK(worst < 1e-3F);
    CHECK(slopes[slopes.size() * 99 / 100] < 1e-3F);
    CHECK(slopes.back() < 0.05F);
  }
  }
}
#endif

SRF_TEST(trajopt_goes_round_a_wall_within_the_limits) {
  for (const auto& arm : {kFour, seven()}) {
  const std::size_t joints_of = arm.joints.size();
  Scene scene(arm);
  scene.put({0.1, 0.1, -0.1}, {0.5, 0.16, 0.3});  // 옆의 벽
  srf_engine::Context context;
  srf_engine::Node node(context, "trajopt");
  std::string error;
  auto chain = ArmChain::from_urdf(srf_engine::parse_urdf(arm.urdf), "base_link", "tip", arm.joints, error);
  CHECK(chain.has_value());
  chain->lower = arm.lower, chain->upper = arm.upper;
  for (const double shoulder : {0.0, arm.lower[1] - 0.3}) {
    Q start(joints_of), goal(joints_of);
    start[1] = shoulder, goal[0] = 1.2;  // 두 번째는 관절 한계 (−1.5) 밖에서 시작한다: 들어올 수 있어야 한다
    const auto planning = scene.planning(0.01, start);
    PlanningRequest request;
    request.start = start, request.goal = goal, request.scene = &planning, request.why_invalid = [&](const srf_manipulation::Joints& q) { return planning.why_invalid(q); };
    RRTConnectPlanner rrt;
    rrt.initialize(node, "rrt", *chain, {});
    const auto before = rrt.plan(request);
    CHECK_EQ(std::string(), before.error);
    for (const bool rrt_seed : {true, false}) {
      PlanOptions options;
      options.rrt_seed = rrt_seed;
      TrajOptPlanner planner;
      planner.initialize(node, "trajopt", *chain, options);
      const auto t = std::chrono::steady_clock::now();
      const auto result = planner.plan(request);
      std::printf("       %zu 관절, 시작 %.1f, RRT 씨 %d: %s%s, %.2f s (RRT %.2f s), 계획 %.0f ms\n", joints_of, start[1], rrt_seed, result.trajectory.note.c_str(), result.error.c_str(), result.trajectory.duration, before.trajectory.duration, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count());
      CHECK(result.success && result.checked);
      if (!result.success) continue;
      CHECK(result.trajectory.note.find("optimization") != std::string::npos);
      const auto& points = result.trajectory.points;
      CHECK(points.front().position == request.start && points.back().position == request.goal);
      if (start[1] > -1.0) CHECK(result.trajectory.duration < before.trajectory.duration);  // 두 번째 시작에서는 RRT 가 벽을 1 cm 로 스쳐 더 짧다 (최적화는 3 cm 를 두려 한다)
      for (std::size_t i = 1; i < points.size(); ++i) {
        CHECK_EQ(std::string(), first_invalid(points[i - 1].position, points[i].position, request.why_invalid));
        for (std::size_t k = 0; k < joints_of; ++k) CHECK(std::abs(points[i].position[k] - points[i - 1].position[k]) <= 0.35 * (points[i].time - points[i - 1].time) + 1e-6);
      }
      CHECK_NEAR(result.trajectory.duration, planner.plan(request).trajectory.duration, 1e-9);  // 난수 씨앗이 정해져 있다
    }
  }
  }
}
