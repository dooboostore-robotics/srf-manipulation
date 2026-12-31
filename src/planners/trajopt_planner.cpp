#include "srf_manipulation/planners/trajopt_planner.hpp"

#include <chrono>
#include <cstdio>
#include <deque>
#include <numeric>
#include <random>
#include <thread>

#include "trajopt_backend.hpp"
#include "trajopt_cost.hpp"
#include "srf_engine/util/i18n/text.hpp"

namespace srf_manipulation {
namespace trajopt {
namespace {
class CpuBackend final : public Backend {
 public:
  [[nodiscard]] std::string name() const override { return "cpu"; }
  void load(const CollisionModel& model) override { model_ = model; }
  void collide(const std::vector<float>& q, std::vector<float>& out) override {
    const std::size_t joints = model_.joints.size() / 6, poses = q.size() / joints, workers = std::clamp<std::size_t>(std::thread::hardware_concurrency() / 2, 1, 8);
    out.resize(poses * (joints + 1));
    const auto work = [&](std::size_t from) {
      for (std::size_t i = from; i < poses; i += workers) Math<float>::collide(model_.joints, model_.spheres, model_.grids, model_.distances, model_.pairs, q.data() + joints * i, out.data() + (joints + 1) * i);
    };
    std::vector<std::thread> threads;
    for (std::size_t w = 1; w < workers; ++w) threads.emplace_back(work, w);
    work(0);
    for (auto& t : threads) t.join();
  }

 private:
  CollisionModel model_;
};
}  // namespace
std::unique_ptr<Backend> make_cpu_backend() { return std::make_unique<CpuBackend>(); }
}  // namespace trajopt

namespace {

using namespace trajopt;
constexpr std::size_t kSeeds = 12;
constexpr int kIterations = 100, kMemory = 8;
constexpr std::array<double, 4> kSteps{1.0, 0.4, 0.1, 0.02};

std::vector<Value> evaluate(trajopt::Backend& backend, const Problem& p, const std::vector<X>& xs) {
  const std::size_t joints = p.start.size();
  std::vector<float> poses(xs.size() * kSamples * joints), hits;
  for (std::size_t n = 0; n < xs.size(); ++n) {
    const auto c = controls(p, xs[n]);
    for (std::size_t s = 0; s < kSamples; ++s) {
      const Q q = at(c, static_cast<double>(s) / kPer);
      for (std::size_t k = 0; k < joints; ++k) poses[(n * kSamples + s) * joints + k] = static_cast<float>(q[k]);
    }
  }
  backend.collide(poses, hits);
  std::vector<Value> out;
  for (std::size_t n = 0; n < xs.size(); ++n) out.push_back(value_of(p, xs[n], poses.data() + n * kSamples * joints, hits.data() + n * kSamples * (joints + 1)));
  return out;
}

double dot(const X& a, const X& b) { return std::inner_product(a.begin(), a.end(), b.begin(), 0.0); }

// 씨마다 L-BFGS. 걸음 크기 kSteps 를 모든 씨에 대해 한꺼번에 재 보고 가장 싼 것으로 간다
void optimize(trajopt::Backend& backend, const Problem& p, std::vector<X>& xs, std::chrono::steady_clock::time_point deadline) {
  struct Memory {
    X s, y;
  };
  const std::size_t size = p.start.size() * kControls + 1;
  auto now = evaluate(backend, p, xs);
  std::vector<std::deque<Memory>> memory(xs.size());
  std::vector<bool> done(xs.size(), false);
  for (int iteration = 0; iteration < kIterations && std::chrono::steady_clock::now() < deadline; ++iteration) {
    std::vector<X> tries;
    std::vector<std::size_t> owner;
    for (std::size_t n = 0; n < xs.size(); ++n) {
      if (done[n]) continue;
      X d = now[n].slope;
      std::vector<double> alpha;
      for (auto m = memory[n].rbegin(); m != memory[n].rend(); ++m) {
        alpha.push_back(dot(m->s, d) / dot(m->s, m->y));
        for (std::size_t i = 0; i < size; ++i) d[i] -= alpha.back() * m->y[i];
      }
      if (!memory[n].empty()) {
        const auto& m = memory[n].back();
        const double scale = dot(m.s, m.y) / dot(m.y, m.y);
        for (double& v : d) v *= scale;
      }
      for (const auto& m : memory[n]) {
        const double beta = alpha.back() - dot(m.y, d) / dot(m.s, m.y);
        alpha.pop_back();
        for (std::size_t i = 0; i < size; ++i) d[i] += beta * m.s[i];
      }
      double most = 0.0;
      for (const double v : d) most = std::max(most, std::abs(v));
      const double scale = most > 0.0 ? std::min(memory[n].empty() ? 0.1 / most : 1.0, 0.3 / most) : 0.0;  // 처음 걸음은 방향만 안다
      for (const double step : kSteps) {
        tries.push_back(xs[n]), owner.push_back(n);
        for (std::size_t i = 0; i < size; ++i) tries.back()[i] -= step * scale * d[i];
      }
    }
    if (tries.empty()) return;
    const auto values = evaluate(backend, p, tries);
    for (std::size_t t = 0; t < tries.size(); t += kSteps.size()) {
      const std::size_t n = owner[t];
      std::size_t best = t;
      for (std::size_t i = t + 1; i < t + kSteps.size(); ++i)
        if (values[i].cost < values[best].cost) best = i;
      if (!(values[best].cost < now[n].cost)) {  // 더 못 내려간다: 기억이 틀렸을 수 있으니 한 번은 비우고 다시
        done[n] = memory[n].empty();
        memory[n].clear();
        continue;
      }
      Memory m{X(size), X(size)};
      for (std::size_t i = 0; i < size; ++i) m.s[i] = tries[best][i] - xs[n][i], m.y[i] = values[best].slope[i] - now[n].slope[i];
      if (dot(m.s, m.y) > 1e-12) memory[n].push_back(std::move(m));
      if (memory[n].size() > kMemory) memory[n].pop_front();
      xs[n] = tries[best], now[n] = values[best];
    }
  }
}

// 길을 길이로 고르게 나눠 제어점으로
X seed_from(const Problem& p, const std::vector<Q>& path) {
  const std::size_t joints = p.start.size();
  std::vector<double> length{0.0};
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    double d = 0.0;
    for (std::size_t k = 0; k < joints; ++k) d += (path[i + 1][k] - path[i][k]) * (path[i + 1][k] - path[i][k]);
    length.push_back(length.back() + std::sqrt(d));
  }
  X x(joints * kControls + 1);
  std::size_t i = 0;
  for (std::size_t n = 0; n < kControls; ++n) {
    const double want = length.back() * static_cast<double>(n + 1) / (kControls + 1);
    while (i + 2 < path.size() && length[i + 1] < want) ++i;
    const double t = std::clamp((want - length[i]) / std::max(length[i + 1] - length[i], 1e-9), 0.0, 1.0);
    for (std::size_t k = 0; k < joints; ++k) x[joints * n + k] = path[i][k] + (path[i + 1][k] - path[i][k]) * t;
  }
  x.back() = std::log(shortest_interval(p, x));
  return x;
}

}  // namespace

TrajOptPlanner::TrajOptPlanner() = default;
TrajOptPlanner::~TrajOptPlanner() = default;

bool TrajOptPlanner::initialize(srf_engine::Node& node, const std::string& name, const ArmChain& chain, const PlanOptions& options) {
  backend_.reset();  // 커널은 관절 수로 지어진다
  return MoveItPlannerPlugin::initialize(node, name, chain, options) && rrt_.initialize(node, name, chain, options);
}

PlanningResult TrajOptPlanner::plan(const PlanningRequest& request) {
  PlanningResult result;
  if (chain_ == nullptr || !request.why_invalid || request.scene == nullptr) {
    result.error = chain_ == nullptr ? std::string(srf_engine::i18n::english("srf-manipulation.ik.no_urdf_chain")) : std::string(srf_engine::i18n::english("srf-manipulation.planner.trajopt_needs")) + " (read_esdf_world)";
    return result;
  }
  const std::size_t joints = chain_->joint_names.size();
  if (request.start.size() != joints || request.goal.size() != joints) return result.error = "start and goal need " + std::to_string(joints) + " joints", result;
  // shortcut: 비용 식은 도는 관절만 안다. 미는 관절이 있는 팔로 이 계획기가 필요해지면 trajopt_place 와 trajopt_pair 에 넣는다
  if (std::any_of(chain_->segments.begin(), chain_->segments.end(), [](const auto& segment) { return segment.prismatic; })) return result.error = "TrajOptPlanner knows turning joints only, this arm has a sliding one: use srf_moveit/RRTConnectPlanner", result;
  const auto& check = request.why_invalid;
  if (const auto why = check(request.start); !why.empty()) return result.error = srf_engine::i18n::english("srf-manipulation.planner.at_the_start") + (": " + why), result;
  if (const auto why = check(request.goal); !why.empty()) return result.error = srf_engine::i18n::english("srf-manipulation.planner.at_the_goal") + (": " + why), result;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(request.allowed_planning_time));

  std::vector<std::vector<Q>> paths{{request.start, request.goal}};
  if (options_.rrt_seed) {
    auto half = request;  // 못 찾아도 나머지 시간에 곧은 길 · 흔든 길로 풀어 본다
    half.allowed_planning_time = request.allowed_planning_time / 2.0;
    result = rrt_.plan(half);
    if (result.success) {
      paths.emplace_back();
      for (const auto& point : result.trajectory.points) paths.back().push_back(point.position);
      result.trajectory.note = "RRTConnect";
    }
  }

  const Problem problem{request.start, request.goal, chain_->lower, chain_->upper, {request.max_joint_speed, request.max_joint_accel, request.max_joint_jerk}};
  std::vector<X> xs;
  for (const auto& path : paths) xs.push_back(seed_from(problem, path));
  std::mt19937 rng(1);
  for (std::size_t n = xs.size(); n < kSeeds; ++n) {  // 가운데를 한쪽으로 밀고 (반 파) S 자로 민다 (한 파)
    X x = xs[n % paths.size()];
    const double size = 0.15 + 0.6 * static_cast<double>(n) / kSeeds;
    for (std::size_t k = 0; k < joints; ++k) {
      const double a = std::normal_distribution<double>(0.0, size)(rng), b = std::normal_distribution<double>(0.0, size / 2.0)(rng);
      for (std::size_t i = 0; i < kControls; ++i) {
        const double s = 3.14159265358979 * static_cast<double>(i + 1) / (kControls + 1);
        x[joints * i + k] = std::clamp(x[joints * i + k] + a * std::sin(s) + b * std::sin(2.0 * s), chain_->lower[k], chain_->upper[k]);
      }
    }
    x.back() = std::log(shortest_interval(problem, x));
    xs.push_back(std::move(x));
  }

  const auto model = request.scene->collision_model();
#ifdef SRF_ENGINE_HAS_OPENCL
  if (!backend_ && options_.device != "cpu") {
    std::string log;
    backend_ = trajopt::make_opencl_backend(options_.device, joints, log);
    if (!backend_ && !log.empty()) std::fprintf(stderr, "[trajopt] no GPU can be used, using the cpu: %s\n", log.c_str());
  }
#endif
  if (!backend_) backend_ = trajopt::make_cpu_backend();
  const auto seeds = xs;
  try {
    backend_->load(model), optimize(*backend_, problem, xs, deadline);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[trajopt] %s failed, using the cpu: %s\n", backend_->name().c_str(), error.what());
    backend_ = trajopt::make_cpu_backend(), xs = seeds;
    backend_->load(model), optimize(*backend_, problem, xs, deadline);
  }

  // 빠른 것부터 내보낼 점 그대로 검사한다
  std::vector<std::pair<double, std::size_t>> order;
  for (std::size_t n = 0; n < xs.size(); ++n) order.emplace_back(shortest_interval(problem, xs[n]) * kSegments, n);
  std::sort(order.begin(), order.end());
  std::string why;
  for (const auto& [duration, n] : order) {
    const auto c = controls(problem, xs[n]);
    Trajectory out;
    why.clear();
    for (int i = 0; why.empty(); ++i) {
      TrajectoryPoint point;
      point.time = std::min(i * request.sample_time, duration);
      point.position = point.time < duration ? at(c, point.time / duration * kSegments) : request.goal;
      if (!out.points.empty()) why = first_invalid(out.points.back().position, point.position, check);
      out.points.push_back(point), out.tcp_path.push_back(chain_->tcp(point.position));
      if (point.time >= duration) break;
    }
    if (!why.empty()) continue;
    out.duration = duration;
    out.note = std::string(srf_engine::i18n::english("srf-manipulation.planner.trajopt")) + " (" + backend_->name() + ", seeds " + std::to_string(n) + ")";
    result.trajectory = std::move(out);
    result.success = result.checked = true;
    result.error.clear();
    return result;
  }
  if (!result.success) result.error = std::string(srf_engine::i18n::english("srf-manipulation.planner.no_way")) + ": " + (options_.rrt_seed ? result.error : srf_engine::i18n::english("srf-manipulation.planner.on_the_fastest") + (": " + why));
  return result;
}

}  // namespace srf_manipulation
