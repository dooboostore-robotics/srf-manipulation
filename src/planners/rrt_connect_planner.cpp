#include "srf_manipulation/planners/rrt_connect_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include "srf_engine/util/i18n/text.hpp"

namespace srf_manipulation {
namespace {

using Q = Joints;
constexpr double kStep = 0.3;  // 나무가 한 번에 뻗는 만큼 (가장 많이 도는 관절, rad)
constexpr int kShortcuts = 150;

struct Tree {
  std::vector<Q> nodes;
  std::vector<int> parent;
  [[nodiscard]] int nearest(const Q& q) const {
    int best = 0;
    double least = 1e18;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
      double d = 0.0;
      for (std::size_t k = 0; k < q.size(); ++k) d += (nodes[i][k] - q[k]) * (nodes[i][k] - q[k]);
      if (d < least) least = d, best = static_cast<int>(i);
    }
    return best;
  }
  [[nodiscard]] std::vector<Q> to_root(int i) const {
    std::vector<Q> out;
    for (; i >= 0; i = parent[static_cast<std::size_t>(i)]) out.push_back(nodes[static_cast<std::size_t>(i)]);
    return out;
  }
};

Q towards(const Q& a, const Q& b, double t) {
  Q q(a.size());
  for (std::size_t k = 0; k < q.size(); ++k) q[k] = a[k] + (b[k] - a[k]) * t;
  return q;
}

}  // namespace

PlanningResult RRTConnectPlanner::plan(const PlanningRequest& request) {
  PlanningResult result;
  if (chain_ == nullptr || !request.why_invalid) {
    result.error = chain_ == nullptr ? std::string(srf_engine::i18n::english("srf-manipulation.ik.no_urdf_chain")) : std::string(srf_engine::i18n::english("srf-manipulation.planner.rrt_needs")) + " (read_esdf_world)";
    return result;
  }
  const auto& check = request.why_invalid;
  if (const auto why = check(request.start); !why.empty()) return result.error = srf_engine::i18n::english("srf-manipulation.planner.at_the_start") + (": " + why), result;
  if (const auto why = check(request.goal); !why.empty()) return result.error = srf_engine::i18n::english("srf-manipulation.planner.at_the_goal") + (": " + why), result;

  std::vector<Q> path;
  if (first_invalid(request.start, request.goal, check).empty()) {
    path = {request.start, request.goal};
  } else {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(request.allowed_planning_time);
    std::mt19937 rng(1);
    std::array<Tree, 2> trees{Tree{{request.start}, {-1}}, Tree{{request.goal}, {-1}}};
    // 한 걸음 뻗는다. 닿은 마디 (막혔으면 -1), reached: to 에 왔다
    const auto extend = [&](Tree& tree, int from, const Q& to, bool& reached) {
      const Q a = tree.nodes[static_cast<std::size_t>(from)];
      double far = 0.0;
      for (std::size_t k = 0; k < a.size(); ++k) far = std::max(far, std::abs(to[k] - a[k]));
      reached = far <= kStep;
      const Q b = reached ? to : towards(a, to, kStep / far);
      if (!first_invalid(a, b, check).empty()) return reached = false, -1;
      tree.nodes.push_back(b), tree.parent.push_back(from);
      return static_cast<int>(tree.nodes.size()) - 1;
    };
    for (std::size_t turn = 0; path.empty(); turn = 1 - turn) {
      if (std::chrono::steady_clock::now() > deadline) return result.error = std::string(srf_engine::i18n::english("srf-manipulation.planner.no_way_in_time")) + " (allowed_planning_time): " + srf_engine::i18n::english("srf-manipulation.planner.straight_on") + ": " + first_invalid(request.start, request.goal, check), result;
      Q random(request.start.size());
      for (std::size_t k = 0; k < random.size(); ++k) random[k] = std::uniform_real_distribution<double>(chain_->lower[k], chain_->upper[k])(rng);
      bool reached = false;
      const int grown = extend(trees[turn], trees[turn].nearest(random), random, reached);
      if (grown < 0) continue;
      auto& other = trees[1 - turn];
      const Q meet = trees[turn].nodes[static_cast<std::size_t>(grown)];
      int at = other.nearest(meet);
      for (reached = false; at >= 0 && !reached;) at = extend(other, at, meet, reached);
      if (!reached) continue;
      path = trees[0].to_root(turn == 0 ? grown : at);
      std::reverse(path.begin(), path.end());
      const auto rest = trees[1].to_root(turn == 0 ? at : grown);
      path.insert(path.end(), rest.begin() + 1, rest.end());
    }
    for (int i = 0; i < kShortcuts && path.size() > 2; ++i) {  // 두 자리를 골라 곧게 이을 수 있으면 사이를 뺀다
      const auto pick = [&] { return std::uniform_real_distribution<double>(0.0, static_cast<double>(path.size() - 1))(rng); };
      double a = pick(), b = pick();
      if (a > b) std::swap(a, b);
      const auto ia = static_cast<std::size_t>(a), ib = static_cast<std::size_t>(b);
      if (ia == ib) continue;
      const Q qa = towards(path[ia], path[ia + 1], a - static_cast<double>(ia)), qb = towards(path[ib], path[std::min(ib + 1, path.size() - 1)], b - static_cast<double>(ib));
      if (!first_invalid(qa, qb, check).empty()) continue;
      std::vector<Q> next(path.begin(), path.begin() + static_cast<std::ptrdiff_t>(ia) + 1);
      next.push_back(qa), next.push_back(qb);
      next.insert(next.end(), path.begin() + static_cast<std::ptrdiff_t>(ib) + 1, path.end());
      path = std::move(next);
    }
  }

  // shortcut: 꺾이는 곳마다 멈춘다 (모서리를 둥글리면 검사한 길에서 벗어난다), 느리다고 느껴지면 둥글린 길을 다시 검사하는 시간 맞추기로
  result.success = result.checked = true;
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    auto leg = request;
    leg.start = path[i], leg.goal = path[i + 1];
    auto part = run(leg, false);
    if (!part.success) return part;
    auto& whole = result.trajectory;
    if (part.trajectory.duration <= 0.0 && !whole.points.empty()) continue;
    for (std::size_t k = whole.points.empty() ? 0 : 1; k < part.trajectory.points.size(); ++k) {
      auto point = part.trajectory.points[k];
      point.time += whole.duration;
      whole.points.push_back(point), whole.tcp_path.push_back(part.trajectory.tcp_path[k]);
    }
    whole.duration += part.trajectory.duration;
  }
  return result;
}

}  // namespace srf_manipulation
