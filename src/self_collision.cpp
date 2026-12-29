#include "srf_manipulation/self_collision.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace srf_manipulation {

namespace {
constexpr double kCell = 0.004;  // RobotBody 의 칸
constexpr double kStep = 0.02;
constexpr double kApart = 0.02;  // m: 겹친 쌍이 떨어질 때까지 서로 움직여도 되는 만큼. 메시는 진짜보다 몇 mm 두껍다
constexpr double kTurned = 0.2;  // rad: 서로 돌아도 되는 만큼. 두 원점을 잇는 축으로 돌면 원점은 안 움직인다
}  // namespace

SelfCollision::SelfCollision(const std::string& urdf, const std::string& srdf, const std::map<std::string, std::string>& packages, const SelfPadding& padding) {
  const auto robot = srf_engine::parse_urdf(urdf);
  std::vector<std::string> joints;
  for (const auto& joint : robot.joints)
    if (joint.movable()) joints.push_back(joint.name);
  std::string warnings;
  body_ = std::make_unique<const RobotBody>(robot, packages, srdf, joints, warnings, padding);
  if (!warnings.empty()) throw std::runtime_error("self collision: " + warnings);
  if (std::none_of(robot.links.begin(), robot.links.end(), [](const auto& link) { return !link.collisions.empty(); })) throw std::runtime_error("self collision: the URDF has no collision shapes");
}

SelfCollision::Watch::Watch(const SelfCollision& body, const Pose& start) : body_(body) {
  const auto placed = body_.body_->place({}, body_.body_->values(start));
  for (const auto& pair : body_.body_->self_contacts(placed, true)) {
    const double gap = body_.body_->gap(placed, pair);
    near_[pair] = {gap - kCell, gap > 0.0 ? std::nullopt : std::optional(between(placed, pair))};
  }
}

SelfCollision::Watch::Between SelfCollision::Watch::between(const std::vector<RobotBody::Matrix>& placed, const std::pair<std::size_t, std::size_t>& pair) {
  const auto &a = placed[pair.first], &b = placed[pair.second];
  const double d[3] = {b[3] - a[3], b[7] - a[7], b[11] - a[11]};
  Between out{};
  for (std::size_t i = 0; i < 3; ++i) {
    out[i] = a[i] * d[0] + a[4 + i] * d[1] + a[8 + i] * d[2];
    out[3 + i] = -(b[i] * d[0] + b[4 + i] * d[1] + b[8 + i] * d[2]);
    for (std::size_t k = 0; k < 3; ++k) out[6 + 3 * i + k] = a[i] * b[k] + a[4 + i] * b[4 + k] + a[8 + i] * b[8 + k];
  }
  return out;
}

std::string SelfCollision::Watch::step(const Pose& pose) {
  const auto& body = *body_.body_;
  const auto placed = body.place({}, body.values(pose));
  std::map<std::pair<std::size_t, std::size_t>, Near> near;  // 떨어진 쌍은 빠진다: 다시 다가오면 막는다
  for (const auto& pair : body.self_contacts(placed, true)) {
    const double gap = body.gap(placed, pair);
    const auto known = near_.find(pair);
    if (known == near_.end() || gap < known->second.least - 1e-9) return body.link_name(pair.first) + " and " + body.link_name(pair.second) + (gap > 0.0 ? " come within " + std::to_string(std::lround(gap * 1000)) + " mm" : " would touch");
    std::optional<Between> touched;
    if (gap <= 0.0) {
      const auto at = between(placed, pair);
      touched = known->second.touched.value_or(at);
      const auto went = [&](std::size_t i) { return std::hypot(at[i] - (*touched)[i], at[i + 1] - (*touched)[i + 1], at[i + 2] - (*touched)[i + 2]); };
      const double turned = std::acos(std::clamp((std::inner_product(at.begin() + 6, at.end(), touched->begin() + 6, 0.0) - 1.0) / 2.0, -1.0, 1.0));
      if (std::max(went(0), went(3)) > kApart || turned > kTurned) return body.link_name(pair.first) + " and " + body.link_name(pair.second) + " touch and do not come apart on this way";
    }
    near[pair] = {std::max(known->second.least, gap - kCell), touched};
  }
  near_ = std::move(near);
  return {};
}

std::string SelfCollision::along(Watch& watch, const Pose& from, const Pose& to) {
  double most = 0.0;
  for (const auto& [name, value] : to)
    if (const auto at = from.find(name); at != from.end()) most = std::max(most, std::abs(value - at->second));
  if (!std::isfinite(most) || most > 100.0) return "a joint has no usable value";
  const int steps = std::max(1, static_cast<int>(std::ceil(most / kStep)));
  Pose pose = from;
  for (int i = 1; i <= steps; ++i) {
    for (const auto& [name, value] : to) {
      const auto at = from.find(name);
      pose[name] = at == from.end() ? value : at->second + (value - at->second) * i / steps;
    }
    if (auto why = watch.step(pose); !why.empty()) return why;
  }
  return {};
}

}  // namespace srf_manipulation
