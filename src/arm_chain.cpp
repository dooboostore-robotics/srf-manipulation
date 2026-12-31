#include "srf_manipulation/arm_chain.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <set>

#include "srf_engine/math.hpp"
#include "srf_engine/util/i18n/text.hpp"

namespace srf_manipulation {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kPitchWeight = 0.20;  // 1 rad 자세오차를 0.20 m 위치오차와 같은 무게로 본다.

srf_engine::msgs::Transform make_transform(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) {
  return {{xyz[0], xyz[1], xyz[2]}, srf_engine::math::from_rpy(rpy[0], rpy[1], rpy[2])};
}

double clamp_joint(double value, double lower, double upper) {
  if (!std::isfinite(value)) {
    return 0.0;
  }
  return std::clamp(value, lower, upper);
}

std::array<double, 4> clamp_joints(const std::array<double, 4>& q, const Joints& lower, const Joints& upper) {
  std::array<double, 4> out{};
  for (std::size_t i = 0; i < q.size(); ++i) {
    out[i] = clamp_joint(q[i], lower[i], upper[i]);
  }
  return out;
}

bool solve4(std::array<std::array<double, 4>, 4> a, std::array<double, 4> b, std::array<double, 4>& x) {
  for (std::size_t col = 0; col < 4; ++col) {
    std::size_t pivot = col;
    for (std::size_t row = col + 1; row < 4; ++row) {
      if (std::abs(a[row][col]) > std::abs(a[pivot][col])) {
        pivot = row;
      }
    }
    if (std::abs(a[pivot][col]) < 1e-14) {
      return false;
    }
    if (pivot != col) {
      std::swap(a[pivot], a[col]);
      std::swap(b[pivot], b[col]);
    }
    for (std::size_t row = col + 1; row < 4; ++row) {
      const double factor = a[row][col] / a[col][col];
      if (factor == 0.0) {
        continue;
      }
      for (std::size_t k = col; k < 4; ++k) {
        a[row][k] -= factor * a[col][k];
      }
      b[row] -= factor * b[col];
    }
  }
  for (int row = 3; row >= 0; --row) {
    double value = b[static_cast<std::size_t>(row)];
    for (std::size_t col = static_cast<std::size_t>(row) + 1; col < 4; ++col) {
      value -= a[static_cast<std::size_t>(row)][col] * x[col];
    }
    x[static_cast<std::size_t>(row)] = value / a[static_cast<std::size_t>(row)][static_cast<std::size_t>(row)];
  }
  return true;
}

struct IkEvaluation {
  srf_engine::msgs::Vector3 position{};
  double pitch = 0.0;
  double yaw = 0.0;
};

double weighted_cost(const IkEvaluation& current, const srf_engine::msgs::Vector3& target, double desired_pitch) {
  const double dx = target.x - current.position.x;
  const double dy = target.y - current.position.y;
  const double dz = target.z - current.position.z;
  const double dp = (desired_pitch - current.pitch) * kPitchWeight;
  return dx * dx + dy * dy + dz * dz + dp * dp;
}

double joint_distance(const std::array<double, 4>& a, const std::array<double, 4>& b) {
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    sum += (a[i] - b[i]) * (a[i] - b[i]);
  }
  return std::sqrt(sum);
}

// s(t) trapezoid. 거리 1을 이동한다. 반환값은 0..1.
double trapezoid_progress(double t, double duration, double distance, double speed, double accel) {
  if (duration <= 0.0 || distance <= 0.0) {
    return 1.0;
  }
  t = std::clamp(t, 0.0, duration);
  const double t_accel = speed / accel;
  if (2.0 * t_accel >= duration) {
    // 삼각 프로파일
    const double half = duration / 2.0;
    const double peak_speed = distance / half;
    const double a = peak_speed / half;
    if (t <= half) {
      return std::min(1.0, 0.5 * a * t * t / distance);
    }
    const double remaining = duration - t;
    return std::min(1.0, 1.0 - 0.5 * a * remaining * remaining / distance);
  }
  const double d_accel = 0.5 * speed * t_accel;
  const double d_decel = d_accel;
  const double d_cruise = std::max(0.0, distance - d_accel - d_decel);
  const double t_cruise = d_cruise / speed;
  double travelled = 0.0;
  if (t <= t_accel) {
    travelled = 0.5 * accel * t * t;
  } else if (t <= t_accel + t_cruise) {
    travelled = d_accel + speed * (t - t_accel);
  } else {
    const double td = t - t_accel - t_cruise;
    travelled = d_accel + d_cruise + speed * td - 0.5 * accel * td * td;
  }
  return std::clamp(travelled / distance, 0.0, 1.0);
}

double profile_duration(double distance, double speed, double accel) {
  if (distance <= 0.0) {
    return 0.0;
  }
  const double v = std::max(1e-6, speed);
  const double a = std::max(1e-6, accel);
  if (distance * a <= v * v) {
    return 2.0 * std::sqrt(distance / a);
  }
  return distance / v + v / a;
}

Joints interpolate_joints(const Joints& a, const Joints& b, double ratio) {
  Joints out(a.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = a[i] + (b[i] - a[i]) * ratio;
  }
  return out;
}

void fill_tcp_path(const ArmChain& chain, Trajectory& trajectory) {
  trajectory.tcp_path.clear();
  trajectory.tcp_path.reserve(trajectory.points.size());
  for (const auto& point : trajectory.points) {
    trajectory.tcp_path.push_back(chain.tcp(point.position));
  }
}

double max_joint_velocity(const std::vector<TrajectoryPoint>& points) {
  double maximum = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    const double dt = points[i].time - points[i - 1].time;
    if (dt <= 1e-9) {
      continue;
    }
    for (std::size_t j = 0; j < points[i].position.size(); ++j) {
      maximum = std::max(maximum, std::abs(points[i].position[j] - points[i - 1].position[j]) / dt);
    }
  }
  return maximum;
}

double max_joint_acceleration(const std::vector<TrajectoryPoint>& points) {
  double maximum = 0.0;
  for (std::size_t i = 2; i < points.size(); ++i) {
    const double dt1 = points[i - 1].time - points[i - 2].time;
    const double dt2 = points[i].time - points[i - 1].time;
    const double dt = 0.5 * (dt1 + dt2);
    if (dt <= 1e-9) {
      continue;
    }
    for (std::size_t j = 0; j < points[i].position.size(); ++j) {
      const double v1 = (points[i - 1].position[j] - points[i - 2].position[j]) / dt1;
      const double v2 = (points[i].position[j] - points[i - 1].position[j]) / dt2;
      maximum = std::max(maximum, std::abs(v2 - v1) / dt);
    }
  }
  return maximum;
}

bool plan_joint(const ArmChain& chain, const Joints& start, const Joints& goal,
                const PlanOptions& options, Trajectory& trajectory, std::string& error) {
  double max_delta = 0.0;
  for (std::size_t i = 0; i < start.size(); ++i) {
    max_delta = std::max(max_delta, std::abs(goal[i] - start[i]));
  }
  const double sample_time = std::max(0.01, options.sample_time);
  trajectory.cartesian = false;
  trajectory.fallback = false;
  if (max_delta < 1e-6) {
    trajectory.points.clear();
    trajectory.points.push_back(TrajectoryPoint{start, 0.0});
    trajectory.duration = 0.0;
    fill_tcp_path(chain, trajectory);
    return true;
  }
  double duration = profile_duration(max_delta, options.max_joint_speed, options.max_joint_accel);
  duration = std::max(duration, sample_time);
  const int steps = std::max(1, static_cast<int>(std::ceil(duration / sample_time)));
  trajectory.points.clear();
  trajectory.points.reserve(static_cast<std::size_t>(steps) + 1);
  for (int step = 0; step <= steps; ++step) {
    const double time = duration * static_cast<double>(step) / static_cast<double>(steps);
    const double ratio = trapezoid_progress(time, duration, max_delta, options.max_joint_speed,
                                            options.max_joint_accel);
    trajectory.points.push_back(TrajectoryPoint{interpolate_joints(start, goal, ratio), time});
  }
  trajectory.points.back().position = goal;
  trajectory.points.back().time = duration;
  trajectory.duration = duration;
  fill_tcp_path(chain, trajectory);
  if (max_joint_velocity(trajectory.points) > options.max_joint_speed * 1.08) {
    error = srf_engine::i18n::english("srf-manipulation.ik.joint_space_speed");
    return false;
  }
  return true;
}

// 두 방향 사이의 각 [rad]
double angle_between(const srf_engine::msgs::Quaternion& a, const srf_engine::msgs::Quaternion& b) {
  return 2.0 * std::acos(std::min(1.0, std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)));
}

bool plan_cartesian(const ArmChain& chain, const Joints& start, const Joints& goal, const PlanOptions& options,
                    Trajectory& trajectory, std::string& error) {
  const bool four = start.size() == 4;
  const srf_engine::msgs::Transform start_tip = chain.fk(start), goal_tip = chain.fk(goal);
  const srf_engine::msgs::Vector3 &start_tcp = start_tip.translation, &goal_tcp = goal_tip.translation;
  const double start_pitch = chain.pitch_down(start), goal_pitch = chain.pitch_down(goal);
  const double dx = goal_tcp.x - start_tcp.x;
  const double dy = goal_tcp.y - start_tcp.y;
  const double dz = goal_tcp.z - start_tcp.z;
  const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
  const double pitch_delta = four ? std::abs(goal_pitch - start_pitch) : angle_between(start_tip.rotation, goal_tip.rotation);
  const double sample_time = std::max(0.01, options.sample_time);
  if (distance < 1e-6 && pitch_delta < 1e-6) {
    return plan_joint(chain, start, goal, options, trajectory, error);
  }
  const double effective_distance = distance + 0.15 * pitch_delta;
  double speed = std::max(0.005, options.cartesian_speed);
  double accel = std::max(0.01, options.cartesian_accel);
  trajectory.points.clear();
  trajectory.cartesian = true;
  trajectory.fallback = false;
  trajectory.note.clear();
  Joints seed = start;
  for (int retry = 0; retry < 6; ++retry) {
    double duration = std::max(profile_duration(effective_distance, speed, accel), sample_time);
    const int steps = std::max(1, static_cast<int>(std::ceil(duration / sample_time)));
    constexpr int kMaxCartesianSteps = 4000;  // 0.05s 샘플 기준 200초. 넘으면 joint-space fallback.
    if (steps > kMaxCartesianSteps) {
      error = std::string(srf_engine::i18n::english("srf-manipulation.ik.cartesian_too_long")) + " (" + std::to_string(steps) + " steps)";
      trajectory.note = error;
      trajectory.points.clear();
      return false;
    }
    std::vector<TrajectoryPoint> points;
    points.reserve(static_cast<std::size_t>(steps) + 1);
    seed = start;
    for (int step = 0; step <= steps; ++step) {
      const double time = duration * static_cast<double>(step) / static_cast<double>(steps);
      const double ratio = trapezoid_progress(time, duration, effective_distance, speed, accel);
      srf_engine::msgs::Vector3 target{start_tcp.x + ratio * dx, start_tcp.y + ratio * dy, start_tcp.z + ratio * dz};
      const double pitch = start_pitch + ratio * (goal_pitch - start_pitch);
      Joints solution;
      std::string ik_error;
      // 경로 샘플은 이전 해(seed) 근처의 해면 충분하다. fast=false로 두면
      // 도달 불가능한 경로에서 모든 seed×iteration을 매 스텝 반복해 수 분씩
      // 블록될 수 있다. fast=true로 실패를 빨리 감지하고 joint-space로 대체한다.
      // 관절이 남는 팔은 같은 자세에 답이 여럿이라, 시작과 목표를 관절로 곧게 이은 자리에서 푼다: 끝이 목표의 관절값에 이어진다
      const bool solved = four ? chain.ik(target, pitch, seed, solution, ik_error, true)
                               : chain.ik({target, srf_engine::math::slerp(start_tip.rotation, goal_tip.rotation, ratio)},
                                          interpolate_joints(start, goal, ratio), solution, ik_error, true);
      if (!solved) {
        std::string message = std::string(srf_engine::i18n::english("srf-manipulation.ik.cartesian_ik_failed")) + " (t=" + std::to_string(time) + "s): " + ik_error;
        error = message;
        trajectory.note = message;
        trajectory.points.clear();
        return false;
      }
      seed = solution;
      if (step == steps) {
        solution = goal;
      }
      points.push_back(TrajectoryPoint{solution, time});
    }
    points.back().position = goal;
    points.back().time = duration;
    const double velocity = max_joint_velocity(points);
    const double acceleration = max_joint_acceleration(points);
    if (velocity > options.max_joint_speed * 1.05 || acceleration > options.max_joint_accel * 1.25) {
      const double scale = std::max(velocity / (options.max_joint_speed * 1.02),
                                    std::sqrt(acceleration / (options.max_joint_accel * 1.15)));
      // 시간만 늘리면 프로파일 속도는 그대로다. 속도/가속도 자체를 낮춰 다시 샘플링한다.
      const double factor = std::max(1.05, scale);
      speed /= factor;
      accel /= factor * factor;
      continue;
    }
    trajectory.points = std::move(points);
    trajectory.duration = duration;
    fill_tcp_path(chain, trajectory);
    return true;
  }
  error = srf_engine::i18n::english("srf-manipulation.ik.cartesian_limits");
  trajectory.points.clear();
  return false;
}

}  // namespace

std::optional<ArmChain> ArmChain::from_urdf(const srf_engine::UrdfRobot& robot, const std::string& base_link,
                                            const std::string& tip_link,
                                            const std::vector<std::string>& joint_names,
                                            std::string& error) {
  if (joint_names.empty()) {
    error = "joint_names is empty";
    return std::nullopt;
  }
  if (robot.find_link(base_link) == nullptr) {
    error = srf_engine::i18n::english("srf-manipulation.ik.no_base_link") + (": " + base_link);
    return std::nullopt;
  }
  if (robot.find_link(tip_link) == nullptr) {
    error = srf_engine::i18n::english("srf-manipulation.ik.no_tip_link") + (": " + tip_link);
    return std::nullopt;
  }
  std::map<std::string, const srf_engine::UrdfJoint*> parent_joint;
  for (const auto& joint : robot.joints) {
    parent_joint[joint.child] = &joint;
  }
  std::vector<const srf_engine::UrdfJoint*> reversed;
  std::set<std::string> visited;
  std::string current = tip_link;
  while (current != base_link) {
    const auto found = parent_joint.find(current);
    if (found == parent_joint.end()) {
      error = srf_engine::i18n::english("srf-manipulation.ik.no_chain_between") + (": " + tip_link) + " → " + base_link;
      return std::nullopt;
    }
    if (!visited.insert(current).second) {
      error = srf_engine::i18n::english("srf-manipulation.ik.chain_in_a_circle");
      return std::nullopt;
    }
    reversed.push_back(found->second);
    current = found->second->parent;
  }
  if (reversed.empty()) {
    error = srf_engine::i18n::english("srf-manipulation.ik.same_links");
    return std::nullopt;
  }
  std::reverse(reversed.begin(), reversed.end());

  ArmChain chain;
  chain.base_link = base_link;
  chain.tip_link = tip_link;
  chain.joint_names = joint_names;
  if (joint_names.size() != 4) chain.lower.assign(joint_names.size(), 0.0), chain.upper.assign(joint_names.size(), 0.0);
  std::vector<bool> seen(joint_names.size()), limit_seen(joint_names.size());
  bool before_first_movable = true;
  srf_engine::msgs::Transform running{};
  for (const srf_engine::UrdfJoint* joint : reversed) {
    ArmChainSegment segment;
    segment.joint = joint->name;
    segment.child_link = joint->child;
    segment.type = joint->type;
    segment.origin = make_transform(joint->xyz, joint->rpy);
    segment.axis = {joint->axis[0], joint->axis[1], joint->axis[2]};
    segment.movable = joint->movable();
    if (joint->type == "prismatic") {
      segment.prismatic = true;
    }
    if (segment.movable) {
      const auto found = std::find(joint_names.begin(), joint_names.end(), joint->name);
      if (found == joint_names.end()) {
        error = srf_engine::i18n::english("srf-manipulation.ik.joint_not_in_settings") + (": " + joint->name);
        return std::nullopt;
      }
      const int index = static_cast<int>(std::distance(joint_names.begin(), found));
      if (seen[static_cast<std::size_t>(index)]) {
        error = srf_engine::i18n::english("srf-manipulation.ik.joint_twice") + (": " + joint->name);
        return std::nullopt;
      }
      seen[static_cast<std::size_t>(index)] = true;
      segment.joint_index = index;
      if (joint->has_limits) {
        chain.lower[static_cast<std::size_t>(index)] = joint->lower;
        chain.upper[static_cast<std::size_t>(index)] = joint->upper;
        limit_seen[static_cast<std::size_t>(index)] = true;
      } else if (joint->type == "continuous") {
        chain.lower[static_cast<std::size_t>(index)] = -kPi;
        chain.upper[static_cast<std::size_t>(index)] = kPi;
      }
      if (before_first_movable) {
        chain.base_to_proximal = running;
        chain.proximal_joint_origin = segment.origin;
        before_first_movable = false;
      }
    } else {
      running = srf_engine::math::compose(running, segment.origin);
    }
    chain.segments.push_back(std::move(segment));
  }
  for (std::size_t i = 0; i < seen.size(); ++i) {
    if (!seen[i]) {
      error = srf_engine::i18n::english("srf-manipulation.ik.joint_not_in_chain") + (": " + joint_names[i]);
      return std::nullopt;
    }
    if (!limit_seen[i] && (chain.lower[i] == chain.upper[i])) {
      error = srf_engine::i18n::english("srf-manipulation.ik.no_joint_limits") + (": " + joint_names[i]);
      return std::nullopt;
    }
  }
  return chain;
}

srf_engine::msgs::Transform ArmChain::fk(const Joints& q) const {
  srf_engine::msgs::Transform transform{};
  for (const auto& segment : segments) {
    transform = srf_engine::math::compose(transform, segment.origin);
    if (segment.movable) {
      const double value = q[static_cast<std::size_t>(segment.joint_index)];
      if (segment.prismatic) {
        transform = srf_engine::math::compose(
            transform, srf_engine::msgs::Transform{{segment.axis.x * value, segment.axis.y * value, segment.axis.z * value},
                                       {}});
      } else {
        transform = srf_engine::math::compose(
            transform, srf_engine::msgs::Transform{{}, srf_engine::math::from_axis_angle(segment.axis, value)});
      }
    }
  }
  return transform;
}

std::vector<std::pair<std::string, srf_engine::msgs::Transform>> ArmChain::link_transforms(
    const Joints& q) const {
  std::vector<std::pair<std::string, srf_engine::msgs::Transform>> out;
  srf_engine::msgs::Transform transform{};
  for (const auto& segment : segments) {
    transform = srf_engine::math::compose(transform, segment.origin);
    if (segment.movable) {
      const double value = q[static_cast<std::size_t>(segment.joint_index)];
      if (segment.prismatic) {
        transform = srf_engine::math::compose(
            transform, srf_engine::msgs::Transform{{segment.axis.x * value, segment.axis.y * value, segment.axis.z * value},
                                       {}});
      } else {
        transform = srf_engine::math::compose(
            transform, srf_engine::msgs::Transform{{}, srf_engine::math::from_axis_angle(segment.axis, value)});
      }
    }
    out.emplace_back(segment.child_link, transform);
  }
  return out;
}

srf_engine::msgs::Vector3 ArmChain::tcp(const Joints& q) const { return fk(q).translation; }

double ArmChain::pitch_down(const Joints& q) const {
  const srf_engine::msgs::Vector3 axis = srf_engine::math::rotate(fk(q).rotation, {1.0, 0.0, 0.0});
  return -std::asin(std::clamp(axis.z, -1.0, 1.0));
}

double ArmChain::tool_yaw(const Joints& q) const {
  const srf_engine::msgs::Vector3 axis = srf_engine::math::rotate(fk(q).rotation, {1.0, 0.0, 0.0});
  return std::atan2(axis.y, axis.x);
}

namespace {

bool identity_rotation(const srf_engine::msgs::Quaternion& q) {
  return std::abs(q.x) < 1e-9 && std::abs(q.y) < 1e-9 && std::abs(q.z) < 1e-9 &&
         std::abs(q.w - 1.0) < 1e-9;
}

// z축 회전뿐인 쿼터니언이면 그 yaw (아니면 nullopt). joint1 원점이 돌아 있는 URDF (q1=0 이 뒤를 보게 한 팔) 용.
std::optional<double> yaw_only(const srf_engine::msgs::Quaternion& q) {
  if (std::abs(q.x) > 1e-9 || std::abs(q.y) > 1e-9) {
    return std::nullopt;
  }
  return 2.0 * std::atan2(q.z, q.w);
}

double wrap_angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// OpenMANIPULATOR-X 전용 폐형해.
// URDF(turtlebot3_manipulation)의 기하가 확인될 때만 적용하고, 아니면 -1(수치 IK 폴백).
//   q1: base z축 yaw, q2/q3/q4: y축 pitch. pitch_down = q2+q3+q4.
//   q2는 (x,z) 오프셋이 있는 링크, q3/q4는 x축 방향 링크.
// 반환: 1=해 찾음, 0=적용됐지만 해 없음, -1=이 체인에 해당 없음.
int analytic_ik(const ArmChain& chain, const srf_engine::msgs::Vector3& target, double desired_pitch,
                const std::array<double, 4>& seed, bool fast, std::array<double, 4>& solution,
                std::string& error) {
  (void)fast;  // 후보가 2개뿐이라 항상 둘 다 비교한다.
  if (chain.base_link != "base_link" || chain.tip_link != "end_effector_link" ||
      chain.joint_names.size() != 4 || chain.joint_names[0] != "joint1" ||
      chain.joint_names[3] != "joint4" || chain.segments.size() != 6) {
    return -1;
  }
  // segments: [0] base_fixed, [1..4] joint1..joint4, [5] end_effector_joint.
  //   joint1 원점만 z축으로 돌아 있어도 된다 (q1 = 0 이 그 yaw 를 본다).
  for (std::size_t i = 0; i < 6; ++i) {
    if (i == 1 ? !yaw_only(chain.segments[i].origin.rotation)
               : !identity_rotation(chain.segments[i].origin.rotation)) {
      return -1;
    }
  }
  const auto zero_yaw = yaw_only(chain.proximal_joint_origin.rotation);
  if (!identity_rotation(chain.base_to_proximal.rotation) || !zero_yaw) {
    return -1;
  }
  for (std::size_t i = 1; i <= 4; ++i) {
    if (chain.segments[i].joint != chain.joint_names[i - 1] || !chain.segments[i].movable) {
      return -1;
    }
  }
  if (chain.segments[5].movable) {
    return -1;
  }
  const srf_engine::msgs::Vector3& a1 = chain.segments[1].axis;
  if (std::abs(a1.x) > 1e-9 || std::abs(a1.y) > 1e-9 || a1.z < 0.0) {
    return -1;
  }
  for (std::size_t i = 2; i <= 4; ++i) {
    const srf_engine::msgs::Vector3& axis = chain.segments[i].axis;
    if (std::abs(axis.x) > 1e-9 || std::abs(axis.z) > 1e-9 || axis.y < 0.0) {
      return -1;
    }
  }
  // q1 축(고정 링크 오프셋 + joint1 원점).
  const double q1x = chain.base_to_proximal.translation.x +
                     chain.proximal_joint_origin.translation.x;
  const double q1y = chain.base_to_proximal.translation.y +
                     chain.proximal_joint_origin.translation.y;
  // shoulder는 q1 축 위에 있어야 한다.
  if (std::abs(chain.segments[2].origin.translation.x) > 1e-9 ||
      std::abs(chain.segments[2].origin.translation.y) > 1e-9) {
    return -1;
  }
  // q3/q4/툴 링크는 x축 방향이어야 한다.
  if (std::abs(chain.segments[3].origin.translation.y) > 1e-9 ||
      std::abs(chain.segments[4].origin.translation.y) > 1e-9 ||
      std::abs(chain.segments[4].origin.translation.z) > 1e-9 ||
      std::abs(chain.segments[5].origin.translation.y) > 1e-9 ||
      std::abs(chain.segments[5].origin.translation.z) > 1e-9) {
    return -1;
  }
  const double q1z = chain.base_to_proximal.translation.z +
                     chain.proximal_joint_origin.translation.z;
  const double dx_target = target.x - q1x;
  const double dy_target = target.y - q1y;
  // 접근 방향(q1)은 두 가지다: radial>0(q1)과 radial<0(q1+π). 팔을 접으면
  // 베이스 뒤쪽도 q1을 돌리지 않고 닿을 수 있으므로 둘 다 시도한다.
  //   q1 은 joint1 원점 yaw (zero_yaw) 를 뺀 관절 값, 팔 방향 (base) 은 q1 + zero_yaw.
  const double q1_primary = wrap_angle(std::atan2(dy_target, dx_target) - *zero_yaw);
  const double q1_secondary =
      q1_primary > 0.0 ? q1_primary - kPi : q1_primary + kPi;
  const double l2 = std::hypot(chain.segments[3].origin.translation.x,
                               chain.segments[3].origin.translation.z);
  const double alpha2 = std::atan2(chain.segments[3].origin.translation.z,
                                   chain.segments[3].origin.translation.x);
  const double l3 = std::abs(chain.segments[4].origin.translation.x);
  const double l4 = std::abs(chain.segments[5].origin.translation.x);
  const double s = std::sin(desired_pitch);
  const double c = std::cos(desired_pitch);
  const double j2z = q1z + chain.segments[2].origin.translation.z;
  std::array<std::array<double, 4>, 4> candidates{};
  std::array<std::array<double, 4>, 4> clamped_candidates{};
  std::size_t count = 0;
  std::size_t clamped_count = 0;
  bool q1_inside = false;
  bool workspace_ok = false;
  double closest_excess = std::numeric_limits<double>::infinity();
  double closest_joint_excess = 0.0;
  int closest_joint = -1;
  double closest_value = 0.0;
  bool closest_upper = false;
  for (const double q1 : {q1_primary, q1_secondary}) {
    if (q1 < chain.lower[0] || q1 > chain.upper[0]) {
      continue;
    }
    q1_inside = true;
    const double radial =
        dx_target * std::cos(q1 + *zero_yaw) + dy_target * std::sin(q1 + *zero_yaw);
    // wrist(joint4) 위치 = TCP - L4 * tool_x. tool_x = (cos pitch, 0, -sin pitch).
    const double wrist_r = radial - l4 * c;
    const double wrist_z = target.z + l4 * s;
    const double dx = wrist_r;  // shoulder is on the q1 axis (radial 0)
    const double dz = wrist_z - j2z;
    const double distance2 = dx * dx + dz * dz;
    const double cos_delta = (distance2 - l2 * l2 - l3 * l3) / (2.0 * l2 * l3);
    if (std::abs(cos_delta) > 1.0) {
      continue;
    }
    workspace_ok = true;
    const double delta = std::acos(std::clamp(cos_delta, -1.0, 1.0));
    const double beta = std::atan2(dz, dx);
    for (const double d : {-delta, delta}) {
      // gamma = -q3 - alpha2 = d  →  q3 = -alpha2 - d
      const double q3 = -alpha2 - d;
      const double q2 = alpha2 - (beta - std::atan2(l3 * std::sin(d), l2 + l3 * std::cos(d)));
      const double q4 = desired_pitch - q2 - q3;
      const std::array<double, 4> candidate{q1, q2, q3, q4};
      bool inside = true;
      double total_excess = 0.0;
      double worst_excess = 0.0;
      int worst_joint = -1;
      bool worst_upper = false;
      for (std::size_t i = 0; i < 4; ++i) {
        double excess = 0.0;
        bool upper = false;
        if (candidate[i] > chain.upper[i]) {
          excess = candidate[i] - chain.upper[i];
          upper = true;
        } else if (candidate[i] < chain.lower[i]) {
          excess = chain.lower[i] - candidate[i];
        }
        if (excess > 0.0) {
          inside = false;
          total_excess += excess;
          if (excess > worst_excess) {
            worst_excess = excess;
            worst_joint = static_cast<int>(i);
            worst_upper = upper;
          }
        }
      }
      if (inside) {
        candidates[count++] = candidate;
      } else if (total_excess < closest_excess) {
        closest_excess = total_excess;
        closest_joint_excess = worst_excess;
        closest_joint = worst_joint;
        closest_value = candidate[static_cast<std::size_t>(worst_joint)];
        closest_upper = worst_upper;
      }
      // 관절한계를 1° 남짓 넘는 해는 한계로 스냅한다. 스냅 오차가
      // 위치 2 mm / 자세 0.57° 안일 때만 받는다. 그 이상 벗어나면 정직하게 실패.
      if (!inside && worst_excess <= 0.02) {
        std::array<double, 4> snapped = candidate;
        for (std::size_t i = 0; i < 4; ++i) {
          snapped[i] = std::clamp(snapped[i], chain.lower[i], chain.upper[i]);
        }
        clamped_candidates[clamped_count++] = snapped;
      }
    }
  }
  if (!q1_inside) {
    char message[160];
    std::snprintf(message, sizeof(message),
                  "%s (q1 %.1f°: %s: ±%.1f°)", srf_engine::i18n::english("srf-manipulation.ik.out_of_reach"),
                  q1_primary * 180.0 / kPi, srf_engine::i18n::english("srf-manipulation.ik.beyond_the_base"), chain.upper[0] * 180.0 / kPi);
    error = message;
    return 0;
  }
  if (!workspace_ok) {
    error = std::string(srf_engine::i18n::english("srf-manipulation.ik.out_of_reach")) + " (" + srf_engine::i18n::english("srf-manipulation.ik.outside_the_workspace") + ")";
    return 0;
  }
  if (count == 0 && clamped_count == 0) {
    char message[192];
    const double limit = closest_upper ? chain.upper[static_cast<std::size_t>(closest_joint)]
                                        : chain.lower[static_cast<std::size_t>(closest_joint)];
    std::snprintf(message, sizeof(message),
                  "%s (joint%d %.1f°: %s: %.1f° / %.1f°)", srf_engine::i18n::english("srf-manipulation.ik.out_of_reach"), closest_joint + 1,
                  closest_value * 180.0 / kPi, closest_upper ? srf_engine::i18n::english("srf-manipulation.ik.over_the_limit") : srf_engine::i18n::english("srf-manipulation.ik.under_the_limit"),
                  limit * 180.0 / kPi, closest_joint_excess * 180.0 / kPi);
    error = message;
    return 0;
  }
  const auto verify = [&](const std::array<double, 4>& candidate, double position_tolerance,
                          double pitch_tolerance) {
    const srf_engine::msgs::Transform tip = chain.fk(candidate);
    const double px = tip.translation.x - target.x;
    const double py = tip.translation.y - target.y;
    const double pz = tip.translation.z - target.z;
    const double position_error = std::sqrt(px * px + py * py + pz * pz);
    const double pitch_error = std::abs(chain.pitch_down(candidate) - desired_pitch);
    return position_error <= position_tolerance && pitch_error <= pitch_tolerance;
  };
  std::sort(candidates.begin(), candidates.begin() + static_cast<std::ptrdiff_t>(count),
            [&seed](const std::array<double, 4>& a, const std::array<double, 4>& b) {
              return joint_distance(a, seed) < joint_distance(b, seed);
            });
  for (std::size_t i = 0; i < count; ++i) {
    if (verify(candidates[i], 1e-4, 1e-3)) {
      solution = candidates[i];
      error.clear();
      return 1;
    }
  }
  // 한계에 딱 걸친 해: 스냅 후 오차가 DLS 시절 허용치 안이면 받는다.
  std::sort(clamped_candidates.begin(),
            clamped_candidates.begin() + static_cast<std::ptrdiff_t>(clamped_count),
            [&seed](const std::array<double, 4>& a, const std::array<double, 4>& b) {
              return joint_distance(a, seed) < joint_distance(b, seed);
            });
  for (std::size_t i = 0; i < clamped_count; ++i) {
    if (verify(clamped_candidates[i], 2e-3, 1e-2)) {
      solution = clamped_candidates[i];
      error.clear();
      return 1;
    }
  }
  if (count == 0) {
    char message[192];
    const double limit = closest_upper ? chain.upper[static_cast<std::size_t>(closest_joint)]
                                        : chain.lower[static_cast<std::size_t>(closest_joint)];
    std::snprintf(message, sizeof(message),
                  "%s (joint%d %.1f°: %s: %.1f° / %.1f°)", srf_engine::i18n::english("srf-manipulation.ik.out_of_reach"), closest_joint + 1,
                  closest_value * 180.0 / kPi, closest_upper ? srf_engine::i18n::english("srf-manipulation.ik.over_the_limit") : srf_engine::i18n::english("srf-manipulation.ik.under_the_limit"),
                  limit * 180.0 / kPi, closest_joint_excess * 180.0 / kPi);
    error = message;
    return 0;
  }
  error = std::string(srf_engine::i18n::english("srf-manipulation.ik.out_of_reach")) + " (analytic: " + srf_engine::i18n::english("srf-manipulation.ik.fk_differs") + ")";
  return 0;
}

}  // namespace

bool ArmChain::ik(const srf_engine::msgs::Vector3& target, double desired_pitch, const Joints& seed_joints,
                  Joints& solution, std::string& error, bool fast) const {
  if (!valid()) {
    error = srf_engine::i18n::english("srf-manipulation.ik.chain_not_ready");
    return false;
  }
  if (joint_names.size() != 4 || seed_joints.size() != 4) {
    error = "a position and a pitch are for an arm of 4 joints, this one has " + std::to_string(joint_names.size()) + ": give the pose of the tip";
    return false;
  }
  const std::array<double, 4> seed{seed_joints[0], seed_joints[1], seed_joints[2], seed_joints[3]};
  if (!std::isfinite(target.x) || !std::isfinite(target.y) || !std::isfinite(target.z) ||
      !std::isfinite(desired_pitch)) {
    error = srf_engine::i18n::english("srf-manipulation.ik.goal_not_finite");
    return false;
  }
  desired_pitch = std::clamp(desired_pitch, -1.5, 1.5);
  {
    std::array<double, 4> analytic_solution{};
    std::string analytic_error;
    const int analytic = analytic_ik(*this, target, desired_pitch, seed, fast, analytic_solution,
                                     analytic_error);
    if (analytic == 1) {
      solution = analytic_solution;
      error.clear();
      return true;
    }
    if (analytic == 0) {
      error = analytic_error;
      return false;
    }
  }

  // q1 초기 추정: link1 평면에서 목표 방향.
  const srf_engine::msgs::Vector3 in_proximal = srf_engine::math::apply(srf_engine::math::inverse(base_to_proximal), target);
  const double q1_guess = wrap_angle(
      std::atan2(in_proximal.y, in_proximal.x - proximal_joint_origin.translation.x) -
      yaw_only(proximal_joint_origin.rotation).value_or(0.0));

  const auto evaluate = [this](const std::array<double, 4>& q) {
    const srf_engine::msgs::Transform tip = fk(q);
    IkEvaluation result;
    result.position = tip.translation;
    const srf_engine::msgs::Vector3 axis = srf_engine::math::rotate(tip.rotation, {1.0, 0.0, 0.0});
    result.pitch = -std::asin(std::clamp(axis.z, -1.0, 1.0));
    result.yaw = std::atan2(axis.y, axis.x);
    return result;
  };

  std::vector<std::array<double, 4>> seeds;
  seeds.push_back(clamp_joints(seed, lower, upper));
  {
    auto q = seed;
    q[0] = q1_guess;
    seeds.push_back(clamp_joints(q, lower, upper));
  }
  seeds.push_back(clamp_joints({q1_guess, -1.9024, 1.3440, 0.9023}, lower, upper));
  seeds.push_back(clamp_joints({q1_guess, 0.0, 0.0, 0.0}, lower, upper));
  seeds.push_back(clamp_joints({q1_guess, -0.6, 0.8, 0.2}, lower, upper));
  seeds.push_back(clamp_joints({q1_guess, -1.2, 1.2, 0.4}, lower, upper));
  seeds.push_back(clamp_joints({q1_guess, 0.4, -0.4, 0.0}, lower, upper));
  seeds.push_back(clamp_joints({q1_guess, -2.2, 1.8, 1.2}, lower, upper));
  seeds.push_back(clamp_joints({q1_guess + 0.35, -1.2, 1.0, 0.5}, lower, upper));
  seeds.push_back(clamp_joints({q1_guess - 0.35, -1.2, 1.0, 0.5}, lower, upper));

  double best_score = std::numeric_limits<double>::infinity();
  std::array<double, 4> best{};
  double best_position_error = std::numeric_limits<double>::infinity();
  double best_pitch_error = std::numeric_limits<double>::infinity();
  bool found = false;

  for (const auto& start : seeds) {
    std::array<double, 4> q = start;
    IkEvaluation current = evaluate(q);
    double cost = weighted_cost(current, target, desired_pitch);
    for (int iteration = 0; iteration < 260; ++iteration) {
      const double dx = target.x - current.position.x;
      const double dy = target.y - current.position.y;
      const double dz = target.z - current.position.z;
      const double dp = desired_pitch - current.pitch;
      const double position_error = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (position_error < 3e-4 && std::abs(dp) < 3e-3) {
        break;
      }
      std::array<std::array<double, 4>, 4> jacobian{};
      constexpr double epsilon = 1e-6;
      for (std::size_t joint = 0; joint < 4; ++joint) {
        std::array<double, 4> perturbed = q;
        double delta = epsilon;
        if (perturbed[joint] + delta > upper[joint]) {
          delta = -epsilon;
        }
        perturbed[joint] += delta;
        const IkEvaluation moved = evaluate(perturbed);
        jacobian[0][joint] = (moved.position.x - current.position.x) / delta;
        jacobian[1][joint] = (moved.position.y - current.position.y) / delta;
        jacobian[2][joint] = (moved.position.z - current.position.z) / delta;
        jacobian[3][joint] = (moved.pitch - current.pitch) / delta * kPitchWeight;
      }
      std::array<double, 4> error_vector{dx, dy, dz, dp * kPitchWeight};
      // A = J^T J + lambda^2 I, b = J^T e
      std::array<std::array<double, 4>, 4> a{};
      std::array<double, 4> b{};
      for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t col = 0; col < 4; ++col) {
          double sum = 0.0;
          for (std::size_t k = 0; k < 4; ++k) {
            sum += jacobian[k][row] * jacobian[k][col];
          }
          a[row][col] = sum;
        }
        double sum = 0.0;
        for (std::size_t k = 0; k < 4; ++k) {
          sum += jacobian[k][row] * error_vector[k];
        }
        b[row] = sum;
      }
      const double lambda = 0.02;
      for (std::size_t i = 0; i < 4; ++i) {
        a[i][i] += lambda * lambda;
      }
      std::array<double, 4> delta_q{};
      if (!solve4(a, b, delta_q)) {
        break;
      }
      double max_step = 0.0;
      for (double value : delta_q) {
        max_step = std::max(max_step, std::abs(value));
      }
      if (max_step > 0.35) {
        for (double& value : delta_q) {
          value *= 0.35 / max_step;
        }
      }
      bool accepted = false;
      double scale = 1.0;
      for (int line = 0; line < 6; ++line) {
        std::array<double, 4> candidate = q;
        for (std::size_t i = 0; i < 4; ++i) {
          candidate[i] = clamp_joint(q[i] + scale * delta_q[i], lower[i], upper[i]);
        }
        const IkEvaluation moved = evaluate(candidate);
        const double moved_cost = weighted_cost(moved, target, desired_pitch);
        if (moved_cost < cost) {
          q = candidate;
          current = moved;
          cost = moved_cost;
          accepted = true;
          break;
        }
        scale *= 0.5;
      }
      if (!accepted) {
        break;
      }
    }
    const double dx = target.x - current.position.x;
    const double dy = target.y - current.position.y;
    const double dz = target.z - current.position.z;
    const double position_error = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double pitch_error = std::abs(desired_pitch - current.pitch);
    const bool converged = position_error < 8e-4 && pitch_error < 8e-3;
    if (converged) {
      // 같은 목표를 만족하는 해가 여러 개면 현재 seed에 가장 가까운 해를 고른다.
      // (팔꿈치 위/아래 해가 바뀌면 궤적에 작은 점프가 생긴다.)
      const double score = joint_distance(q, seed) + position_error * 50.0 + pitch_error * 5.0;
      if (!found || score < best_score) {
        found = true;
        best = q;
        best_score = score;
        best_position_error = position_error;
        best_pitch_error = pitch_error;
      }
      if (fast) {
        break;  // 드래그 preview: 첫 번째로 만족한 해를 바로 쓴다
      }
    } else {
      const double score = 10.0 + position_error / 0.001 + pitch_error / 0.01;
      if (!found && score < best_score) {
        best_score = score;
        best = q;
        best_position_error = position_error;
        best_pitch_error = pitch_error;
      }
    }
  }

  if (!found) {
    char message[160];
    std::snprintf(message, sizeof(message), "%s (pos err %.3f m, pitch err %.1f°)", srf_engine::i18n::english("srf-manipulation.ik.out_of_reach"),
                  best_position_error, best_pitch_error * 180.0 / kPi);
    error = message;
    return false;
  }
  solution = best;
  error.clear();
  (void)best_score;
  return true;
}

namespace {

using Vector = std::array<double, 3>;
constexpr double kTurnWeight = 0.3;     // 방향 1 rad 를 0.3 m 로 센다
constexpr double kPoseDamping = 0.02, kPoseStep = 0.25;
constexpr int kPoseSteps = 200, kPosePatience = 10;  // 1 % 도 못 가까워진 걸음 수
constexpr double kPoseNear = 2e-4, kTurnNear = 1e-3;  // m · rad: 여기까지 왔으면 닿았다
constexpr double kPoseExact = 1e-7;  // 여기까지는 계속 좁힌다. 곧은 길의 점마다 답이 들쭉날쭉하면 그것이 가속도로 보인다

Vector vector(const srf_engine::msgs::Vector3& v) { return {v.x, v.y, v.z}; }
Vector cross(const Vector& a, const Vector& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double dot(const Vector& a, const Vector& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// 축 x 각
Vector turn_of(srf_engine::msgs::Quaternion q) {
  if (q.w < 0.0) q = {-q.x, -q.y, -q.z, -q.w};
  const double sine = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  const double scale = sine < 1e-12 ? 2.0 : 2.0 * std::atan2(sine, q.w) / sine;
  return {q.x * scale, q.y * scale, q.z * scale};
}

// a 를 b 쪽으로 돌리는 가장 짧은 회전. 정반대면 a 에 수직인 아무 축
Vector turn_between(const Vector& a, const Vector& b) {
  Vector axis = cross(a, b);
  const double sine = std::sqrt(dot(axis, axis)), cosine = dot(a, b);
  if (sine < 1e-9) {
    if (cosine > 0.0) return {};
    axis = std::abs(a[0]) < 0.9 ? cross(a, {1.0, 0.0, 0.0}) : cross(a, {0.0, 1.0, 0.0});
    const double length = std::sqrt(dot(axis, axis));
    return {axis[0] / length * kPi, axis[1] / length * kPi, axis[2] / length * kPi};
  }
  const double scale = std::atan2(sine, cosine) / sine;
  return {axis[0] * scale, axis[1] * scale, axis[2] * scale};
}

using Six = std::array<double, 6>;
// a x = b, a 는 대칭이고 양수 (감쇠가 있다)
Six solve6(std::array<Six, 6> a, Six b) {
  for (std::size_t i = 0; i < 6; ++i)
    for (std::size_t r = i + 1; r < 6; ++r) {
      const double f = a[r][i] / a[i][i];
      for (std::size_t c = i; c < 6; ++c) a[r][c] -= f * a[i][c];
      b[r] -= f * b[i];
    }
  for (std::size_t i = 6; i-- > 0;) {
    for (std::size_t c = i + 1; c < 6; ++c) b[i] -= a[i][c] * b[c];
    b[i] /= a[i][i];
  }
  return b;
}

struct PoseTry {
  Joints q;
  bool reached = false;
  double error = std::numeric_limits<double>::infinity(), away = 0.0, turned = 0.0;
};

// 감쇠 최소 제곱: 한계에 걸린 관절은 빼고 나머지로 간다
PoseTry pose_from(const ArmChain& chain, const srf_engine::msgs::Transform& target, Joints q, double turn_weight = kTurnWeight) {
  const std::size_t n = q.size();
  for (std::size_t i = 0; i < n; ++i) q[i] = clamp_joint(q[i], chain.lower[i], chain.upper[i]);
  PoseTry best;
  double last = std::numeric_limits<double>::infinity();
  int last_step = 0;
  for (int step = 0; step < kPoseSteps; ++step) {
    srf_engine::msgs::Transform tip{};
    std::vector<Vector> at(n), axes(n);
    std::vector<bool> slides(n);
    for (const auto& segment : chain.segments) {
      tip = srf_engine::math::compose(tip, segment.origin);
      if (!segment.movable) continue;
      const auto k = static_cast<std::size_t>(segment.joint_index);
      Vector axis = vector(srf_engine::math::rotate(tip.rotation, segment.axis));
      const double length = std::max(std::sqrt(dot(axis, axis)), 1e-12);
      for (double& value : axis) value /= length;
      at[k] = vector(tip.translation), axes[k] = axis, slides[k] = segment.prismatic;
      tip = srf_engine::math::compose(tip, segment.prismatic
                                               ? srf_engine::msgs::Transform{{segment.axis.x * q[k], segment.axis.y * q[k], segment.axis.z * q[k]}, {}}
                                               : srf_engine::msgs::Transform{{}, srf_engine::math::from_axis_angle(segment.axis, q[k])});
    }
    const Vector here = vector(tip.translation), there = vector(target.translation);
    const Vector away{there[0] - here[0], there[1] - here[1], there[2] - here[2]};
    Vector turn{}, forward{};
    if (n >= 6) {
      const auto& from = tip.rotation;
      turn = turn_of(srf_engine::math::compose({{}, target.rotation}, srf_engine::math::inverse({{}, from})).rotation);
    } else if (n >= 4) {
      forward = vector(srf_engine::math::rotate(tip.rotation, {1.0, 0.0, 0.0}));
      turn = turn_between(forward, vector(srf_engine::math::rotate(target.rotation, {1.0, 0.0, 0.0})));
    }
    const double distance = std::sqrt(dot(away, away)), angle = std::sqrt(dot(turn, turn)), error = std::hypot(distance, angle * turn_weight);
    if (error < best.error) best = {q, distance < kPoseNear && angle < kTurnNear, error, distance, angle};
    if (error < kPoseExact) return best;
    if (error < last * 0.99) last = error, last_step = step;
    else if (step - last_step >= kPosePatience) break;

    std::vector<Six> columns(n);
    for (std::size_t k = 0; k < n; ++k) {
      const Vector move = slides[k] ? axes[k] : cross(axes[k], {here[0] - at[k][0], here[1] - at[k][1], here[2] - at[k][2]});
      Vector spin = slides[k] || n < 4 ? Vector{} : axes[k];
      if (n < 6) {  // tip 의 +x 로 도는 것은 세지 않는다
        const double along = dot(spin, forward);
        for (std::size_t r = 0; r < 3; ++r) spin[r] -= along * forward[r];
      }
      for (std::size_t r = 0; r < 3; ++r) columns[k][r] = move[r], columns[k][r + 3] = spin[r] * turn_weight;
    }
    const Six wanted{away[0], away[1], away[2], turn[0] * turn_weight, turn[1] * turn_weight, turn[2] * turn_weight};
    std::vector<bool> held(n);
    std::vector<double> move(n);
    for (bool again = true; again;) {
      std::array<Six, 6> square{};
      for (std::size_t r = 0; r < 6; ++r) {
        square[r][r] = kPoseDamping * kPoseDamping;
        for (std::size_t c = 0; c < 6; ++c)
          for (std::size_t k = 0; k < n; ++k)
            if (!held[k]) square[r][c] += columns[k][r] * columns[k][c];
      }
      const Six y = solve6(square, wanted);
      again = false;
      for (std::size_t k = 0; k < n; ++k) {
        move[k] = 0.0;
        for (std::size_t r = 0; r < 6 && !held[k]; ++r) move[k] += columns[k][r] * y[r];
      }
      for (std::size_t k = 0; k < n && !again; ++k)
        if (!held[k] && ((move[k] > 1e-9 && q[k] >= chain.upper[k]) || (move[k] < -1e-9 && q[k] <= chain.lower[k]))) held[k] = again = true;
    }
    double most = 0.0;
    for (const double value : move) most = std::max(most, std::abs(value));
    const double scale = most > kPoseStep ? kPoseStep / most : 1.0;
    for (std::size_t k = 0; k < n; ++k) q[k] = clamp_joint(q[k] + move[k] * scale, chain.lower[k], chain.upper[k]);
  }
  return best;
}

}  // namespace

bool ArmChain::ik(const srf_engine::msgs::Transform& target, const Joints& seed, Joints& solution, std::string& error, bool fast) const {
  if (!valid() || seed.size() != joint_names.size()) {
    error = valid() ? "the seed has " + std::to_string(seed.size()) + " joints, the arm " + std::to_string(joint_names.size()) : srf_engine::i18n::english("srf-manipulation.ik.chain_not_ready");
    return false;
  }
  const auto& p = target.translation;
  const auto& r = target.rotation;
  const double length = std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w);
  if (!std::isfinite(p.x + p.y + p.z) || !(std::abs(length - 1.0) < 0.01)) {
    error = "the target must be finite, its orientation a unit quaternion";
    return false;
  }
  const srf_engine::msgs::Transform unit{p, {r.x / length, r.y / length, r.z / length, r.w / length}};
  if (joint_names.size() == 4) {
    const auto forward = srf_engine::math::rotate(unit.rotation, {1.0, 0.0, 0.0});
    return ik(p, -std::asin(std::clamp(forward.z, -1.0, 1.0)), seed, solution, error, fast);
  }
  PoseTry best = pose_from(*this, unit, seed);
  // 곧게 편 팔은 어느 쪽으로 굽힐지 모른다: 관절 하나씩 굽힌 데서 다시
  for (std::size_t i = 0; i < seed.size() && !best.reached && !fast; ++i) {
    for (const double bend : {0.6, -0.6}) {
      Joints bent = seed;
      bent[i] += bend;
      if (auto next = pose_from(*this, unit, std::move(bent)); next.error < best.error) best = std::move(next);
      if (best.reached) break;
    }
  }
  if (!best.reached) {
    char message[128];
    std::snprintf(message, sizeof(message), "out of reach (nearest: %.3f m and %.1f deg away)", best.away, best.turned * 180.0 / kPi);
    error = message;
    return false;
  }
  solution = std::move(best.q);
  error.clear();
  return true;
}

Joints ArmChain::nearest(const srf_engine::msgs::Transform& target, const Joints& seed, double turn_weight) const {
  PoseTry best = pose_from(*this, target, seed, turn_weight);
  const auto tip = fk(seed);
  const double away = std::hypot(target.translation.x - tip.translation.x, target.translation.y - tip.translation.y, target.translation.z - tip.translation.z);
  if (best.reached || away < 0.02 || best.away < 0.9 * away) return best.q;
  // 한 걸음도 못 다가갔다: 곧게 편 팔은 어느 쪽으로 굽힐지 모른다 (ik() 와 같다). 조금 굽힌 데서 다시, 단 멀리 돌아가는 답은 안 쓴다
  for (std::size_t i = 0; i < seed.size(); ++i) {
    for (const double bend : {0.3, -0.3}) {
      Joints bent = seed;
      bent[i] += bend;
      auto next = pose_from(*this, target, std::move(bent), turn_weight);
      double most = 0.0;
      for (std::size_t k = 0; k < seed.size(); ++k) most = std::max(most, std::abs(next.q[k] - seed[k]));
      if (most < 1.2 && next.error < best.error - 0.01) best = std::move(next);
    }
  }
  return best.q;
}

std::optional<Trajectory> plan_trajectory(const ArmChain& chain, const Joints& start, const Joints& goal, const PlanOptions& options,
                                          std::string& error) {
  if (!chain.valid()) {
    error = srf_engine::i18n::english("srf-manipulation.ik.chain_not_ready");
    return std::nullopt;
  }
  if (start.size() != chain.joint_names.size() || goal.size() != start.size()) {
    error = "start and goal must have a value for each of the " + std::to_string(chain.joint_names.size()) + " joints";
    return std::nullopt;
  }
  Trajectory trajectory;
  if (!options.cartesian) {
    if (!plan_joint(chain, start, goal, options, trajectory, error)) {
      return std::nullopt;
    }
    return trajectory;
  }
  std::string cartesian_error;
  if (plan_cartesian(chain, start, goal, options, trajectory, cartesian_error)) {
    return trajectory;
  }
  if (!plan_joint(chain, start, goal, options, trajectory, error)) {
    error = cartesian_error + " / " + srf_engine::i18n::english("srf-manipulation.ik.joint_space_failed_too") + ": " + error;
    return std::nullopt;
  }
  trajectory.fallback = true;
  trajectory.note = cartesian_error + " → " + srf_engine::i18n::english("srf-manipulation.ik.joint_space_instead");
  return trajectory;
}

}  // namespace srf_manipulation
