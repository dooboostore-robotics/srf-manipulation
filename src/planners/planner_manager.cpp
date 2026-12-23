#include "srf_manipulation/planners/planner_manager.hpp"

#include <algorithm>
#include <cmath>

namespace srf_manipulation {

std::string first_invalid(const std::array<double, 4>& a, const std::array<double, 4>& b, const std::function<std::string(const std::array<double, 4>&)>& why_invalid) {
  double far = 0.0;
  for (std::size_t k = 0; k < 4; ++k) far = std::max(far, std::abs(b[k] - a[k]));
  const int steps = std::max(1, static_cast<int>(std::ceil(far / 0.01)));
  for (int s = 1; s <= steps; ++s) {
    std::array<double, 4> q;
    for (std::size_t k = 0; k < 4; ++k) q[k] = a[k] + (b[k] - a[k]) * s / steps;
    if (auto why = why_invalid(q); !why.empty()) return why;
  }
  return {};
}

PlanningResult MoveItPlannerPlugin::run(const PlanningRequest& request, bool cartesian) const {
  PlanningResult result;
  if (chain_ == nullptr) {
    result.error = "URDF 체인이 없다";
    return result;
  }
  srf_manipulation::PlanOptions options = options_;
  options.max_joint_speed = request.max_joint_speed;
  options.max_joint_accel = request.max_joint_accel;
  options.sample_time = request.sample_time;
  options.cartesian_speed = request.cartesian_speed;
  options.cartesian_accel = request.cartesian_accel;
  options.cartesian = cartesian;
  auto trajectory = srf_manipulation::plan_trajectory(*chain_, request.start, request.goal, options,
                                                  result.error);
  if (!trajectory) {
    return result;
  }
  result.success = true;
  result.trajectory = std::move(*trajectory);
  return result;
}

}  // namespace srf_manipulation
