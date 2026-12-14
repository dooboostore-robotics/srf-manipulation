#include <memory>

#include "srf/manipulation/planners/cartesian_planner.hpp"
#include "srf/manipulation/planners/joint_space_planner.hpp"
#include "srf/manipulation/planners/planner_manager.hpp"

namespace srf::manipulation {

PlannerRegistry builtin_planners() {
  PlannerRegistry registry;
  registry.add("srf_moveit/CartesianPlanner", [] { return std::make_unique<CartesianPlanner>(); });
  registry.add("srf_moveit/JointSpacePlanner", [] { return std::make_unique<JointSpacePlanner>(); });
  return registry;
}

}  // namespace srf::manipulation
