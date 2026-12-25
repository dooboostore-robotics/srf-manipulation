#include <memory>

#include "srf_manipulation/planners/cartesian_planner.hpp"
#include "srf_manipulation/planners/joint_space_planner.hpp"
#include "srf_manipulation/planners/planner_manager.hpp"
#include "srf_manipulation/planners/trajopt_planner.hpp"
#include "srf_manipulation/planners/rrt_connect_planner.hpp"

namespace srf_manipulation {

PlannerRegistry builtin_planners() {
  PlannerRegistry registry;
  registry.add("srf_moveit/CartesianPlanner", [] { return std::make_unique<CartesianPlanner>(); });
  registry.add("srf_moveit/JointSpacePlanner", [] { return std::make_unique<JointSpacePlanner>(); });
  registry.add("srf_moveit/RRTConnectPlanner", [] { return std::make_unique<RRTConnectPlanner>(); });
  registry.add("srf_moveit/TrajOptPlanner", [] { return std::make_unique<TrajOptPlanner>(); });
  return registry;
}

}  // namespace srf_manipulation
