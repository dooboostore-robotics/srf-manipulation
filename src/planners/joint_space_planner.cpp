#include "srf_manipulation/planners/joint_space_planner.hpp"

namespace srf_manipulation {

PlanningResult JointSpacePlanner::plan(const PlanningRequest& request) {
  return run(request, false);
}

}  // namespace srf_manipulation
