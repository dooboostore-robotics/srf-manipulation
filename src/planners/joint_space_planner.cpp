#include "srf/manipulation/planners/joint_space_planner.hpp"

namespace srf::manipulation {

PlanningResult JointSpacePlanner::plan(const PlanningRequest& request) {
  return run(request, false);
}

}  // namespace srf::manipulation
