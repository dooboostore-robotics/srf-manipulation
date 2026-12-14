#include "srf/manipulation/planners/cartesian_planner.hpp"

namespace srf::manipulation {

PlanningResult CartesianPlanner::plan(const PlanningRequest& request) {
  return run(request, request.cartesian);
}

}  // namespace srf::manipulation
