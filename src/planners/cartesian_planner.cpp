#include "srf_manipulation/planners/cartesian_planner.hpp"

namespace srf_manipulation {

PlanningResult CartesianPlanner::plan(const PlanningRequest& request) {
  return run(request, request.cartesian);
}

}  // namespace srf_manipulation
