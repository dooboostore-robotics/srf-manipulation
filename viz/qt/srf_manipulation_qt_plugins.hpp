#pragma once

#include <memory>
#include <string>
#include <vector>

#include "manipulator_plugin.hpp"
#include "moveit_plugin.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

namespace srf_manipulation::viz {

// Adds the Qt viewer panels named in ids — like srf_viz::qt::register_qt_plugins:
//   "moveit"      — MoveIt tab (drag the TCP target) and dock: plan, preview slider, execute, planner
//   "manipulator" — joint sliders, gripper, torque, the poses of the robot, stop arm, Reset
inline void register_qt_plugins(srf_viz::qt::VizPluginRegistry& registry, const std::vector<std::string>& ids) {
  for (const auto& id : ids) {
    if (id == "moveit") {
      registry.add(id, [] { return std::make_unique<MoveItPlugin>(); });
    } else if (id == "manipulator") {
      registry.add(id, [] { return std::make_unique<ManipulatorPlugin>(); });
    }
  }
}

}  // namespace srf_manipulation::viz
