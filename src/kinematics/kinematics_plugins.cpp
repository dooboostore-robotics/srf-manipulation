#include "srf_manipulation/kinematics/kinematics_plugins.hpp"

#include <memory>

#include "srf_manipulation/kinematics/arm_chain_kinematics.hpp"

namespace srf_manipulation {

KinematicsRegistry builtin_kinematics() {
  KinematicsRegistry registry;
  registry.add("srf_moveit/ArmChainKinematics",
               [] { return std::make_unique<ArmChainKinematics>(); });
  return registry;
}

}  // namespace srf_manipulation
