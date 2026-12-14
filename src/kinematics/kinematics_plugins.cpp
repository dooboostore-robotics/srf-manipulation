#include <memory>

#include "srf/manipulation/kinematics/arm_chain_kinematics.hpp"
#include "srf/manipulation/kinematics/kinematics_base.hpp"

namespace srf::manipulation {

KinematicsRegistry builtin_kinematics() {
  KinematicsRegistry registry;
  registry.add("srf_moveit/ArmChainKinematics",
               [] { return std::make_unique<ArmChainKinematics>(); });
  return registry;
}

}  // namespace srf::manipulation
