#include <memory>

#include "srf_manipulation/kinematics/arm_chain_kinematics.hpp"
#include "srf_manipulation/kinematics/kinematics_base.hpp"

namespace srf_manipulation {

KinematicsRegistry builtin_kinematics() {
  KinematicsRegistry registry;
  registry.add("srf_moveit/ArmChainKinematics",
               [] { return std::make_unique<ArmChainKinematics>(); });
  return registry;
}

}  // namespace srf_manipulation
