#include "srf_manipulation/kinematics/kinematics_base.hpp"

namespace srf_manipulation {

bool MoveItKinematicsPlugin::initialize(srf_engine::Node& node, const std::string& name,
                                        const srf_manipulation::ArmChain& chain) {
  (void)name;
  node_ = &node;
  chain_ = &chain;
  return true;
}

}  // namespace srf_manipulation
