#include "srf_manipulation/kinematics/kinematics_base.hpp"

#include <utility>

namespace srf_manipulation {

bool MoveItKinematicsPlugin::initialize(srf_engine::Node& node, const std::string& name,
                                        const srf_manipulation::ArmChain& chain) {
  (void)name;
  node_ = &node;
  chain_ = &chain;
  return true;
}

void KinematicsRegistry::add(const std::string& type, KinematicsFactory factory) {
  factories_[type] = std::move(factory);
}

std::unique_ptr<MoveItKinematicsPlugin> KinematicsRegistry::create(const std::string& type) const {
  const auto it = factories_.find(type);
  return it == factories_.end() ? nullptr : it->second();
}

bool KinematicsRegistry::contains(const std::string& type) const { return factories_.count(type) != 0; }

std::vector<std::string> KinematicsRegistry::names() const {
  std::vector<std::string> result;
  for (const auto& [type, factory] : factories_) {
    (void)factory;
    result.push_back(type);
  }
  return result;
}

}  // namespace srf_manipulation
