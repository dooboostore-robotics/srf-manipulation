#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_manipulation/arm_chain.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/plugin/plugin.hpp"
#include "srf_engine/plugin/plugin_registry.hpp"

// MoveIt의 kinematics_base 플러그인 흉내.
//   move_group은 URDF 체인을 만들고, IK/FK는 이 플러그인에 맡긴다.
namespace srf_manipulation {

struct KinematicsQuery {
  srf_engine::msgs::Vector3 target;
  double pitch_down = 0.0;                    // 관절 4개인 팔
  srf_engine::msgs::Quaternion orientation;  // 다른 팔: 손끝의 방향
  Joints seed{};
  bool fast = false;
};

struct KinematicsResult {
  bool success = false;
  Joints solution{};
  std::string error;
};

class MoveItKinematicsPlugin : public srf_engine::Plugin {
 public:
  virtual bool initialize(srf_engine::Node& node, const std::string& name, const srf_manipulation::ArmChain& chain);

  [[nodiscard]] virtual KinematicsResult search_position_ik(const KinematicsQuery& query) const = 0;
  [[nodiscard]] virtual srf_engine::msgs::Vector3 get_position_fk(const Joints& joints) const = 0;

 protected:
  srf_engine::Node* node_ = nullptr;
  const srf_manipulation::ArmChain* chain_ = nullptr;
};

using KinematicsRegistry = srf_engine::PluginRegistry<MoveItKinematicsPlugin>;

}  // namespace srf_manipulation
