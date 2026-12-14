#pragma once

#include "srf_manipulation/kinematics/kinematics_base.hpp"

namespace srf_manipulation {

// URDF 체인 해석 IK/FK를 KinematicsBase 플러그인으로 감싼다.
class ArmChainKinematics final : public MoveItKinematicsPlugin {
 public:
  [[nodiscard]] KinematicsResult search_position_ik(const KinematicsQuery& query) const override;
  [[nodiscard]] srf_engine::msgs::Vector3 get_position_fk(const std::array<double, 4>& joints) const override;
  [[nodiscard]] std::string type() const override { return "srf_moveit/ArmChainKinematics"; }
};

}  // namespace srf_manipulation
