#include "srf_manipulation/kinematics/arm_chain_kinematics.hpp"

namespace srf_manipulation {

KinematicsResult ArmChainKinematics::search_position_ik(const KinematicsQuery& query) const {
  KinematicsResult result;
  if (chain_ == nullptr || !chain_->valid()) {
    result.error = "URDF 체인이 없다";
    return result;
  }
  result.success = chain_->joint_names.size() == 4
                       ? chain_->ik(query.target, query.pitch_down, query.seed, result.solution, result.error, query.fast)
                       : chain_->ik({query.target, query.orientation}, query.seed, result.solution, result.error, query.fast);
  return result;
}

srf_engine::msgs::Vector3 ArmChainKinematics::get_position_fk(const Joints& joints) const {
  return chain_ == nullptr ? srf_engine::msgs::Vector3{} : chain_->tcp(joints);
}

}  // namespace srf_manipulation
