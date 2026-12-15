#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_manipulation/arm_chain.hpp"
#include "srf_engine/node.hpp"

// MoveIt의 kinematics_base 플러그인 흉내.
//   move_group은 URDF 체인을 만들고, IK/FK는 이 플러그인에 맡긴다.
namespace srf_manipulation {

struct KinematicsQuery {
  srf_engine::msgs::Vector3 target;
  double pitch_down = 0.0;
  std::array<double, 4> seed{};
  bool fast = false;
};

struct KinematicsResult {
  bool success = false;
  std::array<double, 4> solution{};
  std::string error;
};

class MoveItKinematicsPlugin {
 public:
  virtual ~MoveItKinematicsPlugin() = default;

  virtual bool initialize(srf_engine::Node& node, const std::string& name, const srf_manipulation::ArmChain& chain);

  [[nodiscard]] virtual KinematicsResult search_position_ik(const KinematicsQuery& query) const = 0;
  [[nodiscard]] virtual srf_engine::msgs::Vector3 get_position_fk(const std::array<double, 4>& joints) const = 0;
  [[nodiscard]] virtual std::string type() const = 0;

 protected:
  srf_engine::Node* node_ = nullptr;
  const srf_manipulation::ArmChain* chain_ = nullptr;
};

using KinematicsFactory = std::function<std::unique_ptr<MoveItKinematicsPlugin>()>;

class KinematicsRegistry {
 public:
  void add(const std::string& type, KinematicsFactory factory);
  [[nodiscard]] std::unique_ptr<MoveItKinematicsPlugin> create(const std::string& type) const;
  [[nodiscard]] bool contains(const std::string& type) const;
  [[nodiscard]] std::vector<std::string> names() const;

 private:
  std::map<std::string, KinematicsFactory> factories_;
};

}  // namespace srf_manipulation
