#pragma once

#include "srf_manipulation/kinematics/kinematics_base.hpp"

namespace srf_manipulation {

// 기본 IK/FK 플러그인을 등록한 레지스트리 (정적 라이브러리 링커가 registrar를 버리지 않게 명시적으로).
KinematicsRegistry builtin_kinematics();

}  // namespace srf_manipulation
