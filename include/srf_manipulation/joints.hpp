#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace srf_manipulation {

// 팔의 관절값 하나씩, joint_names 의 차례로 (rad, 미는 관절은 m). 몇 개인지는 팔이 정한다
struct Joints : std::vector<double> {
  using std::vector<double>::vector;
  template <std::size_t N>
  Joints(const std::array<double, N>& values) : std::vector<double>(values.begin(), values.end()) {}
  template <std::size_t N>
  operator std::array<double, N>() const {  // 관절 수를 아는 앱에서
    if (size() != N) throw std::length_error("Joints: " + std::to_string(size()) + " joints, not " + std::to_string(N));
    std::array<double, N> out;
    std::copy(begin(), end(), out.begin());
    return out;
  }
};

}  // namespace srf_manipulation
