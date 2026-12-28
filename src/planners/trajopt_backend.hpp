#pragma once

// TrajOptPlanner 의 계산 장치 (cpu · OpenCL GPU): 자세 묶음 → 자세마다 충돌 비용과 관절마다의 기울기. 식은 한 벌 (trajopt_math.inl)
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "srf_manipulation/planning_scene.hpp"

namespace srf_manipulation::trajopt {

template <class real>
struct Math {
#define FN static
#define MEM const
#define TRAJOPT_MATH(...) __VA_ARGS__
  static real cos(real x) { return std::cos(x); }
  static real sin(real x) { return std::sin(x); }
  static real sqrt(real x) { return std::sqrt(x); }
#include "trajopt_math.inl"
#undef TRAJOPT_MATH
#undef MEM
#undef FN
  // out: 비용 · 관절마다의 기울기
  static void collide(const std::vector<real>& joints, const std::vector<real>& spheres, const std::vector<real>& grids, const std::vector<real>& distances, const std::vector<real>& pairs, const real* q, real* out) {
    const std::size_t n = joints.size() / 6;
    std::vector<real> room(12 * (n + 1) + 6 * n);
    real *at = room.data(), *axis = at + 12 * (n + 1), *origin = axis + 3 * n;
    trajopt_place(static_cast<int>(n), joints.data(), q, at, axis, origin);
    std::fill(out, out + n + 1, real{0});
    for (std::size_t i = 0; i < pairs.size(); i += 4) out[0] += trajopt_pair(pairs.data() + i, spheres.data(), grids.data(), distances.data(), at, axis, origin, out + 1);
  }
};

class Backend {
 public:
  virtual ~Backend() = default;
  [[nodiscard]] virtual std::string name() const = 0;
  virtual void load(const CollisionModel& model) = 0;
  // q: 자세마다 관절 수, out: 자세마다 하나 더 (비용 · 기울기). 장치가 실패하면 던진다
  virtual void collide(const std::vector<float>& q, std::vector<float>& out) = 0;
};

std::unique_ptr<Backend> make_cpu_backend();
#ifdef SRF_ENGINE_HAS_OPENCL
// want: auto | cuda | gpu | mps, joints: 커널을 그 관절 수로 짓는다. 못 쓰면 nullptr 과 까닭
std::unique_ptr<Backend> make_opencl_backend(const std::string& want, std::size_t joints, std::string& log);
#endif

}  // namespace srf_manipulation::trajopt
