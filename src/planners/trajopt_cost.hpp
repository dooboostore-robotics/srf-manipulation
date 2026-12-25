#pragma once

// TrajOptPlanner 의 궤적과 비용 (자세 하나의 충돌 비용은 trajopt_math.inl). 균일 3 차 B-스플라인은 cuRobo v2 의 논문 (arXiv 2603.05493) 의 방법이다
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace srf_manipulation::trajopt {

using Q = std::array<double, 4>;
using X = std::vector<double>;                         // 제어점 kControls x 4, 마지막은 log(매듭 간격)
constexpr std::size_t kControls = 12;                  // 움직이는 제어점
constexpr std::size_t kSegments = kControls + 3, kPer = 4, kSamples = kSegments * kPer + 1;  // 마디마다 네 자리에서 본다 (cuRobo v2 의 N_interp = 4)
constexpr std::size_t kSize = kControls * 4 + 1;
// 무게. 시간 1 s = 1. 논문에 적힌 값이 아니고 아직 조율하지 않은 첫 값이다
constexpr double kCollision = 100.0, kLimit = 100.0, kBound = 100.0, kSmooth = 0.3;

struct Problem {
  Q start, goal, lower, upper;
  std::array<double, 3> limits;  // 속도 · 가속 · 저크
};

// 양 끝을 세 번씩 겹친 제어점: 시작 · 목표를 정확히 지나고 거기서 속도 · 가속이 0
inline std::array<Q, kControls + 6> controls(const Problem& p, const X& x) {
  std::array<Q, kControls + 6> c;
  for (std::size_t i = 0; i < c.size(); ++i)
    for (std::size_t k = 0; k < 4; ++k) c[i][k] = i < 3 ? p.start[k] : i >= kControls + 3 ? p.goal[k] : x[4 * (i - 3) + k];
  return c;
}
inline std::array<double, 4> basis(double t) {
  const double s = 1.0 - t;
  return {s * s * s / 6.0, (3.0 * t * t * t - 6.0 * t * t + 4.0) / 6.0, (3.0 * s * s * s - 6.0 * s * s + 4.0) / 6.0, t * t * t / 6.0};
}
inline Q at(const std::array<Q, kControls + 6>& c, double u) {  // u: 0 – kSegments
  const auto i = std::min(static_cast<std::size_t>(std::max(u, 0.0)), kSegments - 1);
  const auto b = basis(std::min(u - static_cast<double>(i), 1.0));
  Q q{};
  for (std::size_t n = 0; n < 4; ++n)
    for (std::size_t k = 0; k < 4; ++k) q[k] += b[n] * c[i + n][k];
  return q;
}

// 속도 · 가속 · 저크는 제어점의 차분이 감싼다 (볼록 껍질): 표본 사이에서도 넘지 않는다. f(차수 1 – 3, 처음 제어점, 관절, 매듭 간격 1 의 값)
constexpr double kDifference[3][4] = {{-1, 1, 0, 0}, {1, -2, 1, 0}, {-1, 3, -3, 1}};
template <typename F>
void differences(const std::array<Q, kControls + 6>& c, const F& f) {
  for (std::size_t order = 1; order <= 3; ++order)
    for (std::size_t i = 0; i + order < c.size(); ++i)
      for (std::size_t k = 0; k < 4; ++k) {
        double d = 0.0;
        for (std::size_t n = 0; n <= order; ++n) d += kDifference[order - 1][n] * c[i + n][k];
        f(order, i, k, d);
      }
}
// 이 모양의 길이 한계를 지키는 가장 짧은 매듭 간격
inline double shortest_interval(const Problem& p, const X& x) {
  double h = 1e-3;
  differences(controls(p, x), [&](std::size_t order, std::size_t, std::size_t, double d) { h = std::max(h, std::pow(std::abs(d) / p.limits[order - 1], 1.0 / static_cast<double>(order))); });
  return h;
}

struct Value {
  double cost = std::numeric_limits<double>::infinity();
  X slope;
};
// 충돌 (지나는 길이로 무게를 준다: 빨리 지나가서 싸게 만들 수 없다) + 한계 + 매끈함 + 시간. hits: 표본마다 비용 · 기울기
template <class real>
Value value_of(const Problem& p, const X& x, const real* poses, const real* hits) {
  Value v{0.0, X(kSize, 0.0)};
  std::array<Q, kSamples> slope{};
  for (std::size_t s = 0; s + 1 < kSamples; ++s) {
    double length = 1e-8;
    Q d;
    for (std::size_t k = 0; k < 4; ++k) d[k] = static_cast<double>(poses[4 * (s + 1) + k]) - static_cast<double>(poses[4 * s + k]), length += d[k] * d[k];
    length = std::sqrt(length);
    const real *a = hits + 5 * s, *b = a + 5;
    const double both = 0.5 * kCollision * static_cast<double>(a[0] + b[0]);
    v.cost += both * length;
    for (std::size_t k = 0; k < 4; ++k) {
      slope[s][k] += 0.5 * kCollision * length * static_cast<double>(a[1 + k]) - both * d[k] / length;
      slope[s + 1][k] += 0.5 * kCollision * length * static_cast<double>(b[1 + k]) + both * d[k] / length;
    }
  }
  const auto add = [&](std::size_t control, std::size_t k, double g) {
    if (control >= 3 && control < kControls + 3) v.slope[4 * (control - 3) + k] += g;
  };
  static const auto kBasis = [] {
    std::array<std::array<double, 4>, kPer + 1> b;
    for (std::size_t n = 0; n <= kPer; ++n) b[n] = basis(static_cast<double>(n) / kPer);
    return b;
  }();
  for (std::size_t s = 0; s < kSamples; ++s) {
    const std::size_t i = std::min(s / kPer, kSegments - 1);
    for (std::size_t n = 0; n < 4; ++n)
      for (std::size_t k = 0; k < 4; ++k) add(i + n, k, kBasis[s - i * kPer][n] * slope[s][k]);
  }
  const auto c = controls(p, x);
  const double h = std::exp(x.back());
  double& by_time = v.slope.back();
  v.cost += h * kSegments, by_time += h * kSegments;
  differences(c, [&](std::size_t order, std::size_t i, std::size_t k, double d) {
    const double scale = 1.0 / (std::pow(h, static_cast<double>(order)) * p.limits[order - 1]), r = d * scale, over = std::max(0.0, std::abs(r) - 1.0);
    const double smooth = order == 1 ? 0.0 : kSmooth / static_cast<double>(c.size() * 4);
    v.cost += kLimit * over * over + smooth * r * r;
    const double g = 2.0 * kLimit * over * (r < 0 ? -1.0 : 1.0) + 2.0 * smooth * r;
    by_time -= static_cast<double>(order) * r * g;
    for (std::size_t n = 0; n <= order; ++n) add(i + n, k, g * scale * kDifference[order - 1][n]);
  });
  for (std::size_t i = 0; i < kControls; ++i)
    for (std::size_t k = 0; k < 4; ++k) {
      const double q = x[4 * i + k], over = q - std::clamp(q, p.lower[k], p.upper[k]);
      v.cost += kBound * over * over, v.slope[4 * i + k] += 2.0 * kBound * over;
    }
  return v;
}

}  // namespace srf_manipulation::trajopt
