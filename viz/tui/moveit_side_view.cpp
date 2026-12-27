#include "tui/moveit_side_view.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "core/moveit_model.hpp"
#include "core/moveit_text.hpp"
#include "srf_viz/tui/painter/dot_canvas.hpp"

namespace srf_manipulation::viz {

using srf_viz::core::Tone;

namespace {
struct Point {
  double r;  // 목표 방향의 거리 (m)
  double z;  // 높이 (m)
};
}  // namespace

ftxui::Element side_view(MoveitModel& model, int cols, int rows) {
  const MoveitSetup& setup = model.setup();
  const double yaw = std::atan2(setup.y, setup.x);
  const auto side = [yaw](double x, double y, double z) { return Point{radius_along(x, y, yaw), z}; };
  const auto from = [&side](const std::shared_ptr<const srf_engine::msgs::Path>& path) {
    std::vector<Point> out;
    if (path) {
      for (const auto& stamped : path->poses) out.push_back(side(stamped.pose.position.x, stamped.pose.position.y, stamped.pose.position.z));
    }
    return out;
  };
  const auto arm_latest = model.arm().latest();
  const auto path_latest = model.path().latest();
  const std::vector<Point> arm = from(arm_latest);
  const std::vector<Point> path = from(path_latest);
  const Point target = side(setup.x, setup.y, setup.z);
  const auto state = model.state();
  std::optional<Point> tip;
  if (state.tcp) tip = side((*state.tcp)[0], (*state.tcp)[1], (*state.tcp)[2]);

  // 범위: 원점 · 목표 · 손끝 · 팔 · 경로가 모두 든다
  double top_r = 0.05, low_z = 0.0, top_z = 0.05;
  const auto grow = [&](const Point& p) {
    top_r = std::max(top_r, p.r);
    low_z = std::min(low_z, p.z);
    top_z = std::max(top_z, p.z);
  };
  grow(target);
  if (tip) grow(*tip);
  for (const auto& p : arm) grow(p);
  for (const auto& p : path) grow(p);
  const auto world = model.world_slice(yaw, 0.04);  // 장애물: 팔이 지나는 평면의 앞뒤 2 cm
  top_r *= world.empty() ? 1.1 : 1.6;               // 목표 너머의 것도 보이게
  top_z += (top_z - low_z) * 0.1;

  srf_viz::tui::DotCanvas canvas(cols, rows);
  const auto at = [&](const Point& p) {
    const int x = static_cast<int>(std::lround(std::clamp(p.r / top_r, 0.0, 1.0) * (canvas.width() - 1)));
    const int y = static_cast<int>(std::lround((top_z - p.z) / (top_z - low_z) * (canvas.height() - 1)));
    return std::pair{x, y};
  };
  const auto ground = at(Point{0.0, 0.0});
  canvas.line(0, ground.second, canvas.width() - 1, ground.second, Tone::Dim);  // 바닥 (z = 0)
  for (const auto& [r, z] : world) {
    if (r < 0.0 || r > top_r || z < low_z || z > top_z) continue;
    const auto [x, y] = at(Point{r, z});
    canvas.dot(x, y, Tone::Error);
  }
  const auto draw = [&](const std::vector<Point>& points, Tone tone) {
    for (std::size_t i = 1; i < points.size(); ++i) {
      const auto [x0, y0] = at(points[i - 1]);
      const auto [x1, y1] = at(points[i]);
      canvas.line(x0, y0, x1, y1, tone);
    }
  };
  draw(path, Tone::Info);
  draw(arm, Tone::Normal);
  if (tip) {
    const auto [x, y] = at(*tip);
    canvas.dot(x, y, Tone::Warn);
  }
  const auto [x, y] = at(target);
  canvas.dot(x, y, Tone::Good);
  return canvas.element();
}

}  // namespace srf_manipulation::viz
