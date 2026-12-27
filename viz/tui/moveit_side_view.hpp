#pragma once
// 옆면 (반지름 × 높이, 목표가 보는 평면): 손끝 · 팔 · 계획한 경로 · 목표 (base_link). 지도는 위에서 본 것이라 높이를 못 본다.
// 빨강 = 3D 지도 (map_surface) 에서 그 평면에 걸리는 것: 지도를 쌓는 앱에서만.
#include <ftxui/dom/elements.hpp>

namespace srf_manipulation::viz {

class MoveitModel;

[[nodiscard]] ftxui::Element side_view(MoveitModel& model, int cols, int rows);

}  // namespace srf_manipulation::viz
