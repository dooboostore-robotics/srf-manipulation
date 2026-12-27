#pragma once
// MoveIt 화면 (터미널): 오른쪽 칸 = 목표 · 플래너 · 자세 · 직선 · 계획 · 실행 · 취소 · 정지 · 둘러보기 + 상태 (글 줄, 아래 옆면).
// 가운데는 지도 그대로 (팔 · 계획 경로 · 목표가 겹침으로 보인다). 둘러보기는 사람이 확인한 뒤에만 간다.
#include <memory>
#include <string>

#include "srf_viz/core/lifetime.hpp"
#include "srf_viz/tui/pages/page.hpp"

namespace srf_viz::tui {
class App;
}

namespace srf_manipulation::viz {

class MoveitModel;

class MoveitPage final : public srf_viz::tui::Page {
 public:
  MoveitPage(srf_viz::tui::App& app, MoveitModel& model);
  ~MoveitPage() override;
  [[nodiscard]] srf_viz::tui::Component* status() override;
  void tick() override;

 private:
  class Status;
  void edit_setup();
  void pick_planner();
  void pick_pose();
  void send(bool plan_only, std::string pose = {});
  void cancel();
  void stop();
  void look_around(bool on);
  void look_now(bool on);

  srf_viz::tui::App& app_;
  MoveitModel& model_;
  std::unique_ptr<Status> status_;
  srf_viz::core::Lifetime lifetime_;
};

}  // namespace srf_manipulation::viz
