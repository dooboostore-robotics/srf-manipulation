#pragma once
// MoveIt 팔 계획 (터미널): 지도에 팔 · 계획 경로 · 목표 겹침, 메인 메뉴 "m" 으로 MoveIt 화면 (목표 · 플래너 · 자세 · 계획 · 실행 · 취소 · 정지 · 둘러보기).
#include <memory>

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/plugin.hpp"

namespace srf_manipulation::viz {

class MoveitModel;

class MoveitTuiPlugin final : public srf_viz::tui::Plugin {
 public:
  MoveitTuiPlugin();
  ~MoveitTuiPlugin() override;
  [[nodiscard]] srf_viz::tui::PluginInfo info() const override { return {"moveit", srf_viz::tr("srf-manipulation.moveit.arm_planning")}; }
  void install(srf_viz::tui::App& app) override;

 private:
  std::unique_ptr<MoveitModel> model_;
};

}  // namespace srf_manipulation::viz
