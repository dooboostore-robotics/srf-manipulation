#include "tui/moveit_plugin.hpp"

#include <cmath>
#include <vector>

#include "core/moveit_model.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/map/layers/path_layer.hpp"
#include "srf_viz/core/map/layers/pose_list_layer.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/go_menu.hpp"
#include "tui/moveit_page.hpp"

namespace srf_manipulation::viz {

namespace core = srf_viz::core;
namespace tui = srf_viz::tui;

MoveitTuiPlugin::MoveitTuiPlugin() = default;
MoveitTuiPlugin::~MoveitTuiPlugin() = default;

void MoveitTuiPlugin::install(tui::App& app) {
  app.add_lang(SRF_MANIPULATION_LANG);
  model_ = std::make_unique<MoveitModel>(app.topics(), app.services(), app.actions(), app.frames());
  MoveitModel& model = *model_;

  auto& map = app.map();
  map.add_layer<core::PathLayer>("moveit_arm", srf_viz::i18n::tr_later("srf-manipulation.moveit.arm"), model.arm(), app.frames(), core::palette::kLocalPlan);
  map.add_layer<core::PathLayer>("moveit_path", srf_viz::i18n::tr_later("srf-manipulation.moveit.planned_path"), model.path(), app.frames(), core::palette::kPlan);
  map.add_layer<core::PoseListLayer>(
      "moveit_target", srf_viz::i18n::tr_later("srf-manipulation.moveit.target"),
      [&model] {
        const MoveitSetup& setup = model.setup();
        return std::vector<core::PoseListLayer::Item>{{core::Pose2{setup.x, setup.y, std::atan2(setup.y, setup.x)}, srf_viz::tr("srf-manipulation.moveit.target"), true}};
      },
      core::palette::kGoal);

  app.navigator().route("moveit", [&app, &model](const core::Params&) { return std::make_unique<MoveitPage>(app, model); });
  app.window().main_menu().add<tui::GoMenu>("m", srf_viz::i18n::tr_later("srf-manipulation.moveit.arm_planning"), app.window(), [&app] { return app.navigator().make("moveit"); });
}

}  // namespace srf_manipulation::viz
