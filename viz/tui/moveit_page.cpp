#include "tui/moveit_page.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <ftxui/dom/elements.hpp>

#include "core/moveit_model.hpp"
#include "core/moveit_text.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/ui_spec.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/action_item.hpp"
#include "srf_viz/tui/menus/toggle_item.hpp"
#include "srf_viz/tui/views/text_view.hpp"
#include "tui/moveit_side_view.hpp"

namespace srf_manipulation::viz {

namespace core = srf_viz::core;
namespace tui = srf_viz::tui;
namespace msgs = srf_engine::msgs;

namespace {
std::string fixed(double value, int digits) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.*f", digits, value);
  return text;
}

// 비틀기 · 숙임 · 좌우
std::string turned(const std::array<double, 3>& rpy) { return fixed(rpy[0], 0) + "° " + fixed(rpy[1], 0) + "° " + fixed(rpy[2], 0) + "°"; }

std::string number_text(double value) {
  std::ostringstream out;
  out << value;
  return out.str();
}
}  // namespace

// 상태 칸: 글 줄 (위) · 옆면 (아래, 자리가 넉넉할 때만)
class MoveitPage::Status final : public tui::Component {
 public:
  explicit Status(MoveitModel& model) : model_(model), text_([this] { return lines(); }) {}

  ftxui::Element render(const tui::RenderContext& context) override {
    const int plot = context.height >= 14 ? context.height / 2 : 0;
    const int text_rows = std::max(1, context.height - plot);
    ftxui::Elements rows{text_.render({context.width, text_rows, false}) | ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, text_rows)};
    if (plot > 0) rows.push_back(side_view(model_, context.width, plot) | ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, plot));
    return ftxui::vbox(std::move(rows));
  }

 private:
  tui::Lines lines() {
    const auto state = model_.state();
    const MoveitSetup& setup = model_.setup();
    const std::string status = model_.status();
    tui::Lines out;
    out.push_back({.text = status.empty() ? std::string(srf_viz::tr("srf-manipulation.moveit.waiting_for_moveit_state_is")) : srf_viz::i18n::received(status),
                   .tone = status.empty() ? core::Tone::Dim : status_tone(status)});
    const std::string tip = state.tcp ? fixed((*state.tcp)[0], 2) + " " + fixed((*state.tcp)[1], 2) + " " + fixed((*state.tcp)[2], 2) + " m" + (state.rpy ? "" : " · " + fixed(state.pitch, 0) + "°") : "-";
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.tool_tip"), .value = tip});
    const std::string turns = std::string(srf_viz::tr("srf-manipulation.moveit.roll")) + " · " + srf_viz::tr("srf-manipulation.moveit.pitch") + " · " + srf_viz::tr("srf-manipulation.moveit.yaw");
    if (state.rpy) out.push_back({.text = turns, .value = turned(*state.rpy)});
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.target"), .value = fixed(setup.x, 2) + " " + fixed(setup.y, 2) + " " + fixed(setup.z, 2) + " m" + (state.rpy ? "" : " · " + fixed(setup.pitch, 0) + "°")});
    if (state.rpy) out.push_back({.text = turns, .value = turned({setup.roll, setup.pitch, setup.yaw})});
    const std::string& planner = model_.catalog().planner.current;
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.planner"), .value = planner.empty() ? "-" : planner_name(planner)});
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.grip"), .value = setup.grip < 0.0 ? std::string(srf_viz::tr("srf-manipulation.moveit.keep")) : fixed(setup.grip, 0) + " mm"});
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.pitch_tolerance"), .value = fixed(setup.tolerance, 0) + "°"});
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.speed"), .value = fixed(setup.speed, 1)});
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.straight_line_cartesian"), .value = std::string(srf_viz::tr(setup.cartesian ? "srf-manipulation.moveit.on" : "srf-manipulation.moveit.off"))});
    if (!model_.notice().empty()) out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.last"), .tone = status_tone(model_.notice()), .value = model_.notice()});
    out.push_back({.text = srf_viz::tr("srf-manipulation.moveit.side_legend"), .tone = core::Tone::Dim});
    return out;
  }

  MoveitModel& model_;
  tui::TextView text_;
};

MoveitPage::MoveitPage(tui::App& app, MoveitModel& model)
    : Page(srf_viz::i18n::tr_later("srf-manipulation.moveit.arm_planning")), app_(app), model_(model), status_(std::make_unique<Status>(model)) {
  add<tui::ActionItem>("e", srf_viz::i18n::tr_later("srf-manipulation.moveit.edit_target_settings"), [this] { edit_setup(); });
  add<tui::ActionItem>("c", srf_viz::i18n::tr_later("srf-manipulation.moveit.current_pose"), [this] { model_.use_current_pose(); });
  add<tui::ActionItem>("p", srf_viz::i18n::tr_later("srf-manipulation.moveit.choose_planner"), [this] { pick_planner(); });
  add<tui::ActionItem>("s", srf_viz::i18n::tr_later("srf-manipulation.moveit.named_pose"), [this] { pick_pose(); });
  add<tui::ToggleItem>("l", srf_viz::i18n::tr_later("srf-manipulation.moveit.straight_line_cartesian"), [this] { return model_.setup().cartesian; },
                       [this](bool on) { model_.setup().cartesian = on; });
  add<tui::ActionItem>("m", srf_viz::i18n::tr_later("srf-manipulation.moveit.plan_motion"), [this] { send(true); });
  add<tui::ActionItem>("g", srf_viz::i18n::tr_later("srf-manipulation.moveit.execute"), [this] { send(false); });
  add<tui::ActionItem>("u", srf_viz::i18n::tr_later("srf-manipulation.moveit.cancel"), [this] { cancel(); });
  add<tui::ActionItem>("x", srf_viz::i18n::tr_later("srf-manipulation.common.stop"), [this] { stop(); });
  add<tui::ActionItem>("w", srf_viz::i18n::tr_later("srf-manipulation.moveit.look_around_the_arm"), [this] { look_around(true); }, tui::PredicateFn(),
                       [this] { return model_.catalog().reads_world; });  // 3D 지도를 읽는 앱만
}

MoveitPage::~MoveitPage() = default;

tui::Component* MoveitPage::status() { return status_.get(); }

void MoveitPage::tick() {
  model_.follow_current();
  model_.load_catalog();
}

void MoveitPage::edit_setup() {
  const MoveitSetup& setup = model_.setup();
  core::FormSpec spec;
  spec.title = srf_viz::tr("srf-manipulation.moveit.target_and_settings");
  spec.body = {srf_viz::tr("srf-manipulation.moveit.tcp_target_base_link")};
  const auto field = [](std::string key, std::string label, double value, double low, double high, std::string hint = {}) {
    core::FormField out;
    out.key = std::move(key);
    out.label = std::move(label);
    out.kind = core::FormField::Kind::Number;
    out.value = number_text(value);
    out.validate = core::number_between(low, high);
    out.hint = std::move(hint);
    return out;
  };
  spec.fields = {
      field("x", srf_viz::tr("srf-manipulation.moveit.x_m"), setup.x, -2.0, 2.0),
      field("y", srf_viz::tr("srf-manipulation.moveit.y_m"), setup.y, -2.0, 2.0),
      field("z", srf_viz::tr("srf-manipulation.moveit.z_m"), setup.z, -1.0, 2.0),
      field("pitch", srf_viz::tr("srf-manipulation.moveit.pitch_deg"), setup.pitch, -90.0, 90.0),
      field("roll", srf_viz::tr("srf-manipulation.moveit.roll_deg"), setup.roll, -180.0, 180.0),
      field("yaw", srf_viz::tr("srf-manipulation.moveit.yaw_deg"), setup.yaw, -180.0, 180.0),
      field("grip", srf_viz::tr("srf-manipulation.moveit.grip_mm_label"), setup.grip, -1.0, 30.0, srf_viz::tr("srf-manipulation.moveit.grip_hint")),
      field("tolerance", srf_viz::tr("srf-manipulation.moveit.pitch_tolerance"), setup.tolerance, 0.0, 90.0, srf_viz::tr("srf-manipulation.moveit.may_tilt_this_much_from")),
      field("speed", srf_viz::tr("srf-manipulation.moveit.speed"), setup.speed, 0.1, 4.0),
  };
  const bool free = model_.state().rpy.has_value();
  if (!free) std::erase_if(spec.fields, [](const core::FormField& one) { return one.key == "roll" || one.key == "yaw"; });
  app_.ui().form(spec, [this, free](std::optional<core::FormValues> values) {
    if (!values) return;
    const auto number = [&values](const char* key) { return std::stod(values->at(key)); };
    MoveitSetup& next = model_.setup();
    next.x = number("x");
    next.y = number("y");
    next.z = number("z");
    next.pitch = number("pitch");
    if (free) next.roll = number("roll"), next.yaw = number("yaw");
    next.grip = number("grip");
    next.tolerance = number("tolerance");
    next.speed = number("speed");
    model_.mark_edited();  // 손끝을 더 따라가지 않는다
  });
}

// 고르면 앱의 플래너가 바뀐다 (이 화면의 목표만이 아니다). 안 되면 까닭을 보이고, 상태 줄은 앱이 말하는 지금 것 그대로
void MoveitPage::pick_planner() {
  const PlannerChoice choice = model_.catalog().planner;
  if (choice.types.empty()) {
    app_.ui().toast(srf_viz::tr("srf-manipulation.moveit.planners_not_answered"), core::Tone::Warn);
    return;
  }
  std::vector<std::string> names;
  std::size_t now = 0;
  for (const auto& type : choice.types) {
    if (type == choice.current) now = names.size();
    names.push_back(planner_name(type));
  }
  app_.ui().select(srf_viz::tr("srf-manipulation.moveit.planner"), names, [this, types = choice.types](std::optional<std::size_t> picked) {
    if (!picked) return;
    model_.set_planner(types[*picked]).then(lifetime_.guard(), [this](const core::Result<msgs::String>& answer) {
      const std::string error = answer ? switch_error(answer.value().data) : answer.error();
      if (!error.empty()) app_.ui().toast(srf_viz::i18n::text("srf-manipulation.moveit.not_switched", error.c_str()), core::Tone::Error);
      model_.read_planners();
    });
  }, now);
}

void MoveitPage::pick_pose() {
  const std::vector<std::string> poses = model_.catalog().poses;
  if (poses.empty()) {
    app_.ui().toast(srf_viz::tr("srf-manipulation.moveit.no_named_poses"), core::Tone::Warn);
    return;
  }
  app_.ui().select(srf_viz::tr("srf-manipulation.moveit.choose_a_pose"), poses, [this, poses](std::optional<std::size_t> picked) {
    if (picked) send(false, poses[*picked]);  // 자세 단추와 같다: 계획하고 실행한다
  });
}

// 계획 · 실행 · 취소 · 정지 · 둘러보기는 창을 띄우지 않는다: 처리 중 창은 키를 막아 실행 중에 취소를 못 누른다. 진행은 상태 칸의 "마지막" 줄에.
void MoveitPage::send(bool plan_only, std::string pose) {
  model_.set_notice(srf_viz::tr(plan_only ? "srf-manipulation.moveit.planning" : "srf-manipulation.moveit.executing"));
  model_.send(plan_only, pose).then(lifetime_.guard(), [this, plan_only](const core::Result<std::string>& result) {
    const std::string error = result ? result.value() : result.error();  // 앱과 못 닿은 일도 안 된 까닭으로
    if (error.empty()) {
      const std::string done = srf_viz::tr(plan_only ? "srf-manipulation.moveit.plan_ready" : "srf-manipulation.moveit.motion_done");
      model_.set_notice(done);
      app_.ui().toast(done);
      return;
    }
    model_.set_notice(error);
    app_.ui().toast(srf_viz::i18n::text("srf-manipulation.common.moveit_failed_2", error.c_str()), core::Tone::Error);
  });
}

void MoveitPage::cancel() {
  model_.cancel().then(lifetime_.guard(), [this](const core::Result<core::Unit>& result) {
    if (result) app_.ui().toast(srf_viz::tr("srf-manipulation.moveit.cancel_sent"));
    else app_.ui().toast(srf_viz::i18n::text("srf-manipulation.common.moveit_failed_2", result.error().c_str()), core::Tone::Error);
  });
}

void MoveitPage::stop() {
  model_.stop().then(lifetime_.guard(), [this](const core::Result<msgs::TriggerResponse>& result) {
    const std::string error = result ? (result.value().success ? std::string() : result.value().message) : result.error();
    if (error.empty()) {
      app_.ui().toast(srf_viz::tr("srf-manipulation.moveit.stop_sent"));
      return;
    }
    model_.set_notice(error);
    app_.ui().toast(srf_viz::i18n::text("srf-manipulation.common.moveit_failed_2", error.c_str()), core::Tone::Error);
  });
}

void MoveitPage::look_around(bool on) {
  if (!on) return look_now(false);
  core::ConfirmSpec spec;
  spec.title = srf_viz::tr("srf-manipulation.moveit.look_around_the_arm");
  spec.body = {srf_viz::tr("srf-manipulation.moveit.the_arm_passes_places_it")};
  spec.question = srf_viz::tr("srf-manipulation.moveit.the_arm_will_move_is");
  spec.danger = true;  // 사람이 '예' 를 골라야 간다
  app_.ui().confirm(spec, [this](bool yes) {
    if (yes) look_now(true);
  });
}

void MoveitPage::look_now(bool on) {
  model_.look_around(on).then(lifetime_.guard(), [this](const core::Result<msgs::SetBoolResponse>& result) {
    if (!result) {
      app_.ui().toast(srf_viz::i18n::text("srf-manipulation.common.moveit_failed_2", result.error().c_str()), core::Tone::Error);
      return;
    }
    const std::string text = srf_viz::i18n::text("srf-manipulation.moveit.look_around_message", srf_viz::i18n::received(result.value().message).c_str());
    model_.set_notice(text);
    app_.ui().toast(text, result.value().success ? core::Tone::Info : core::Tone::Error);
  });
}

}  // namespace srf_manipulation::viz
