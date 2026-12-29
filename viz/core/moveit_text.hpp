#pragma once

// MoveIt 화면의 글 규칙 (Qt · 웹 · 터미널이 같이 읽는다): moveit_state 읽기 · 상태 글의 뜻 · 옆면 좌표. Qt 와 상관없는 순수 함수. 시험: tests/test_moveit.cpp
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/util/json.hpp"
#include "srf_viz/core/tone.hpp"

namespace srf_manipulation::viz {

inline constexpr double kPi = 3.14159265358979323846;

// moveit_state 한 줄: "tcp=x,y,z;pitch=deg;[rpy=r,p,y;]frame=base_link;grip=mm;points=N;duration=s;index=i;executing=0/1;has_plan=0/1;err=0/1;touch=…"
struct MoveitState {
  std::optional<std::array<double, 3>> tcp;  // 손끝 (frame, m). 아직 모르면 nullopt
  std::optional<std::array<double, 3>> rpy;  // 손끝이 돌아간 각 (deg): 관절이 4 개가 아닌 팔만 — 4 개면 좌우 방향은 자리가 정한다
  std::string frame = "base_link";            // 목표를 재는 틀
  double pitch = 0.0;                         // deg
  double grip_mm = 0.0;
  int points = 0;
  int index = 0;
  bool executing = false;
  bool has_plan = false;
  bool error = false;  // 팔 오류 (err=1)
};

namespace detail {
// "key=value;key=value" → {key: value}
inline std::map<std::string, std::string> fields(const std::string& text) {
  std::map<std::string, std::string> out;
  std::size_t begin = 0;
  while (begin <= text.size()) {
    std::size_t end = text.find(';', begin);
    if (end == std::string::npos) end = text.size();
    const std::string part = text.substr(begin, end - begin);
    if (const auto equal = part.find('='); equal != std::string::npos) out[part.substr(0, equal)] = part.substr(equal + 1);
    begin = end + 1;
  }
  return out;
}

// "a,b,c" → 숫자 셋 (모자라거나 숫자가 아니면 nullopt — 예: "tcp=-" · 관절을 모를 때의 "tcp=nan,nan,nan")
inline std::optional<std::array<double, 3>> triple(const std::string& text) {
  std::array<double, 3> out{};
  std::size_t begin = 0;
  for (std::size_t i = 0; i < 3; ++i) {
    std::size_t end = text.find(',', begin);
    if (i < 2 && end == std::string::npos) return std::nullopt;
    if (end == std::string::npos) end = text.size();
    char* stop = nullptr;
    const std::string part = text.substr(begin, end - begin);
    out[i] = std::strtod(part.c_str(), &stop);
    if (part.empty() || stop == part.c_str() || !std::isfinite(out[i])) return std::nullopt;
    begin = end + 1;
  }
  return out;
}
}  // namespace detail

inline MoveitState parse_state(const std::string& text) {
  const auto f = detail::fields(text);
  const auto number = [&f](const char* key) {
    const auto it = f.find(key);
    return it == f.end() ? 0.0 : std::strtod(it->second.c_str(), nullptr);
  };
  MoveitState state;
  if (const auto it = f.find("tcp"); it != f.end()) state.tcp = detail::triple(it->second);
  if (const auto it = f.find("rpy"); it != f.end()) state.rpy = detail::triple(it->second);
  if (const auto it = f.find("frame"); it != f.end()) state.frame = it->second;
  state.pitch = state.rpy ? (*state.rpy)[1] : number("pitch");
  state.grip_mm = number("grip");
  state.points = static_cast<int>(number("points"));
  state.index = static_cast<int>(number("index"));
  state.executing = number("executing") != 0.0;
  state.has_plan = number("has_plan") != 0.0;
  state.error = number("err") != 0.0;
  return state;
}

// 상태 글의 뜻 (웹 moveit.js 와 같은 말 찾기): 실패 말 → 빨강, 된 말 → 초록, 그 밖 → 노랑
inline srf_viz::core::Tone status_tone(const std::string& text) {
  std::string low;
  for (const char c : text) low += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  const auto has = [&low](const char* word) { return low.find(word) != std::string::npos; };
  if (has("fail") || has("error") || has("reject") || has("abort")) return srf_viz::core::Tone::Error;
  if (has("ok") || has("done") || has("succeed") || has("ready")) return srf_viz::core::Tone::Good;
  return srf_viz::core::Tone::Warn;
}

// 옆면의 가로 (반지름): 목표가 보는 방향 (yaw) 으로 잰 점의 자리. 그 방향에 있는 점은 목표와 같은 평면에 든다
inline double radius_along(double x, double y, double yaw) { return x * std::cos(yaw) + y * std::sin(yaw); }

// moveit_planner/list_plugins 의 JSON → 플래너 고르는 칸 (web moveit.js plannerChoice 와 같다). 여기 플래너의 id 는 type 그대로라 available 이 목록의 전부다
struct PlannerChoice {
  std::vector<std::string> types;  // set_plugin 에 줄 글
  std::string current;             // 지금 것. 비었으면 아직 모른다
  std::string description;         // 지금 것의 설명 (번역 전)
};
inline PlannerChoice planner_choice(const std::string& json) {
  const auto parsed = srf_engine::Json::parse(json).value_or(srf_engine::Json::object());
  PlannerChoice out;
  out.current = parsed["current"].as_string();
  for (const auto& item : parsed["available"].as_array()) {
    out.types.push_back(item["type"].as_string());
    if (out.types.back() == out.current) out.description = item["description"].as_string();
  }
  return out;
}
inline std::string planner_name(const std::string& type) { return type.substr(type.rfind('/') + 1); }  // '/' 가 없으면 npos + 1 = 0: 그대로

// set_plugin 의 답 {ok, error} → 안 된 까닭 ("" = 됐다)
inline std::string switch_error(const std::string& json) {
  const auto answer = srf_engine::Json::parse(json);
  if (!answer) return "?";
  return (*answer)["ok"].as_bool() ? std::string() : (*answer)["error"].as_string();
}

}  // namespace srf_manipulation::viz
