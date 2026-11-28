#include <contour/ui/keyboard_map.hpp>
#include <algorithm>
#include <set>
#include <stdexcept>
#include <vector>

namespace contour::ui {
KeyboardBindings KeyboardBindings::defaults() {
  return {{{Qt::Key_Right, Qt::Key_Left, Qt::Key_Up, Qt::Key_Down, Qt::Key_PageUp,
            Qt::Key_PageDown, Qt::Key_Escape, Qt::Key_F1, Qt::Key_1, Qt::Key_2,
            Qt::Key_3, Qt::Key_4, Qt::Key_K, Qt::Key_C, Qt::Key_S}}};
}
const char *key_action_label(KeyAction a) {
  static constexpr const char *labels[]{"X positive", "X negative", "Y positive", "Y negative",
    "Z positive", "Z negative", "Stop / disable", "Reset shortcut (stop / disable only)",
    "Step 0.01 mm", "Step 0.1 mm", "Step 1 mm", "Step 10 mm",
    "Keyboard jog on / off", "Keyboard mode: Continuous", "Keyboard mode: Step"};
  return labels[static_cast<unsigned>(a)];
}
std::string KeyboardBindings::validate() const {
  if (keys[static_cast<unsigned>(KeyAction::Stop)] != Qt::Key_Escape)
    return "Escape remains the Stop key.";
  std::set<int> used;
  for (int key : keys) {
    if (key <= 0 || key == Qt::Key_unknown || key == Qt::Key_Control || key == Qt::Key_Shift ||
        key == Qt::Key_Alt || key == Qt::Key_Meta || (key & Qt::KeyboardModifierMask))
      return "Use one unmodified key per action; Ctrl is reserved for single steps.";
    if (!used.insert(key).second)
      return "Two actions use the same key. Choose a unique key for every action.";
  }
  return {};
}
domain::Json KeyboardBindings::json() const { return {{"schema", 1}, {"keys", keys}}; }
KeyboardBindings KeyboardBindings::from_json(const domain::Json &j) {
  if (j.value("schema", 0) != 1) throw std::runtime_error("Unknown keyboard mapping version");
  KeyboardBindings value;
  const auto saved = j.at("keys").get<std::vector<int>>();
  const auto before = static_cast<std::size_t>(KeyAction::KeyboardJog);
  if (saved.size() != value.keys.size() && saved.size() != before)
    throw std::runtime_error("Unknown keyboard mapping size");
  std::copy(saved.begin(), saved.end(), value.keys.begin());
  if (saved.size() == before) {
    // A mapping saved before the keyboard-jog and mode shortcuts existed: give each new
    // action the first of its candidate keys that the operator's mapping does not use.
    static constexpr int candidates[3][3]{{Qt::Key_K, Qt::Key_J, Qt::Key_F6},
                                          {Qt::Key_C, Qt::Key_H, Qt::Key_F7},
                                          {Qt::Key_S, Qt::Key_T, Qt::Key_F8}};
    for (std::size_t i = 0; i < 3; ++i) {
      const auto used = value.keys.begin() + before + i;
      auto free = [&](int key) { return std::find(value.keys.begin(), used, key) == used; };
      for (int key : candidates[i])
        if (!value.keys[before + i] && free(key))
          value.keys[before + i] = key;
      // All three taken: any unused letter or function key, so the saved mapping still loads.
      for (int key = Qt::Key_A; key <= Qt::Key_Z && !value.keys[before + i]; ++key)
        if (free(key))
          value.keys[before + i] = key;
      for (int key = Qt::Key_F2; key <= Qt::Key_F12 && !value.keys[before + i]; ++key)
        if (free(key))
          value.keys[before + i] = key;
    }
  }
  if (const auto error = value.validate(); !error.empty()) throw std::runtime_error(error);
  return value;
}
void KeyboardInput::bindings(const KeyboardBindings &b) {
  if (const auto error = b.validate(); !error.empty()) throw std::runtime_error(error);
  clear(); bindings_ = b;
}
domain::Vec3 KeyboardInput::vector() const {
  domain::Vec3 v{};
  for (const auto &[key, action] : down_)
    if (action && static_cast<unsigned>(*action) < 6) {
      const auto index = static_cast<unsigned>(*action);
      v[index / 2] += index % 2 ? -1. : 1.;
    }
  for (auto &x : v) x = std::clamp(x, -1., 1.);
  return v;
}
void KeyboardInput::clear() {
  // Keep pressed-key tombstones: focus regain or a modifier change never re-arms
  // a key which has not been physically released.
  for (auto &[key, action] : down_) action.reset();
}
void KeyboardInput::reconcile_released(const std::function<bool(int)> &physically_down, bool quarantined_only) {
  for(auto it=down_.begin();it!=down_.end();)
    if((!quarantined_only || !it->second) && !physically_down(it->first)) it=down_.erase(it); else ++it;
}
KeyEffect KeyboardInput::event(int key, Qt::KeyboardModifiers mods, bool press, bool repeat,
                               bool motion_allowed, bool shortcuts_allowed, bool step_mode) {
  KeyEffect e;
  const auto old = vector();
  if(!press && !repeat && down_.contains(key)) {
    down_.erase(key); e.consumed=true; e.continuous=vector(); e.changed=old!=e.continuous;
    return e;
  }
  auto found = std::find(bindings_.keys.begin(), bindings_.keys.end(), key);
  if (found == bindings_.keys.end()) return e;
  auto action = static_cast<KeyAction>(found - bindings_.keys.begin());
  if (repeat) { e.consumed = down_.contains(key); return e; }
  if (!press) {
    e.consumed = down_.erase(key) != 0;
  } else if (down_.contains(key)) {
    e.consumed = true;
  } else if (action == KeyAction::Stop ||
             (action == KeyAction::ResetStop && shortcuts_allowed && mods == Qt::NoModifier)) {
    down_[key] = std::nullopt; e.consumed = e.stop = true; clear();
  } else if (static_cast<unsigned>(action) < 6 && motion_allowed &&
             (mods == Qt::NoModifier || mods == Qt::ControlModifier)) {
    e.consumed = true;
    if (mods == Qt::ControlModifier || step_mode) {
      down_[key] = std::nullopt;
      domain::Vec3 direction{};
      const auto index = static_cast<unsigned>(action);
      direction[index / 2] = index % 2 ? -1. : 1.;
      // Do not splice a step into an already held continuous gesture.
      if (old == domain::Vec3{}) e.step = direction;
    } else down_[key] = action;
  } else if (static_cast<unsigned>(action) >= static_cast<unsigned>(KeyAction::KeyboardJog) &&
             shortcuts_allowed && mods == Qt::NoModifier) {
    if (action == KeyAction::KeyboardJog) e.toggle_keyboard = true;
    else e.mode = action == KeyAction::ModeStep ? 1 : 0;
    e.consumed = true; down_[key] = std::nullopt;
  } else if (static_cast<unsigned>(action) >= static_cast<unsigned>(KeyAction::Step001) &&
             static_cast<unsigned>(action) <= static_cast<unsigned>(KeyAction::Step10) &&
             shortcuts_allowed && mods == Qt::NoModifier) {
    static constexpr double presets[]{.01, .1, 1., 10.};
    e.preset = presets[static_cast<unsigned>(action) - static_cast<unsigned>(KeyAction::Step001)];
    e.consumed = true; down_[key] = std::nullopt;
  }
  e.continuous = vector(); e.changed = old != e.continuous;
  return e;
}
} // namespace contour::ui
