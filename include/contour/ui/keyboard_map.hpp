#pragma once
#include <contour/domain/types.hpp>
#include <Qt>
#include <array>
#include <map>
#include <functional>
#include <optional>
#include <string>

namespace contour::ui {
enum class KeyAction { XPlus, XMinus, YPlus, YMinus, ZPlus, ZMinus, Stop, ResetStop,
                       Step001, Step01, Step1, Step10,
                       KeyboardJog, ModeContinuous, ModeStep, Count };
struct KeyboardBindings {
  std::array<int, static_cast<unsigned>(KeyAction::Count)> keys{};
  static KeyboardBindings defaults();
  std::string validate() const;
  domain::Json json() const;
  static KeyboardBindings from_json(const domain::Json &);
};
struct KeyEffect {
  bool consumed{}, changed{}, stop{};
  domain::Vec3 continuous{};
  std::optional<domain::Vec3> step;
  std::optional<double> preset;
  bool toggle_keyboard{};   // Keyboard jog on / off
  std::optional<int> mode;  // 0 continuous, 1 step
};
// Every physical key press keeps its original role until key-up. Releasing Ctrl
// cannot turn a single step into a continuous jog. Auto-repeat never adds motion.
class KeyboardInput {
  KeyboardBindings bindings_{KeyboardBindings::defaults()};
  std::map<int, std::optional<KeyAction>> down_;
public:
  const KeyboardBindings &bindings() const { return bindings_; }
  void bindings(const KeyboardBindings &);
  KeyEffect event(int key, Qt::KeyboardModifiers modifiers, bool press, bool repeat,
                  bool motion_allowed, bool shortcuts_allowed, bool step_mode = false);
  domain::Vec3 vector() const;
  void clear();
  void reconcile_released(const std::function<bool(int)> &physically_down, bool quarantined_only = false);
};
const char *key_action_label(KeyAction);
} // namespace contour::ui
