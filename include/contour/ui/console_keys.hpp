#pragma once
// ContourCNC · Console · Keys — the few widgets the stylesheet alone cannot produce.
// Everything else in the look comes from resources/theme.qss (drop-in).
//
// All colours are passed through a ColorMap so the app's theme_color() keeps owning dark/light:
//   contour::ui::keys::set_color_map([](const QColor &c){ return contour::ui::theme_color(c); });
// After every apply_theme() call:  contour::ui::keys::refresh(window);

#include <QAbstractSlider>
#include <QIcon>
#include <QLabel>
#include <QPushButton>
#include <QWidget>
#include <functional>
#include <vector>

class QDockWidget;
class QGridLayout;
class QHBoxLayout;
class QToolButton;

namespace contour::ui::keys {

using ColorMap = std::function<QColor(const QColor &)>;
void set_color_map(ColorMap map);           // default: identity (dark)
QColor color(const char *dark_hex);         // dark hex -> current theme colour

// ---------------------------------------------------------------- glyph icons
enum class Glyph { ArrowUp, ArrowDown, ArrowLeft, ArrowRight, OpenWindow, Float, Close };
QIcon glyph_icon(Glyph glyph, const QColor &color, int logical_px = 12);
// Remembers glyph + dark colour on the button so refresh() can repaint it after a theme change.
void set_glyph(QAbstractButton *button, Glyph glyph, const char *dark_hex, int logical_px = 12);

// "…" replacement. Strips a trailing "…" from the visible text and shows a small
// "opens a window" glyph on the right instead. The original text is kept in
// property("launchText") and in accessibleName, so tests and screen readers still find it.
void make_launch_button(QAbstractButton *button);
// Same for every QAbstractButton below root whose text ends with "…" (call once after building).
void make_launch_buttons(QWidget *root);

// Repaint all glyph icons and painted kit widgets for the current theme.
void refresh(QWidget *root);

// ---------------------------------------------------------------- dock title bar
// Replaces QDockWidget's native title so titles can be upper-case and carry a hint
// and/or extra widgets (e.g. the Program tabs). Float / close keep working.
// Cockpit (1.13.0): each panel heading carries its own colour and a small picture of what
// the panel is for, so the operator finds Position, Jog, Feed, Spindle or Cycle at a glance.
enum class PanelIcon { None, Position, Jog, Feed, Spindle, Cycle, Toolpath, Program, Messages };
class PanelTitleBar : public QWidget {
  Q_OBJECT
public:
  explicit PanelTitleBar(QDockWidget *dock, const QString &hint = {});
  QHBoxLayout *content() const { return content_; }   // add widgets between title and buttons
  void set_hint(const QString &hint);
  // Colours the title text and a thin line along the top edge, and shows the icon left of the title.
  void set_accent(const QColor &accent, PanelIcon icon);
  QColor accent() const { return accent_; }
  PanelIcon icon() const { return icon_kind_; }
  // Use an existing, app-owned label as the hint (e.g. Console::keyboard_hint_, whose text changes at runtime).
  void use_hint_label(QLabel *label);
  QSize sizeHint() const override;
protected:
  void paintEvent(QPaintEvent *) override;
private:
  QDockWidget *dock_;
  QLabel *title_, *hint_, *icon_;
  QColor accent_;
  PanelIcon icon_kind_ = PanelIcon::None;
  QHBoxLayout *content_;
  QToolButton *float_, *close_;
  void sync();
};
// Installs a PanelTitleBar on the dock and returns it.
PanelTitleBar *install_title_bar(QDockWidget *dock, const QString &hint = {});

// ---------------------------------------------------------------- feed dial
// Override dial, 10–200 %. A QAbstractSlider: connect it exactly like the old QSlider
// (valueChanged <-> override_ spin box). Drag around the arc, wheel, arrow keys, PgUp/PgDn.
class FeedDial : public QAbstractSlider {
  Q_OBJECT
public:
  explicit FeedDial(QWidget *parent = nullptr);
  QSize sizeHint() const override { return {72, 72}; }
  QSize minimumSizeHint() const override { return {64, 64}; }
protected:
  void paintEvent(QPaintEvent *) override;
  void mousePressEvent(QMouseEvent *) override;
  void mouseMoveEvent(QMouseEvent *) override;
  void mouseReleaseEvent(QMouseEvent *) override;
  void wheelEvent(QWheelEvent *) override;
private:
  void set_from_point(QPointF p);
};

// ---------------------------------------------------------------- step presets
// Replaces the jogStepPresets combo with an LED strip of presets. No preset lit = custom step.
class StepPresetBar : public QWidget {
  Q_OBJECT
public:
  explicit StepPresetBar(std::vector<double> values = {.01, .1, 1., 10.}, QWidget *parent = nullptr);
  void sync_to(double step);           // call from step_size_->valueChanged
  int current_index() const;           // -1 = custom
  QSize sizeHint() const override { return {200, 28}; }
signals:
  void preset_chosen(double value);    // set step_size_ and focus_jog()
protected:
  void paintEvent(QPaintEvent *) override;
private:
  std::vector<double> values_;
  std::vector<QPushButton *> buttons_;
};

// ---------------------------------------------------------------- jog keypad
// LED tile in the middle of the keypad showing the current step.
class JogStepReadout : public QLabel {
  Q_OBJECT
public:
  explicit JogStepReadout(QWidget *parent = nullptr);
  void set_step(double mm);
};
struct JogKeys { QPushButton *x_plus, *x_minus, *y_plus, *y_minus, *z_plus, *z_minus; };
// Pendant layout:     .   Y+   .    Z+
//                     X−  STEP X+   Z
//                     .   Y−   .    Z−
// Keeps the existing buttons (text "X+", "X−", … stays exactly the same; tests find them by text),
// adds the arrow glyphs and the axis="z" property. Returns the grid to add to the Jog panel.
QGridLayout *jog_keypad(const JogKeys &keys, JogStepReadout *step);

} // namespace contour::ui::keys
