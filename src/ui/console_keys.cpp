#include <contour/ui/console_keys.hpp>

#include <QApplication>
#include <QButtonGroup>
#include <QDockWidget>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QStyle>
#include <QStyleOption>
#include <QToolButton>
#include <QWheelEvent>
#include <QtMath>
#include <algorithm>
#include <cmath>

namespace contour::ui::keys {
namespace {
ColorMap &color_map() { static ColorMap map = [](const QColor &c) { return c; }; return map; }
constexpr auto glyph_property = "keysGlyph", glyph_color_property = "keysGlyphColor", glyph_size_property = "keysGlyphSize";

void draw_glyph(QPainter &p, Glyph g, const QRectF &r, const QColor &c) {
  p.setRenderHint(QPainter::Antialiasing);
  const double s = r.width();
  auto pt = [&](double x, double y) { return QPointF(r.left() + x * s, r.top() + y * s); };
  QPen pen(c, std::max(1.2, s / 9.), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  switch (g) {
  case Glyph::ArrowUp: case Glyph::ArrowDown: case Glyph::ArrowLeft: case Glyph::ArrowRight: {
    QPolygonF tri{pt(.5, .18), pt(.88, .78), pt(.12, .78)};
    p.save();
    p.translate(r.center());
    p.rotate(g == Glyph::ArrowUp ? 0 : g == Glyph::ArrowRight ? 90 : g == Glyph::ArrowDown ? 180 : 270);
    p.translate(-r.center());
    p.setPen(Qt::NoPen); p.setBrush(c); p.drawPolygon(tri);
    p.restore();
    break;
  }
  case Glyph::OpenWindow: {   // small window with an outward arrow: "opens a window"
    p.setPen(pen); p.setBrush(Qt::NoBrush);
    QPainterPath frame;
    frame.moveTo(pt(.52, .14)); frame.lineTo(pt(.14, .14)); frame.lineTo(pt(.14, .86));
    frame.lineTo(pt(.86, .86)); frame.lineTo(pt(.86, .48));
    p.drawPath(frame);
    p.drawLine(pt(.48, .52), pt(.88, .12));
    p.drawLine(pt(.62, .12), pt(.88, .12));
    p.drawLine(pt(.88, .12), pt(.88, .38));
    break;
  }
  case Glyph::Float:
    p.setPen(QPen(c, std::max(1., s / 11.))); p.setBrush(Qt::NoBrush);
    p.drawRect(QRectF(pt(.1, .32), pt(.68, .9)));
    p.drawPolyline(QPolygonF{pt(.32, .32), pt(.32, .1), pt(.9, .1), pt(.9, .68), pt(.68, .68)});
    break;
  case Glyph::Close:
    p.setPen(pen);
    p.drawLine(pt(.22, .22), pt(.78, .78)); p.drawLine(pt(.78, .22), pt(.22, .78));
    break;
  }
}
void draw_panel_icon(QPainter &p, PanelIcon icon, const QRectF &r, const QColor &c) {
  p.setRenderHint(QPainter::Antialiasing);
  const double s = r.width();
  auto pt = [&](double x, double y) { return QPointF(r.left() + x * s, r.top() + y * s); };
  QPen pen(c, std::max(1.3, s / 10.), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  p.setPen(pen); p.setBrush(Qt::NoBrush);
  switch (icon) {
  case PanelIcon::None: break;
  case PanelIcon::Position:   // cross-hair: where the tool is
    p.drawEllipse(QRectF(pt(.22, .22), pt(.78, .78)));
    p.drawLine(pt(.5, .04), pt(.5, .3)); p.drawLine(pt(.5, .7), pt(.5, .96));
    p.drawLine(pt(.04, .5), pt(.3, .5)); p.drawLine(pt(.7, .5), pt(.96, .5));
    p.setBrush(c); p.drawEllipse(pt(.5, .5), s * .06, s * .06);
    break;
  case PanelIcon::Jog: {      // four arrows: move the axes by hand
    p.setBrush(c);
    for (int k = 0; k < 4; ++k) {
      p.save(); p.translate(r.center()); p.rotate(90. * k); p.translate(-r.center());
      p.drawPolygon(QPolygonF{pt(.5, .04), pt(.68, .26), pt(.32, .26)});
      p.restore();
    }
    p.drawEllipse(pt(.5, .5), s * .08, s * .08);
    break;
  }
  case PanelIcon::Feed:       // gauge with needle: feed rate
    p.drawArc(QRectF(pt(.08, .12), pt(.92, .96)), -30 * 16, 240 * 16);
    p.drawLine(pt(.5, .54), pt(.76, .3));
    p.setBrush(c); p.drawEllipse(pt(.5, .54), s * .08, s * .08);
    break;
  case PanelIcon::Spindle:    // turning arrow: spindle rotation
    p.drawArc(QRectF(pt(.12, .12), pt(.88, .88)), 60 * 16, 290 * 16);
    p.setBrush(c);
    p.drawPolygon(QPolygonF{pt(.6, .0), pt(.86, .2), pt(.56, .32)});
    p.drawEllipse(pt(.5, .5), s * .1, s * .1);
    break;
  case PanelIcon::Cycle:      // play: run the program
    p.setBrush(c);
    p.drawPolygon(QPolygonF{pt(.24, .1), pt(.88, .5), pt(.24, .9)});
    break;
  case PanelIcon::Toolpath:   // a cut path with its end point
    p.drawPolyline(QPolygonF{pt(.06, .84), pt(.3, .3), pt(.52, .7), pt(.74, .18)});
    p.setBrush(c); p.drawEllipse(pt(.84, .16), s * .1, s * .1);
    break;
  case PanelIcon::Program:    // lines of code
    p.drawLine(pt(.08, .2), pt(.92, .2)); p.drawLine(pt(.22, .42), pt(.78, .42));
    p.drawLine(pt(.22, .64), pt(.92, .64)); p.drawLine(pt(.08, .86), pt(.6, .86));
    break;
  case PanelIcon::Messages:   // list of messages
    for (double y : {.22, .5, .78}) {
      p.setBrush(c); p.drawEllipse(pt(.12, y), s * .06, s * .06);
      p.drawLine(pt(.3, y), pt(.92, y));
    }
    break;
  }
}
QColor dark_property_color(const QObject *o) { return o->property(glyph_color_property).value<QColor>(); }
} // namespace

void set_color_map(ColorMap map) { color_map() = std::move(map); }
QColor color(const char *dark_hex) { return color_map()(QColor(dark_hex)); }

QIcon glyph_icon(Glyph glyph, const QColor &c, int px) {
  QIcon icon;
  for (double dpr : {1., 1.5, 2.}) {
    QPixmap pm(QSize(px, px) * dpr);
    pm.setDevicePixelRatio(dpr); pm.fill(Qt::transparent);
    QPainter p(&pm); draw_glyph(p, glyph, QRectF(0, 0, px, px), c);
    icon.addPixmap(pm);
    QColor dim = c; dim.setAlphaF(0.4f);
    QPixmap pd(QSize(px, px) * dpr); pd.setDevicePixelRatio(dpr); pd.fill(Qt::transparent);
    QPainter q(&pd); draw_glyph(q, glyph, QRectF(0, 0, px, px), dim);
    icon.addPixmap(pd, QIcon::Disabled);
  }
  return icon;
}

void set_glyph(QAbstractButton *b, Glyph g, const char *dark_hex, int px) {
  b->setProperty(glyph_property, int(g));
  b->setProperty(glyph_color_property, QColor(dark_hex));
  b->setProperty(glyph_size_property, px);
  b->setIconSize(QSize(px, px));
  b->setIcon(glyph_icon(g, color_map()(QColor(dark_hex)), px));
}

void make_launch_button(QAbstractButton *b) {
  const QString text = b->text();
  if (!text.endsWith(QChar(0x2026))) return;
  b->setProperty("launchText", text);
  if (b->accessibleName().isEmpty()) b->setAccessibleName(text);
  b->setText(text.chopped(1).trimmed());
  b->setLayoutDirection(Qt::RightToLeft);            // icon on the right of the label
  set_glyph(b, Glyph::OpenWindow, "#7F8E9C", 11);
  if (b->toolTip().isEmpty()) b->setToolTip(text.chopped(1).trimmed() + " — opens a window");
}
void make_launch_buttons(QWidget *root) {
  for (auto *b : root->findChildren<QAbstractButton *>()) make_launch_button(b);
}

void refresh(QWidget *root) {
  for (auto *b : root->findChildren<QAbstractButton *>()) {
    const QVariant g = b->property(glyph_property);
    if (!g.isValid()) continue;
    const int px = b->property(glyph_size_property).toInt();
    b->setIcon(glyph_icon(Glyph(g.toInt()), color_map()(dark_property_color(b)), px));
  }
  for (auto *w : root->findChildren<QWidget *>()) w->update();
}

// ---------------------------------------------------------------- PanelTitleBar
PanelTitleBar::PanelTitleBar(QDockWidget *dock, const QString &hint) : QWidget(dock), dock_(dock) {
  setObjectName("panelTitleBar");
  setAttribute(Qt::WA_StyledBackground);
  auto *row = new QHBoxLayout(this);
  row->setContentsMargins(10, 0, 8, 0);
  row->setSpacing(7);
  title_ = new QLabel; title_->setObjectName("panelTitle");
  icon_ = new QLabel; icon_->setObjectName("panelIcon"); icon_->setFixedSize(16, 16); icon_->hide();
  hint_ = new QLabel; hint_->setObjectName("panelHint"); hint_->setWordWrap(true);
  hint_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  hint_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  content_ = new QHBoxLayout; content_->setSpacing(2); content_->setContentsMargins(0, 0, 0, 0);
  float_ = new QToolButton; close_ = new QToolButton;
  for (auto *b : {float_, close_}) { b->setObjectName("panelTitleButton"); b->setFocusPolicy(Qt::NoFocus); b->setAutoRaise(true); }
  float_->setToolTip("Float / dock panel"); close_->setToolTip("Close panel (Panels menu reopens it)");
  set_glyph(float_, Glyph::Float, "#C8D3DD", 10);
  set_glyph(close_, Glyph::Close, "#C8D3DD", 10);
  row->addWidget(icon_);
  row->addWidget(title_);
  row->addLayout(content_);
  row->addWidget(hint_, 1);
  row->addWidget(float_);
  row->addWidget(close_);
  connect(float_, &QToolButton::clicked, dock, [dock] { dock->setFloating(!dock->isFloating()); });
  connect(close_, &QToolButton::clicked, dock, &QDockWidget::close);
  connect(dock, &QDockWidget::windowTitleChanged, this, [this] { sync(); });
  connect(dock, &QDockWidget::featuresChanged, this, [this] { sync(); });
  set_hint(hint);
  sync();
}
void PanelTitleBar::set_hint(const QString &hint) { hint_->setText(hint); hint_->setVisible(!hint.isEmpty()); }
void PanelTitleBar::use_hint_label(QLabel *label) {
  auto *row = static_cast<QHBoxLayout *>(layout());
  const int at = row->indexOf(hint_);
  row->removeWidget(hint_); hint_->deleteLater();
  hint_ = label;
  // Cockpit: narrow deck panels let a long hint wrap onto a second line instead of losing its start.
  hint_->setObjectName("panelHint"); hint_->setWordWrap(true);
  hint_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  hint_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  row->insertWidget(at, hint_, 1); hint_->show();
}
void PanelTitleBar::set_accent(const QColor &accent, PanelIcon icon) {
  accent_ = accent; icon_kind_ = icon;
  // The title bars are dark slate in both themes, so the accent is the same in light and dark.
  title_->setStyleSheet(accent.isValid() ? QString("color: %1;").arg(accent.name()) : QString());
  if (icon == PanelIcon::None || !accent.isValid()) { icon_->hide(); update(); return; }
  const double dpr = 2.;
  QPixmap pm(QSize(16, 16) * dpr); pm.setDevicePixelRatio(dpr); pm.fill(Qt::transparent);
  { QPainter p(&pm); draw_panel_icon(p, icon, QRectF(1.5, 1.5, 13, 13), accent); }
  icon_->setPixmap(pm); icon_->show();
  update();
}
void PanelTitleBar::sync() {
  title_->setText(dock_->windowTitle().toUpper());
  float_->setVisible(dock_->features() & QDockWidget::DockWidgetFloatable);
  close_->setVisible(dock_->features() & QDockWidget::DockWidgetClosable);
}
QSize PanelTitleBar::sizeHint() const { return {QWidget::sizeHint().width(), 32}; }
void PanelTitleBar::paintEvent(QPaintEvent *) {
  QStyleOption o; o.initFrom(this); QPainter p(this);
  style()->drawPrimitive(QStyle::PE_Widget, &o, &p, this);
  if (accent_.isValid()) {            // accent line along the rounded top edge
    p.setRenderHint(QPainter::Antialiasing);
    QPainterPath clip; clip.addRoundedRect(QRectF(rect()), 5, 5);
    p.setClipPath(clip);
    p.fillRect(QRectF(0, 0, width(), 2), accent_);
  }
}
PanelTitleBar *install_title_bar(QDockWidget *dock, const QString &hint) {
  auto *bar = new PanelTitleBar(dock, hint);
  dock->setTitleBarWidget(bar);
  return bar;
}

// ---------------------------------------------------------------- FeedDial
namespace { constexpr double start_deg = 225., span_deg = 270.; }
FeedDial::FeedDial(QWidget *parent) : QAbstractSlider(parent) {
  setObjectName("feedDial");
  setRange(10, 200); setValue(100); setSingleStep(1); setPageStep(10);
  setFocusPolicy(Qt::NoFocus);       // never steal keyboard-jog focus
  setCursor(Qt::PointingHandCursor);
  setAccessibleName("Feed override dial");
  setToolTip("Feed override · drag around the dial or use the wheel · 10–200 %");
  connect(this, &QAbstractSlider::valueChanged, this, qOverload<>(&QWidget::update));
}
void FeedDial::paintEvent(QPaintEvent *) {
  QPainter p(this); p.setRenderHint(QPainter::Antialiasing);
  const double side = std::min(width(), height()) - 8.;
  const QRectF r((width() - side) / 2., (height() - side) / 2., side, side);
  const double t = double(value() - minimum()) / std::max(1, maximum() - minimum());
  const double stroke = std::max(5., side / 9.);
  QPen track(color("#05080B"), stroke, Qt::SolidLine, Qt::RoundCap);
  p.setPen(track); p.drawArc(r, int(start_deg * 16), int(-span_deg * 16));
  QPen edge(color("#1B252F"), 1.); p.setPen(edge); p.setBrush(Qt::NoBrush);
  QColor accent = isEnabled() ? color("#2DB7CC") : color("#3A4651");
  p.setPen(QPen(accent, stroke, Qt::SolidLine, Qt::RoundCap));
  p.drawArc(r, int(start_deg * 16), int(-span_deg * t * 16));
  // ticks at 10, 100, 200 %
  p.setPen(QPen(color("#66737F"), 1.5, Qt::SolidLine, Qt::RoundCap));
  const QPointF c = r.center(); const double ro = side / 2. + 4., ri = side / 2. - stroke / 2. - 2.;
  for (int v : {10, 100, 200}) {
    const double a = qDegreesToRadians(start_deg - span_deg * double(v - minimum()) / (maximum() - minimum()));
    p.drawLine(QPointF(c.x() + std::cos(a) * ri * 1.12, c.y() - std::sin(a) * ri * 1.12),
               QPointF(c.x() + std::cos(a) * ro, c.y() - std::sin(a) * ro));
  }
  QFont f("Bahnschrift"); f.setPixelSize(int(side * .3)); f.setWeight(QFont::DemiBold);
  p.setFont(f); p.setPen(color("#DCE4EB"));
  p.drawText(QRectF(r.left(), r.top() + side * .26, side, side * .36), Qt::AlignCenter, QString::number(value()));
  QFont u("Segoe UI"); u.setPixelSize(std::max(9, int(side * .13))); p.setFont(u); p.setPen(color("#66737F"));
  p.drawText(QRectF(r.left(), r.top() + side * .6, side, side * .18), Qt::AlignCenter, "%");
}
void FeedDial::set_from_point(QPointF pos) {
  const QPointF c = rect().center();
  double a = qRadiansToDegrees(std::atan2(c.y() - pos.y(), pos.x() - c.x()));   // 0 = east, ccw +
  double from_start = start_deg - a; while (from_start < -45.) from_start += 360.; while (from_start >= 315.) from_start -= 360.;
  const double t = std::clamp(from_start / span_deg, 0., 1.);
  setValue(int(std::lround(minimum() + t * (maximum() - minimum()))));
  triggerAction(QAbstractSlider::SliderMove);
}
void FeedDial::mousePressEvent(QMouseEvent *e) { if (e->button() == Qt::LeftButton) { setSliderDown(true); set_from_point(e->position()); } }
void FeedDial::mouseMoveEvent(QMouseEvent *e) { if (e->buttons() & Qt::LeftButton) set_from_point(e->position()); }
void FeedDial::mouseReleaseEvent(QMouseEvent *e) { if(e->button()==Qt::LeftButton) {setSliderDown(false);e->accept();} }
void FeedDial::wheelEvent(QWheelEvent *e) { setValue(value() + (e->angleDelta().y() > 0 ? pageStep() : -pageStep())); e->accept(); }

// ---------------------------------------------------------------- StepPresetBar
StepPresetBar::StepPresetBar(std::vector<double> values, QWidget *parent) : QWidget(parent), values_(std::move(values)) {
  setObjectName("segmentedChoice");
  setAttribute(Qt::WA_StyledBackground);
  setToolTip("Jog step presets · keyboard 1, 2, 3, 4 (customizable). No preset lit = custom step.");
  auto *row = new QHBoxLayout(this); row->setContentsMargins(2, 2, 2, 2); row->setSpacing(2);
  auto *group = new QButtonGroup(this); group->setExclusive(false);
  for (double v : values_) {
    auto *b = new QPushButton(QString::number(v));
    b->setObjectName("segment"); b->setCheckable(true); b->setFocusPolicy(Qt::NoFocus);
    b->setAccessibleName(QString("Jog step %1 mm").arg(v));
    row->addWidget(b, 1); buttons_.push_back(b);
    connect(b, &QPushButton::clicked, this, [this, v] { sync_to(v); emit preset_chosen(v); });
  }
}
void StepPresetBar::sync_to(double step) {
  for (size_t i = 0; i < values_.size(); ++i) buttons_[i]->setChecked(std::abs(values_[i] - step) < 1e-9);
}
int StepPresetBar::current_index() const {
  for (size_t i = 0; i < buttons_.size(); ++i) if (buttons_[i]->isChecked()) return int(i);
  return -1;
}
void StepPresetBar::paintEvent(QPaintEvent *) {
  QStyleOption o; o.initFrom(this); QPainter p(this);
  style()->drawPrimitive(QStyle::PE_Widget, &o, &p, this);
}

// ---------------------------------------------------------------- jog keypad
JogStepReadout::JogStepReadout(QWidget *parent) : QLabel(parent) {
  setObjectName("jogStepReadout");
  setAlignment(Qt::AlignCenter);
  setTextFormat(Qt::RichText);
  setAccessibleName("Current jog step");
  set_step(.1);
}
void JogStepReadout::set_step(double mm) {
  setText(QString("<div style='font-family:Segoe UI;font-size:8px;font-weight:700;color:#6B7884;letter-spacing:1px'>STEP</div>"
                  "<div>%1</div>").arg(QString::number(mm, 'f', mm < .01 ? 3 : 3)));
}
QGridLayout *jog_keypad(const JogKeys &k, JogStepReadout *step) {
  auto *g = new QGridLayout;
  g->setHorizontalSpacing(5); g->setVerticalSpacing(5);
  struct Place { QPushButton *b; int row, col; Glyph glyph; bool z; };
  for (const Place &pl : {Place{k.y_plus, 0, 1, Glyph::ArrowUp, false}, Place{k.x_minus, 1, 0, Glyph::ArrowLeft, false},
                          Place{k.x_plus, 1, 2, Glyph::ArrowRight, false}, Place{k.y_minus, 2, 1, Glyph::ArrowDown, false},
                          Place{k.z_plus, 0, 4, Glyph::ArrowUp, true}, Place{k.z_minus, 2, 4, Glyph::ArrowDown, true}}) {
    pl.b->setProperty("axis", pl.z ? "z" : "xy");
    pl.b->setMinimumHeight(38);   // 1.14: larger keys; theme.qss sets the same (its min-height wins)
    set_glyph(pl.b, pl.glyph, pl.z ? "#7CC4FF" : "#2DB7CC", 12);
    g->addWidget(pl.b, pl.row, pl.col);
  }
  if (step) g->addWidget(step, 1, 1);
  auto *z = new QLabel("Z"); z->setObjectName("zColumnLabel");
  g->addWidget(z, 1, 4);
  g->setColumnMinimumWidth(3, 4);
  for (int c : {0, 1, 2, 4}) g->setColumnStretch(c, 1);
  return g;
}

} // namespace contour::ui::keys
