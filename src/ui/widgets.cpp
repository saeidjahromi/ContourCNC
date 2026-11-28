#include <contour/ui/console_keys.hpp>
#include <QApplication>
#include <QFile>
#include <QFontDatabase>
#include <QPainter>
#include <QPalette>
#include <QResizeEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QFrame>
#include <QLabel>
#include <QProgressBar>
#include <QVBoxLayout>
#include <QHash>
#include <QRegularExpression>
#include <QtConcurrent>
#include <algorithm>
#include <cmath>
#include <contour/ui.hpp>
static void initialize_icons() { Q_INIT_RESOURCE(contour_icons); }

namespace contour::ui {
namespace {
bool light_theme{}; // UI thread only; worker render jobs receive resolved colors.
const QHash<QRgb,QRgb> &light_colors() {
  static const auto colors=[] {
    QHash<QRgb,QRgb> result;
    const std::pair<const char *,const char *> values[]{
      // Console Keys: light-mode LED wells are pale.
      {"#05080B","#F9FBFD"},{"#1B252F","#B0BDC8"},{"#E3EAF0","#1D2B36"},
      {"#6B7884","#596C7A"},{"#8FE5B4","#146A41"},{"#F0C27A","#855508"},
      {"#121A21","#E1E7ED"},{"#56616B","#8795A0"},{"#8C99A5","#728291"},
      {"#1F5C66","#BEDAE1"},{"#3D7A57","#B9D7C3"},
      // Console Keys v2: machine well, machine digits, key trays, tray border.
      {"#0B0905","#FBF4E4"},{"#F3D9A6","#5A3F0C"},{"#0F161C","#EDF1F4"},{"#1E2A34","#C9D3DC"},
      // Cockpit (1.13.0): position blue, machine yellow and its edge.
      {"#4BA3FF","#1D63C4"},{"#F2D44E","#6E5A00"},{"#E0C23C","#A88A12"},
// ContourCNC · Console · Keys — dark -> light colour table.
// Older pairs stay so colours still hard-coded in .cpp files keep working.
// Colours that are deliberately NOT listed stay identical in both themes:
//   LED panels  #05080B #1B252F #E3EAF0 #6B7884 #8FE5B4 #F0C27A #121A21 #56616B #8C99A5 #1F5C66 #3D7A57
//   signal keys #36AE63 #2A8F4F #17532D #0F3B20 #3BBA6B #23793F (Cycle Start)
//               #E4AE48 #C98F25 #7A5410 #5A3D0A #EDBA57 #B07D1E #1C1406 (Cycle Pause)
//               #D9434A #B72E35 #6E1519 #4A0E11 #E24E55 #8F2228 #EF5A60 #CF3A40 #8A1C22 #F28C91 #FFD6D8 (Stop / Reset)
//   #FFFFFF
// Title bars stay dark slate in the light theme (Console look): #1D2832 -> #2F3D4A and its text stays light.
      // surfaces
      {"#0B1015","#CBD3DB"},{"#111820","#EDF1F4"},{"#151D25","#F3F5F7"},{"#10171D","#FFFFFF"},{"#131B22","#F6F8FA"},
      {"#1D2832","#2F3D4A"},{"#25313C","#AEB9C3"},{"#202A34","#D8DEE4"},{"#1E2934","#E1E7ED"},
      // text
      {"#DCE4EB","#18212A"},{"#9AA8B5","#4C5864"},{"#7F8E9C","#6E7A86"},{"#66737F","#8A95A0"},{"#4A5661","#A9B3BC"},
      {"#C8D3DD","#E9EFF4"},{"#7F8E9D","#AEBBC6"},{"#2A3846","#3D4D5C"},
      // keys
      {"#25303A","#FFFFFF"},{"#1C252E","#E7ECF0"},{"#0A0F14","#9DA9B4"},{"#05080A","#8E9BA7"},
      {"#2C3945","#F6F9FB"},{"#222C36","#DDE3E9"},{"#172028","#D3DAE1"},
      {"#182028","#E6EAEE"},{"#121920","#C9D1D8"},
      {"#2C3946","#B7C1CA"},{"#3B4B59","#9EAAB5"},{"#33414E","#AEB9C3"},
      // state strip
      {"#3A4651","#A4AFB9"},{"#283139","#CED5DC"},{"#3CCB6E","#1E9A4E"},{"#2E6B47","#86CFA3"},{"#7C8A96","#6B7783"},
      // accent
      {"#2DB7CC","#0E8DA3"},{"#04161A","#FFFFFF"},{"#13606B","#0B6E80"},{"#45C6D9","#1499AF"},{"#2399AB","#0B7A8C"},
      {"#17414A","#BFDDE3"},{"#5F8E97","#5D8C95"},{"#123239","#A9CCD3"},
      {"#173A44","#CDEBF0"},{"#E3F6F9","#0B4F5A"},{"#9EE6F1","#0B6878"},{"#7CC4FF","#1D5FD1"},
      // disabled signal keys
      {"#2A2618","#EEE8D8"},{"#7E7354","#8C7D52"},{"#1F1C12","#D8CFB5"},
      {"#3A1E22","#F1DADC"},{"#B9898D","#9E5A60"},{"#2B1518","#DDB8BB"},
      // Reset dim phase (flashing while motion is disabled)
      {"#4A1D22","#F0CFD2"},{"#F2C4C7","#8E2329"},{"#5E2329","#D9A3A8"},
      // notices
      {"#193A2C","#DDF3E5"},{"#7FE0A2","#146A36"},{"#2F6B47","#86CFA3"},
      {"#3A1A1E","#F9E1E3"},{"#F2A3A8","#9A2530"},{"#6E2A30","#E3A9AE"},
      {"#3A2F17","#F7EDD3"},{"#EBC77A","#7A5410"},{"#6E5522","#D9BE7E"},
      // painted surfaces (Toolpath canvas, window backdrop)
      {"#080C10","#F9FAFB"},{"#141C24","#E3E8ED"},{"#2E3A45","#C4CCD4"},

      {"#1D2328","#F1F4F6"},{"#262E35","#FFFFFF"},{"#20282E","#FFFFFF"},
      {"#E9EEF2","#20313B"},{"#B3BDC6","#586A76"},{"#A5B0B8","#6A7B87"},
      {"#36414B","#E4EAEE"},{"#53616B","#AAB9C3"},{"#3E4952","#CDD7DE"},
      {"#43515D","#D5E1E8"},{"#81939D","#748D9B"},{"#263F4B","#CCDDE6"},
      {"#8AC6D6","#196E84"},{"#8D98A1","#6E7B84"},{"#2C353D","#E5EBEF"},
      {"#303C44","#E0E9EE"},{"#17262D","#FFFFFF"},{"#A5D5E0","#1B7E96"},
      {"#B9E3EE","#174E65"},{"#6EACBD","#155C70"},{"#354C56","#D5E2E9"},
      {"#9AAFB8","#647C88"},{"#465B65","#B7C8D1"},{"#C8ECCE","#186141"},
      {"#F6D9A9","#86601A"},{"#213C2C","#DFEEE3"},{"#628E72","#3E805A"},
      {"#B5DEBA","#256542"},{"#2D373F","#DFE7EC"},{"#3B4B56","#CFDEE7"},
      {"#EDCE99","#845D17"},{"#334D3D","#D8E8DC"},{"#A7BDAE","#537560"},
      {"#415B4B","#9DB7A7"},{"#314953","#D6E7F0"},{"#303D45","#E0E8ED"},
      {"#92A8B0","#526C79"},{"#465861","#AABDC7"},
      {"#685B36","#ECE4D3"},{"#C2B48F","#786842"},{"#776944","#C9BC9E"},
      {"#673A40","#EAD6D8"},{"#D8B0B4","#895860"},{"#8C5059","#BC969C"},
      {"#29414C","#DEEAF0"},{"#243B2E","#E2F0E6"},{"#B7DCC1","#245E3B"},
      {"#293F49","#DEEAF0"},{"#C7DFE8","#315565"},
      {"#4E2F32","#F9E3E5"},{"#F4BBC1","#922C3B"},{"#473D26","#F6EDD7"},
      {"#E8CE90","#7A5717"},{"#30281C","#F6EDD7"},{"#303A42","#E5EBEF"},
      {"#C2CCD3","#526773"},{"#232B31","#EDF1F4"},{"#79858F","#74828C"},
      {"#748893","#6F8C9B"},{"#63717B","#A4B5C0"},{"#4D5C66","#D3DEE5"},
      {"#171D22","#BBC9D2"},{"#11171B","#A4B5BF"},{"#B3BEDB","#5D529B"},
      {"#E0F2F6","#2D8195"},
      // Canvas colors, including reference layers and the thin tool marker.
      {"#182329","#F9FBFC"},{"#2D3B43","#E0E7EB"},{"#CFDDE1","#425866"},
      {"#C6D8DF","#425866"},{"#D8CCA9","#80672F"},{"#B79C67","#907746"},
      {"#879CA7","#536F80"},{"#F0C579","#A65100"},{"#9BAFB8","#667D8B"},
      {"#14232B","#FFFFFF"},{"#10191E","#FFFFFF"},{"#9CB3E0","#586FB2"},
      {"#68D8C6","#007B69"},{"#E7AE74","#A56A27"},{"#C8B8ED","#7862A5"}
    };
    for(const auto &[from,to]:values)if(!result.contains(QColor(from).rgb()))result.insert(QColor(from).rgb(),QColor(to).rgb());
    return result;
  }();
  return colors;
}
}
ReferenceNotice reference_notice(int trust, bool review_ack, bool position_kept,
                                 const QString &reason) {
  const bool review = trust == 2 && !review_ack;
  ReferenceNotice n;
  n.warning = review;
  // 1.12.0: plain words. A kept position after a controller restart is a quiet note.
  n.text = trust < 0 ? QString("Home mapping loads on connection")
           : review  ? QString("Check the machine position")
           : trust == 0 ? QString("Set Home once at the physical reference")
           : position_kept ? QString("Last position kept")
                        : QString("Machine Home retained");
  if (trust == 1 && position_kept)
    n.tooltip = QString("The controller was switched off and on. ContourCNC kept the last machine "
                        "and work numbers.");
  if (review)
    n.tooltip = QString("%1. Check the machine position before you move or run, and set Home again "
                        "if it is off. Nothing is blocked.")
                    .arg(reason.isEmpty() ? QString("Home was kept after an interruption") : reason);
  return n;
}
QColor theme_color(const QColor &color) {
  if(!light_theme)return color;
  auto value=QColor::fromRgb(light_colors().value(color.rgb(),color.rgb()));
  value.setAlpha(color.alpha());return value;
}
QString theme_stylesheet(const QString &source) {
  if(!light_theme)return source;
  static const QRegularExpression hex("#[0-9a-fA-F]{6}\\b");
  auto matches=hex.globalMatch(source);QString result;qsizetype previous{};
  while(matches.hasNext()) {
    auto match=matches.next();result+=source.mid(previous,match.capturedStart()-previous);
    result+=theme_color(QColor(match.captured())).name();previous=match.capturedEnd();
  }
  return result+source.mid(previous);
}
QVariant CodeModel::data(const QModelIndex &i, int role) const {
  if (!i.isValid() || i.row() >= lines.size())
    return {};
  if (role == Qt::DisplayRole)
    return QString("%1  %2").arg(i.row() + 1, 6).arg(lines.at(i.row()));
  if (role == Qt::FontRole) {
    QFont font("Consolas");
    font.setPixelSize(13);
    return font;
  }
  if (role == Qt::BackgroundRole && i.row() + 1 == paused_line_)
    return theme_color(QColor("#7A5410")); // Waiting here: the program-stop line.
  if (role == Qt::BackgroundRole && i.row() + 1 == submitted_line_)
    return theme_color(QColor("#173A44"));
  return {};
}
void CodeModel::set(QStringList values) {
  beginResetModel();
  submitted_line_ = paused_line_ = 0;
  lines = std::move(values);
  endResetModel();
}
void CodeModel::submitted_line(int line) {
  line = line > 0 && line <= lines.size() ? line : 0;
  if (line == submitted_line_)
    return;
  const int old = submitted_line_;
  submitted_line_ = line;
  for (auto row : {old, line})
    if (row > 0)
      emit dataChanged(index(row - 1, 0), index(row - 1, 0), {Qt::BackgroundRole});
}
void CodeModel::paused_line(int line) {
  line = line > 0 && line <= lines.size() ? line : 0;
  if (line == paused_line_)
    return;
  const int old = paused_line_;
  paused_line_ = line;
  for (auto row : {old, line})
    if (row > 0)
      emit dataChanged(index(row - 1, 0), index(row - 1, 0), {Qt::BackgroundRole});
}
Toolpath::Toolpath(QWidget *p) : QWidget(p) {
  setAttribute(Qt::WA_OpaquePaintEvent); // paintEvent covers every pixel.
  setMinimumSize(250, 150);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  setAccessibleName("Toolpath preview");
  setToolTip(
      "Drag to rotate · right-drag or Shift-drag to pan · wheel to zoom · double-click to fit");
  setFocusPolicy(Qt::NoFocus);
  follow_refresh_.setSingleShot(true);
  follow_refresh_.setInterval(180);
  connect(&follow_refresh_, &QTimer::timeout, this, [this] { queue_render(); });
  auto *overlay = new QFrame(this);
  overlay->setObjectName("toolpathGenerationOverlay");
  auto *layout = new QVBoxLayout(overlay);
  layout->setContentsMargins(18, 12, 18, 12);
  generation_label_ = new QLabel("Generating toolpath…", overlay);
  generation_label_->setAlignment(Qt::AlignCenter);
  layout->addWidget(generation_label_);
  auto *progress = new QProgressBar(overlay);
  progress->setObjectName("toolpathGenerationProgress");
  progress->setRange(0, 0);
  progress->setTextVisible(false);
  progress->setFixedHeight(6);
  progress->setAccessibleName("Toolpath generation in progress");
  layout->addWidget(progress);
  generation_overlay_ = overlay;
  overlay->hide();
}
void Toolpath::set_generating(bool active, const QString &detail) {
  generation_label_->setText(detail.isEmpty() ? QStringLiteral("Generating toolpath…") : detail);
  generation_overlay_->setFixedWidth(std::min(320, std::max(200, width() - 32)));
  generation_overlay_->adjustSize();
  generation_overlay_->move((width() - generation_overlay_->width()) / 2,
                            (height() - readout_height - generation_overlay_->height()) / 2);
  generation_overlay_->setVisible(active);
  if (active) generation_overlay_->raise();
}
void Toolpath::set(std::shared_ptr<const Geometry> g) {
  geometry_ = std::move(g);
  fit_job_only_ = false;
  zoom_ = 1.;
  pan_ = {};
  if (follow_tool_) follow_position();
  ++geometry_generation_;
  raster_ = {};
  queue_render();
  update();
}
void Toolpath::overlays(std::vector<PreviewLayer> layers) {
  overlays_ = std::move(layers); ++geometry_generation_; raster_ = {};
  queue_render(); update();
}
void Toolpath::reference_layer(PreviewLayer layer) {
  reference_layer_ = std::move(layer);
  ++geometry_generation_; raster_ = {}; queue_render(); update();
}
void Toolpath::pin_layer(PreviewLayer layer) {
  pin_layer_ = std::move(layer);
  ++geometry_generation_; raster_ = {}; queue_render(); update();
}
void Toolpath::set_follow_tool(bool enabled) {
  enabled = enabled && tool_known_ && tool_live_;
  if (follow_tool_ == enabled) return;
  follow_tool_ = enabled;
  if (enabled) center_on_tool();
  else follow_refresh_.stop();
  if (follow_changed) follow_changed(enabled);
  update();
}
void Toolpath::machine_travel(const domain::Vec3 &lo,const domain::Vec3 &hi,
                             bool home_confirmed,bool limits_enabled) {
  const bool changed=!travel_||travel_->minimum!=lo||travel_->maximum!=hi;
  const bool labels=travel_home_confirmed_!=home_confirmed||travel_limits_enabled_!=limits_enabled;
  travel_home_confirmed_=home_confirmed;travel_limits_enabled_=limits_enabled;
  if(changed) {
    auto outline=std::make_shared<Geometry>();outline->minimum=lo;outline->maximum=hi;
    outline->points={{lo[0],lo[1],hi[2]},{hi[0],lo[1],hi[2]},{hi[0],hi[1],hi[2]},
      {lo[0],hi[1],hi[2]},{lo[0],lo[1],hi[2]},{lo[0],lo[1],lo[2]},
      {hi[0],lo[1],lo[2]},{hi[0],lo[1],hi[2]},{hi[0],lo[1],lo[2]},
      {hi[0],hi[1],lo[2]},{hi[0],hi[1],hi[2]},{hi[0],hi[1],lo[2]},
      {lo[0],hi[1],lo[2]},{lo[0],hi[1],hi[2]},{lo[0],hi[1],lo[2]},
      {lo[0],lo[1],lo[2]}};
    travel_=std::move(outline);++geometry_generation_;raster_={};queue_render();
  }
  if(changed||labels) {
    const auto extent=QString("Configured machine travel, mm: X %1 to %2; Y %3 to %4; Z %5 to %6. ")
      .arg(lo[0]).arg(hi[0]).arg(lo[1]).arg(hi[1]).arg(lo[2]).arg(hi[2]);
    setAccessibleDescription(extent+travel_caption());
    setToolTip(extent+travel_caption()+". This outline is a display guide, not collision detection. "
      "Drag to rotate; right-drag to pan; wheel to zoom; double-click fits travel and job.");
    update();
  }
}
void Toolpath::show_machine_travel(bool visible) {
  if(travel_visible_==visible)return;
  travel_visible_=visible;++geometry_generation_;raster_={};queue_render();update();
}
void Toolpath::set_file_open(bool open) {
  if (file_open_ == open) return;
  file_open_ = open; update();
}
void Toolpath::draw_empty_state(QPainter &p) const {
  // 1.14: an empty view says what goes here and how to fill it.
  p.save();
  QFont title=p.font();title.setPixelSize(15);
  QFont hint=p.font();hint.setPixelSize(12);
  const QRect centre=rect().adjusted(12,0,-12,0);
  {  // a quiet backing so the lines stay readable over the machine-travel outline
    p.setFont(title);const int w1=p.fontMetrics().horizontalAdvance("No G-code loaded");
    p.setFont(hint);const int w2=p.fontMetrics().horizontalAdvance("Use Open G-code or Recent to show the toolpath here");
    const int w=std::min(centre.width(),std::max(w1,w2)+32);
    QColor back=theme_color(QColor("#080C10"));back.setAlpha(225);
    p.setPen(Qt::NoPen);p.setBrush(back);
    p.drawRoundedRect(QRectF(centre.center().x()-w/2.,centre.center().y()-34,w,68),6,6);p.setBrush(Qt::NoBrush);
  }
  p.setFont(title);p.setPen(theme_color(QColor("#DCE4EB")));
  p.drawText(centre.adjusted(0,0,0,-22),Qt::AlignCenter,"No G-code loaded");
  p.setFont(hint);p.setPen(theme_color(QColor("#9AA8B5")));
  p.drawText(centre.adjusted(0,22,0,0),Qt::AlignCenter,"Use Open G-code or Recent to show the toolpath here");
  p.restore();
}
QString Toolpath::travel_caption() const {
  return QString("Machine travel · Home ")+(travel_home_confirmed_?"confirmed":"unconfirmed")+
    (travel_limits_enabled_?"\nSoft limits ON":"\nSoft limits OFF");
}
void Toolpath::position(domain::Vec3 p, bool live) {
  if (!live || !std::all_of(p.begin(), p.end(), [](double v) { return std::isfinite(v); })) {
    position_stale();
    return;
  }
  const bool first = !tool_known_;
  if (!first && tool_live_ && p == tool_)
    return;
  if (first)
    tool_anchor_ = p;
  tool_ = p;
  tool_known_ = tool_live_ = true;
  if (follow_tool_) follow_position();
  // Position updates only repaint the marker over the cached scene. The first
  // position also supplies a camera when no file or travel bounds are present.
  if (first && !geometry_ && overlays_.empty() && !reference_layer_.geometry && !pin_layer_.geometry && !travel_)
    queue_render();
  update();
}
void Toolpath::position_stale() {
  set_follow_tool(false);
  if (tool_live_) {
    tool_live_ = false;
    update();
  }
}
namespace {
QPointF project(const domain::Vec3 &p, double yaw, double pitch) {
  const double a = yaw * std::acos(-1.) / 180., b = pitch * std::acos(-1.) / 180.;
  return {std::cos(a) * p[0] - std::sin(a) * p[1],
          std::sin(b) * (std::sin(a) * p[0] + std::cos(a) * p[1]) + std::cos(b) * p[2]};
}
QTransform projection(const Geometry &geometry, QSize size, double yaw, double pitch, double zoom,
                      QPointF pan) {
  auto box = geometry.bounds;
  if (!geometry.points.empty()) {
    double lo_x = 1e300, lo_y = 1e300, hi_x = -1e300, hi_y = -1e300;
    for (unsigned mask = 0; mask < 8; ++mask) {
      domain::Vec3 p;
      for (unsigned axis = 0; axis < 3; ++axis)
        p[axis] = mask & (1u << axis) ? geometry.maximum[axis] : geometry.minimum[axis];
      const auto q = project(p, yaw, pitch);
      lo_x = std::min(lo_x, q.x());
      lo_y = std::min(lo_y, q.y());
      hi_x = std::max(hi_x, q.x());
      hi_y = std::max(hi_y, q.y());
    }
    box = QRectF(QPointF(lo_x, lo_y), QPointF(hi_x, hi_y));
  }
  box.adjust(-1, -1, 1, 1);
  const double scene_height = size.height() - Toolpath::readout_height;
  double scale = std::min((size.width() - 40.) / std::max(1., box.width()),
                          (scene_height - 60.) / std::max(1., box.height())) *
                 zoom;
  QTransform t;
  t.translate(size.width() / 2. + pan.x(), scene_height / 2. + pan.y());
  t.scale(scale, -scale);
  t.translate(-box.center().x(), -box.center().y());
  return t;
}
} // namespace
QTransform Toolpath::camera_transform() const {
  Geometry envelope;
  bool have_bounds = false;
  auto include = [&](const std::shared_ptr<const Geometry> &g) {
    if (!g)
      return;
    if (!have_bounds) {
      envelope.minimum = g->minimum;
      envelope.maximum = g->maximum;
      envelope.bounds = g->bounds;
      have_bounds = true;
    } else {
      for (int i = 0; i < 3; ++i) {
        envelope.minimum[i] = std::min(envelope.minimum[i], g->minimum[i]);
        envelope.maximum[i] = std::max(envelope.maximum[i], g->maximum[i]);
      }
      envelope.bounds = envelope.bounds.united(g->bounds);
    }
    if (!g->points.empty())
      envelope.points.push_back(g->points.front());
  };
  include(geometry_);
  for (const auto &layer : overlays_)
    if (layer.visible)
      include(layer.geometry);
  if (reference_layer_.visible) include(reference_layer_.geometry);
  if (pin_layer_.visible) include(pin_layer_.geometry);
  if (travel_visible_ && (!fit_job_only_ || !geometry_))
    include(travel_);
  // Hiding the outline must not remove the camera or the tool marker.
  if (!have_bounds)
    include(travel_);
  if (!have_bounds) {
    for (int axis = 0; axis < 3; ++axis) {
      envelope.minimum[axis] = tool_anchor_[axis] - 50.;
      envelope.maximum[axis] = tool_anchor_[axis] + 50.;
    }
    envelope.points.push_back(tool_anchor_);
  }
  return projection(envelope, size(), yaw_, pitch_, zoom_, pan_);
}
void Toolpath::queue_render() {
  if (rendering_) {
    render_again_ = true;
    return;
  }
  if ((!geometry_ && overlays_.empty() && !reference_layer_.geometry && !pin_layer_.geometry && !(travel_&&travel_visible_) && !tool_known_) ||
      width() < 1 || height() < 1)
    return;
  rendering_ = true;
  render_again_ = false;
  auto geometry = geometry_;
  auto layers = overlays_;
  if (reference_layer_.geometry) layers.push_back(reference_layer_);
  if (pin_layer_.geometry) layers.push_back(pin_layer_);
  for(auto &layer:layers)layer.color=theme_color(layer.color);
  const auto travel_color=theme_color(QColor("#B79C67")), path_color=theme_color(QColor("#879CA7"));
  auto travel=travel_visible_?travel_:nullptr;
  auto extent = size();
  auto dpr = devicePixelRatioF();
  auto generation = geometry_generation_;
  const auto yaw = yaw_, pitch = pitch_;
  const auto transform = camera_transform();
  // Overscan lets Follow translate the cached image immediately. Refill only
  // after meaningful travel, never once per telemetry sample.
  const int margin = std::max(128, std::min(extent.width(), extent.height()) / 2);
  auto *watcher = new QFutureWatcher<QImage>(this);
  connect(watcher, &QFutureWatcher<QImage>::finished, this,
          [this, watcher, extent, dpr, generation, transform, yaw, pitch, margin] {
            auto image = watcher->result();
            watcher->deleteLater();
            rendering_ = false;
            if (generation == geometry_generation_ && extent == size() &&
                dpr == devicePixelRatioF()) {
              raster_ = std::move(image);
              raster_size_ = extent;
              raster_dpr_ = dpr;
              raster_transform_ = transform;
              raster_yaw_ = yaw;
              raster_pitch_ = pitch;
              raster_margin_ = margin;
              update();
            } else
              render_again_ = true;
            if (render_again_)
              queue_render();
          });
  watcher->setFuture(QtConcurrent::run([geometry, layers, travel, extent, dpr, transform, yaw, pitch, margin, travel_color, path_color] {
    QImage image(QSize(qRound((extent.width() + 2 * margin) * dpr), qRound((extent.height() + 2 * margin) * dpr)),
                 QImage::Format_ARGB32_Premultiplied);
    image.setDevicePixelRatio(dpr);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.translate(margin, margin);
    painter.setTransform(transform, true);
    auto draw=[&](const std::shared_ptr<const Geometry> &g, QColor color, double opacity,Qt::PenStyle style=Qt::SolidLine) {
      if(!g) return;
      painter.setOpacity(std::clamp(opacity,0.,1.)); painter.setPen(QPen(color,0,style));
      if(g->points.empty()) painter.drawPath(g->path);
      else {
        QPainterPath path; path.moveTo(project(g->points.front(),yaw,pitch));
        for(std::size_t i=1;i<g->points.size();++i) path.lineTo(project(g->points[i],yaw,pitch));
        painter.drawPath(path);
      }
    };
    draw(travel,travel_color,.85,Qt::DashLine);
    draw(geometry,path_color,.88);
    for(const auto &layer:layers) if(layer.visible) draw(layer.geometry,layer.color,layer.opacity);
    return image;
  }));
}
void Toolpath::resizeEvent(QResizeEvent *event) {
  QWidget::resizeEvent(event);
  if (follow_tool_) follow_position();
  generation_overlay_->move((width() - generation_overlay_->width()) / 2,
                            (height() - readout_height - generation_overlay_->height()) / 2);
  queue_render();
}
void Toolpath::paintEvent(QPaintEvent *) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.fillRect(rect(), theme_color(QColor("#080C10")));
  p.setPen(QPen(theme_color(QColor("#141C24")), 1));
  for (int x = 0; x < width(); x += 32)
    p.drawLine(x, 0, x, height());
  for (int y = 0; y < height(); y += 32)
    p.drawLine(0, y, width(), y);
  if (!geometry_ && overlays_.empty() && !reference_layer_.geometry && !pin_layer_.geometry && !(travel_&&travel_visible_) && !tool_known_) {
    if (!file_open_) draw_empty_state(p);
    return;
  }
  const bool have_raster = !raster_.isNull() && raster_size_ == size() &&
                           raster_dpr_ == devicePixelRatioF();
  const auto current_transform = camera_transform();
  const bool same_view = have_raster && yaw_ == raster_yaw_ && pitch_ == raster_pitch_ &&
    std::abs(current_transform.m11() - raster_transform_.m11()) < 1e-9 &&
    std::abs(current_transform.m22() - raster_transform_.m22()) < 1e-9;
  const QPointF translation = same_view ? current_transform.map(QPointF()) -
    raster_transform_.map(QPointF()) : QPointF();
  if (have_raster)
    p.drawImage(translation - QPointF(raster_margin_, raster_margin_), raster_);
  else {
    // Geometry/camera mutations already request another render when needed.
    // Repainting telemetry while one is pending must not enqueue a duplicate.
    if (!rendering_) queue_render();
    p.setPen(theme_color(QColor("#CFDDE1")));
    p.drawText(rect(), Qt::AlignCenter, "Preparing preview…");
  }
  // 1.14: drawn under the captions so it never covers "Soft limits"; only with no file open
  // (an open file whose toolpath was cleared is not "No G-code loaded").
  if(have_raster && !file_open_ && !geometry_ && overlays_.empty() && !reference_layer_.geometry && !pin_layer_.geometry)
    draw_empty_state(p);
  p.setPen(theme_color(QColor("#C6D8DF")));
  const bool comparing = !overlays_.empty() || (reference_layer_.geometry && reference_layer_.visible);
  p.drawText(12, 22, comparing ? "Comparison preview only · not executed" : "XYZ · machine space");
  int legendY=40;
  if(travel_&&travel_visible_) {
    // 1.14: an unconfirmed Home is a marked warning tag; the rest of the caption stays plain.
    const QString home=QString("Machine travel · Home ")+(travel_home_confirmed_?"confirmed":"unconfirmed");
    const QRect homeText=p.fontMetrics().boundingRect(home).adjusted(-6,-3,6,3).translated(12,44);
    if(!travel_home_confirmed_) {
      p.setPen(QPen(theme_color(QColor("#6E5522")),1));p.setBrush(theme_color(QColor("#3A2F17")));
      p.drawRoundedRect(QRectF(homeText).adjusted(.5,.5,-.5,-.5),3,3);p.setBrush(Qt::NoBrush);
      p.setPen(theme_color(QColor("#EBC77A")));
    } else p.setPen(theme_color(QColor("#C6D8DF")));
    p.drawText(12,44,home);
    p.setPen(theme_color(QColor("#C6D8DF")));
    p.drawText(12,64,travel_limits_enabled_?"Soft limits ON":"Soft limits OFF");
    legendY=88;
  }
  for(const auto &layer:overlays_) if(layer.visible && !layer.title.isEmpty()) {
    p.setPen(theme_color(layer.color)); p.drawText(12,legendY,layer.title); legendY+=17;
  }
  if (reference_layer_.geometry && reference_layer_.visible) {
    p.setPen(theme_color(reference_layer_.color));
    p.drawText(12, legendY, p.fontMetrics().elidedText(reference_layer_.title, Qt::ElideRight, width() - 24));
    legendY += 17;
  }
  if (pin_layer_.geometry && pin_layer_.visible) {
    p.setPen(theme_color(pin_layer_.color));
    p.drawText(12, legendY, p.fontMetrics().elidedText(pin_layer_.title, Qt::ElideRight, width() - 24));
  }
  bool outside = false;
  const QColor tool_color=theme_color(QColor(tool_live_ ? "#F0C579" : "#9BAFB8"));
  if (tool_known_ && have_raster) {
    const auto point = translation + raster_transform_.map(
        geometry_ && geometry_->points.empty()
          ? QPointF(tool_[0] - .55 * tool_[1], .35 * tool_[1] + tool_[2])
          : project(tool_, raster_yaw_, raster_pitch_));
    const QRectF viewport(18., 18., width() - 36., height() - readout_height - 36.);
    outside = !viewport.contains(point);
    QPainterPath marker;
    if (outside) {
      // An edge arrow is a direction indicator, never a clamped tool position.
      const auto delta = point - viewport.center();
      const double ratio = std::min(viewport.width() / (2. * std::max(.001, std::abs(delta.x()))),
                                    viewport.height() / (2. * std::max(.001, std::abs(delta.y()))));
      const auto tip = viewport.center() + delta * ratio;
      const auto direction = delta / std::hypot(delta.x(), delta.y());
      const QPointF normal(-direction.y(), direction.x());
      marker.moveTo(tip - direction * 12. + normal * 6.);
      marker.lineTo(tip);
      marker.lineTo(tip - direction * 12. - normal * 6.);
      marker.moveTo(tip);
      marker.lineTo(tip - direction * 23.);
      p.setBrush(Qt::NoBrush);
      p.setPen(QPen(theme_color(QColor("#14232B")), 4., Qt::SolidLine, Qt::RoundCap));
      p.drawPath(marker);
      p.setPen(QPen(tool_color, 2., Qt::SolidLine, Qt::RoundCap));
      p.drawPath(marker);
    } else {
      // Draw in widget coordinates over the cached scene, never through the
      // camera transform. The 14 px plus stays thin at every camera zoom.
      // Pixel-center alignment avoids a blurry two-pixel stroke at integral DPR.
      const qreal dpr = devicePixelRatioF();
      const QPointF center((std::floor(point.x() * dpr) + .5) / dpr,
                           (std::floor(point.y() * dpr) + .5) / dpr);
      p.save();
      p.setRenderHint(QPainter::Antialiasing, false);
      p.setBrush(Qt::NoBrush);
      // Dark clearance separates the fine colored stroke from dense paths.
      // The foreground stays the approved fixed-size one-pixel plus.
      p.setPen(QPen(theme_color(QColor("#10191E")), 3., Qt::SolidLine, Qt::FlatCap));
      p.drawLine(center - QPointF(7., 0.), center + QPointF(7., 0.));
      p.drawLine(center - QPointF(0., 7.), center + QPointF(0., 7.));
      p.setPen(QPen(tool_color, 1., Qt::SolidLine, Qt::FlatCap));
      p.drawLine(center - QPointF(7., 0.), center + QPointF(7., 0.));
      p.drawLine(center - QPointF(0., 7.), center + QPointF(0., 7.));
      p.restore();
    }
  }
  if (tool_known_ || travel_) {
    QString readout = "Tool position unavailable";
    if (tool_known_) {
      readout = QString("%1  X %2   Y %3   Z %4 mm")
          .arg(tool_live_ ? "Tool" : "Last reported")
          .arg(tool_[0], 0, 'f', 3).arg(tool_[1], 0, 'f', 3).arg(tool_[2], 0, 'f', 3);
      if (follow_tool_ && !outside) readout = "Following tool · " + readout;
      if (outside)
        readout = "Outside view — Center on tool  ·  " + readout;
    }
    p.fillRect(QRect(0, height() - readout_height, width(), readout_height), theme_color(QColor("#05080B")));
    p.setPen(theme_color(QColor("#1B252F")));
    p.drawRect(QRect(0, height() - readout_height, width()-1, readout_height-1));
    QFont led("Bahnschrift"); led.setPixelSize(12); p.setFont(led);
    const int split = readout.indexOf("  X ");
    const QString caption = split < 0 ? readout : readout.left(split);
    const QRect band(12, height() - readout_height + 4, width() - 24, 24);
    p.setPen(theme_color(QColor("#6B7884")));
    p.drawText(band, Qt::AlignVCenter, p.fontMetrics().elidedText(caption,Qt::ElideRight,band.width()));
    if(split >= 0) {
      const int offset=p.fontMetrics().horizontalAdvance(caption)+10;
      p.setPen(theme_color(QColor("#E3EAF0")));
      p.drawText(band.adjusted(offset,0,0,0),Qt::AlignVCenter,
        p.fontMetrics().elidedText(readout.mid(split).trimmed(),Qt::ElideRight,std::max(0,band.width()-offset)));
    }
  }
}
void Toolpath::follow_position() {
  if (!follow_tool_ || !tool_live_) return;
  const auto point = geometry_ && geometry_->points.empty()
    ? QPointF(tool_[0] - .55 * tool_[1], .35 * tool_[1] + tool_[2])
    : project(tool_, yaw_, pitch_);
  pan_ += QPointF(width() / 2., (height() - readout_height) / 2.) - camera_transform().map(point);
  const auto delta = camera_transform().map(QPointF()) - raster_transform_.map(QPointF());
  if ((raster_.isNull() || std::abs(delta.x()) > raster_margin_ / 2. ||
       std::abs(delta.y()) > raster_margin_ / 2.) && !follow_refresh_.isActive())
    follow_refresh_.start();
}
void Toolpath::center_on_tool() {
  if (!tool_known_)
    return;
  const auto point = geometry_ && geometry_->points.empty()
      ? QPointF(tool_[0] - .55 * tool_[1], .35 * tool_[1] + tool_[2])
      : project(tool_, yaw_, pitch_);
  pan_ += QPointF(width() / 2., (height() - readout_height) / 2.) - camera_transform().map(point);
  queue_render();
  update();
}
void Toolpath::fit() {
  set_follow_tool(false);
  fit_job_only_=false;
  zoom_ = 1.;
  pan_ = {};
  queue_render();
  update();
}
void Toolpath::fit_job() {
  set_follow_tool(false);
  fit_job_only_=true;zoom_=1.;pan_={};queue_render();update();
}
void Toolpath::view(double yaw, double pitch) {
  yaw_ = yaw;
  pitch_ = pitch;
  fit();
}
void Toolpath::mousePressEvent(QMouseEvent *event) {
  if (event->button() == Qt::LeftButton || event->button() == Qt::RightButton ||
      event->button() == Qt::MiddleButton) {
    drag_button_ = event->button();
    drag_point_ = event->position();
    setCursor(Qt::ClosedHandCursor);
    event->accept();
  } else
    QWidget::mousePressEvent(event);
}
void Toolpath::mouseMoveEvent(QMouseEvent *event) {
  if (drag_button_ == Qt::NoButton || !(event->buttons() & drag_button_))
    return;
  const auto delta = event->position() - drag_point_;
  drag_point_ = event->position();
  if (drag_button_ != Qt::LeftButton || event->modifiers().testFlag(Qt::ShiftModifier)) {
    set_follow_tool(false);
    pan_ += delta;
  } else {
    yaw_ = std::remainder(yaw_ + delta.x() * .5, 360.);
    pitch_ = std::clamp(pitch_ + delta.y() * .5, -90., 90.);
    if (follow_tool_) follow_position();
  }
  queue_render();
  event->accept();
}
void Toolpath::mouseReleaseEvent(QMouseEvent *event) {
  drag_button_ = Qt::NoButton;
  unsetCursor();
  event->accept();
}
void Toolpath::mouseDoubleClickEvent(QMouseEvent *event) {
  if (event->button() == Qt::LeftButton) {
    fit();
    event->accept();
  }
}
void Toolpath::wheelEvent(QWheelEvent *event) {
  const double next = std::clamp(zoom_ * std::pow(1.0015, event->angleDelta().y()), .1, 50.);
  const auto cursor = event->position() - QPointF(width() / 2., height() / 2.);
  pan_ = cursor - (cursor - pan_) * (next / zoom_);
  zoom_ = next;
  if (follow_tool_) follow_position();
  queue_render();
  event->accept();
}
void Toolpath::refresh_theme() {
  ++geometry_generation_;raster_={};queue_render();update();
}
void apply_theme(QApplication &app, const QString &resources, bool light) {
  static bool initialized{};
  if(!initialized) {
    initialize_icons();
    keys::set_color_map(theme_color);
    if (QGuiApplication::platformName() == "offscreen") {
      QFontDatabase::addApplicationFont("C:/Windows/Fonts/segoeui.ttf");
      QFontDatabase::addApplicationFont("C:/Windows/Fonts/consola.ttf");
      QFontDatabase::addApplicationFont("C:/Windows/Fonts/bahnschrift.ttf");
      QFontDatabase::addApplicationFont("C:/Windows/Fonts/seguisb.ttf");
    }
    app.setStyle("Fusion");initialized=true;
  }
  light_theme=light;app.setProperty("contourLightTheme",light);
  QFont ui_font("Segoe UI");
  ui_font.setPixelSize(13);
  app.setFont(ui_font);
  QPalette p;
  p.setColor(QPalette::Window, QColor("#0B1015"));
  p.setColor(QPalette::WindowText, QColor("#DCE4EB"));
  p.setColor(QPalette::Base, QColor("#10171D"));
  p.setColor(QPalette::AlternateBase, QColor("#131B22"));
  p.setColor(QPalette::Text, QColor("#DCE4EB"));
  p.setColor(QPalette::PlaceholderText, QColor("#66737F"));
  p.setColor(QPalette::Button, QColor("#25303A"));
  p.setColor(QPalette::ButtonText, QColor("#DCE4EB"));
  p.setColor(QPalette::Light, QColor("#3B4B59"));
  p.setColor(QPalette::Midlight, QColor("#2C3946"));
  p.setColor(QPalette::Mid, QColor("#25313C"));
  p.setColor(QPalette::Dark, QColor("#0A0F14"));
  p.setColor(QPalette::Shadow, QColor("#05080A"));
  p.setColor(QPalette::Highlight, QColor("#173A44"));
  p.setColor(QPalette::HighlightedText, QColor("#E3F6F9"));
  p.setColor(QPalette::Link, QColor("#2DB7CC"));
  p.setColor(QPalette::LinkVisited, QColor("#9EE6F1"));
  p.setColor(QPalette::ToolTipBase, QColor("#1E2934"));
  p.setColor(QPalette::ToolTipText, QColor("#DCE4EB"));
  p.setColor(QPalette::Disabled, QPalette::Text, QColor("#66737F"));
  p.setColor(QPalette::Disabled, QPalette::WindowText, QColor("#66737F"));
  p.setColor(QPalette::Disabled, QPalette::ButtonText, QColor("#66737F"));
  p.setColor(QPalette::Disabled, QPalette::Button, QColor("#182028"));
  p.setColor(QPalette::Disabled, QPalette::Base, QColor("#05080B"));
  p.setColor(QPalette::Disabled, QPalette::Highlight, QColor("#17414A"));
  p.setColor(QPalette::Disabled, QPalette::HighlightedText, QColor("#9AA8B5"));
  if(light)for(auto group:{QPalette::Active,QPalette::Inactive,QPalette::Disabled})
    for(int role=0;role<int(QPalette::NColorRoles);++role)
      p.setColor(group,QPalette::ColorRole(role),theme_color(p.color(group,QPalette::ColorRole(role))));
  app.setPalette(p);
  QFile f(resources + "/theme.qss");
  if (f.open(QIODevice::ReadOnly))
    app.setStyleSheet(theme_stylesheet(QString::fromUtf8(f.readAll())));
  for(auto *window:app.topLevelWidgets())keys::refresh(window);
  for(auto *widget:app.allWidgets())if(auto *path=qobject_cast<Toolpath *>(widget))path->refresh_theme();
}
} // namespace contour::ui
