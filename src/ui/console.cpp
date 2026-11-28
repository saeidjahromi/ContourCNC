#include <contour/ui/console_keys.hpp>
#include <contour/companion/host.hpp>
#include <contour/fusion.hpp>
#include <QCryptographicHash>
#include <QApplication>
#include <contour/version.hpp>
#include <contour/surfacing.hpp>
#include <QActionGroup>
#include <QBoxLayout>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialogButtonBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QDockWidget>
#include <QSignalBlocker>
#include <QFile>
#include <QFileDialog>
#include <fstream>
#include <QFileInfo>
#include <QFontMetrics>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QListView>
#include <QLocale>
#include <QMenu>
#include <QMenuBar>
#include <QProgressBar>
#include <QMessageBox>
#include <QKeySequence>
#include <QRegularExpression>
#include <QPlainTextEdit>
#include <QPainter>
#include <QPushButton>
#include <QResizeEvent>
#include <QSlider>
#include <QSpinBox>
#include <QStackedLayout>
#include <QStyle>
#include <QStyleOption>
#include <QTabBar>
#include <QTabWidget>
#include <QToolButton>
#include <QtConcurrent>
#include <algorithm>
#include <cmath>
#include <contour/programs/restart.hpp>
#include <contour/ui.hpp>
#include <contour/ui/cached_button.hpp>
#include <contour/ui/pokeys_settings.hpp>
#include <contour/platform/keyboard.hpp>

namespace contour::ui {
using namespace domain;
namespace {
using platform::physical_key_down;
QPushButton *button(const QString &t, const char *name = "compact") {
  auto *b = new CachedButton(t);
  b->setObjectName(name);
  b->setMinimumHeight(27);
  b->setFocusPolicy(Qt::NoFocus);
  return b;
}
// 1.14: the connection chip is a button holding labels; a button sizes itself by its own
// (empty) text, so its width follows the labels' layout whenever the status text changes.
void fit_connection_chip(QLabel *status) {
  if (auto *chip = status ? status->parentWidget() : nullptr; chip && chip->layout()) {
    chip->setMinimumWidth(chip->layout()->sizeHint().width());
    chip->setToolTip(status->text() + QString::fromUtf8(" · Connection — opens a window"));
  }
}
QLabel *label(const QString &t, const char *name = "muted") {
  auto *l = new QLabel(t);
  l->setObjectName(name);
  return l;
}
class InstrumentPanel final : public QFrame {
  bool compact_height_{};
  QPixmap background_;
  QStyle::State painted_state_{};
  void fit_height() {
    if (!compact_height_ || !layout()) return;
    const auto hint = layout()->hasHeightForWidth()
        ? layout()->totalHeightForWidth(width()) : layout()->totalSizeHint().height();
    const auto height = std::max(layout()->totalMinimumSize().height(), hint);
    if (height > 0 && maximumHeight() != height) setMaximumHeight(height);
  }
public:
  InstrumentPanel() { setAttribute(Qt::WA_OpaquePaintEvent); }
  void compact_height() {
    compact_height_ = true;
    setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
    fit_height();
  }
protected:
  bool event(QEvent *event) override {
    if (event->type()==QEvent::StyleChange || event->type()==QEvent::PaletteChange ||
        event->type()==QEvent::FontChange || event->type()==QEvent::DynamicPropertyChange ||
        event->type()==QEvent::Resize)
      background_=QPixmap();
    const auto result = QFrame::event(event);
    if (event->type() == QEvent::LayoutRequest || event->type() == QEvent::Show ||
        event->type() == QEvent::Resize || event->type() == QEvent::FontChange ||
        event->type() == QEvent::StyleChange)
      fit_height();
    return result;
  }
  void paintEvent(QPaintEvent *) override {
    // Cover the rounded frame's corners too, so Qt need not repaint every
    // ancestor background beneath each frequently updated instrument.
    QStyleOptionFrame option; initStyleOption(&option);
    const auto ratio=devicePixelRatioF();
    if (background_.isNull() || background_.devicePixelRatio()!=ratio || painted_state_!=option.state) {
      background_=QPixmap(QSize(qRound(width()*ratio),qRound(height()*ratio)));
      background_.setDevicePixelRatio(ratio);
      background_.fill(theme_color(QColor("#0B1015")));
      QPainter painter(&background_);
      style()->drawPrimitive(QStyle::PE_Widget,&option,&painter,this);
      style()->drawControl(QStyle::CE_ShapedFrame,&option,&painter,this);
      painted_state_=option.state;
    }
    QPainter painter(this);painter.drawPixmap(0,0,background_);
  }
};
std::pair<InstrumentPanel *, QVBoxLayout *> panel(const QString &t, const char *name = "instrumentPanel") {
  auto *f = new InstrumentPanel;
  f->setObjectName(name);
  auto *v = new QVBoxLayout(f);
  v->setContentsMargins(9, 6, 9, 7);
  v->setSpacing(4);
  if (!t.isEmpty())
    v->addWidget(label(t, "section"));
  return {f, v};
}
class Number : public QDoubleSpinBox {
public:
  explicit Number(double value, double maximum = 4000) {
    setDecimals(1);
    setRange(0, maximum);
    setValue(value);
    setButtonSymbols(QAbstractSpinBox::NoButtons);
    setKeyboardTracking(false);
    setMinimumHeight(30);
    setAlignment(Qt::AlignLeft);
    setFocusPolicy(Qt::ClickFocus);
  }

protected:
  void wheelEvent(QWheelEvent *e) override { e->ignore(); }
};
class Integer : public QSpinBox {
public:
  Integer(int value, int lo, int hi) {
    setRange(lo, hi);
    setValue(value);
    setButtonSymbols(QAbstractSpinBox::NoButtons);
    setKeyboardTracking(false);
    setAlignment(Qt::AlignLeft);
    setMinimumHeight(30);
    setFocusPolicy(Qt::ClickFocus);
  }

protected:
  void wheelEvent(QWheelEvent *e) override { e->ignore(); }
};
struct LoadResult {
  QString filename;
  std::string source, error;
  QStringList lines;
};
struct PreviewResult {
  std::shared_ptr<planner::PlanArtifact> plan;
  std::shared_ptr<Geometry> geometry;
  std::string error;
};
std::shared_ptr<Geometry> build_geometry(const planner::PlanArtifact &p) {
  auto g = std::make_shared<Geometry>();
  g->points = p.points;
  if (!g->points.empty()) {
    g->minimum = g->maximum = g->points.front();
    for (const auto &point : g->points)
      for (unsigned axis = 0; axis < 3; ++axis) {
        g->minimum[axis] = std::min(g->minimum[axis], point[axis]);
        g->maximum[axis] = std::max(g->maximum[axis], point[axis]);
      }
  }
  return g;
}
QString xyz(const Vec3 &p) {
  return QString("X %1   Y %2   Z %3 mm")
      .arg(p[0], 0, 'f', 3)
      .arg(p[1], 0, 'f', 3)
      .arg(p[2], 0, 'f', 3);
}
// 2 = Cockpit (1.13.0). A layout saved by an older version is ignored, so the Cockpit
// arrangement appears once; the operator can save their own again from the Panels menu.
constexpr int panel_layout_version = 2;
void group_compact_docks(QMainWindow *workspace) {
  auto tabify=[workspace](const char *first,const char *second) {
    auto *a=workspace->findChild<QDockWidget *>(first),*b=workspace->findChild<QDockWidget *>(second);
    if(a&&b&&!a->isFloating()&&!b->isFloating()&&!a->isHidden()&&!b->isHidden()) {
      workspace->tabifyDockWidget(a,b);a->raise();
    }
  };
  tabify("jogDock","feedDock");tabify("jogDock","spindleDock");
  tabify("toolpathDock","programDock");
  // 1.14: compact tabs show their whole name ("Toolpath", not "Toolp…").
  QTimer::singleShot(0,workspace,[workspace]{
    for(auto *bar:workspace->findChildren<QTabBar *>(Qt::FindDirectChildrenOnly)) {
      bar->setElideMode(Qt::ElideNone);bar->setUsesScrollButtons(true);
    }
  });
}
QString clock_text(const Json &seconds) {
  if (!seconds.is_number() || !std::isfinite(seconds.get<double>())) return QString::fromUtf8("—");
  const auto n = std::max(0ll, static_cast<long long>(seconds.get<double>()));
  if (n >= 3600)
    return QString("%1:%2:%3").arg(n/3600).arg(n/60%60,2,10,QChar('0')).arg(n%60,2,10,QChar('0'));
  return QString("%1:%2").arg(n/60).arg(n%60,2,10,QChar('0'));
}
QString progress_text(const Json &p) {
  if (!p.is_object() || p.empty()) return "No retained run progress. Load a previous job to review recovery.";
  if (!p.contains("confirmed_complete_line"))
    return QString("Last submitted only: L%1. Completion and checkpoint evidence are unavailable for this record.\nReview the physical position and a safe restart line.")
      .arg(p.value("last_submitted_line",0u));
  return QString("Submitted L%1 · Confirmed complete through L%2\nCheckpoint L%3 (%4) · Suggested review L%5\n%6")
    .arg(p.value("last_submitted_line",0u)).arg(p.value("confirmed_complete_line",0u))
    .arg(p.value("checkpoint_line",0u)).arg(QString::fromStdString(p.value("checkpoint_kind",std::string("unknown"))))
    .arg(p.value("suggested_restart_line",1u))
    .arg(QString::fromStdString(p.value("uncertainty",std::string("Checkpoint may be inside a source line. Verify physical position; no automatic motion."))));
}
} // namespace
Console::Console(const service::Options &o, const QString &service, const QString &resources)
    : options_(o), resources_(resources), client_(this) {
  setWindowTitle(QStringLiteral("ContourCNC Native · ") + QStringLiteral(CONTOUR_VERSION));
  resize(1280, 720);
  setMinimumSize(900, 560);
  setFocusPolicy(Qt::StrongFocus);
  bool light=false;
  try { light=persistence::read_json(options_.data/"appearance.json",4096).value("theme",std::string("dark"))=="light"; }
  catch(...) {} // Missing/damaged appearance cannot prevent opening the console.
  apply_theme(*qApp,resources_,light);
  build();
  read_history();
  read_connection_preferences();
  read_keyboard_preferences();
  read_pin_preferences();
  connect(mode_, &QComboBox::currentIndexChanged, this, [this] {
    save_connection_preferences();
    if (status_.contains("config") && !status_.value("connected", false))
      update_state(status_);
  });
  connect(devices_, &QComboBox::currentIndexChanged, this,
          [this] { save_connection_preferences(); });
  qApp->installEventFilter(this);
  connect(&client_, &ipc::Client::received, this, &Console::receive);
  connect(&client_, &ipc::Client::connectionError, this, [this](const QString &s) {
    log(s, true);
    banner_->setText(s);
    status_["armed"] = false;
    status_["connected"] = false;
    spindle_pending_ = 0;
    mark_telemetry_stale(s);
  });
  jog_start_timer_.setSingleShot(true);
  jog_start_timer_.setInterval(8); // Merge near-simultaneous keys before starting a planner.
  connect(&jog_start_timer_, &QTimer::timeout, this, &Console::jog_change);
  jog_timer_.setTimerType(Qt::PreciseTimer);
  jog_timer_.setInterval(50);
  jog_heartbeat_.start();
  connect(&jog_timer_, &QTimer::timeout, this, [this] {
    keyboard_input_.reconcile_released(physical_key_down, true);
    if (jog_heartbeat_.restart() >= 250 && jog_command_) {
      release_jog();
      return;
    }
    restart_jog_if_ready();
    auto v = vector();
    if (jog_command_ && !jog_release_sent_ && keyboard_->isChecked() && !text_focus() &&
        jog_window_active() && v != Vec3{})
      send({{"action", "jog_intent"}, {"vector", v}, {"input_generation", jog_generation_}}, true);
    else if (jog_command_ && !jog_release_sent_ && mouse_vector_ != Vec3{} && isActiveWindow())
      send({{"action", "jog_intent"},
            {"vector", mouse_vector_},
            {"input_generation", jog_generation_}},
           true);
    else if (jog_command_ && !jog_release_sent_)
      release_jog();
  });
  jog_timer_.start();
  flash_timer_.setInterval(650);
  connect(&flash_timer_, &QTimer::timeout, this, [this] {
    flash_ = !flash_;
    update_reset_light();
    update_start_attention();
    if (status_.value("connected",false) && telemetry_age_.isValid() && telemetry_age_.elapsed() > 1500 && !telemetry_stale_)
      mark_telemetry_stale("Status updates delayed · position unavailable. Stop remains available.");
  });
  flash_timer_.start();
  fusion_receiver_ = std::make_unique<fusion::Receiver>(QString::fromStdWString(options_.data.wstring()),
      [this](const QString &id) { return receive_fusion(id); }, this);
  client_.launch(service, o);
}
Console::~Console() {
  fusion_receiver_.reset();
  companion_.reset();
  if (cancel_preview_)
    *cancel_preview_ = true;
  if (cancel_overlay_)
    *cancel_overlay_ = true;
  if (cancel_pin_preview_)
    *cancel_pin_preview_ = true;
  client_.finish();
}
void Console::build() {
  // The entire operator surface is opaque. Cover it once instead of having
  // transparent child groups repeatedly redraw the outer window background.
  auto *root = new InstrumentPanel;
  setCentralWidget(root);
  auto *outer = new QVBoxLayout(root);
  outer->setContentsMargins(12, 8, 12, 8);
  outer->setSpacing(6);
  auto *header = new QHBoxLayout;
  header->setContentsMargins(0,0,0,0);
  header->addWidget(label("ContourCNC", "title"));
  native_label_ = label(CONTOUR_VERSION_SHORT);
  header->addWidget(native_label_);
  header->setSpacing(6);
  auto *operateNav = button("Operate", "headerNav");
  operateNav->setProperty("active", true);
  header->addWidget(operateNav);
  connect(operateNav, &QPushButton::clicked, this, [this] { focus_jog(); });
  auto *projectNav = button("Project", "headerNav");
  projectNav->setProperty("idleOnly", true);
  header->addWidget(projectNav);
  connect(projectNav, &QPushButton::clicked, this, &Console::project_dialog);
  auto *diagnosticsNav = button("Diagnostics", "headerNav");
  header->addWidget(diagnosticsNav);
  connect(diagnosticsNav, &QPushButton::clicked, this, &Console::diagnostics_dialog);
  auto *setupNav = button("Settings", "headerNav");
  setupNav->setProperty("idleOnly", true);
  header->addWidget(setupNav);
  setupNav->setProperty("hasMenu",true);
  auto *headerSeparator = new QFrame;
  headerSeparator->setObjectName("headerSeparator");
  header->addWidget(headerSeparator);

  header->addStretch();
  // Connection chip: a status dot plus the existing connectionStatus label. 1.14: the chip is
  // also the button that opens the Connection window (one control for the connection).
  auto *connectionNav = new QPushButton;
  connectionNav->setObjectName("connectionChip");
  connectionNav->setAccessibleName("Connection…");
  connectionNav->setFocusPolicy(Qt::NoFocus);
  connectionNav->setCursor(Qt::PointingHandCursor);
  auto *chipRow = new QHBoxLayout(connectionNav);
  chipRow->setContentsMargins(12, 0, 12, 0);
  chipRow->setSpacing(7);
  connection_dot_ = label(QString::fromUtf8("●"), "connectionDot");
  connection_dot_->setProperty("state", "off");
  chipRow->addWidget(connection_dot_);
  connection_label_ = label("Not connected", "connectionStatus");
  chipRow->addWidget(connection_label_);
  auto *chipGlyph = new QLabel;   // the same "opens a window" mark as the other launch keys
  chipGlyph->setObjectName("connectionChipGlyph");
  chipGlyph->setPixmap(keys::glyph_icon(keys::Glyph::OpenWindow, keys::color("#7F8E9C"), 11).pixmap(11, 11));
  chipRow->addWidget(chipGlyph);
  for (auto *child : {static_cast<QWidget *>(connection_dot_), static_cast<QWidget *>(connection_label_),
                      static_cast<QWidget *>(chipGlyph)})
    child->setAttribute(Qt::WA_TransparentForMouseEvents);
  fit_connection_chip(connection_label_);
  companion_button_=button("Companion…");
  companion_button_->setObjectName("companionButton");
  companion_button_->setCheckable(true);
  companion_button_->setToolTip("Enable the optional iPad companion · off at every app startup");
  header->addWidget(connectionNav);
  header->addWidget(companion_button_);
  connect(companion_button_,&QPushButton::clicked,this,&Console::companion_dialog);
  connect(connectionNav, &QPushButton::clicked, this, [this] {
    release_jog(); connection_dialog_->exec(); focus_jog();
  });
  auto *headerBar = new QWidget;
  headerBar->setObjectName("headerBar");
  headerBar->setAttribute(Qt::WA_StyledBackground);
  headerBar->setLayout(header);
  outer->addWidget(headerBar);
  connection_dialog_ = new QDialog(this);
  connection_dialog_->setWindowTitle("Controller connection");
  connection_dialog_->setMinimumWidth(440);
  auto *connectionBox = new QVBoxLayout(connection_dialog_);
  connectionBox->addWidget(label("Choose the controller, then Connect. Reset enables motion."));
  mode_ = new QComboBox;
  mode_->setObjectName("controllerMode");
  mode_->addItems({"Simulation", "PoKeys57CNC · Ethernet"});
  mode_->setAccessibleName("Controller mode");
  mode_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  mode_->setMinimumContentsLength(16);
  mode_->setFocusPolicy(Qt::ClickFocus);
  connectionBox->addWidget(mode_);
  discover_ = button("Find controllers");
  connectionBox->addWidget(discover_);
  devices_ = new QComboBox;
  devices_->setMinimumWidth(170);
  connectionBox->addWidget(devices_);
  connect_ = button("Connect");
  connectionBox->addWidget(connect_);
  auto *connectionDone = button("Done");
  connectionBox->addWidget(connectionDone);
  connect(connectionDone, &QPushButton::clicked, connection_dialog_, &QDialog::accept);
  reset_ = button("Reset", "resetControl");
  reset_->setFixedHeight(64);
  reset_->setProperty("state", "disabled");
  reset_->setToolTip("Steady green: motion enabled; one click stops and disables at once (same as Esc). "
                     "Flashing red: motion disabled; click to initialize and enable.");
  // One header navigation surface. Legacy actions remain addressable for shortcuts.
  menuBar()->hide();
  auto *fileMenu = new QMenu("File", this);
  auto *connectionMenu = new QMenu("Connection", this);
  auto *settingsMenu = new QMenu("Settings", this);
  settingsMenu->setObjectName("configurationMenu");setupNav->setMenu(settingsMenu);
  auto *viewMenu = new QMenu("View", this);
  auto *panelsMenu = new QMenu("Panels", this);
  auto menuButton = [&](const QString &text, const char *name, QMenu *menu) {
    auto *b = new QToolButton;
    b->setObjectName(name); b->setText(text); b->setMenu(menu);
    b->setPopupMode(QToolButton::InstantPopup); b->setFocusPolicy(Qt::NoFocus);
    header->insertWidget(header->count()-2,b);   // before the chip and Companion
    return b;
  };
  menuButton("File", "fileMenuButton", fileMenu);
  menuButton("View", "viewMenuButton", viewMenu);
  auto *themes=viewMenu->addMenu("Theme");
  auto *themeGroup=new QActionGroup(this);themeGroup->setExclusive(true);
  for(bool light:{false,true}) {
    auto *action=themes->addAction(light?"Light":"Dark");
    action->setObjectName(light?"lightTheme":"darkTheme");action->setCheckable(true);
    themeGroup->addAction(action);action->setChecked(qApp->property("contourLightTheme").toBool()==light);
    connect(action,&QAction::triggered,this,[this,light]{set_theme(light);});
  }
  viewMenu->addSeparator();
  menuButton("Panels", "panelsMenuButton", panelsMenu);
  persistent_stop_ = button("Stop · Esc", "stop");
  persistent_stop_->setAccessibleName("Always available Cycle Stop");
  header->addWidget(persistent_stop_);
  connect(persistent_stop_, &QPushButton::pressed, this, &Console::stop_now);
  connectionMenu->addAction("Controller connection…", this, [this] {
    release_jog();
    connection_dialog_->exec();
    focus_jog();
  });
  connect_action_ = connectionMenu->addAction("Connect", connect_, &QPushButton::click);
  connect_action_->setObjectName("connectAction");
  banner_ = label("Starting native motion service…", "banner");
  banner_->setMinimumHeight(27);
  banner_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
  banner_->setToolTip("Click to open message history");
  banner_->setCursor(Qt::PointingHandCursor);
  // Cockpit status band: the machine state on the left; messages and the cycle notice on
  // top, run progress below; Undo zero and History on the right.
  auto *statusBand = new QFrame;
  statusBand->setObjectName("statusBand");
  auto *messageRow = new QHBoxLayout(statusBand);
  messageRow->setContentsMargins(6, 5, 6, 5);
  messageRow->setSpacing(8);
  // Machine state at a glance: READY / RUNNING / PAUSED / DISABLED / DISCONNECTED / FAULT.
  state_chip_ = label("STARTING", "machineState");
  state_chip_->setProperty("state", "off");
  state_chip_->setAlignment(Qt::AlignCenter);
  state_chip_->setMinimumWidth(132);
  state_chip_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Expanding);
  messageRow->addWidget(state_chip_);
  auto *statusText = new QVBoxLayout;
  statusText->setSpacing(4);
  auto *statusNotices = new QHBoxLayout;
  statusNotices->setSpacing(6);
  statusNotices->addWidget(banner_, 3);
  statusText->addLayout(statusNotices);
  auto *statusProgress = new QHBoxLayout;
  statusProgress->setSpacing(12);
  statusText->addLayout(statusProgress);
  messageRow->addLayout(statusText, 1);
  undo_work_ = button("Undo zero", "undoWorkZero");
  undo_work_->setVisible(false);
  messageRow->addWidget(undo_work_);
  connect(undo_work_, &QPushButton::clicked, this, &Console::undo_work_zero);
  auto *historyButton = button("History", "messageHistory");
  messageRow->addWidget(historyButton);
  connect(historyButton,&QPushButton::clicked,this,&Console::show_messages);
  outer->addWidget(statusBand);
  workspace_ = new QMainWindow(root);
  // QMainWindow creates a window even with a parent. This shell is embedded in
  // the operator page; only its explicitly floated docks are separate windows.
  workspace_->setWindowFlags(Qt::Widget);
  workspace_->setObjectName("operatorWorkspace");
  // Split drops are the everyday interaction. Tab groups remain available by
  // explicit opt-in and programmatically for the compact layout.
  workspace_->setDockOptions(QMainWindow::AllowNestedDocks);
  workspace_->setTabPosition(Qt::AllDockWidgetAreas,QTabWidget::North);
  outer->addWidget(workspace_,1);
  auto makeDock = [&](const QString &title,const char *name,QWidget *content) {
    auto *dock = new QDockWidget(title,workspace_);
    dock->setObjectName(name);
    dock->setWidget(content);
    auto *titleBar=keys::install_title_bar(dock);
    titleBar->setToolTip("Drag towards the top or bottom of another panel to stack it. "
                         "Tab grouping is optional in the Panels menu.");
    dock->setFeatures(QDockWidget::DockWidgetMovable|QDockWidget::DockWidgetFloatable|QDockWidget::DockWidgetClosable);
    dock->setMinimumWidth(220);
    dock_panels_.push_back(dock);
    panelsMenu->addAction(dock->toggleViewAction());
    connect(dock,&QDockWidget::topLevelChanged,this,[this]{ release_jog(); });
    connect(dock,&QDockWidget::dockLocationChanged,this,[this]{ release_jog(); });
    connect(dock,&QDockWidget::visibilityChanged,this,[this](bool visible){ if(!visible)release_jog(); });
    return dock;
  };
  // Cockpit Position panel: work numbers (white, blue edge) and machine numbers (yellow) side
  // by side on each axis row, the amber Set 0 key at the end of the row; the zero, go and
  // Home keys in a column on the right.
  auto [w,wbox] = panel("", "workPanel");
  auto *workDock = makeDock("Position", "workDock", w);
  auto *positionRow = new QHBoxLayout;
  positionRow->setSpacing(10);
  auto *readoutColumn = new QVBoxLayout;
  readoutColumn->setSpacing(4);
  auto *keyColumn = new QVBoxLayout;
  keyColumn->setSpacing(4);
  positionRow->addLayout(readoutColumn, 1);
  positionRow->addLayout(keyColumn);
  wbox->addLayout(positionRow);
  auto *fixtureRow = new QHBoxLayout;
  fixtureRow->setSpacing(6);
  fixture_ = new QComboBox;
  fixture_->setFixedWidth(84);
  fixture_->setFocusPolicy(Qt::ClickFocus);
  for (auto f : Fixtures) fixture_->addItem(f);
  fixtureRow->addWidget(fixture_);
  auto *offsets = button("Offsets…");
  fixtureRow->addWidget(offsets, 1);
  readoutColumn->addLayout(fixtureRow);
  static_cast<keys::PanelTitleBar *>(workDock->titleBarWidget())->set_hint("Amber keys change work zero");
  connect(offsets, &QPushButton::clicked, this, &Console::fixtures);
  auto *coordinates = new QGridLayout;
  coordinates->setHorizontalSpacing(6); coordinates->setVerticalSpacing(4);
  coordinates->setColumnMinimumWidth(0,20);
  auto *workHeader = label("WORK", "workHeader");
  auto *machineHeader = label("MACHINE", "machineHeader");
  workHeader->setAlignment(Qt::AlignRight); machineHeader->setAlignment(Qt::AlignRight);
  machineHeader->setToolTip("Machine coordinates from Home · read only, no zero");
  coordinates->addWidget(workHeader, 0, 1);
  coordinates->addWidget(machineHeader, 0, 2);
  for (int i=0; i<3; ++i) {
    coordinates->addWidget(label(QString("XYZ"[i]), "lcdAxis"), i + 1, 0);
    work_[i] = button("0.000","workLCD");
    work_[i]->setMinimumSize(112,32);
    work_[i]->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
    work_[i]->setAccessibleName(QString("Work %1 coordinate").arg("XYZ"[i]));
    work_[i]->setProperty("idleOnly",true);
    coordinates->addWidget(work_[i],i + 1,1);
    // 1.12.1: each work row carries its own Set 0 key where "mm" was. It asks first.
    auto *zero = button("Set 0", "setWork");
    zero->setFixedSize(58, 32);
    zero->setAccessibleName(QString("Set work %1 to zero").arg("XYZ"[i]));
    zero->setToolTip(QString("Set work %1 to zero here, in the selected fixture. Asks first; "
                             "does not move.").arg("XYZ"[i]));
    zero->setProperty("idleOnly", true);
    zero->setProperty("needs", "connected");
    coordinates->addWidget(zero, i + 1, 3);
    connect(zero, &QPushButton::clicked, this, [this, i] { zero_work(i, i); });
    machine_[i] = button("0.000","machineLCD");
    machine_[i]->setMinimumSize(96,32);
    machine_[i]->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
    machine_[i]->setAccessibleName(QString("Machine %1 coordinate, read only").arg("XYZ"[i]));
    machine_[i]->setAttribute(Qt::WA_TransparentForMouseEvents);
    coordinates->addWidget(machine_[i],i + 1,2);
    connect(work_[i],&QPushButton::clicked,this,[this,i]{edit_work(i);});
  }
  coordinates->setColumnStretch(1,5);
  coordinates->setColumnStretch(2,4);
  readoutColumn->addLayout(coordinates);
  readoutColumn->addStretch();
  auto *originBox = keyColumn;
  auto *keyColumnWidth = new QWidget;   // holds the key column at one width
  keyColumnWidth->setFixedSize(120, 0);
  keyColumn->addWidget(keyColumnWidth);
  // 1.12.1: "Probe Z" asks once, then starts the Z touch-off with the saved probe settings
  // (Settings > Probe). Amber like the Set 0 keys: it changes the work zero too.
  // 1.14: the key column has three headed groups: Touch-off, Move to work zero, Machine.
  originBox->addWidget(label("Touch-off", "positionGroup"));
  auto *probeZ = button("Probe Z", "setWork");
  probeZ->setFixedHeight(26);
  probeZ->setProperty("idleOnly", true);
  probeZ->setProperty("needs", "connected");
  probeZ->setToolTip("Asks first, then probes the plate and sets work Z (Settings > Probe for the settings)");
  originBox->addWidget(probeZ);
  connect(probeZ, &QPushButton::clicked, this, &Console::probe_z);
  auto *divider = new QFrame;
  divider->setObjectName("workDivider");
  divider->setFrameShape(QFrame::HLine);
  originBox->addWidget(divider);
  originBox->addWidget(label("Move to work zero", "goWorkGroup"));
  auto goRow = [&](const std::string &space) {
    for (auto axis : {"XY", "Z"}) {
      auto *b = button(QString("Go to %1 0").arg(axis), "goWork");
      b->setFixedHeight(26);
      b->setProperty("idleOnly", true);
      b->setProperty("needs", "armed");
      b->setToolTip("Needs a connected controller with motion enabled (Reset)");
      originBox->addWidget(b);
      connect(b, &QPushButton::clicked, this, [this,space,axis] { go_zero(space,axis); });
    }
  };
  goRow("work");
  auto *machineDivider = new QFrame;
  machineDivider->setObjectName("workDivider");
  machineDivider->setFrameShape(QFrame::HLine);
  originBox->addWidget(machineDivider);
  originBox->addWidget(label("Machine", "positionGroup"));
  auto *homeAll = button("Set Home here…");
  homeAll->setObjectName("setMachineHome");
  homeAll->setProperty("idleOnly", true);
  homeAll->setProperty("needs", "connected");
  homeAll->setToolTip("Set all three machine coordinates at a known physical reference. Does not move.");
  homeAll->setFixedHeight(28);
  keyColumn->addWidget(homeAll);
  connect(homeAll, &QPushButton::clicked, this, [this] { home({true,true,true}); });
  soft_ = button("Soft limits", "stateToggle");
  soft_->setCheckable(true);
  soft_->setFixedHeight(28);
  keyColumn->addWidget(soft_);
  connect(soft_, &QPushButton::clicked, this,
          [this] { send({{"action","soft_limits"},{"enabled",soft_->isChecked()}}); });
  keyColumn->addStretch();
  reference_label_ = label("Set Home once at the physical reference");
  reference_label_->setObjectName("referenceNotice");
  reference_label_->setWordWrap(true);
  readoutColumn->addWidget(reference_label_);
  auto *confirm = confirm_home_ = button("Home may have changed · Confirm");
  readoutColumn->addWidget(confirm);
  motion_caption_ = label("Connect a controller to enable motion", "motionCaption");
  motion_caption_->setAlignment(Qt::AlignHCenter);
  confirm->hide();
  connect(confirm, &QPushButton::clicked, this, [this] {
    if (QMessageBox::question(this, "Retained Home",
          "Confirm that these machine coordinates still match the physical machine:\n" +
          xyz(status_.value("machine", Vec3{})),
          QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) == QMessageBox::Yes)
      send({{"action","confirm_home"}});
  });
  auto [msg, msgbox] = panel("");
  auto *messageDock = makeDock("Message history", "messagesDock", msg);
  messages_ = new QPlainTextEdit;
  messages_->setObjectName("messageConsole");
  messages_->setReadOnly(true);
  messages_->setMaximumBlockCount(400);
  messages_->setMinimumHeight(48);
  msgbox->addWidget(messages_);
  auto [pathPanel,center] = panel("", "pathPanel");
  auto *pathDock = makeDock("Toolpath", "toolpathDock", pathPanel);
  pathDock->setMinimumWidth(430);
  auto *files = new QHBoxLayout;
  // 1.12.1: Open, Recent and Close are one family: same style, size and spacing.
  auto fileKey = [&](const QString &text) {
    auto *key = button(text, "fileKey");
    key->setFixedSize(104, 30);
    key->setProperty("idleOnly", true);
    files->addWidget(key);
    return key;
  };
  files->setSpacing(6);
  auto *load = fileKey("Open G-code");
  auto *recent = fileKey("Recent");
  auto *recentMenu = new QMenu(recent);
  recent->setMenu(recentMenu);
  fileMenu->addAction("Open G-code…", load, &QPushButton::click)->setProperty("idleOnly", true);
  fileMenu->addMenu(recentMenu)->setText("Recent G-code");
  connect(recentMenu, &QMenu::aboutToShow, this, [this, recentMenu] {
    recentMenu->clear();
    for (const auto &path : recent_)
      recentMenu->addAction(QFileInfo(path).fileName(), this, [this, path] { load_file(path); });
  });
  auto *close = fileKey("Close");
  fileMenu->addAction("Close G-code", close, &QPushButton::click)->setProperty("idleOnly", true);
  generate_ = button("Generate toolpath", "generateToolpath");
  generate_->setAccessibleName("Generate toolpath");
  fileMenu->addAction("Generate toolpath", generate_, &QPushButton::click)
      ->setProperty("idleOnly", true);
  fileMenu->addSeparator();
  fileMenu->addAction("From Fusion…", this, &Console::fusion_dialog)->setObjectName("fusionTransfers");
  fileMenu->addAction("Exit", this, &QWidget::close);
  files->addStretch();
  air_ = button("Air run", "stateToggle");
  air_->setCheckable(true);
  air_->setChecked(true);
  center->addLayout(files);
  // The file name lives in the panel title bar; Air run and Generate move to the cycle row.
  file_label_ = label("No G-code loaded", "fileName");
  file_label_->setMinimumWidth(40);
  static_cast<keys::PanelTitleBar *>(pathDock->titleBarWidget())->use_hint_label(file_label_);
  file_label_->setObjectName("fileName");
  auto *pathTools = new QHBoxLayout;
  pathTools->setSpacing(6);
  files->addLayout(pathTools);
  path_ = new Toolpath;
  path_->setObjectName("mainToolpath");
  center->addWidget(path_, 7);
  viewMenu->addAction("Fit travel and toolpath", path_, &Toolpath::fit);
  viewMenu->addAction("Fit job only", path_, &Toolpath::fit_job);
  viewMenu->addAction("Center on tool", path_, &Toolpath::center_on_tool);
  auto *travel=viewMenu->addAction("Show machine travel outline");
  travel->setObjectName("showMachineTravel");travel->setCheckable(true);travel->setChecked(true);
  connect(travel,&QAction::toggled,path_,&Toolpath::show_machine_travel);
  viewMenu->addAction("Isometric", this, [this] { path_->view(30., 30.); });
  viewMenu->addAction("Top · XY", this, [this] { path_->view(0., 90.); });
  viewMenu->addAction("Front · XZ", this, [this] { path_->view(0., 0.); });
  viewMenu->addAction("Side · YZ", this, [this] { path_->view(90., 0.); });
  auto *followTool = viewMenu->addAction("Follow tool");
  followTool->setObjectName("followTool"); followTool->setCheckable(true);
  connect(followTool,&QAction::toggled,this,[this,followTool](bool on) {
    path_->set_follow_tool(on);
    QSignalBlocker guard(followTool); followTool->setChecked(path_->follow_tool());
  });
  path_->follow_changed = [followTool](bool on) { QSignalBlocker guard(followTool); followTool->setChecked(on); };
  auto *overlay = button("Compare overlay…", "compareOverlay");
  pathTools->addWidget(overlay);
  connect(overlay,&QPushButton::clicked,this,&Console::comparison_overlay);
  auto *pins = button("Pin holes…", "pinHoles");
  pathTools->addWidget(pins);
  connect(pins,&QPushButton::clicked,this,&Console::pin_holes_dialog);
  auto *surface = fileMenu->addAction("Surface stock…", this, &Console::surfacing_dialog);
  surface->setObjectName("surfaceStockAction");surface->setProperty("idleOnly",true);
  auto *surfaceButton = button("Surface stock…", "surfaceStock");
  surfaceButton->setProperty("idleOnly",true);
  connect(surfaceButton,&QPushButton::clicked,this,&Console::surfacing_dialog);
  pathTools->addWidget(surfaceButton);
  pin_notice_ = label("", "pinPlacementNotice");
  pin_notice_->setWordWrap(true);
  pin_notice_->hide();
  center->insertWidget(center->count()-1,pin_notice_);
  blocker_ = label("Connect a controller or select Simulation", "cycleNotice");
  blocker_->setProperty("state", "blocked");
  blocker_->setWordWrap(true);
  blocker_->setMinimumWidth(160);
  blocker_->setMinimumHeight(27);
  blocker_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  statusNotices->addWidget(blocker_, 2);
  progress_ = new QProgressBar;
  progress_->setObjectName("cycleProgress");
  progress_->setRange(0,1000);
  progress_->setValue(0);
  progress_->setTextVisible(false);
  progress_->setFixedHeight(8);
  progress_->setAccessibleName("G-code source progress");
  statusProgress->addWidget(progress_, 1);
  auto *progressRow = statusProgress;
  progress_label_ = label("Line 0 / 0 · 0%", "runProgress");
  progress_label_->setToolTip("Progress by source line submitted, not elapsed time or measured tool position.");
  progressRow->addWidget(progress_label_);
  timing_label_ = label("Elapsed 0:00 · Remaining — · Total —", "runTiming");
  timing_label_->setToolTip("Estimated duration from the planned motion and current feed override; excludes unmeasured operator delays.");
  progressRow->addWidget(timing_label_);
  buffer_label_ = label("Buffer · idle", "bufferStatus");
  buffer_label_->setToolTip("Estimated acknowledged motion remaining, sampled after refill. Not a measured buffer minimum.");
  progressRow->addWidget(buffer_label_);
  // Cockpit Cycle panel: Cycle Start on top, Pause and Stop, then Generate and Air run, and
  // the motion key (Reset) at the bottom. Heights are set together by scale_keys().
  start_ = button("Cycle Start", "cycleStart");
  pause_ = button("Cycle Pause", "pause");
  // 1.14: same name as the header Stop, because both run the same stop (stop_now).
  stop_ = button("Stop · Esc", "stop");
  stop_->setAccessibleName("Cycle Stop");
  auto [cyclePanel, cycleBox] = panel("", "cyclePanel");
  auto *cycleDock = makeDock("Cycle", "cycleDock", cyclePanel);
  cycleBox->setSpacing(6);
  for (auto *b : {start_, pause_, stop_, generate_, air_, reset_})
    b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  cycleBox->addWidget(start_);
  auto *holdRow = new QHBoxLayout;
  holdRow->setSpacing(6);
  holdRow->addWidget(pause_, 1);
  holdRow->addWidget(stop_, 1);
  cycleBox->addLayout(holdRow);
  auto *prepareRow = new QHBoxLayout;
  prepareRow->setSpacing(6);
  prepareRow->addWidget(generate_, 1);
  prepareRow->addWidget(air_, 1);
  cycleBox->addLayout(prepareRow);
  cycleBox->addStretch();
  cycleBox->addWidget(reset_);
  cycleBox->addWidget(motion_caption_);
  scale_keys();
  auto [codePanel,codeBox] = panel("", "codePanel");
  auto *codeDock = makeDock("Program", "programDock", codePanel);
  codeDock->setMinimumWidth(430);
  auto *tabs = tabs_ = new QTabWidget;
  tabs->setObjectName("operatorTabs");
  tabs->setDocumentMode(true);
  tabs->setMinimumHeight(112);
  codeBox->addWidget(tabs,1);
  editor_ = new QListView;
  editor_->setObjectName("gcodeView");
  editor_->setAccessibleName("G-code source lines");
  code_ = new CodeModel(this);
  editor_->setModel(code_);
  editor_->setUniformItemSizes(true);
  editor_->setSelectionMode(QAbstractItemView::SingleSelection);
  // 1.14: with no file open the list says what goes here instead of staying blank.
  auto *codePage = new QWidget;
  auto *codeStack = new QStackedLayout(codePage);
  codeStack->setStackingMode(QStackedLayout::StackAll);
  codeStack->addWidget(editor_);
  auto *emptyProgram = new QWidget;
  emptyProgram->setObjectName("emptyProgram");
  emptyProgram->setAttribute(Qt::WA_TransparentForMouseEvents);
  auto *emptyBox = new QVBoxLayout(emptyProgram);
  emptyBox->addStretch();
  for (auto [text, name] : {std::pair{"No program open", "emptyTitle"},
                            std::pair{"Lines appear here when a G-code file is open", "emptyHint"}}) {
    auto *l = label(text, name);
    l->setAlignment(Qt::AlignHCenter);
    emptyBox->addWidget(l);
  }
  emptyBox->addStretch();
  codeStack->addWidget(emptyProgram);
  codeStack->setCurrentWidget(emptyProgram);
  auto syncEmptyProgram = [this, emptyProgram] { emptyProgram->setVisible(code_->rowCount() == 0); };
  connect(code_, &QAbstractItemModel::modelReset, emptyProgram, syncEmptyProgram);
  connect(code_, &QAbstractItemModel::rowsInserted, emptyProgram, syncEmptyProgram);
  connect(code_, &QAbstractItemModel::rowsRemoved, emptyProgram, syncEmptyProgram);
  syncEmptyProgram();
  tabs->addTab(codePage, "G-code");
  auto *mdiPage = new QWidget;
  auto *mdibox = new QVBoxLayout(mdiPage);
  mdibox->addWidget(label("Manual command · selected work fixture"));
  auto *mdiRow = new QHBoxLayout;
  mdi_ = new QLineEdit;
  mdi_->setPlaceholderText("G0 X0 Y0");
  mdiRow->addWidget(mdi_,1);
  auto *mdiRun = button("Review and run command");
  mdiRow->addWidget(mdiRun);
  mdibox->addLayout(mdiRow);
  mdibox->addStretch();
  tabs->addTab(mdiPage, "Command");
  auto *recoveryPage = new QWidget;
  auto *recBox = new QVBoxLayout(recoveryPage);
  recovery_label_ = new QPlainTextEdit;
  recovery_label_->setObjectName("recoverySummary");
  recovery_label_->setReadOnly(true);
  recovery_label_->setMinimumHeight(48);
  recovery_label_->setPlainText("Interrupted jobs require position and line review.");
  recBox->addWidget(recovery_label_);
  auto *recoverButton = button("Load previous job");
  recBox->addWidget(recoverButton);
  recBox->addStretch();
  tabs->addTab(recoveryPage, "Recovery");
  connect(recoverButton, &QPushButton::clicked, this, &Console::recover);
  connect(mdiRun, &QPushButton::clicked, this, [this] {
    release_jog();
    if (QMessageBox::question(this, "Manual command",
                              mdi_->text() + "\n\nRun this command in " +
                                  QString::fromStdString(config_.active_fixture) + "?",
                              QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) ==
        QMessageBox::Yes)
      send({{"action", "mdi"}, {"source", mdi_->text().toStdString()}});
  });
  auto *restart = new QHBoxLayout;
  restart->addWidget(label("From line"));
  from_line_ = new Integer(1, 1, 2000000);
  from_line_->setObjectName("fromLine");
  from_line_->setMaximumWidth(95);
  restart->addWidget(from_line_);
  auto *review = button("Review line start");
  review->setProperty("capability", "restart");
  restart->addWidget(review);
  follow_ = button("Follow line", "stateToggle");
  follow_->setCheckable(true);
  follow_->setChecked(true);
  follow_->setToolTip("Keep the last submitted G-code line selected and visible while running.");
  restart->addWidget(follow_);
  connect(follow_, &QPushButton::toggled, this, [this](bool on) {
    if (on)
      follow_line(followed_line_);
  });
  restart->addStretch();
  phase_label_ = label("Idle", "runState");
  restart->addWidget(phase_label_);
  codeBox->addLayout(restart);
  connect(editor_->selectionModel(), &QItemSelectionModel::currentChanged, this,
          [this](const QModelIndex &i) {
            if (i.isValid() && !following_selection_) {
              from_line_->setValue(i.row() + 1);
              if (status_.value("phase", std::string{}) == "Running")
                follow_->setChecked(false);
            }
          });
  connect(review, &QPushButton::clicked, this, &Console::restart_review);
  auto [j, jbox] = panel("");
  auto *jogDock = makeDock("Jog", "jogDock", j);
  auto *jh = new QHBoxLayout;

  keyboard_ = button("Keyboard jog", "stateToggle");
  keyboard_->setCheckable(true);
  jh->addWidget(keyboard_, 1);
  jbox->addLayout(jh);
  step_mode_ = button("Mouse step", "stateToggle");
  step_mode_->setToolTip("On-screen buttons use the selected step. Keyboard: hold to jog; Ctrl + direction takes one step.");
  keyboard_->setToolTip(
      "Hold arrows or Page Up/Down to jog. Release to decelerate and stop; Esc aborts.");
  step_mode_->setCheckable(true);
  jog_feed_ = new Number(4000, 4000);
  jog_feed_->setObjectName("jogFeed");
  jog_feed_->setMinimum(1);
  jog_feed_->setAccessibleName("Jog feed in millimeters per minute");

  step_size_ = new Number(.1, 100);
  step_size_->setDecimals(3);
  step_size_->setMinimum(.001);
  step_size_->setObjectName("jogStepSize");
  step_size_->setToolTip("Distance is resolved to the calibrated motor steps. Ctrl + direction sends one step per fresh press.");
  auto *fields = new QGridLayout;
  fields->setHorizontalSpacing(6); fields->setVerticalSpacing(3);
  fields->addWidget(label("Feed · mm/min","controlLabel"),0,0);
  fields->addWidget(label("Step mm","controlLabel"),0,1);
  fields->addWidget(jog_feed_,1,0); fields->addWidget(step_size_,1,1);
  fields->setColumnStretch(0,1); fields->setColumnStretch(1,1);
  jbox->addLayout(fields);
  auto *presets = new keys::StepPresetBar({.01,.1,1.,10.});
  presets->setObjectName("jogStepPresets");
  presets->setToolTip("Ctrl + direction: one step. Preset shortcuts: 1, 2, 3, 4 (customizable).");
  presets->sync_to(step_size_->value());
  jbox->addWidget(presets);
  connect(presets,&keys::StepPresetBar::preset_chosen,this,[this](double v){step_size_->setValue(v);focus_jog();});
  connect(step_size_,&QDoubleSpinBox::valueChanged,presets,&keys::StepPresetBar::sync_to);
  jh->addWidget(step_mode_,1);
  auto *keyModeRow = new QHBoxLayout;
  keyModeRow->setSpacing(4);
  keyModeRow->addWidget(label("Keyboard mode", "controlLabel"));
  // The drop-down stays as the hidden state holder; the operator uses the two buttons or
  // their shortcuts (Settings, Keyboard).
  keyboard_mode_ = new QComboBox(j);
  keyboard_mode_->setObjectName("keyboardJogMode");
  keyboard_mode_->addItems({"Continuous", "Step"});
  keyboard_mode_->hide();
  keyboard_continuous_ = button("Continuous", "stateToggle");
  keyboard_step_ = button("Step", "stateToggle");
  keyboard_continuous_->setAccessibleName("Keyboard mode continuous");
  keyboard_step_->setAccessibleName("Keyboard mode step");
  auto syncKeyboardMode = [this] {
    keyboard_continuous_->setChecked(keyboard_mode_->currentIndex() == 0);
    keyboard_step_->setChecked(keyboard_mode_->currentIndex() == 1);
  };
  int modeIndex = 0;
  for (auto *b : {keyboard_continuous_, keyboard_step_}) {
    b->setCheckable(true);
    keyModeRow->addWidget(b, 1);
    connect(b, &QPushButton::clicked, this, [this, modeIndex, syncKeyboardMode] {
      keyboard_mode_->setCurrentIndex(modeIndex);
      syncKeyboardMode(); // Clicking the active button must not uncheck it.
      focus_jog();
    });
    ++modeIndex;
  }
  syncKeyboardMode();
  jbox->insertLayout(1,keyModeRow);
  connect(keyboard_mode_, &QComboBox::currentIndexChanged, this, [this, syncKeyboardMode] {
    syncKeyboardMode();
    release_jog(); focus_jog(); ready_buttons();
  });
  QPushButton *jogKeys[3][2]{};
  for (int i = 0; i < 3; ++i)
    for (int sign : {1, -1}) {
      auto *b = button(QString("%1%2").arg("XYZ"[i]).arg(sign > 0 ? "+" : "−"));
      b->setProperty("capability", "jog");
      jogKeys[i][sign>0?0:1]=b;
      connect(b, &QPushButton::pressed, this, [this, i, sign] {
        mouse_vector_[i] = sign;
        jog_change();
      });
      connect(b, &QPushButton::released, this, [this, i] {
        mouse_vector_[i] = 0;
        // Releasing this control must not clear other held keyboard/mouse axes.
        jog_change();
      });
    }
  // 1.14: no step box between the arrows; the step already shows in the field and presets.
  jbox->addLayout(keys::jog_keypad({jogKeys[0][0],jogKeys[0][1],jogKeys[1][0],jogKeys[1][1],jogKeys[2][0],jogKeys[2][1]},nullptr));
  keyboard_hint_ = label("Arrows: X/Y · Page Up/Down: Z");
  keyboard_hint_->setWordWrap(true);
  static_cast<keys::PanelTitleBar *>(jogDock->titleBarWidget())->use_hint_label(keyboard_hint_);
  jbox->addStretch();
  connect(keyboard_, &QPushButton::clicked, this, [this](bool on) {
    if (!on) {
      release_jog();
    } else {
      focus_jog();
      // Give Qt's click/focus dispatch time to finish before taking jog focus.
      QTimer::singleShot(0, this, [this] {
        if (keyboard_->isChecked() && isActiveWindow())
          focus_jog();
      });
    }
  });
  connect(keyboard_, &QPushButton::toggled, this, [this](bool on) {
    if (!on)
      release_jog();
  });
  auto [f, fbox] = panel("");
  auto *feedDock = makeDock("Feed", "feedDock", f);
  static_cast<keys::PanelTitleBar *>(feedDock->titleBarWidget())->set_hint("commanded");
  feed_label_ = label("— mm/min", "feedReadout");

  program_feed_ = label("Program F —");
  program_feed_->setAlignment(Qt::AlignRight);
  auto *feedRow = new QHBoxLayout;
  auto *slider = new keys::FeedDial;
  slider->setFixedSize(64,64);
  feedRow->addWidget(slider);
  auto *feedColumn = new QVBoxLayout;
  feedColumn->addWidget(feed_label_); feedColumn->addWidget(program_feed_);
  feedRow->addLayout(feedColumn,1); fbox->addLayout(feedRow);
  auto *fr = new QHBoxLayout;
  auto *minus = button("−");
  minus->setToolTip("Decrease feed override by 10%");
  auto *plus = button("+");
  plus->setToolTip("Increase feed override by 10%");
  minus->setFixedWidth(34); plus->setFixedWidth(34);
  override_ = new Integer(100, 10, 200);
  override_->setSuffix(" %");
  fr->addWidget(minus);

  fr->addWidget(override_,1);
  fr->addWidget(plus);
  fbox->addLayout(fr);
  auto *hundred = button("Reset 100%");
  hundred->setAccessibleName("Reset feed override to 100%");
  hundred->setFixedWidth(84);
  fr->addWidget(hundred);
  fbox->addStretch();
  connect(minus, &QPushButton::clicked, this,
          [this] { override_->setValue(override_->value() - 10); });
  connect(plus, &QPushButton::clicked, this,
          [this] { override_->setValue(override_->value() + 10); });
  connect(hundred, &QPushButton::clicked, this, [this] { override_->setValue(100); });
  connect(slider, &QAbstractSlider::valueChanged, override_, &QSpinBox::setValue);
  connect(override_, &QSpinBox::valueChanged, this, [this, slider](int n) {
    slider->setValue(n);
    send({{"action", "feed"}, {"percent", n}}, true);
  });
  auto [s, sbox] = panel("");
  auto *spindleDock = makeDock("Spindle", "spindleDock", s);
  spindle_label_ = label("0 rpm", "feedReadout");
  sbox->addWidget(spindle_label_);
  static_cast<keys::PanelTitleBar *>(spindleDock->titleBarWidget())->use_hint_label(label("no RPM feedback"));
  spindle_rpm_ = new Number(18000, 18000);
  spindle_rpm_->setObjectName("spindleSpeed");
  spindle_rpm_->setDecimals(0);
  spindle_rpm_->setAccessibleName("Spindle target in rpm");

  auto *sr = new QHBoxLayout;
  auto *sm = button("−");
  auto *sp = button("+");
  sm->setFixedWidth(34); sp->setFixedWidth(34);
  sm->setToolTip("Decrease speed by 1000 rpm"); sp->setToolTip("Increase speed by 1000 rpm");
  sr->addWidget(sm);
  sr->addWidget(spindle_rpm_,1);
  sr->addWidget(label("rpm"));
  sr->addWidget(sp);
  sbox->addLayout(sr);
  connect(sm, &QPushButton::clicked, this,
          [this] { spindle_rpm_->setValue(spindle_rpm_->value() - 1000); });
  connect(sp, &QPushButton::clicked, this,
          [this] { spindle_rpm_->setValue(spindle_rpm_->value() + 1000); });
  auto *sa = new QHBoxLayout;
  spindle_toggle_ = button("Spindle start", "stateToggle");
  spindle_toggle_->setProperty("role", "spindleToggle");
  spindle_toggle_->setProperty("readbackState", true);
  spindle_toggle_->setCheckable(true);
  spindle_apply_ = button("Apply speed");
  spindle_apply_->setObjectName("applySpindleSpeed");
  sa->addWidget(spindle_toggle_, 1);
  sa->addWidget(spindle_apply_);
  sbox->addLayout(sa);
  connect(spindle_toggle_, &QPushButton::pressed, this, [this] {
    const auto phase=status_.value("phase",std::string{});
    if(!jog_command_ && status_.value("spindle_rpm",0.)>0 &&
       (phase=="Running" || phase=="Pausing" || phase=="Finishing")) {
      const auto operation=status_.value("operation",0ull);
      if(QMessageBox::question(this,"Stop spindle during cycle",
          "Pause the cycle and stop the spindle?\nThe axes will pause first; the spindle stays on until motion is held.",
          QMessageBox::Yes|QMessageBox::Cancel,QMessageBox::Cancel)!=QMessageBox::Yes) return;
      if(status_.value("operation",0ull)!=operation) return;
      const auto current_phase=status_.value("phase",std::string{});
      if(telemetry_stale_ || !status_.value("connected",false) ||
         current_phase=="Fault" || current_phase=="Stopped") return;
      spindle_stop_operation_=operation;
      spindle_stop_after_pause_=true;
      // Finishing also occurs at mid-program spindle barriers. Request Hold
      // there too; OFF is deferred until matching held/idle telemetry arrives.
      if(current_phase=="Running" || current_phase=="Pausing" || current_phase=="Finishing") {
        spindle_pause_command_=send({{"action","pause"}},true);
        if(!spindle_pause_command_) spindle_stop_after_pause_=false;
      }
      update_state(status_);
    } else if (spindle_pending_ || status_.value("spindle_rpm",0.) > 0)
      send({{"action", "spindle_off"}}, true);
    else {
      const double rpm=spindle_rpm_->value();
      if(QMessageBox::question(this,"Start spindle",
          QString("Start the spindle at %1 rpm?\nCheck that the tool is clear and cooling is ready.").arg(rpm,0,'f',0),
          QMessageBox::Yes|QMessageBox::Cancel,QMessageBox::Cancel)!=QMessageBox::Yes) return;
      // Recheck after the modal event loop; settings/session may have changed.
      if(!spindle_toggle_->isEnabled() || status_.value("air_run",true) ||
         !status_.value("armed",false) || spindle_pending_ || status_.value("spindle_rpm",0.)>0) return;
      spindle_pending_ = send({{"action", "spindle"}, {"rpm", rpm}, {"direction", 1}});
    }
    ready_buttons();
  });
  connect(spindle_apply_, &QPushButton::pressed, this, [this] {
    spindle_pending_ = send({{"action", "spindle"}, {"rpm", spindle_rpm_->value()}, {"direction", 1}, {"require_running",true}});
    ready_buttons();
  });
  sbox->addStretch();
  // Cockpit headings: one colour and picture per panel (blue = position, green = cycle).
  auto accent = [](QDockWidget *dock, const char *hex, keys::PanelIcon icon) {
    static_cast<keys::PanelTitleBar *>(dock->titleBarWidget())->set_accent(QColor(hex), icon);
  };
  accent(workDock, "#4BA3FF", keys::PanelIcon::Position);
  accent(jogDock, "#2DD4BF", keys::PanelIcon::Jog);
  accent(feedDock, "#FB923C", keys::PanelIcon::Feed);
  accent(spindleDock, "#B197FC", keys::PanelIcon::Spindle);
  accent(cycleDock, "#3CCB6E", keys::PanelIcon::Cycle);
  accent(pathDock, "#F59AC0", keys::PanelIcon::Toolpath);
  accent(codeDock, "#C4E06A", keys::PanelIcon::Program);
  accent(messageDock, "#9AA8B5", keys::PanelIcon::Messages);
  // Cockpit arrangement: Toolpath and Program across the top; Position, Jog, Feed above
  // Spindle, and Cycle along the bottom deck. Every gap is the same workspace separator.
  workspace_->addDockWidget(Qt::LeftDockWidgetArea,pathDock);
  workspace_->splitDockWidget(pathDock,workDock,Qt::Vertical);
  workspace_->splitDockWidget(pathDock,codeDock,Qt::Horizontal);
  workspace_->splitDockWidget(workDock,jogDock,Qt::Horizontal);
  workspace_->splitDockWidget(jogDock,feedDock,Qt::Horizontal);
  workspace_->splitDockWidget(feedDock,cycleDock,Qt::Horizontal);
  workspace_->splitDockWidget(feedDock,spindleDock,Qt::Vertical);
  workspace_->addDockWidget(Qt::BottomDockWidgetArea,messageDock);
  messageDock->setFloating(true);
  messageDock->resize(640,280);
  messageDock->hide();
  workspace_->resizeDocks({pathDock,workDock},{262,328},Qt::Vertical);
  workspace_->resizeDocks({pathDock,codeDock},{820,430},Qt::Horizontal);
  workspace_->resizeDocks({workDock,jogDock,feedDock,cycleDock},{450,276,246,266},Qt::Horizontal);
  workspace_->resizeDocks({feedDock,spindleDock},{164,158},Qt::Vertical);
  default_layout_state_ = workspace_->saveState(panel_layout_version);
  panelsMenu->addSeparator();
  auto *tabDrops=panelsMenu->addAction("Group panels as tabs when dragging");
  tabDrops->setObjectName("allowPanelTabDrops");
  tabDrops->setCheckable(true);
  tabDrops->setToolTip("Off: drag panels above, below or beside one another. "
                      "On: dropping in the centre can also create tabs. Existing tabs are kept.");
  connect(tabDrops,&QAction::toggled,this,[this](bool enabled) {
    release_jog();
    auto options=workspace_->dockOptions();
    options.setFlag(QMainWindow::AllowTabbedDocks,enabled);
    workspace_->setDockOptions(options);
  });
  auto *saveLayout = panelsMenu->addAction("Save layout",this,&Console::save_panel_layout);
  saveLayout->setObjectName("savePanelLayout");
  auto *restoreLayout = panelsMenu->addAction("Restore defaults",this,[this]{restore_panel_layout(true);});
  restoreLayout->setObjectName("restorePanelDefaults");
  QTimer::singleShot(0,this,[this]{restore_panel_layout();});
  auto *controlSettings=settingsMenu->addAction("Control configuration…",this,[this]{machine_setup("Machine");});
  controlSettings->setObjectName("controlConfiguration");controlSettings->setProperty("idleOnly",true);
  auto *poKeysSettings=settingsMenu->addAction("PoKeys57CNC configuration…",this,&Console::controller_review);
  poKeysSettings->setObjectName("pokeysConfiguration");poKeysSettings->setProperty("idleOnly",true);
  settingsMenu->addSeparator();
  settingsMenu->addAction("Spindle setup",this,&Console::spindle_settings)->setProperty("idleOnly",true);
  settingsMenu->addAction("Fixtures / tools",this,&Console::tools_settings)->setProperty("idleOnly",true);
  auto *probe =
      settingsMenu->addAction("Probe settings · input test and Z touch-off", this, &Console::probe_settings);
  probe->setObjectName("probeSettings");
  probe->setProperty("idleOnly", true);
  settingsMenu->addAction("Work offsets", this, &Console::fixtures)->setProperty("idleOnly", true);
  settingsMenu->addAction("Keyboard shortcuts", this, &Console::keyboard_settings)->setObjectName("keyboardSettings");
  auto *importTuning = settingsMenu->addAction("Import Mach3 motor tuning", this, [this] {
    release_jog();
    const auto revision=status_.value("revision",0ull);
    if(auto proposed=import_mach3_profile(this,config_))
      send({{"action","settings"},{"config",proposed->to_json()},{"expected_revision",revision}});
  });
  importTuning->setObjectName("importMach3Tuning"); importTuning->setProperty("idleOnly",true);
  auto *projectAction = fileMenu->addAction("Guitar project", this, &Console::project_dialog);
  projectAction->setObjectName("guitarProject"); projectAction->setProperty("idleOnly", true);
  viewMenu->addAction("Diagnostics", this, &Console::diagnostics_dialog)->setObjectName("diagnostics");
  auto *toolchange = settingsMenu->addAction("Tool change / park", this, &Console::toolchange_dialog);
  toolchange->setObjectName("toolChange"); toolchange->setProperty("idleOnly", true);
  fileMenu->addSeparator();
  fileMenu->addAction(toolchange);
  auto *retained = connectionMenu->addAction("Confirm retained physical position", this, &Console::retained_position_review);
  retained->setObjectName("confirmRetainedPosition");
  auto *retainedButton = button("Review retained physical position");
  connectionBox->insertWidget(connectionBox->count()-1,retainedButton);
  connect(retainedButton,&QPushButton::clicked,retained,&QAction::trigger);
  connect(retained,&QAction::changed,retainedButton,[retained,retainedButton]{retainedButton->setEnabled(retained->isEnabled());});
  connect(load, &QPushButton::clicked, this, [this] {
    auto p = QFileDialog::getOpenFileName(this, "Load G-code", last_folder_,
                                          "G-code (*.nc *.tap *.gcode *.ngc);;All files (*)");
    if (!p.isEmpty())
      load_file(p);
  });
  connect(close, &QPushButton::clicked, this, [this] {
    auto phase = status_.value("phase", std::string{});
    if (phase == "Running" || phase == "Pausing" || phase == "Paused" || phase == "Finishing" ||
        phase == "Planning") {
      log("Finish or stop the active cycle before closing its G-code", true);
      return;
    }
    source_start_.reset();
    source_.clear();
    filename_.clear();
    code_->set({});
    file_label_->setText("No G-code loaded");
    invalidate("No G-code loaded");
  });
  connect(generate_, &QPushButton::clicked, this, &Console::generate);
  connect(start_, &QPushButton::clicked, this, &Console::run);
  connect(pause_, &QPushButton::clicked, this, [this] { send({{"action", "pause"}}, true); });
  connect(stop_, &QPushButton::pressed, this, &Console::stop_now);
  connect(discover_, &QPushButton::clicked, this, [this] { send({{"action", "discover"}}); });
  connect(connect_, &QPushButton::clicked, this, [this] {
    auto_connect_done_ = true; // the operator connects or disconnects by hand: no automatic attempt
    connection_dialog_->accept();
    focus_jog();
    if (status_.value("connected", false))
      send({{"action", "disconnect"}});
    else {
      Json d = Json::object();
      if (mode_->currentIndex() == 1) {
        if (devices_->currentIndex() >= 0)
          d = Json::parse(devices_->currentData().toString().toStdString());
        else if (config_.device_serial)
          d["serial"] = config_.device_serial;
      }
      send({{"action", "connect"},
            {"provider", mode_->currentIndex() ? "pokeys" : "simulation"},
            {"device", d}});
    }
  });
  connect(reset_, &QPushButton::pressed, this, [this] {
    reset_stopped_on_press_ =
        status_.value("armed", false) || status_.value("phase", std::string{}) == "Planning";
    if (reset_stopped_on_press_)
      stop_now();
  });
  connect(reset_, &QPushButton::clicked, this, [this] {
    if (!reset_stopped_on_press_) {
      focus_jog();
      send({{"action", "reset"}});
    }
    reset_stopped_on_press_ = false;
  });
  connect(fixture_, &QComboBox::currentTextChanged, this, [this](const QString &s) {
    if (status_.contains("fixture") && s.toStdString() != status_.at("fixture").get<std::string>())
      send({{"action", "fixture"}, {"fixture", s.toStdString()}});
  });
  connect(air_, &QPushButton::clicked, this,
          [this] { send({{"action", "air_run"}, {"enabled", air_->isChecked()}}); });
  for (auto *spin : findChildren<QAbstractSpinBox *>())
    connect(spin, &QAbstractSpinBox::editingFinished, this, [this, spin] {
      if (spin->hasFocus() || spin->isAncestorOf(qApp->focusWidget()))
        focus_jog();
    });
  keys::make_launch_buttons(this);
  keys::refresh(this);
  ready_buttons();
}
void Console::scale_keys() {
  // One factor for the operator keys: 1.0 at the 1280x720 design size, up to 1.6 when
  // the window is maximized on a large display, so the keys get bigger together
  // rather than staying small while the panels grow around them.
  const double factor = std::clamp(std::min(width() / 1280., height() / 720.), 1., 1.6);
  if (std::abs(factor - key_scale_) < .01) return;
  key_scale_ = factor;
  const int keyHeight = qRound(42 * factor), keyFont = qRound(13 * factor), cycleFont = qRound(14 * factor);
  for (auto *b : {generate_, air_, start_, pause_, stop_}) {
    if (!b) continue;
    b->setFixedHeight(keyHeight);
    // The theme's QPushButton min-height replaces a minimum set in code, so the height
    // has to be stated in the stylesheet too. It excludes padding and border (8 px).
    b->setStyleSheet(QString("font-size: %1px; min-height: %2px; max-height: %2px;")
                         .arg(cycleFont).arg(keyHeight - 8));
  }
  if (start_) {   // Cycle Start is the largest key of the Cycle panel
    const int startHeight = qRound(50 * factor);
    start_->setFixedHeight(startHeight);
    start_->setStyleSheet(QString("font-size: %1px; min-height: %2px; max-height: %2px;")
                              .arg(qRound(16 * factor)).arg(startHeight - 8));
  }
  if (reset_) {
    reset_->setFixedHeight(qRound(60 * factor));
    reset_->setStyleSheet(QString("font-size: %1px; min-height: %2px; max-height: %2px;")
                              .arg(qRound(16 * factor)).arg(qRound(52 * factor)));
  }
  if (progress_) progress_->setFixedHeight(qRound(6 * factor));
  for (auto *l : {progress_label_, timing_label_})
    if (l) l->setStyleSheet(QString("font-size: %1px;").arg(keyFont));
  if (state_chip_) state_chip_->setStyleSheet(QString("font-size: %1px;").arg(qRound(18 * factor)));
}
void Console::resizeEvent(QResizeEvent *event) {
  QMainWindow::resizeEvent(event);
  scale_keys();
  if (native_label_) native_label_->setVisible(width()>=1100);
  // 1.14: the chip is also the Connection button, so it always stays; on a narrow window it
  // keeps only its dot and window mark (the status text is in its tooltip).
  if (connection_label_) {
    connection_label_->setVisible(width()>=1220);   // same width as compact mode
    fit_connection_chip(connection_label_);
  }
  if(workspace_ && !default_layout_state_.isEmpty()) {
    // Cockpit: the bottom deck needs about 1200 px side by side; below that Jog, Feed and
    // Spindle share one tabbed column (compact mode) so every key stays on screen.
    const bool compact=width()<1220 || height()<700;
    if(compact!=compact_layout_) {
      compact_layout_=compact;
      if(compact) {
        wide_layout_state_=workspace_->saveState(panel_layout_version);
        group_compact_docks(workspace_);
      } else if(!wide_layout_state_.isEmpty())workspace_->restoreState(wide_layout_state_,panel_layout_version);
    }
  }
}
void Console::show_messages() {
  release_jog();
  if(auto *dock=findChild<QDockWidget *>("messagesDock")) {
    dock->show(); dock->raise();
  }
}
void Console::set_theme(bool light, bool persist) {
  release_jog();
  apply_theme(*qApp,resources_,light);
  if (auto *glyph = findChild<QLabel *>("connectionChipGlyph"))
    glyph->setPixmap(keys::glyph_icon(keys::Glyph::OpenWindow, keys::color("#7F8E9C"), 11).pixmap(11, 11));
  if(auto *action=findChild<QAction *>(light?"lightTheme":"darkTheme"))action->setChecked(true);
  if(persist)try {
    persistence::durable_json(options_.data/"appearance.json",{{"theme",light?"light":"dark"}});
  }catch(const std::exception &e){log(QString("Theme changed; could not save preference: %1").arg(e.what()),true);}
}
void Console::save_panel_layout() {
  try {
    persistence::durable_json(options_.data/"panel-layout.json",
      {{"version",panel_layout_version},{"state",(compact_layout_?wide_layout_state_:workspace_->saveState(panel_layout_version)).toBase64().toStdString()},
       {"tab_drops",workspace_->dockOptions().testFlag(QMainWindow::AllowTabbedDocks)}});
  } catch(const std::exception &e) { log(QString::fromUtf8(e.what()),true); }
}
void Console::restore_panel_layout(bool defaults) {
  release_jog();
  try {
    QByteArray state=default_layout_state_;
    bool tabDrops=false;
    if(!defaults) {
      const auto saved=persistence::read_json(options_.data/"panel-layout.json");
      if(saved.is_object()&&saved.value("version",0)==panel_layout_version) {
        state=QByteArray::fromBase64(QByteArray::fromStdString(saved.value("state",std::string{})));
        tabDrops=saved.value("tab_drops",false);
      }
    }
    findChild<QAction *>("allowPanelTabDrops")->setChecked(tabDrops);
    if(state.isEmpty()||!workspace_->restoreState(state,panel_layout_version))
      workspace_->restoreState(default_layout_state_,panel_layout_version);
    if(compact_layout_) {
      wide_layout_state_=workspace_->saveState(panel_layout_version);
      group_compact_docks(workspace_);
    }
    if(defaults) save_panel_layout();
  } catch(const std::exception &e) { log(QString::fromUtf8(e.what()),true); }
}
void Console::log(const QString &s, bool error) {
  messages_->appendPlainText((error ? "ERROR  " : "") + s);
  banner_->show();   // 1.14: the banner may be hidden before anything has happened
  event_history_.push_back({{"time", QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs).toStdString()},
                           {"error", error}, {"message", s.toStdString()}});
  if (!history_file_failed_) {
    // Best effort: a full disk must never stop the operator screen from working.
    try {
      const auto path = options_.data / "messages.jsonl";
      std::error_code ec;
      if (std::filesystem::exists(path, ec) && std::filesystem::file_size(path, ec) > 4 * 1024 * 1024) {
        std::filesystem::remove(options_.data / "messages.previous.jsonl", ec);
        std::filesystem::rename(path, options_.data / "messages.previous.jsonl", ec);
      }
      std::ofstream file(path, std::ios::app | std::ios::binary);
      file << event_history_.back().dump(-1, ' ', false, Json::error_handler_t::replace) << '\n';
      if (!file) history_file_failed_ = true;
    } catch (...) {
      history_file_failed_ = true;
    }
  }
  if (event_history_.size() > 500) event_history_.erase(event_history_.begin());
  banner_->setText(telemetry_stale_ ? telemetry_notice_ : s);
  banner_->setProperty("state", error || telemetry_stale_ ? "error" : "normal");
  banner_->style()->unpolish(banner_);
  banner_->style()->polish(banner_);
  if (error) {
    last_error_ = s;
    banner_->setText(telemetry_stale_ ? telemetry_notice_ : s);
    banner_->setProperty("state", "error");
    banner_->style()->unpolish(banner_);
    banner_->style()->polish(banner_);
    blocker_->setText(s);
    blocker_->setProperty("state", "blocked");
  }
}
std::uint64_t Console::send(Json j, bool priority) {
  try {
    const auto action = j.value("action", std::string{});
    if (telemetry_stale_ && action!="stop" && action!="shutdown" && action!="pause" &&
        action!="spindle_off" && action!="jog_release")
      throw std::runtime_error("Status unavailable; wait for fresh telemetry before commanding motion or changing settings");
    if (!priority)
      last_error_.clear();
    if ((action == "settings" || action == "soft_limits" || action == "probe_settings") &&
        !j.contains("expected_revision"))
      j["expected_revision"] = status_.value("revision", 0ull);
    const auto id = client_.command(std::move(j), priority);
    if (action=="reset" || action=="connect" || action=="disconnect" || action=="prepare" ||
        action=="run" || action=="mdi" || action=="jog" || action=="go_zero" || action=="probe" ||
        action=="toolchange_park" || action=="toolchange_return_xy" || action=="toolchange_return_z")
      fusion_pending_commands_.insert(id);
    return id;
  } catch (const std::exception &e) {
    log(QString::fromUtf8(e.what()), true);
    return 0;
  }
}
void Console::receive(const QByteArray &packet) {
  try {
    auto j = Json::parse(packet.toStdString());
    if(companion_ && j.value("kind",std::string{})=="result")companion_->result(j);
    if (j.at("kind") == "telemetry") {
      telemetry_age_.restart();
      if (telemetry_stale_) {
        telemetry_notice_.clear();
        banner_->setText(!last_error_.isEmpty() ? last_error_ : event_history_.empty() ? QString{} :
            QString::fromStdString(event_history_.back().value("message",std::string{})));
      }
      telemetry_stale_=false;
      update_state(j.at("body"));
    } else {
      auto b = j.at("body");
      auto a = b.value("action", std::string{});
      // The probe dialog owns its bounded polling replies and error display.
      if (a == "probe_input")
        return;
      auto st = b.value("status", std::string{});
      if (st!="Accepted" && fusion_pending_commands_.erase(j.value("command",0ull)))
        fusion_after_revision_=std::max(fusion_after_revision_,
            b.value("session",Json::object()).value("snapshot_revision",0ull)+1);
      if (a == "resume" && st != "Accepted")
        resume_pending_ = false;
      if (a == "resume" && (st == "Applied" || st == "Accepted") && pause_marked_line_) {
        pause_done_line_ = pause_marked_line_;
        pause_done_operation_ = displayed_operation_;
      }
      if(a=="pause" && j.value("command",0ull)==spindle_pause_command_ &&
         (st=="Rejected" || st=="Indeterminate")) {
        spindle_stop_after_pause_=false;
        spindle_pause_command_=0;
      }
      if (a == "spindle" && st != "Accepted" && j.value("command",0ull)==spindle_pending_) {
        if(st!="Applied" || status_.value("spindle_rpm",0.)>0) spindle_pending_=0;
        ready_buttons();
      }
      if(a=="spindle_off" && st=="Applied") spindle_pending_=0;
      auto message = QString::fromStdString(b.value("message", std::string{}));
      if (a == "run" && st == "Applied" && message == "Complete" &&
          displayed_operation_ && j.value("command", 0ull) == displayed_operation_) {
        display_complete_ = true;
        if(status_.value("operation",0ull)==displayed_operation_)
          update_state(status_);
      }
      if (work_undo_ && work_undo_->pending.contains(j.value("command", 0ull)) && st != "Accepted") {
        // Only the zero's own Applied commands arm its Undo; a refused one cancels it.
        if (st == "Applied")
          work_undo_->pending.erase(j.value("command", 0ull));
        else {
          work_undo_.reset();
          undo_work_->setVisible(false);
        }
      }
      if (auto_connect_command_ && j.value("command", 0ull) == auto_connect_command_ &&
          st != "Accepted") {
        // An automatic connect that fails is one plain line, never an error or a window.
        auto_connect_command_ = 0;
        if (st != "Applied") {
          auto_connect_refusal_ = message.toStdString();
          log("Auto-connect: " + message + ". Use the Connection button (top right) to connect.");
        }
        else if (!message.isEmpty())
          log(message);
      } else if (a != "jog_intent" && a != "feed" && !message.isEmpty())
        log(message, st == "Rejected" || st == "Indeterminate");
      if (a == "discover" && st == "Applied") {
        devices_->clear();
        for (auto &d : b.at("details").at("devices")) {
          devices_->addItem(QString("%1 · %2")
                                .arg(d.at("serial").get<unsigned>())
                                .arg(QString::fromStdString(d.at("ip").get<std::string>())),
                            QString::fromStdString(d.dump()));
        }
      }
      // The open configuration window owns its read/apply receipts. A late
      // response must never open a new editor or overwrite another draft.
      if ((a == "prepare" || a == "reset") && st == "Rejected") {
        if (message.startsWith("Controller axis slots changed:") ||
            message.startsWith("Controller settings need review:")) {
          // Another program (Mach3's PoKeys plugin) can rewrite the controller. Offer to put
          // the approved values back; reviewing and accepting the new ones stays available.
          const bool can_restore = message.startsWith("Controller settings need review:") &&
                                   config_.hardware.contains("approval_snapshot");
          QMessageBox box(QMessageBox::Question, "Review controller settings",
                          message +
                              (can_restore
                                   ? "\n\nRestore approved settings puts back the values this "
                                     "app last approved, for example after another program such "
                                     "as Mach3 changed them. You see every change before "
                                     "anything is written.\n\nReview current settings opens "
                                     "Controller mapping so you can check and accept the "
                                     "controller's values instead.\n\nNeither enables motion."
                                   : "\n\nOpen the current settings for review? This does not "
                                     "enable motion."),
                          QMessageBox::NoButton, this);
          box.setObjectName("controllerReviewPrompt");
          QPushButton *restore = nullptr;
          if (can_restore) {
            restore = box.addButton("Restore approved settings", QMessageBox::AcceptRole);
            restore->setObjectName("restoreApprovedSettings");
          }
          auto *review = box.addButton(can_restore ? "Review current settings" : "Review settings",
                                       QMessageBox::ActionRole);
          review->setObjectName("reviewCurrentSettings");
          box.addButton(QMessageBox::Cancel);
          box.setDefaultButton(restore ? restore : review);
          box.exec();
          if (restore && box.clickedButton() == restore)
            restore_controller_settings();
          else if (box.clickedButton() == review)
            controller_review();
        }
      }
      if (a == "jog" && st != "Accepted" && j.value("command", 0ull) == keyboard_step_command_) {
        keyboard_step_command_ = 0;
        if (st != "Applied") release_jog();
        else restart_jog_if_ready();
      }
      if (a == "jog" && st != "Accepted" && j.value("command", 0ull) == jog_command_) {
        jog_command_ = 0;
        if (st != "Applied" || message != "Jog stopped" || !jog_restart_pending_)
          release_jog();
        restart_jog_if_ready();
      }
      ready_buttons();
    }
  } catch (const std::exception &e) {
    log(QString::fromUtf8(e.what()), true);
  }
}
void Console::mark_telemetry_stale(const QString &message) {
  telemetry_stale_=true;
  banner_->show();
  telemetry_notice_=message;
  spindle_stop_after_pause_=false;
  spindle_pause_command_=0;
  path_->position_stale();
  release_jog();
  for (auto *readouts : {&work_, &machine_})
    for (auto *readout : *readouts) {
      readout->setText(QString::fromUtf8("—"));
      readout->setToolTip("Position unavailable until fresh status arrives");
    }
  connection_label_->setText(status_.value("connected",false) ? "Status unavailable" : "Motion service connection lost");
  banner_->setText(message);
  banner_->setProperty("state","error");
  banner_->style()->unpolish(banner_);banner_->style()->polish(banner_);
  ready_buttons();
}
void Console::update_state(const Json &s) {
  const auto previousMessage = status_.value("message",std::string{});
  status_ = s;
  // 1.12.0: once the service is ready, connect to the last controller one time. Connect only:
  // outputs stay disabled and Reset stays the operator's step. Never retried.
  if (!auto_connect_done_ && s.contains("phase")) {
    auto_connect_done_ = true;
    if (options_.auto_connect && !s.value("connected", false) &&
        auto_connect_preferences_.contains("provider")) {
      const auto provider = auto_connect_preferences_.value("provider", std::string{});
      Json device = Json::object();
      if (provider == "pokeys" && auto_connect_preferences_.contains("serial"))
        device["serial"] = auto_connect_preferences_.at("serial");
      log("Auto-connect: connecting to the last controller");
      auto_connect_command_ =
          send({{"action", "connect"}, {"provider", provider}, {"device", device}});
    }
  }
  if(s.value("spindle_rpm",0.)>0 || !s.value("connected",false)) spindle_pending_=0;
  if(spindle_stop_after_pause_ && !telemetry_stale_) {
    const auto phase=s.value("phase",std::string{});
    if(!s.value("connected",false) || s.value("operation",0ull)!=spindle_stop_operation_ ||
       phase=="Fault" || phase=="Stopped") spindle_stop_after_pause_=false;
    else if(phase=="Paused" || phase=="Ready") {
      spindle_stop_after_pause_=false;
      send({{"action","spindle_off"}},true);
    }
  }
  // Configuration is normally unchanged across hundreds of position samples.
  // Keep parsing/validation off that hot path without weakening change detection.
  if (rendered_config_ != s.at("config")) {
    config_ = MachineConfig::from_json(s.at("config"));
    rendered_config_ = s.at("config");
  }
  refresh_work_undo();
  const auto pins = s.value("pin_holes",Json::object());
  const auto pinToken = pins.dump();
  if (pinToken != pin_status_seen_) {
    pin_status_seen_ = pinToken;
    if (!selected_pin_id_.empty() && pins.value("id",std::string{}) == selected_pin_id_ &&
        pins.value("revision",0ull) != pin_record_.value("revision",0ull))
      select_pin_pattern(selected_pin_id_);
  }
  update_pin_notice();
  const bool connected = s.value("connected", false) && !telemetry_stale_;
  for (int i = 0; i < 3; ++i) {
    work_[i]->setText(connected ? QString::number(s.at("work").at(i).get<double>(), 'f', 3) : "—");
    machine_[i]->setText(connected ? QString::number(s.at("machine").at(i).get<double>(), 'f', 3)
                                   : "—");
    for (auto *readout : {work_[i], machine_[i]}) {
      QFont numeric("Bahnschrift");
      // Cockpit: machine numbers start a step smaller than work numbers (18 / 22 px).
      int pixels = readout == machine_[i] ? 18 : 22;
      numeric.setPixelSize(pixels);
      while (pixels > 8 && QFontMetrics(numeric).horizontalAdvance(readout->text()) > readout->width() - 22)
        numeric.setPixelSize(--pixels);
      if (readout->property("numericPixels").toInt() != pixels) {
        readout->setProperty("numericPixels",pixels);
        readout->setStyleSheet(QString("font-size: %1px;").arg(pixels));
      }
      readout->setToolTip(readout->accessibleName() + ": " + readout->text() + " mm");
    }
  }
  path_->machine_travel(config_.minimum,config_.maximum,
    connected&&s.value("reference_trust",0)==1,config_.soft_limits_enabled);
  path_->position(s.at("machine").get<Vec3>(), connected);
  fixture_->blockSignals(true);
  fixture_->setCurrentText(QString::fromStdString(config_.active_fixture));
  fixture_->blockSignals(false);
  air_->setChecked(s.value("air_run", true));
  soft_->setChecked(config_.soft_limits_enabled);
  jog_feed_->setMaximum(*std::max_element(config_.max_feed.begin(), config_.max_feed.end()));
  spindle_rpm_->setMaximum(config_.spindle_setup.value("spindle_max_rpm", 18000.));
  feed_label_->setText(QString::number(s.value("feed_effective", 0.), 'f', 0) + " mm/min");
  program_feed_->setText("Program F " + QString::number(s.value("feed_programmed", 0.), 'f', 0) +
                         " · " + QString::number(s.value("feed_override", 100.), 'f', 0) + "%");
  spindle_label_->setText(QString::number(s.value("spindle_rpm", 0.), 'f', 0) + " rpm");
  const auto submitted_line = s.value("line", 0u);
  const auto phase = s.value("phase", std::string{});
  const auto timing = s.value("run_timing",Json::object());
  timing_label_->setText(QString("Elapsed %1 · Remaining %2 · Total %3%4%5")
    .arg(clock_text(timing.value("elapsed_seconds",Json(0))))
    .arg(clock_text(timing.value("remaining_seconds",Json())))
    .arg(clock_text(timing.value("total_seconds",Json())))
    .arg(timing.value("estimate",false) ? " est." : "")
    .arg(timing.value("paused",false) ? " · paused" : ""));
  const auto recovery = s.value("recovery_status",Json::object());
  if (recovery.is_object() && recovery.value("available",false) && recovery_progress_.empty()) {
    const auto text = progress_text(recovery.value("progress",recovery));
    if (recovery_label_->toPlainText() != text) recovery_label_->setPlainText(text);
  }
  const bool our_program =
      displayed_operation_ && displayed_operation_ == s.value("operation", 0ull);
  unsigned display_line = our_program ? submitted_line : 0u;
  if (our_program && !jog_command_) {
    // A newly reserved operation can briefly carry the previous run's Ready /
    // Complete telemetry. Only its matching terminal command receipt (receive)
    // may latch completion; a status message alone is not completion evidence.
    // M2/M30 and trailing modal/OFF blocks need not emit a motion frame.
    // Once completion is verified, follow the confirmed terminal source line,
    // while preserving the service's distinct last-submitted-motion evidence.
    if (display_complete_)
      display_line = s.value("progress", Json::object()).value("confirmed_complete_line", submitted_line);
    code_->submitted_line(int(display_line));
    if (display_line != followed_line_) {
      followed_line_ = display_line;
      follow_line(display_line);
    }
    const int progress =
        display_complete_
            ? 1000
            : std::clamp(int(1000ull * submitted_line / std::max(1, code_->rowCount())), 0, 999);
    progress_->setValue(progress);
    progress_label_->setText(QString("Line %1 / %2 · %3%")
                                 .arg(QLocale::c().toString(display_line))
                                 .arg(QLocale::c().toString(code_->rowCount()))
                                 .arg(progress / 10., 0, 'f', 0));
  }
  const bool completed_program = our_program && !jog_command_ && display_complete_;
  // 1.14: the status band already says "not connected"; the Program panel stays quiet then.
  phase_label_->setText(phase == "Disconnected" && !display_line ? QString{} :
                        (completed_program && phase == "Ready" ? QString("Complete")
                              : QString::fromStdString(phase)) +
                        (display_line ? QString(" · L%1").arg(display_line) : QString{}));
  phase_label_->setToolTip(
      completed_program ? "Program end confirmed after the motion buffer drained and controller counts matched"
                        : "Last source line submitted to the controller; this is not a measured cutter position");
  connect_->setText(s.value("connected", false) ? "Disconnect" : "Connect");
  connect_action_->setText(connect_->text());
  connection_label_->setText(
      s.value("connected", false)
          ? (s.value("physical", false)
                 ? QString("PoKeys %1 · connected").arg(config_.device_serial)
                 : QString("Simulation · connected"))
          : QString("Not connected"));
  fit_connection_chip(connection_label_);
  confirm_home_->setVisible(connected && s.value("reference_trust", 0) == 2);
  reference_label_->setVisible(true);
  confirm_home_->setToolTip(QString::fromStdString(s.value("reference_reason", std::string{})));
  {
    const auto notice = reference_notice(
        connected ? s.value("reference_trust", 0) : -1, s.value("reference_review_ack", false),
        s.value("reference_restore", Json::object()).value("position_kept", false),
        QString::fromStdString(s.value("reference_reason", std::string{})));
    reference_label_->setText(notice.text);
    reference_label_->setToolTip(notice.tooltip);
    const auto state = QString(notice.warning ? "warning" : "normal");
    if (reference_label_->property("state").toString() != state) {
      reference_label_->setProperty("state", state);
      reference_label_->style()->unpolish(reference_label_);
      reference_label_->style()->polish(reference_label_);
    }
  }
  auto message = s.value("message", std::string{});
  // The refusal of an automatic connect is already one plain "Auto-connect:" line.
  if (!message.empty() && message != previousMessage && message != auto_connect_refusal_)
    log(QString::fromStdString(message),phase=="Fault");
  if (message.empty())
    message = s.value("phase", std::string{});
  const bool pokeys = connected ? s.value("physical", false) : mode_->currentIndex() == 1;
  auto banner = (pokeys ? "PoKeys · " : "Simulation · ") + QString::fromStdString(message);
  QString bufferState = "idle", bufferText = "Buffer · idle";
  if ((phase == "Running" || phase == "Pausing" || phase == "Finishing") && s.contains("buffer")) {
    const auto &buffer = s.at("buffer");
    const auto horizon = buffer.value("estimated_horizon_us", 0ull) / 1000;
    const auto age = buffer.value("sample_age_us", 0ll);
    const bool stale = age > 250000;
    bufferState = stale ? "warning" : horizon >= 60 ? "ready" : horizon > 20 ? "warning" : "low";
    bufferText = stale ? "Buffer · awaiting update" : QString("Buffer ~%1 ms").arg(horizon);
  }
  buffer_label_->setText(bufferText);
  if (buffer_label_->property("state").toString() != bufferState) {
    buffer_label_->setProperty("state", bufferState);
    buffer_label_->style()->unpolish(buffer_label_);
    buffer_label_->style()->polish(buffer_label_);
  }
  // Keep the newest command/result in the strip; telemetry supplies the initial state.
  if (event_history_.empty()) banner_->setText(last_error_.isEmpty() ? banner : last_error_);
  // 1.14: before anything has happened, "Simulation · Disconnected" only repeats the state
  // chip; the cycle notice next to it already says what to do. Messages and errors still show.
  banner_->setVisible(connected || telemetry_stale_ || !event_history_.empty() || !last_error_.isEmpty());
  const QString banner_state = last_error_.isEmpty() ? "normal" : "error";
  if (banner_->property("state").toString() != banner_state) {
    banner_->setProperty("state", banner_state);
    banner_->style()->unpolish(banner_);
    banner_->style()->polish(banner_);
  }
  {
    // A program stop (M0) pauses the job by design. Show it where the operator is looking:
    // mark and scroll to the waiting M0 line and flash Cycle Start. No window.
    const bool ours = displayed_operation_ && displayed_operation_ == s.value("operation", 0ull);
    const bool programPause = ours && s.value("phase", std::string{}) == "Paused" &&
                              s.value("message", std::string{}).rfind("Program pause", 0) == 0;
    if (!programPause && pause_marked_line_) { // That stop is behind us once the job continues.
      pause_done_line_ = pause_marked_line_;
      pause_done_operation_ = displayed_operation_;
    }
    int stopLine = 0;
    if (programPause) {
      const int last = int(s.value("line", 0u));
      const int done = pause_done_operation_ == displayed_operation_ ? pause_done_line_ : 0;
      const int first = std::max({last > 0 ? last - 1 : 0, int(run_from_line_) - 1, done});
      if (pause_scan_operation_ != displayed_operation_ || pause_scan_first_ != first ||
          pause_scan_rows_ != code_->rowCount()) {
        pause_scan_operation_ = displayed_operation_;
        pause_scan_first_ = first;
        pause_scan_rows_ = code_->rowCount();
        pause_scan_line_ = program_stop_line(first);
      }
      stopLine = pause_scan_line_;
    }
    code_->paused_line(stopLine);
    if (stopLine && stopLine != pause_marked_line_) {
      // No selection on top of it: the waiting line shows in its own colour.
      following_selection_ = true;
      editor_->setCurrentIndex(QModelIndex());
      editor_->clearSelection();
      editor_->scrollTo(code_->index(stopLine - 1, 0), QAbstractItemView::PositionAtCenter);
      following_selection_ = false;
    }
    pause_marked_line_ = stopLine;
    start_waiting_ = s.value("phase", std::string{}) == "Paused";
    if (!start_waiting_)
      resume_pending_ = false;
    update_start_attention();
  }
  if (plan_ && s.value("revision", 0ull) != preview_revision_)
    invalidate("Coordinates or settings changed; regenerate toolpath");
  ready_buttons();
  restart_jog_if_ready();
  if (auto_preview_pending_ && !loading_ && !generating_ && !source_.empty())
    generate();
}
bool Console::jogging_now() const {
  if (jog_command_ || keyboard_step_command_)
    return true;
  const auto phase = status_.value("phase", std::string{});
  return status_.value("operation_kind", std::string{}) == "jog" &&
         (phase == "Planning" || phase == "Running" || phase == "Pausing" || phase == "Finishing");
}
void Console::ready_buttons() {
  auto caps = Capabilities::from_json(status_.value("capabilities", Json::object()));
  auto can = [&](std::string_view action) { return capability_blocker(caps, action).empty(); };
  const bool control_link = status_.value("connected", false);
  bool connected = control_link && !telemetry_stale_, armed = connected && status_.value("armed", false);
  auto phase = status_.value("phase", std::string{});
  bool active = jog_command_ != 0 || keyboard_step_command_ != 0 || phase == "Running" || phase == "Pausing" ||
                phase == "Finishing" || phase == "Planning" || phase == "Paused";
  discover_->setEnabled(!connected && !options_.simulation_only);
  mode_->setEnabled(!connected && !options_.simulation_only);
  connect_->setEnabled(!active);
  connect_action_->setEnabled(!active);
  devices_->setEnabled(!connected && !active && !options_.simulation_only);
  reset_->setEnabled(control_link && (!telemetry_stale_ || status_.value("armed",false)));
  update_reset_light();
  keyboard_->setEnabled(armed && (!active || jog_command_ != 0) && can("jog"));
  if (!armed)
    keyboard_->setChecked(false);
  const bool spindleOn = status_.value("spindle_rpm",0.) > 0;
  const bool spindleStoppingAvailable = spindleOn || spindle_pending_;
  spindle_toggle_->setChecked(spindleStoppingAvailable);
  spindle_toggle_->setText(spindle_stop_after_pause_ ? "Pausing cycle" : spindle_pending_ ? "Starting · stop" : spindleOn ? "Spindle stop" : "Spindle start");
  spindle_toggle_->setEnabled(connected && !spindle_stop_after_pause_ && (spindleStoppingAvailable ||
    (armed && !active && can("spindle") && !status_.value("air_run",true))));
  spindle_toggle_->setToolTip("Commanded spindle state, not measured rotation. During a cycle, pause is confirmed before spindle OFF.");
  spindle_apply_->setEnabled(connected && armed && !active && spindleOn && !spindle_pending_ &&
    can("spindle") && !status_.value("air_run",true));
  keyboard_mode_->setEnabled(!active);
  keyboard_continuous_->setEnabled(!active);
  keyboard_step_->setEnabled(!active);
  if (const auto &keys = keyboard_input_.bindings().keys; keys != shortcut_hint_keys_) {
    // Only when the operator's key mapping changes, not on every status update.
    shortcut_hint_keys_ = keys;
    auto shortcut = [&](KeyAction a) { return QKeySequence(keys[static_cast<unsigned>(a)]).toString(); };
    keyboard_continuous_->setToolTip(QString("Hold a direction key to move, release to stop. Shortcut: %1").arg(shortcut(KeyAction::ModeContinuous)));
    keyboard_step_->setToolTip(QString("One selected step per key press. Shortcut: %1").arg(shortcut(KeyAction::ModeStep)));
    keyboard_->setToolTip(QString("Hold arrows or Page Up/Down to jog. Release to decelerate and stop; Esc aborts. "
                                  "On / off shortcut: %1").arg(shortcut(KeyAction::KeyboardJog)));
  }
  keyboard_hint_->setText(keyboard_->isChecked() ? text_focus()
                                                       ? "Editing · finish entry to jog"
                                                       : keyboard_mode_->currentIndex()==1 ? "Step per press · 1–4 presets" : "Hold to jog · Ctrl: one step"
                                                 : "Arrows X/Y · PgUp/PgDn Z");
  // A jog runs as an operation too. Before, every jog greyed Cycle Start and lit Cycle Pause, so
  // both flickered on and off while jogging. Pause is not offered for a jog, and Cycle Start keeps
  // its look until the jog has finished (run() waits for that).
  const bool jogging = jogging_now();
  if (!jogging)
    pause_->setEnabled(control_link && phase == "Running" && can("pause"));
  air_->setEnabled(!active);
  soft_->setEnabled(connected && !active);
  soft_->setToolTip(active ? "Finish or stop the cycle before changing Soft limits"
                           : "Protect the saved machine travel ranges; can be changed while idle");
  fixture_->setEnabled(connected && !active);
  override_->setEnabled(connected && can("feed"));
  stop_->setEnabled(control_link);
  persistent_stop_->setEnabled(control_link);
  generate_->setEnabled(!source_.empty() && !active && !loading_ && !generating_);
  path_->set_file_open(!source_.empty());
  auto reason = status_.value("run_blocker", std::string("Motion service starting"));
  if (reason.empty() && !can("run"))
    reason = capability_blocker(caps, "run");
  if (generating_)
    reason = "Generating toolpath…";
  else if (loading_)
    reason = "Loading G-code…";
  else if (!plan_ && reason.empty())
    reason = preview_notice_.isEmpty() ? "Generate a toolpath before starting"
                                       : preview_notice_.toStdString();
  if (reason.empty() && !loaded_pin_id_.empty()) {
    if(pin_loading_) reason="Loading saved pin-hole history…";
    else if(selected_pin_id_!=loaded_pin_id_ || pin_record_.empty())
      reason="Pin-hole program loaded: select its pattern in Pin holes, or load another G-code file";
  }
  const bool outside_travel=plan_&&!plan_->limit_violations.empty();
  if (reason.empty() && config_.soft_limits_enabled && outside_travel)
    reason = plan_->limit_violations.front();
  const bool travel_warning=!active&&reason.empty()&&outside_travel&&!config_.soft_limits_enabled;
  // The loaded toolpath no longer starts where the machine stands (jog or Go-to-zero after
  // Generate). Cycle Start will not run it; say so before the operator presses.
  const bool stale_start = plan_ && !active && reason.empty() && from_line_->value() <= 1 &&
                           !source_start_ && !plan_start_is_current();
  if (!jogging)
    start_->setEnabled(connected && ((!active && reason.empty() && plan_ && can("run")) ||
                       (phase == "Paused" && can("resume"))));
  for (auto *b : findChildren<QPushButton *>()) {
    auto property = b->property("capability");
    if (!property.isValid())
      continue;
    auto action = property.toString().toStdString();
    auto why = capability_blocker(caps, action);
    bool available = why.empty() && connected && !active;
    if (action == "jog")
      available = why.empty() && armed && (!active || jog_command_ != 0);
    if (action == "spindle")
      available = available && armed && !status_.value("air_run", true);
    if (action == "restart")
      available = available && bool(plan_);
    b->setEnabled(available);
    b->setToolTip(QString::fromStdString(why));
  }
  for (auto *widget : findChildren<QWidget *>())
    if (widget->property("idleOnly").toBool()) {
      // "needs" marks keys that cannot work without a controller or enabled motion.
      const auto needs = widget->property("needs").toString();
      widget->setEnabled(!active && (needs.isEmpty() || (needs == "armed" ? armed : connected)));
    }
  if (auto *retained = findChild<QAction *>("confirmRetainedPosition"))
    retained->setEnabled(status_.value("reference_restore", Json::object()).value("can_confirm_retained_position", false));
  for (auto *action : findChildren<QAction *>()) {
    if (action->property("idleOnly").toBool())
      action->setEnabled(!active);
    if (action->property("capability").isValid())
      action->setEnabled(connected && !active &&
                         can(action->property("capability").toString().toStdString()));
  }
  // 1.14: not connected is an ordinary state, not an error: one plain line saying what to do.
  // Only the service's own "not connected" reason; start-up, loading and generating keep theirs.
  const bool not_connected_notice = !telemetry_stale_ && !active &&
                                    reason == "Connect a controller or select Simulation";
  if (telemetry_stale_)
    blocker_->setText("Status unavailable · motion commands blocked · use Stop if needed");
  else if (not_connected_notice)
    blocker_->setText("Connect a controller or choose Simulation · Connection button, top right");
  else if (phase == "Paused")
    blocker_->setText("Paused · Cycle Start resumes the held program");
  else if (active)
    blocker_->setText(phase == "Running"
                          ? "Cycle running · Pause holds · Stop ends and disables motion"
                          : QString::fromStdString(phase));
  else if (!reason.empty())
    blocker_->setText(QString::fromStdString(reason));
  else if(travel_warning)
    blocker_->setText("Outside configured travel · Soft limits OFF · "+
                      QString::fromStdString(plan_->limit_violations.front()));
  else if (display_complete_ && displayed_operation_ &&
           displayed_operation_ == status_.value("operation", 0ull))
    blocker_->setText("Complete · program finished");
  else if (stale_start)
    blocker_->setText("Machine moved since the toolpath was generated · press Generate toolpath before Cycle Start");
  else
    blocker_->setText("Ready · " + QString::number(plan_ ? plan_->duration() : 0., 'f', 1) +
                      " s planned at 100%");
  const QString notice_state = telemetry_stale_ ? "blocked" : not_connected_notice ? "info" : travel_warning || stale_start ? "warning" : active || reason.empty() ? "ready" : "blocked";
  if (blocker_->property("state").toString() != notice_state) {
    blocker_->setProperty("state", notice_state);
    blocker_->style()->unpolish(blocker_);
    blocker_->style()->polish(blocker_);
  }
  // Machine state chip: one word, one colour, always the first thing on the strip.
  QString chip_text, chip_state;
  if (telemetry_stale_) { chip_text = control_link ? "STATUS LOST" : "SERVICE LOST"; chip_state = "fault"; }
  else if (!connected) { chip_text = "DISCONNECTED"; chip_state = "off"; }
  else if (phase == "Fault") { chip_text = "FAULT"; chip_state = "fault"; }
  else if (phase == "Paused" || phase == "Pausing") { chip_text = QString::fromStdString(phase).toUpper(); chip_state = "running"; }
  else if (phase == "Running" || phase == "Finishing" || phase == "Planning") { chip_text = QString::fromStdString(phase).toUpper(); chip_state = "running"; }
  else if (!armed) { chip_text = "DISABLED"; chip_state = "off"; }
  else if (jog_command_ || keyboard_step_command_) { chip_text = "JOGGING"; chip_state = "running"; }
  else { chip_text = "READY"; chip_state = "ready"; }
  state_chip_->setText(chip_text);
  if (state_chip_->property("state").toString() != chip_state) {
    state_chip_->setProperty("state", chip_state);
    state_chip_->style()->unpolish(state_chip_);
    state_chip_->style()->polish(state_chip_);
  }
  const QString dot_state = telemetry_stale_ ? "fault" : !control_link ? "off"
                            : status_.value("physical", false) ? "on" : "sim";
  if (connection_dot_->property("state").toString() != dot_state) {
    connection_dot_->setProperty("state", dot_state);
    connection_dot_->style()->unpolish(connection_dot_);
    connection_dot_->style()->polish(connection_dot_);
  }
  if (telemetry_stale_) {
    connection_label_->setText(control_link ? "Status unavailable" : "Motion service connection lost");
    fit_connection_chip(connection_label_);
    banner_->setText(telemetry_notice_);
    if (banner_->property("state").toString()!="error") {
      banner_->setProperty("state","error");
      banner_->style()->unpolish(banner_);banner_->style()->polish(banner_);
    }
  }
}
void Console::invalidate(const QString &message) {
  auto_preview_pending_ = false;
  preview_notice_ = message;
  if (cancel_preview_)
    *cancel_preview_ = true;
  ++preview_generation_;
  generating_ = false;
  loading_ = false;
  path_->set_generating(false);
  plan_.reset();
  path_->set({});
  displayed_operation_ = followed_line_ = 0;
  display_complete_ = false;
  progress_->setValue(0);
  progress_label_->setText(QString("Line 0 / %1 · 0%").arg(QLocale::c().toString(code_->rowCount())));
  blocker_->setText(message);
  ready_buttons();
}
void Console::load_file(const QString &name, const std::string &project_operation,
                         std::uint64_t reviewed_project_revision,
                         const std::string &reviewed_operation_fingerprint,
                         std::optional<Vec3> original_start, const std::string &pin_pattern,
                         const QString &expected_sha256) {
  auto phase = status_.value("phase", std::string{});
  if (phase == "Running" || phase == "Pausing" || phase == "Paused" || phase == "Finishing" ||
      phase == "Planning") {
    log("Stop the active cycle before loading another file", true);
    return;
  }
  QString verified_hash=expected_sha256, fusion_title;
  const auto inbox=QDir(QString::fromStdWString(options_.data.wstring())).filePath("fusion-inbox");
  if (QDir::cleanPath(QFileInfo(name).absolutePath()).startsWith(QDir::cleanPath(inbox)+"/",Qt::CaseInsensitive)) {
    try {
      const auto job=fusion::read_job(QString::fromStdWString(options_.data.wstring()),QFileInfo(name).dir().dirName());
      if(QFileInfo(name).canonicalFilePath()!=QFileInfo(job.file).canonicalFilePath())
        throw std::runtime_error("Fusion source does not match its saved manifest");
      verified_hash=job.hash;fusion_title=job.document+" · "+job.program;
    }catch(const std::exception&e){log(QString::fromUtf8(e.what()),true);return;}
  }
  source_start_.reset();
  loaded_pin_id_ = pin_pattern;
  recovery_line_.reset();
  recovery_progress_ = Json::object();
  source_.clear();
  project_operation_id_.clear();
  last_error_.clear();
  invalidate("Loading G-code…");
  loading_ = true;
  path_->set_generating(true,"Loading G-code…");
  ready_buttons();
  auto gen = preview_generation_;
  const auto bound_project=project_operation.empty()?std::filesystem::path{}:project_file_;
  auto *w = new QFutureWatcher<LoadResult>(this);
  connect(w, &QFutureWatcher<LoadResult>::finished, this, [this, w, gen, project_operation, bound_project,
        reviewed_project_revision, reviewed_operation_fingerprint, original_start, pin_pattern, fusion_title] {
    auto r = w->result();
    w->deleteLater();
    if (gen != preview_generation_)
      return;
    loading_ = false;
    if (!r.error.empty()) {
      path_->set_generating(false);
      preview_notice_ = QString::fromStdString(r.error);
      log(QString::fromStdString(r.error), true);
      ready_buttons();
      return;
    }
    source_ = std::move(r.source);
    source_start_ = original_start;
    filename_ = r.filename;
    project_operation_id_ = project_operation;
    loaded_project_file_ = bound_project;
    loaded_project_revision_ = reviewed_project_revision;
    loaded_operation_fingerprint_ = reviewed_operation_fingerprint;
    code_->set(std::move(r.lines));
    from_line_->setValue(recovery_line_.value_or(1));
    recovery_line_.reset();
    const bool generated_surface = source_.find(surfacing::marker) != std::string::npos;
    file_label_->setText(generated_surface ? QStringLiteral("Stock surfacing") :
      pin_pattern.empty() ? QFileInfo(filename_).fileName() :
      QString::fromStdString(pin_record_.value("name",std::string("Saved pattern")))+" · pin holes");
    if(!fusion_title.isEmpty())file_label_->setText(fusion_title+" · "+QFileInfo(filename_).fileName());
    file_label_->setToolTip(filename_);
    if(pin_pattern.empty() && !generated_surface) {
      last_folder_ = QFileInfo(filename_).absolutePath();
      recent_.removeAll(filename_);
      recent_.prepend(filename_);
      while (recent_.size() > 12) recent_.removeLast();
      save_history();
    }
    log("Loaded " + filename_);
    preview_notice_ = "Generating the loaded G-code toolpath";
    auto_preview_pending_ = true;
    ready_buttons();
    if (status_.contains("config")) generate();
  });
  w->setFuture(QtConcurrent::run([name, expected_sha256=verified_hash] {
    LoadResult r;
    r.filename = name;
    QFile file(name);
    if (!file.open(QIODevice::ReadOnly) || file.size() > 32 * 1024 * 1024) {
      r.error = "Cannot read G-code or file exceeds 32 MiB";
      return r;
    }
    auto data = file.readAll();
    if (file.error()!=QFileDevice::NoError || (!expected_sha256.isEmpty() &&
        QCryptographicHash::hash(data,QCryptographicHash::Sha256).toHex()!=expected_sha256.toLatin1())) {
      r.error = "Fusion file changed or could not be fully read. Send it again from Fusion.";
      return r;
    }
    r.source = data.toStdString();
    r.lines = QString::fromUtf8(data).split('\n');
    return r;
  }));
}
void Console::generate() {
  if (source_.empty() || loading_ || generating_)
    return;
  generating_ = true;
  path_->set_generating(true,"Generating toolpath…");
  last_error_.clear();
  if (cancel_preview_)
    *cancel_preview_ = true;
  auto cancel = cancel_preview_ = std::make_shared<std::atomic<bool>>(false);
  auto gen = ++preview_generation_;
  auto config = config_;
  auto initial = source_start_.value_or(status_.value("machine", Vec3{}));
  auto source = source_;
  auto staging = options_.data / "staged";
  const auto surface_data = options_.data;
  const auto surface_binding = surfacing::run_binding(config, status_.value("physical",false),status_.value("reference",Vec3{}));
  auto revision = status_.value("revision", 0ull);
  planner::PlanOptions opts;
  opts.engine_path = options_.engine;
  opts.cache_directory = options_.data / "preview";
  opts.enforce_limits = false;
  opts.allow_limit_preview = true;
  opts.cancelled = [cancel] { return cancel->load(); };
  auto *w = new QFutureWatcher<PreviewResult>(this);
  generate_->setEnabled(false);
  blocker_->setText("Generating toolpath…");
  ready_buttons();
  connect(w, &QFutureWatcher<PreviewResult>::finished, this, [this, w, gen, revision] {
    auto r = w->result();
    w->deleteLater();
    if (gen != preview_generation_)
      return;
    generating_ = false;
    path_->set_generating(false);
    if (!r.error.empty()) {
      auto_preview_pending_ = false;
      plan_.reset();
      preview_notice_ = QString::fromStdString(r.error);
      ready_buttons();
      log(QString::fromStdString(r.error), true);
      return;
    }
    if (revision != status_.value("revision", 0ull)) {
      const bool retry = auto_preview_pending_;
      invalidate("Coordinates or settings changed; regenerate toolpath");
      auto_preview_pending_ = retry;
      if (retry) QTimer::singleShot(0,this,&Console::generate);
      return;
    }
    auto_preview_pending_ = false;
    plan_ = std::move(r.plan);
    preview_notice_.clear();
    preview_revision_ = revision;
    path_->set(std::move(r.geometry));
    path_->fit_job();
    log("Toolpath ready · " + QString::number(plan_->frame_count) + " motion intervals");
    if (!plan_->ignored_codes.empty()) {
      QStringList notes;
      for (const auto &[name, count] : plan_->ignored_codes)
        notes << QString("%1 ×%2").arg(QString::fromStdString(name)).arg(count);
      log("Adjusted while loading (no effect on this machine): " + notes.join(", "));
    }
    ready_buttons();
  });
  w->setFuture(QtConcurrent::run([source, config, initial, opts, staging, surface_data, surface_binding] {
    PreviewResult r;
    try {
      if(source.find(surfacing::marker)!=std::string::npos) {
        const auto record=surfacing::load(surface_data,sha256(source));
        const auto reason=surfacing::binding_error(record.at("binding"),surface_binding);
        if(!reason.empty())throw std::runtime_error(reason);
      }
      r.plan = planner::plan(source, config, initial, config.get_work_offset(), opts);
      r.geometry = build_geometry(*r.plan);
      persistence::durable_bytes(staging / (r.plan->source_hash + ".nc"), source);
    } catch (const std::exception &e) {
      r.error = e.what();
    }
    return r;
  }));
}
void Console::run() {
  release_jog();
  if (jogging_now()) {
    // Cycle Start keeps its look during a jog; the cycle itself starts only once the jog stopped.
    log("Cycle not started: wait for the jog to stop, then press Cycle Start", true);
    return;
  }
  if (status_.value("phase", std::string{}) == "Paused") {
    resume_review();
    return;
  }
  if (!plan_) {
    log("Generate a toolpath first", true);
    return;
  }
  if (from_line_->value() <= 1 && !source_start_ && !plan_start_is_current()) {
    // A toolpath starts from where the machine stood when it was generated. After a jog
    // or a Go-to-zero it is out of date and the service refuses it. That refusal used to
    // be one line in the message bar and looked like nothing happened. The cycle still
    // does not start; the operator is told why, in a window, and what to press.
    log("Cycle not started: the machine moved after the toolpath was generated", true);
    QMessageBox box(QMessageBox::Warning, "Toolpath is out of date",
                    "The machine has moved since this toolpath was generated, so the cycle "
                    "was not started.\n\nPress Generate toolpath to update it for the "
                    "current position, then press Cycle Start again.",
                    QMessageBox::NoButton, this);
    box.setObjectName("staleToolpathWarning");
    auto *update = box.addButton("Generate toolpath", QMessageBox::AcceptRole);
    box.addButton(QMessageBox::Close);
    box.setDefaultButton(update);
    box.exec();
    if (box.clickedButton() == update)
      generate(); // Updates the preview only. Starting stays a separate Cycle Start.
    return;
  }
  const auto reviewedHash=plan_->source_hash;
  const auto reviewedRevision=preview_revision_;
  const int reviewedLine=from_line_->value();
  const bool reviewedAir=status_.value("air_run",true);
  QString approachText;
  std::optional<Vec3> approachFrom;
  if (reviewedLine > 1) {
    // A restart goes to its start point by itself; say how, in the one question asked.
    try {
      if (!status_.contains("machine"))
        throw std::runtime_error("The machine position is not known yet; wait for status, then try again");
      approachFrom = status_.at("machine").get<Vec3>();
      const auto point = programs::restart_point(*plan_, unsigned(reviewedLine), config_,
                                                 config_.get_work_offset());
      approachText = "\n" + QString::fromStdString(
                                 programs::restart_approach(*plan_, point, *approachFrom, config_,
                                                            reviewedAir)
                                     .description);
    } catch (const std::exception &e) {
      log(QString::fromUtf8(e.what()), true);
      return;
    }
  }
  if(QMessageBox::question(this,"Start cycle",
      QString("Run %1 from line %2?\n%3%4")
        .arg(file_label_->text()).arg(reviewedLine)
        .arg(reviewedAir ? "Air run is ON: spindle commands are inhibited."
                        : "Air run is OFF: this program may start the spindle.")
        .arg(approachText),
      QMessageBox::Yes|QMessageBox::Cancel,QMessageBox::Cancel)!=QMessageBox::Yes) return;
  if(!plan_ || plan_->source_hash!=reviewedHash || preview_revision_!=reviewedRevision ||
     from_line_->value()!=reviewedLine || status_.value("air_run",true)!=reviewedAir || !start_->isEnabled()) {
    log("Cycle setup changed; review Cycle Start again",true); return;
  }
  auto path = options_.data / "staged" / (plan_->source_hash + ".nc");
  follow_->setChecked(true);
  followed_line_ = 0;
  display_complete_ = false;
  progress_->setValue(0);
  Json command = {{"action", "run"},
                               {"path", path_to_utf8(path)},
                               {"source_hash", plan_->source_hash},
                               {"preview_start", plan_->start},
                               {"from_line", from_line_->value()},
                               {"original_start", plan_->source_start.value_or(plan_->start)},
                               {"config_signature", planner::config_signature(config_)}};
  if(!project_operation_id_.empty() && !loaded_project_file_.empty()) {
    command["project_path"] = path_to_utf8(loaded_project_file_);
    command["project_operation_id"] = project_operation_id_;
    command["project_revision"] = loaded_project_revision_;
    command["project_operation_fingerprint"] = loaded_operation_fingerprint_;
  }
  if (approachFrom)
    command["approach_from"] = *approachFrom;
  if(!bind_pin_run(command)) return;
  if (status_.value("reference_trust", 0) == 2 && !status_.value("reference_review_ack", false))
    log(QString("Warning: machine Home may have changed (%1). Check the machine position. "
                "The cycle starts anyway.")
            .arg(QString::fromStdString(status_.value("reference_reason", std::string("retained after an interruption")))));
  run_from_line_ = unsigned(std::max(1, from_line_->value()));
  pause_done_line_ = 0;
  displayed_operation_ = send(std::move(command));
}
bool Console::plan_start_is_current() const {
  if (!plan_)
    return false;
  const auto machine = status_.value("machine", Vec3{});
  for (int axis = 0; axis < 3; ++axis)
    if (std::abs(plan_->start[axis] - machine[axis]) > .51 / config_.steps_per_mm[axis])
      return false;
  return true;
}
void Console::resume_review() {
  release_jog();
  const auto operation = status_.value("operation",0ull);
  const auto spindle = status_.value("resume_spindle",Json::object());
  const bool air = spindle.value("air_run",status_.value("air_run",true));
  const bool required = spindle.value("spindle_required",false);
  if (air || !required) {
    // Nothing to decide: the spindle stays off (air run) or is off (an M0 stop, or a pause
    // before the spindle started). Cycle Start continues at once; the program's own spindle
    // commands still apply. A second press while the first is still unanswered is ignored;
    // the two-second limit only covers a lost answer.
    if (resume_pending_ && resume_sent_.elapsed() < 2000)
      return;
    resume_pending_ = true;
    resume_sent_.start();
    send({{"action","resume"},{"spindle_guard",air ? "air_run" : "program_off"}},true);
    return;
  }
  QDialog dialog(this);
  dialog.setObjectName("resumeSpindleDialog");
  dialog.setWindowTitle(air || required ? "Review spindle before resume" : "Program paused");
  dialog.setMinimumWidth(460);
  auto *box = new QVBoxLayout(&dialog);
  auto *detail = label(air ? "Air run is active. The spindle stays OFF while this held program resumes."
    : required ? QString("Expected spindle: %1 rpm · %2\nCommanded now: %3 rpm\nVerify the cutter and spindle before resuming the held path.")
      .arg(spindle.value("programmed_rpm",0.),0,'f',0)
      .arg(spindle.value("direction",1)<0 ? "counterclockwise" : "clockwise")
      .arg(spindle.value("commanded_rpm",0.),0,'f',0)
    : "The program is paused with the spindle off (an M0 stop, or Cycle Pause before the spindle "
      "started). Continue runs the rest of the program; its own spindle commands still apply.");
  detail->setWordWrap(true); box->addWidget(detail);
  QString guard;
  auto choice = [&](const QString &title,const char *name,const QString &value) {
    auto *b = button(title);
    b->setObjectName(name); b->setAutoDefault(false); b->setDefault(false);
    box->addWidget(b);
    connect(b,&QPushButton::clicked,&dialog,[&,value]{guard=value;dialog.accept();});
    return b;
  };
  if (air) choice("Resume air run — spindle OFF","resumeAirRun","air_run");
  else if (required) {
    auto *confirm = choice("Confirm running and resume","resumeConfirmRunning","confirm_running");
    confirm->setEnabled(spindle.value("commanded_rpm",0.)>0. && !spindle.value("interrupted",false));
    if (!confirm->isEnabled()) confirm->setToolTip("The application reports the spindle OFF or interrupted. Use Start spindle and resume.");
    choice("Start spindle and resume","resumeStartSpindle","start_spindle");
    box->addWidget(label("Start waits for the configured spindle spin-up time before resuming."));
  } else choice("Continue program","resumeProgramOff","program_off");
  auto *buttons = new QHBoxLayout;
  auto *cancel = button("Cancel"); cancel->setAutoDefault(false);
  buttons->addWidget(cancel); connect(cancel,&QPushButton::clicked,&dialog,&QDialog::reject);
  auto *stop = button("Stop", "stop"); stop->setAutoDefault(false);
  buttons->addWidget(stop);
  connect(stop,&QPushButton::pressed,&dialog,[this,&dialog]{stop_now();dialog.reject();});
  box->addLayout(buttons);
  connect(&client_,&ipc::Client::received,&dialog,[this,&dialog,operation] {
    if(status_.value("phase",std::string{})!="Paused" || status_.value("operation",0ull)!=operation)
      dialog.reject();
  });
  if(dialog.exec()!=QDialog::Accepted) return;
  if(status_.value("phase",std::string{})!="Paused" || status_.value("operation",0ull)!=operation) {
    log("The held operation changed during spindle review. Review it again before resuming.",true);
    return;
  }
  send({{"action","resume"},{"spindle_guard",guard.toStdString()}},true);
}
void Console::follow_line(unsigned line) {
  if (!follow_->isChecked() || !line || line > unsigned(code_->rowCount()))
    return;
  following_selection_ = true;
  const auto index = code_->index(int(line) - 1, 0);
  editor_->setCurrentIndex(index);
  editor_->scrollTo(index, QAbstractItemView::PositionAtCenter);
  following_selection_ = false;
}
void Console::focus_jog() {
  if (QApplication::activeModalWidget() || QApplication::activePopupWidget())
    return;
  if (auto *focus = qApp->focusWidget(); focus && focus != this)
    focus->clearFocus();
  setFocus(Qt::OtherFocusReason);
}
bool Console::jog_window_active() const {
  // The Surfacing window in front counts like the main window, so the operator can jog to each
  // corner and record it without closing that window.
  if (isActiveWindow())
    return true;
  const auto *front = QApplication::activeWindow();
  return front && front != this && front->objectName() == "surfacingDialog" && front->isVisible();
}
void Console::stop_now() {
  send({{"action", "stop"}}, true);
  release_jog();
}
bool Console::text_focus() const {
  auto *w = qApp->focusWidget();
  return qobject_cast<QLineEdit *>(w) || qobject_cast<QAbstractSpinBox *>(w) ||
         qobject_cast<QPlainTextEdit *>(w) || qobject_cast<QComboBox *>(w) ||
         qobject_cast<QAbstractItemView *>(w);
}
Vec3 Console::vector() const {
  Vec3 v = keyboard_input_.vector();
  for (int i = 0; i < 3; ++i) v[i] = std::clamp(v[i] + mouse_vector_[i], -1., 1.);
  return v;
}
void Console::jog_change() {
  auto v = vector();
  if (v == Vec3{} && jog_start_timer_.isActive() && !jog_command_ && !keyboard_step_command_ &&
      tap_vector_ != Vec3{} && status_.value("armed", false)) {
    // The key went down and up again before the 8 ms merge timer fired. Before, that tap was
    // dropped and the machine never moved. Send the jog, then its release: the service makes the
    // tap's short move and stops.
    jog_start_timer_.stop();
    const auto tap = tap_vector_;
    tap_vector_ = {};
    jog_restart_pending_ = false;
    jog_release_sent_ = false;
    ++jog_generation_;
    jog_command_ = send({{"action", "jog"},
                         {"vector", tap},
                         {"feed", jog_feed_->value()},
                         {"input_generation", jog_generation_}});
    release_jog();
    return;
  }
  tap_vector_ = {};
  if (v == Vec3{}) {
    release_jog();
    return;
  }
  if (!status_.value("armed", false))
    return;
  if (keyboard_step_command_) {
    // Ready telemetry can precede the bounded step's terminal receipt. Retain
    // this fresh held intent, but submit nothing until that receipt arrives.
    jog_restart_pending_ = true;
    return;
  }
  if (jog_command_) {
    if (!jog_release_sent_)
      send({{"action", "jog_intent"}, {"vector", v}, {"input_generation", jog_generation_}}, true);
    else
      jog_restart_pending_ = true;
    return;
  }
  jog_restart_pending_ = false;
  jog_release_sent_ = false;
  ++jog_generation_;
  Json command = {{"action", "jog"},
                  {"vector", v},
                  {"feed", jog_feed_->value()},
                  {"input_generation", jog_generation_}};
  if (step_mode_->isChecked() && keyboard_input_.vector() == Vec3{})
    command["step"] = step_size_->value();
  jog_command_ = send(command);
}
void Console::release_jog() {
  jog_start_timer_.stop();
  tap_vector_ = {};
  jog_restart_pending_ = false;
  held_.clear();
  keyboard_input_.clear();
  mouse_vector_ = {};
  if (jog_command_ && !jog_release_sent_) {
    jog_release_sent_ = true;
    send({{"action", "jog_release"}, {"input_generation", jog_generation_}}, true);
  }
}
void Console::restart_jog_if_ready() {
  if (!jog_restart_pending_ || jog_command_ || keyboard_step_command_)
    return;
  const auto phase = status_.value("phase", std::string{});
  if (!status_.value("armed", false) || !jog_window_active() || text_focus() || vector() == Vec3{} ||
      (mouse_vector_ == Vec3{} && !keyboard_->isChecked()) || phase == "Stopped" ||
      phase == "Fault") {
    release_jog();
    return;
  }
  if (phase == "Ready")
    jog_change();
}
bool Console::eventFilter(QObject *object, QEvent *event) {
  // Dialogs are constructed lazily. Apply launch glyphs after all controls exist,
  // before their first paint, including modeless and nested configuration pages.
  if (event->type() == QEvent::Show)
    if (auto *dialog = qobject_cast<QDialog *>(object)) {
      keys::make_launch_buttons(dialog);
      keys::refresh(dialog);
    }
  if (object == banner_ && event->type() == QEvent::MouseButtonRelease) {
    show_messages();
    return true;
  }
  if(event->type()==QEvent::ApplicationDeactivate)
    restore_jog_focus_ = keyboard_->isChecked() && !text_focus();
  if(event->type()==QEvent::ApplicationActivate ||
     (object==this && event->type()==QEvent::WindowActivate)) {
    keyboard_input_.reconcile_released(physical_key_down);
    jog_heartbeat_.restart();
    if (restore_jog_focus_) QTimer::singleShot(0,this,[this] {
      if(isActiveWindow() && keyboard_->isChecked()) focus_jog();
      restore_jog_focus_=false;
    });
  }
  if (event->type() == QEvent::Wheel &&
      (qobject_cast<QAbstractSpinBox *>(object) || qobject_cast<QComboBox *>(object))) {
    event->ignore();
    return true;
  }
  if (event->type() == QEvent::ApplicationDeactivate || event->type() == QEvent::WindowDeactivate) {
    release_jog();
  }
  if (event->type() == QEvent::FocusIn && text_focus())
    release_jog();
  if (event->type() == QEvent::KeyPress || event->type() == QEvent::KeyRelease) {
    auto *k = static_cast<QKeyEvent *>(event);
    bool press = event->type() == QEvent::KeyPress;
    const bool focus_allowed = !text_focus() && jog_window_active() &&
                               !QApplication::activeModalWidget() && !QApplication::activePopupWidget();
    const auto phase = status_.value("phase", std::string{});
    const bool motion_allowed = focus_allowed && keyboard_->isChecked() && keyboard_->isEnabled() &&
                                (phase == "Ready" || jog_command_);
    auto effect = keyboard_input_.event(k->key(), k->modifiers(), press, k->isAutoRepeat(),
                                         motion_allowed, focus_allowed, keyboard_mode_->currentIndex()==1);
    if (effect.stop) stop_now();
    if (effect.preset) step_size_->setValue(*effect.preset);
    if (effect.toggle_keyboard && keyboard_->isEnabled()) keyboard_->click();
    if (effect.mode && keyboard_mode_->isEnabled()) keyboard_mode_->setCurrentIndex(*effect.mode);
    if (effect.step && !keyboard_step_command_ && !jog_command_ && mouse_vector_ == Vec3{} && phase == "Ready") {
      keyboard_step_command_ = send({{"action", "jog"}, {"vector", *effect.step},
        {"feed", jog_feed_->value()}, {"step", step_size_->value()}, {"input_generation", ++jog_generation_}});
    }
    if (effect.changed) {
      if (press && !jog_command_ && vector()!=Vec3{}) {
        tap_vector_ = vector();
        if (!jog_start_timer_.isActive()) jog_start_timer_.start();
      } else jog_change();
    }
    if (effect.consumed) return true;
  }
  return QMainWindow::eventFilter(object, event);
}
void Console::home(std::array<bool, 3> axes) {
  release_jog();
  if (QMessageBox::question(this, "Set machine Home",
                            "At the actual physical reference, set the selected machine axes to "
                            "zero?\nThis saves the Home mapping and does not move any motor.",
                            QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) !=
      QMessageBox::Yes)
    return;
  send({{"action", "home"}, {"axes", axes}, {"position", {0., 0., 0.}}});
}
void Console::edit_work(int axis) {
  release_jog();
  bool ok = false;
  double value = QInputDialog::getDouble(
      this, "Work coordinate", QString("Set work %1 without moving (mm)").arg("XYZ"[axis]),
      status_.value("work", Vec3{})[axis], -100000, 100000, 3, &ok);
  if (ok) {
    log(QString("Previous %1 offset (machine mm): %2")
            .arg(QString::fromStdString(config_.active_fixture), xyz(config_.get_work_offset())));
    remember_work_zero();
    work_undo_->pending.insert(send({{"action", "work_set"}, {"axis", axis}, {"value", value}}));
  }
}
void Console::zero_work(int first, int last) {
  release_jog();
  const auto fixture = QString::fromStdString(config_.active_fixture);
  const QString axes = first == last ? QString("XYZ"[first]) : QString("X, Y and Z");
  // Every Set 0 asks first, Cancel by default. Undo zero still follows.
  if (QMessageBox::question(this, QString("Set %1 0").arg(first == last ? QString("XYZ"[first]) : "XYZ"),
          QString("Set %1 work %2 to zero at the current position?\n\n"
                  "Work position now: %3\n"
                  "This replaces the %1 %2 zero. Undo zero puts it back.")
              .arg(fixture, axes, xyz(status_.value("work", Vec3{}))),
          QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes)
    return;
  log(QString("Previous %1 offset (machine mm): %2").arg(fixture, xyz(config_.get_work_offset())));
  remember_work_zero();
  for (int axis = first; axis <= last; ++axis)
    work_undo_->pending.insert(send({{"action", "work_zero"}, {"axis", axis}}));
}
void Console::probe_z() {
  release_jog();
  if (QMessageBox::question(this, "Probe Z",
          "Start the Z touch-off now?\n\n"
          "Place the plate under the tool and keep clear of Z travel. It uses the saved probe "
          "settings (Settings > Probe) and sets work Z.",
          QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes)
    return;
  const auto command = send({{"action", "probe"},
                             {"settings", config_.probe_setup},
                             {"expected_revision", status_.value("revision", 0ull)}});
  if (command)
    probe_progress(command);
}
void Console::remember_work_zero() {
  work_undo_ = WorkUndo{config_.active_fixture, config_.get_work_offset(), {}, std::nullopt};
  undo_work_->setVisible(false);
}
void Console::refresh_work_undo() {
  if (!work_undo_ || !undo_work_)
    return;
  const auto phase = status_.value("phase", std::string{});
  if (!status_.value("connected", false) ||
      (status_.value("operation_kind", std::string{}) == "program" &&
       (phase == "Planning" || phase == "Running"))) {
    work_undo_.reset();
    undo_work_->setVisible(false);
    return;
  }
  // The Undo belongs to exactly one change. Any later change of that fixture made
  // another way (touch-off, Offsets window, a second key) or a fixture switch retires it.
  const auto now = config_.get_work_offset(work_undo_->fixture);
  if (config_.active_fixture != work_undo_->fixture ||
      (work_undo_->after && now != *work_undo_->after)) {
    work_undo_.reset();
    undo_work_->setVisible(false);
    return;
  }
  if (!work_undo_->after && work_undo_->pending.empty() && now != work_undo_->before) {
    work_undo_->after = now;
    undo_work_->setToolTip(QString("Put the %1 zero back to where it was before the last change "
                                   "(machine mm): %2")
                               .arg(QString::fromStdString(work_undo_->fixture), xyz(work_undo_->before)));
    undo_work_->setVisible(true);
  }
}
void Console::undo_work_zero() {
  if (!work_undo_ || !work_undo_->after)
    return;
  const auto undo = *work_undo_;
  work_undo_.reset();
  undo_work_->setVisible(false);
  log(QString("Undo: %1 zero back to (machine mm): %2")
          .arg(QString::fromStdString(undo.fixture), xyz(undo.before)));
  send({{"action", "work_restore"}, {"fixture", undo.fixture}, {"offset", undo.before},
        {"expected_offset", *undo.after}});
}
void Console::go_zero(const std::string &space, const std::string &axes) {
  release_jog();
  if (QMessageBox::question(
          this, "Go to zero",
          QString("Move %1 to %2 zero at %3 mm/min?\nOther axes remain unchanged.")
              .arg(QString::fromStdString(axes), QString::fromStdString(space))
              .arg(jog_feed_->value()),
          QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) == QMessageBox::Yes)
    send({{"action", "go_zero"}, {"space", space}, {"axes", axes}, {"feed", jog_feed_->value()}});
}
void Console::read_history() {
  try {
    auto j = persistence::read_json(options_.data / "file-history.json");
    if (j.is_null())
      j = persistence::read_json(options_.data / "ui-state.json");
    if (j.is_object()) {
      last_folder_ =
          QString::fromStdString(j.value("last_folder", j.value("folder", std::string{})));
      for (auto &p : j.value("recent", Json::array()))
        recent_.append(QString::fromStdString(p.get<std::string>()));
    }
  } catch (const std::exception &e) {
    log(e.what(), true);
  }
}
void Console::read_connection_preferences() {
  try {
    const auto saved = persistence::read_json(options_.data / "connection-preferences.json");
    // Only a controller the operator chose before is connected automatically.
    if (saved.is_object() && saved.contains("provider"))
      auto_connect_preferences_ = saved;
    if (options_.simulation_only)
      return;
    const auto machine = persistence::Store(options_.data).load_config();
    const auto preferences = saved.is_object() ? saved : Json::object();
    const auto provider =
        preferences.value("provider", machine.device_serial ? "pokeys" : "simulation");
    mode_->setCurrentIndex(provider == "pokeys" ? 1 : 0);
    const auto serial = preferences.value("serial", machine.device_serial);
    if (serial)
      devices_->addItem(QString("%1 · find on Connect").arg(serial),
                        QString::fromStdString(Json({{"serial", serial}}).dump()));
  } catch (const std::exception &e) {
    log(e.what(), true);
  }
}
void Console::save_connection_preferences() {
  if (options_.simulation_only)
    return;
  try {
    auto serial = config_.device_serial;
    if (devices_->currentIndex() >= 0)
      serial =
          Json::parse(devices_->currentData().toString().toStdString()).value("serial", serial);
    persistence::durable_json(
        options_.data / "connection-preferences.json",
        {{"provider", mode_->currentIndex() == 1 ? "pokeys" : "simulation"}, {"serial", serial}});
  } catch (const std::exception &e) {
    log(e.what(), true);
  }
}
// Cycle Start flashes while a paused job is waiting for it (M0 or Cycle Pause).
void Console::update_start_attention() {
  const auto state = QString(start_waiting_ && start_->isEnabled() && flash_ ? "on" : "off");
  if (start_->property("attention").toString() == state)
    return;
  start_->setProperty("attention", state);
  start_->style()->unpolish(start_);
  start_->style()->polish(start_);
  start_->update();
}
// First row (0-based) at or after first_row that holds a program stop word (M0 / M00), ignoring
// comments. Returns the 1-based line, or 0. Display only: the planner decides where a job stops.
int Console::program_stop_line(int first_row) const {
  static const QRegularExpression word("M([+-]?(?:[0-9]+\\.?[0-9]*|\\.[0-9]+))"), comment("\\(.*?\\)");
  for (int row = std::max(0, first_row); row < code_->rowCount(); ++row) {
    auto text = code_->lines.at(row).toUpper();
    text.remove(comment);
    if (const auto semi = text.indexOf(';'); semi >= 0)
      text.truncate(semi);
    QString compact;
    for (const QChar ch : text)
      if (!ch.isSpace())
        compact.append(ch);
    for (auto words = word.globalMatch(compact); words.hasNext();)
      if (words.next().captured(1).toDouble() == 0.)
        return row + 1;
  }
  return 0;
}
void Console::update_reset_light() {
  const bool armed = status_.value("armed", false);
  const auto state = QString(armed ? "enabled" : (flash_ ? "disabled-bright" : "disabled"));
  if (reset_->property("state").toString() != state) {
    reset_->setProperty("state", state);
    reset_->style()->unpolish(reset_);
    reset_->style()->polish(reset_);
    reset_->update();
  }
  reset_->setAccessibleDescription(armed ? "Motion enabled. Press to stop and disable."
                                         : "Motion disabled. Press to initialize and enable.");
  if (motion_caption_)
    motion_caption_->setText(!status_.value("connected", false) ? "Connect a controller to enable motion"
                             : armed ? "Motion enabled · click to stop and disable"
                                     : "Motion disabled · click to enable");
}
void Console::save_history() {
  try {
    Json recent = Json::array();
    for (const auto &p : recent_)
      recent.push_back(p.toStdString());
    persistence::durable_json(options_.data / "file-history.json",
                              {{"last_folder", last_folder_.toStdString()}, {"recent", recent}});
  } catch (const std::exception &e) {
    log(e.what(), true);
  }
}
void Console::closeEvent(QCloseEvent *e) {
  if (closing_) {
    e->accept();
    return;
  }
  e->ignore();
  if (close_prompt_open_)
    return;
  const auto phase = status_.value("phase", std::string{});
  if (status_.value("connected", false) &&
      (phase == "Running" || phase == "Pausing" || phase == "Paused" || phase == "Finishing")) {
    // Closing shuts the motion service down, which stops the machine mid-cut and leaves
    // Home marked for review. A stray click on the window's X must not do that.
    close_prompt_open_ = true;
    const auto answer = QMessageBox::question(this, "Stop the job and close?",
        "A program is running or paused.\n\nClosing ContourCNC stops the machine now. The job "
        "can only continue through Recovery, after you review the position.\n\n"
        "Stop the job and close?",
        QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    close_prompt_open_ = false;
    if (answer != QMessageBox::Yes)
      return;
  }
  closing_ = true;
  save_panel_layout();
  release_jog();
  if (cancel_pin_preview_)
    *cancel_pin_preview_ = true;
  if (cancel_preview_)
    *cancel_preview_ = true;
  client_.finish();
  connect(&client_, &QThread::finished, this, [this] { close(); });
  QTimer::singleShot(2300, this, [this] {
    if (closing_)
      close();
  });
}
void Console::smoke_screenshot(const QString &path) { grab().save(path); }
} // namespace contour::ui
