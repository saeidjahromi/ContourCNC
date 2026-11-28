#include <QApplication>
#include <QBoxLayout>
#include <QCheckBox>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QKeySequenceEdit>
#include <QPainter>
#include <QPainterPath>
#include <cmath>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QSpinBox>
#include <QStyle>
#include <QTabWidget>
#include <QtConcurrent>
#include <contour/programs/restart.hpp>
#include <contour/ui.hpp>
#include <contour/ui/setup_dialog.hpp>
#include <contour/ui/pokeys_settings.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <QGroupBox>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QPointer>

namespace contour::ui {
using namespace domain;
namespace {
QString xyz(const Vec3 &p) {
  return QString("X %1   Y %2   Z %3 mm")
      .arg(p[0], 0, 'f', 3)
      .arg(p[1], 0, 'f', 3)
      .arg(p[2], 0, 'f', 3);
}
QDoubleSpinBox *number(double value, double low, double high, int digits = 3) {
  auto *n = new SetupNumber;
  n->setRange(low, high);
  n->setDecimals(digits);
  n->setButtonSymbols(QAbstractSpinBox::NoButtons);
  n->setValue(value);
  return n;
}
class MotorGraph final : public QWidget {
public:
  std::array<double, 3> speeds{}, accelerations{};
  explicit MotorGraph(QWidget *parent = nullptr) : QWidget(parent) {
    setMinimumHeight(110);
    setMaximumHeight(140);
    setAccessibleName("Motor acceleration and maximum speed chart");
  }
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), palette().color(QPalette::Base));
    QRectF area(65, 20, std::max(1, width() - 90), std::max(1, height() - 60));
    double maxSpeed = 1., maxTime = .1;
    for (int i = 0; i < 3; ++i) {
      maxSpeed = std::max(maxSpeed, speeds[i]);
      maxTime = std::max(maxTime, speeds[i] / 60. / std::max(.001, accelerations[i]));
    }
    maxTime *= 1.25;
    p.setPen(QColor("#7A8D96"));
    p.drawLine(area.bottomLeft(), area.topLeft());
    p.drawLine(area.bottomLeft(), area.bottomRight());
    const QColor colors[]{QColor("#8AC6D6"), QColor("#EDCE99"), QColor("#C8B8ED")};
    for (int i = 0; i < 3; ++i) {
      const double t = speeds[i] / 60. / std::max(.001, accelerations[i]);
      QPainterPath line;
      line.moveTo(area.bottomLeft());
      line.lineTo(area.left() + area.width() * t / maxTime,
                  area.bottom() - area.height() * speeds[i] / maxSpeed);
      line.lineTo(area.right(), area.bottom() - area.height() * speeds[i] / maxSpeed);
      p.setPen(QPen(theme_color(colors[i]), 2));
      p.drawPath(line);
      p.drawText(QPointF(70 + i * 190, height() - 7),
                 QString("%1  %2 s to speed").arg("XYZ"[i]).arg(t, 0, 'f', 2));
    }
    p.setPen(palette().color(QPalette::Text));
    p.drawText(5, 18, "mm/min");
    p.drawText(5, 38, QString::number(maxSpeed, 'f', 0));
    p.drawText(QPointF(area.right() - 90, area.bottom() + 18),
               QString("%1 s").arg(maxTime, 0, 'f', 2));
  }
};
} // namespace
void Console::settings() { machine_setup("Machine"); }
void Console::fixtures() { machine_setup("Work & tools"); }
void Console::spindle_settings() { machine_setup("Spindle"); }
void Console::tools_settings() { machine_setup("Work & tools"); }
void Console::probe_settings() { machine_setup("Probe"); }
void Console::machine_setup(const QString &section) {
  if (auto *existing = active_machine_setup(this)) {
    for (int i = 0; i < existing->pages->count(); ++i)
      if (existing->pages->tabText(i) == section)
        existing->pages->setCurrentIndex(i);
    existing->raise();
    existing->activateWindow();
    return;
  }
  release_jog();
  auto revision = status_.value("revision", 0ull);
  const bool pokeysPage = section.startsWith("PoKeys") || section == "Pulse engine";
  auto original_config = config_;
  MachineSetupDialog d(this);
  d.setObjectName("machineSettingsDialog");
  d.setWindowTitle(pokeysPage ? "PoKeys57CNC configuration" : "Control configuration");
  d.resize(1220, 660);
  d.stop = [this] { stop_now(); };
  auto *v = new QVBoxLayout(&d);
  v->setSpacing(12);
  v->setContentsMargins(12, 10, 12, 10);
  v->setSpacing(8);
  auto *title = new QLabel(d.windowTitle());
  title->setObjectName("setupTitle");
  v->addWidget(title);
  auto *ownerNote =
      new QLabel("Edit the settings, then choose Apply or OK. Cancel discards unapplied changes.");
  ownerNote->setObjectName("setupOwner");
  ownerNote->setWordWrap(true);
  v->addWidget(ownerNote);
  auto *tabs = d.pages = new QTabWidget;
  tabs->setObjectName("machineSetupTabs");
  v->addWidget(tabs, 1);
  auto page = [&](const QString &name) {
    auto *w = new QWidget;
    auto *box = new QVBoxLayout(w);
    box->setContentsMargins(12, 10, 12, 10);
    box->setSpacing(8);
    tabs->addTab(w, name);
    return std::pair{w, box};
  };
  auto heading = [](const QString &text) {
    auto *w = new QLabel(text);
    w->setProperty("setupHeading", true);
    return w;
  };
  auto description = [](const QString &text) {
    auto *w = new QLabel(text);
    w->setWordWrap(true);
    return w;
  };
  auto field = [](QGridLayout *grid, int row, int column, const QString &text, QWidget *editor) {
    auto *cell = new QWidget;
    auto *box = new QVBoxLayout(cell);
    box->setContentsMargins(0, 0, 0, 0);
    box->setSpacing(4);
    auto *label = new QLabel(text);
    label->setBuddy(editor);
    label->setWordWrap(true);
    box->addWidget(label);
    box->addWidget(editor, 0, Qt::AlignLeft);
    box->addStretch();
    grid->addWidget(cell, row, column, Qt::AlignTop);
  };
  auto [machinePage, machineBox] = page("Motors");
  auto [inputsPage, inputsBox] = page("Inputs");
  auto [homePage, homeBox] = page("Homing / Soft limits");
  auto [probePage, probeBox] = page("Probe");
  probePage->setObjectName("probeDialog");
  auto [spindlePage, spindleBox] = page("Spindle");
  auto [workPage, workBox] = page("Work & tools");
  auto [interfacePage, interfaceBox] = page("Interface");
  interfacePage->setObjectName("keyboardDialog");
  machineBox->addWidget(heading("Motor tuning"));
  auto *mappingSummary = description("XYZ use motors 1–3. Read the connected controller to review "
                                     "its current channel topology and direction.");
  mappingSummary->setObjectName("setupMappingSummary");
  machineBox->addWidget(mappingSummary);
  auto *motorCards = new QHBoxLayout;
  motorCards->setSpacing(16);
  const QStringList motorTitles{"Axis",         "Enabled",    "Steps / mm", "Max mm/min",
                                "Accel. mm/s²", "Minimum mm", "Maximum mm"};
  std::array<QCheckBox *, 3> enabled{};
  std::array<std::array<QDoubleSpinBox *, 5>, 3> motorFields{};
  for (int axis = 0; axis < 3; ++axis) {
    auto *card = new QGroupBox(QString("%1 / Motor %2").arg(QChar("XYZ"[axis])).arg(axis + 1));
    auto *form = new QFormLayout(card);
    form->setVerticalSpacing(10);
    form->setHorizontalSpacing(16);
    motorCards->addWidget(card);
    enabled[axis] = new SetupToggle;
    enabled[axis]->setChecked(config_.enabled_axes[axis]);
    enabled[axis]->setObjectName(QString("motorEnabled%1").arg(axis));
    form->addRow("Enabled", enabled[axis]);
    const std::array<double, 5> values{config_.steps_per_mm[axis], config_.max_feed[axis],
                                       config_.acceleration[axis], config_.minimum[axis],
                                       config_.maximum[axis]};
    for (int c = 0; c < 5; ++c) {
      motorFields[axis][c] = number(values[c], c < 3 ? .001 : -100000, 100000);
      motorFields[axis][c]->setObjectName(QString("motorSetting%1_%2").arg(axis).arg(c));
      if (c < 3)
        form->addRow(motorTitles[c + 2], motorFields[axis][c]);
      else {
        motorFields[axis][c]->setParent(machinePage);
        motorFields[axis][c]->hide();
      }
    }
  }
  machineBox->addLayout(motorCards);
  auto *graph = new MotorGraph;
  graph->setObjectName("motorSpeedGraph");
  auto updateGraph = [graph, motorFields] {
    for (int axis = 0; axis < 3; ++axis) {
      graph->speeds[axis] = motorFields[axis][1]->value();
      graph->accelerations[axis] = motorFields[axis][2]->value();
    }
    graph->update();
  };
  for (int axis = 0; axis < 3; ++axis)
    for (int column : {1, 2})
      connect(motorFields[axis][column], &QDoubleSpinBox::valueChanged, &d, updateGraph);
  updateGraph();
  machineBox->addWidget(graph);
  machineBox->addWidget(description("Configured single-axis ramp, not measured motion. The planner "
                                    "also limits short moves, corners and combined-axis motion."));
  auto *limits = new SetupToggle("Enforce host soft limits");
  limits->setChecked(config_.soft_limits_enabled);
  machineBox->addWidget(limits);
  machineBox->addWidget(description("Home records the stationary machine reference. This machine "
                                    "has no automatic switch-homing cycle."));
  auto *machineActions = new QHBoxLayout;
  auto *readMapping = new QPushButton("Read controller mapping");
  readMapping->setObjectName("setupReadMapping");
  auto *importTuning = new QPushButton("Import Mach3 motor tuning…");
  machineActions->addWidget(readMapping);
  machineActions->addWidget(importTuning);
  machineActions->addStretch();
  machineBox->addLayout(machineActions);
  machineBox->addStretch();

  auto savedMapping = config_.hardware.is_object() ? config_.hardware : Json::object();
  bool adoptMapping = false;
  Json mappingSnapshot;
  unsigned reviewedDirection = savedMapping.value("direction_invert_mask", 0u);
  inputsBox->addWidget(heading("Driver feedback and machine checks"));
  inputsBox->addWidget(description(
      "Monitor only connected fault inputs. Probe pin and polarity have one owner on Probe. E-stop "
      "polarity and home/limit firmware inputs are in Advanced readback."));
  auto *feedbackGrid = new QGridLayout;
  const std::array<const char *, 4> faultKeys{"driver_error_mask", "driver_error_active_low_mask",
                                              "misc_error_mask", "misc_error_active_low_mask"};
  const std::array<const char *, 4> faultLabels{"Monitor driver", "Invert driver",
                                                "Monitor auxiliary", "Invert auxiliary"};
  std::array<std::array<QCheckBox *, 8>, 4> faultBits{};
  for (int column = 0; column < 4; ++column) {
    feedbackGrid->addWidget(new QLabel(faultLabels[column]), 0, column + 1);
    for (int channel = 0; channel < 8; ++channel) {
      auto *check = new SetupToggle;
      check->setObjectName(QString("fault_%1_%2").arg(faultKeys[column]).arg(channel));
      check->setChecked(savedMapping.value(faultKeys[column], 0u) & (1u << channel));
      check->setAccessibleName(QString("%1, channel %2").arg(faultLabels[column]).arg(channel + 1));
      faultBits[column][channel] = check;
      feedbackGrid->addWidget(check, channel + 1, column + 1, Qt::AlignLeft);
    }
  }
  for (int channel = 0; channel < 8; ++channel)
    feedbackGrid->addWidget(
        new QLabel(channel < 3
                       ? QString("%1 · Motor %2").arg(QChar("XYZ"[channel])).arg(channel + 1)
                       : QString("Channel %1").arg(channel + 1)),
        channel + 1, 0);
  feedbackGrid->setColumnStretch(5, 1);
  inputsBox->addLayout(feedbackGrid);
  auto *reviewed = new SetupToggle("I reviewed which fault inputs are monitored");
  reviewed->setObjectName("faultInputsReviewed");
  reviewed->setChecked(savedMapping.value("fault_inputs_reviewed", false));
  for (const auto &column : faultBits)
    for (auto *bit : column)
      connect(bit, &QCheckBox::toggled, reviewed, [reviewed] { reviewed->setChecked(false); });
  auto *estop = new SetupToggle("The independent physical E-stop has been tested");
  estop->setChecked(savedMapping.value("physical_estop_verified", false));
  auto *scales = new SetupToggle("XYZ direction and calibration have been tested");
  scales->setChecked(savedMapping.value("direction_and_scale_verified", false));
  inputsBox->addWidget(reviewed);
  inputsBox->addWidget(estop);
  inputsBox->addWidget(scales);
  inputsBox->addStretch();

  spindleBox->addWidget(heading("Spindle mapping and speed command"));
  spindleBox->addWidget(
      description("Saved with the machine profile. Changed wiring requires fresh controller "
                  "mapping readback. Reset applies the reviewed mapping before enabling motion."));
  auto *useSpindle = new SetupToggle("Use spindle control");
  useSpindle->setChecked(savedMapping.value("pwm_channel", -1) >= 0);
  spindleBox->addWidget(useSpindle);
  auto *spindleGrid = new QGridLayout;
  spindleGrid->setHorizontalSpacing(24);
  spindleGrid->setVerticalSpacing(8);
  auto *pwm = new SetupChoice;
  pwm->setFixedWidth(240);
  for (int channel = 0; channel < 6; ++channel)
    pwm->addItem(QString("Pin %1 · PWM channel %2").arg(22 - channel).arg(channel), 22 - channel);
  pwm->setCurrentIndex(std::clamp(savedMapping.value("pwm_channel", 5), 0, 5));
  auto *runOutput = new SetupChoice;
  runOutput->setFixedWidth(180);
  runOutput->addItem("Relay 1", 2);
  runOutput->addItem("Relay 2", 3);
  runOutput->addItem("OC 1", 0);
  runOutput->addItem("OC 2", 1);
  runOutput->addItem("Digital pin", -1);
  runOutput->setCurrentIndex(
      std::max(0, runOutput->findData(savedMapping.value("enable_pe_output", 2))));
  auto integer = [](unsigned value, int maximum) {
    auto *w = new SetupInteger;
    w->setRange(0, maximum);
    w->setValue(value);
    return w;
  };
  auto *runPin = integer(savedMapping.value("enable_pin", 0u), 55),
       *direction = integer(savedMapping.value("direction_pin", 0u), 55);
  auto *frequency = integer(savedMapping.value("pwm_frequency_hz", 20000u), 125000);
  frequency->setRange(20000, 20000);
  frequency->setToolTip(
      "Fixed carrier for the isolated 0–10 V converter; not the VFD motor frequency.");
  auto *rpm = number(
      config_.spindle_setup.value("spindle_max_rpm", savedMapping.value("spindle_max_rpm", 18000.)),
      1, 100000, 0);
  rpm->setObjectName("setupSpindleMaxRpm");
  auto *startWait = number(savedMapping.value("spindle_start_delay", 15.), 0, 120, 1),
       *stopWait = number(savedMapping.value("spindle_stop_delay", 15.), 0, 120, 1);
  field(spindleGrid, 0, 0, "Speed output", pwm);
  field(spindleGrid, 0, 1, "Run output", runOutput);
  field(spindleGrid, 0, 2, "Full-output RPM", rpm);
  field(spindleGrid, 1, 0, "Run pin · digital output only", runPin);
  field(spindleGrid, 1, 1, "Direction pin · 0 for CW only", direction);
  field(spindleGrid, 1, 2, "PWM carrier · Hz", frequency);
  field(spindleGrid, 2, 0, "Start / speed wait · seconds", startWait);
  field(spindleGrid, 2, 1, "Stop wait · seconds", stopWait);
  spindleGrid->setColumnStretch(3, 1);
  spindleBox->addLayout(spindleGrid);
  auto *runHigh = new SetupToggle("Run output active high");
  runHigh->setChecked(savedMapping.value("enable_active_high", true));
  auto *cwHigh = new SetupToggle("Clockwise direction output high");
  cwHigh->setChecked(savedMapping.value("cw_level", 1) == 1);
  auto *spindleVerified = new SetupToggle("This spindle output mapping has been tested");
  spindleVerified->setChecked(savedMapping.value("spindle_verified", false));
  auto *failsafeVerified = new SetupToggle("Spindle OFF on communication loss has been tested");
  failsafeVerified->setChecked(savedMapping.value("pe_output_failsafe_verified", false));
  auto *spindleChecks = new QGridLayout;
  spindleChecks->addWidget(runHigh, 0, 0);
  spindleChecks->addWidget(cwHigh, 0, 1);
  spindleChecks->addWidget(spindleVerified, 1, 0);
  spindleChecks->addWidget(failsafeVerified, 1, 1);
  spindleBox->addLayout(spindleChecks);
  spindleBox->addWidget(description("RPM is commanded; no speed encoder feedback is fitted. PWM "
                                    "carrier frequency is separate from motor frequency."));
  spindleBox->addStretch();
  workBox->addWidget(heading("Work offsets and tool lengths"));
  auto *workColumns = new QHBoxLayout;
  auto *offsetBox = new QVBoxLayout;
  auto *toolBox = new QVBoxLayout;
  auto *offsetEditor = new SetupRecords({"Fixture", "X · mm", "Y · mm", "Z · mm"}, 6);
  std::array<std::array<QDoubleSpinBox *, 3>, 6> offsets{};
  for (int row = 0; row < 6; ++row) {
    offsetEditor->setText(row, 0, Fixtures[row]);
    auto offset = config_.get_work_offset(Fixtures[row]);
    for (int axis = 0; axis < 3; ++axis) {
      offsets[row][axis] = number(offset[axis], -100000, 100000);
      offsets[row][axis]->setObjectName(QString("fixture%1_%2").arg(row).arg(axis));
      offsetEditor->setCellWidget(row, axis + 1, offsets[row][axis]);
    }
  }
  offsetBox->addWidget(offsetEditor);
  offsetBox->addWidget(
      description("Offsets are relative to machine Home. Saving offsets does not move the axes."));
  offsetBox->addStretch();
  auto *toolMode = new SetupChoice;
  toolMode->addItem("Touch off installed cutter · no separate length", "touch_off");
  toolMode->addItem("Use tool table lengths", "table");
  toolMode->setCurrentIndex(config_.tool_length_mode == "touch_off" ? 0 : 1);
  toolMode->setMaximumWidth(350);
  toolBox->addWidget(toolMode);
  auto *toolTable = new SetupRecords({"Tool", "Z length · mm"}, 32);
  toolTable->setObjectName("setupToolTable");
  std::array<QDoubleSpinBox *, 32> toolLengths{};
  for (int i = 0; i < 32; ++i) {
    toolTable->setText(i, 0, QString("Tool %1").arg(i + 1));
    toolLengths[i] = number(config_.tool_lengths.value(std::to_string(i + 1), 0.), -1000, 1000);
    toolTable->setCellWidget(i, 1, toolLengths[i]);
  }
  toolBox->addWidget(toolTable);
  workColumns->addLayout(offsetBox);
  workColumns->addSpacing(24);
  workColumns->addLayout(toolBox, 1);
  workBox->addLayout(workColumns, 1);

  interfaceBox->addWidget(heading("Keyboard shortcuts"));
  interfaceBox->addWidget(
      description("Text entry suspends keyboard jog. Ctrl + direction takes one selected step. "
                  "Stop/Reset shortcuts only stop and disable; they cannot enable motion."));
  auto *keyGrid = new QGridLayout;
  std::array<QKeySequenceEdit *, static_cast<unsigned>(KeyAction::Count)> keyEditors{};
  auto savedKeys = keyboard_input_.bindings();
  for (unsigned i = 0; i < keyEditors.size(); ++i) {
    const int row = int(i % 6), column = int(i / 6) * 2;
    auto *w = new QKeySequenceEdit(QKeySequence(savedKeys.keys[i]));
    w->setMaximumSequenceLength(1);
    w->setFixedWidth(144);
    w->setObjectName(QString("keyBinding%1").arg(i));
    if (i == static_cast<unsigned>(KeyAction::Stop))
      w->setEnabled(false);
    keyEditors[i] = w;
    keyGrid->addWidget(new QLabel(key_action_label(static_cast<KeyAction>(i))), row, column);
    keyGrid->addWidget(w, row, column + 1, Qt::AlignLeft);
  }
  keyGrid->setColumnStretch(6, 1);
  interfaceBox->addLayout(keyGrid);
  auto *keyActions = new QHBoxLayout;
  auto *restoreKeys = new QPushButton("Restore shortcut defaults");
  keyActions->addWidget(restoreKeys);
  keyActions->addStretch();
  interfaceBox->addLayout(keyActions);
  auto *keyError = description(
      "Apply or OK saves these shortcuts. Cancel discards edits that have not been applied.");
  keyError->setObjectName("keyboardSettingsError");
  interfaceBox->addWidget(keyError);
  interfaceBox->addStretch();
  connect(restoreKeys, &QPushButton::clicked, &d, [&] {
    auto defaults = KeyboardBindings::defaults();
    for (unsigned i = 0; i < keyEditors.size(); ++i)
      keyEditors[i]->setKeySequence(QKeySequence(defaults.keys[i]));
  });
  auto collectKeys = [&] {
    KeyboardBindings draft;
    for (unsigned i = 0; i < keyEditors.size(); ++i)
      draft.keys[i] =
          keyEditors[i]->keySequence().isEmpty() ? 0 : keyEditors[i]->keySequence()[0].toCombined();
    const auto why = draft.validate();
    if (!why.empty())
      throw std::runtime_error(why);
    return draft;
  };

  probeBox->addWidget(heading("Z touch-off"));
  probeBox->addWidget(description("Probe input and approach sequence share this machine profile. "
                                  "Contact testing does not move an axis."));
  auto *probeColumns = new QHBoxLayout;
  probeColumns->setSpacing(24);
  auto *contactContainer = new QWidget;
  contactContainer->setFixedWidth(300);
  auto *contact = new QVBoxLayout(contactContainer);
  contact->setContentsMargins(0, 0, 0, 0);
  contact->setSpacing(8);
  contact->addWidget(heading("Input & contact"));
  auto *pin = new SetupInteger;
  pin->setObjectName("probePin");
  pin->setRange(1, 55);
  pin->setValue(std::max(1, config_.probe_setup.value("pin_number", 19)));
  auto *pinLabel = new QLabel("Physical input pin · dedicated PROBE = 19");
  pinLabel->setBuddy(pin);
  contact->addWidget(pinLabel);
  contact->addWidget(pin, 0, Qt::AlignLeft);
  auto *low = new SetupToggle("Invert input · contact pulls LOW");
  low->setObjectName("probeActiveLow");
  low->setChecked(config_.probe_setup.value("active_low", true));
  contact->addWidget(low);
  auto *contactTest = new SetupToggle("Verify touch / release first");
  contactTest->setObjectName("probeRequireContactTest");
  contactTest->setChecked(config_.probe_setup.value("require_contact_test", true));
  contact->addWidget(contactTest);
  auto *indicator = new QLabel("INPUT TEST IDLE");
  indicator->setObjectName("probeContact");
  indicator->setProperty("state", "unknown");
  indicator->setMinimumHeight(32);
  indicator->setAccessibleName("Live probe contact");
  contact->addWidget(indicator);
  auto *monitor = new QPushButton("Start input test");
  monitor->setObjectName("probeMonitor");
  monitor->setCheckable(true);
  contact->addWidget(monitor, 0, Qt::AlignLeft);
  auto *level = description("Connect PoKeys with motion disabled, then start the input test.");
  level->setObjectName("probeLevel");
  contact->addWidget(level);
  auto *sequence = description("");
  sequence->setObjectName("probeSequence");
  contact->addWidget(sequence);
  contact->addStretch();
  auto *touchContainer = new QWidget;
  auto *touch = new QVBoxLayout(touchContainer);
  touch->setContentsMargins(0, 0, 0, 0);
  touch->setSpacing(8);
  touch->addWidget(heading("Touch-off sequence"));
  auto *sequenceForm = new QGridLayout;
  sequenceForm->setHorizontalSpacing(16);
  sequenceForm->setVerticalSpacing(8);
  for (int column = 0; column < 3; ++column)
    sequenceForm->setColumnMinimumWidth(column, 168);
  const auto savedThickness = config_.probe_setup.value("plate_thickness", Json());
  auto *thickness = number(savedThickness.is_number() ? savedThickness.get<double>() : 0., 0, 100);
  thickness->setObjectName("probeThickness");
  thickness->setSpecialValueText("Unset");
  auto *startDelay = number(config_.probe_setup.value("start_delay_s", 5.), 0, 120, 1);
  startDelay->setObjectName("probeStartDelay");
  auto *passes = new SetupChoice;
  passes->setFixedWidth(120);
  passes->addItem("One", 1);
  passes->addItem("Two", 2);
  passes->setObjectName("probePasses");
  passes->setCurrentIndex(config_.probe_setup.value("passes", 2) == 1 ? 0 : 1);
  const double maxProbeFeed =
      std::max(1., std::min({1000., config_.max_feed[2], 60000. / config_.steps_per_mm[2]}));
  // A search may be up to 100 mm; the service covers it in bounded steps of this size.
  const double maxProbeTravel = 100.;
  const double probeSearchStep = std::min(100., 3200. / config_.steps_per_mm[2]);
  auto *firstFeed =
      number(config_.probe_setup.value("first_feed", 100.), 1,
             std::max(maxProbeFeed, config_.probe_setup.value("first_feed", 100.)), 1);
  firstFeed->setObjectName("probeFirstFeed");
  auto *secondFeed =
      number(config_.probe_setup.value("second_feed", 20.), 1,
             std::max(maxProbeFeed, config_.probe_setup.value("second_feed", 20.)), 1);
  secondFeed->setObjectName("probeSecondFeed");
  auto *agreement = number(config_.probe_setup.value("agreement", .05), .001, 5., 3);
  agreement->setObjectName("probeAgreement");
  auto *firstTravel =
      number(config_.probe_setup.value("first_travel", 20.), .01,
             std::max(maxProbeTravel, config_.probe_setup.value("first_travel", 20.)));
  firstTravel->setObjectName("probeFirstTravel");
  auto *secondTravel =
      number(config_.probe_setup.value("second_travel", 5.), .01,
             std::max(maxProbeTravel, config_.probe_setup.value("second_travel", 5.)));
  secondTravel->setObjectName("probeSecondTravel");
  auto *retract = number(config_.probe_setup.value("retract", 2.), .01, 100.);
  retract->setObjectName("probeRetract");
  auto *clearance = number(config_.probe_setup.value("clearance", 10.), .01, 100.);
  clearance->setObjectName("probeClearance");
  field(sequenceForm, 0, 0, "Plate thickness · mm", thickness);
  field(sequenceForm, 0, 1, "Wait before approach · s", startDelay);
  field(sequenceForm, 0, 2, "Passes", passes);
  field(sequenceForm, 1, 0, "First approach · mm/min", firstFeed);
  field(sequenceForm, 1, 1, "Second approach · mm/min", secondFeed);
  field(sequenceForm, 1, 2, "Retract · mm", retract);
  field(sequenceForm, 2, 0, "First search · mm", firstTravel);
  field(sequenceForm, 2, 1, "Second search · mm", secondTravel);
  field(sequenceForm, 2, 2, "Max difference · mm", agreement);
  field(sequenceForm, 3, 0, "Final clearance · mm", clearance);
  sequenceForm->setColumnStretch(3, 1);
  touch->addLayout(sequenceForm);
  auto *note = description("");
  note->setObjectName("probeSequenceSummary");
  note->hide();
  touch->addWidget(note);
  auto *sequenceNote = description(QString("Search distance up to 100 mm. A long search runs in steps of "
                                           "up to %1 mm with a short stop between them. Feed up to "
                                           "%2 mm/min. Second search must exceed retraction.")
                                       .arg(probeSearchStep, 0, 'f', 2)
                                       .arg(maxProbeFeed, 0, 'f', 0));
  sequenceNote->setObjectName("probeSequenceLimits");
  touch->addWidget(sequenceNote);
  auto updateSequence = [&] {
    const bool twice = passes->currentData().toInt() == 2;
    for (auto *n : {secondFeed, agreement, retract, secondTravel})
      n->setEnabled(twice);
    note->setText(QString("%1 pass(es), delay %2 s, first search %3 mm at %4 mm/min; final "
                          "clearance %5 mm. Work Z uses measured plate thickness.")
                      .arg(passes->currentData().toInt())
                      .arg(startDelay->value())
                      .arg(firstTravel->value())
                      .arg(firstFeed->value())
                      .arg(clearance->value()));
    sequenceNote->setToolTip(note->text());
  };
  for (auto *n : {startDelay, firstFeed, secondFeed, agreement, firstTravel, secondTravel, retract,
                  clearance})
    connect(n, &QDoubleSpinBox::valueChanged, &d, updateSequence);
  connect(contactTest, &QCheckBox::toggled, &d, updateSequence);
  connect(passes, &QComboBox::currentIndexChanged, &d, updateSequence);
  updateSequence();
  auto *runReason = description("");
  touch->addWidget(runReason);
  auto *run = new QPushButton("Start Z touch-off");
  run->setObjectName("probeStart");
  touch->addWidget(run, 0, Qt::AlignLeft);
  touch->addStretch();
  probeColumns->addWidget(contactContainer);
  probeColumns->addWidget(touchContainer, 1);
  probeBox->addLayout(probeColumns, 1);
  auto mappingValues = [&] {
    auto mapping = savedMapping;
    mapping["pwm_channel"] = useSpindle->isChecked() ? pwm->currentIndex() : -1;
    mapping["pwm_pin_number"] = useSpindle->isChecked() ? pwm->currentData().toUInt() : 0;
    mapping["enable_pe_output"] = useSpindle->isChecked() ? runOutput->currentData().toInt() : -1;
    mapping["enable_pin"] =
        useSpindle->isChecked() && runOutput->currentData().toInt() < 0 ? runPin->value() : 0;
    mapping["direction_pin"] = useSpindle->isChecked() ? direction->value() : 0;
    mapping["enable_active_high"] = runHigh->isChecked();
    mapping["cw_level"] = cwHigh->isChecked() ? 1 : 0;
    mapping["pwm_frequency_hz"] = frequency->value();
    mapping["spindle_max_rpm"] = rpm->value();
    mapping["spindle_start_delay"] = startWait->value();
    mapping["spindle_stop_delay"] = stopWait->value();
    mapping["spindle_verified"] = useSpindle->isChecked() && spindleVerified->isChecked();
    mapping["pe_output_failsafe_verified"] =
        useSpindle->isChecked() && failsafeVerified->isChecked();
    mapping["fault_inputs_reviewed"] = reviewed->isChecked();
    mapping["physical_estop_verified"] = estop->isChecked();
    mapping["direction_and_scale_verified"] = scales->isChecked();
    for (int c = 0; c < 4; ++c) {
      unsigned mask = 0;
      for (int channel = 0; channel < 8; ++channel)
        if (faultBits[c][channel]->isChecked())
          mask |= 1u << channel;
      mapping[faultKeys[c]] = mask;
    }
    return mapping;
  };
  auto initialMappingValues = mappingValues();
  std::array<std::array<double, 5>, 3> initialMotors{};
  std::array<Vec3, 6> initialOffsets{};
  std::array<double, 32> initialTools{};
  for (int axis = 0; axis < 3; ++axis)
    for (int c = 0; c < 5; ++c)
      initialMotors[axis][c] = motorFields[axis][c]->value();
  for (int row = 0; row < 6; ++row)
    for (int axis = 0; axis < 3; ++axis)
      initialOffsets[row][axis] = offsets[row][axis]->value();
  for (int i = 0; i < 32; ++i)
    initialTools[i] = toolLengths[i]->value();
  auto initialRpm = rpm->value();
  auto collectProfile = [&] {
    auto proposed = original_config;
    for (int axis = 0; axis < 3; ++axis) {
      proposed.enabled_axes[axis] = enabled[axis]->isChecked();
      std::array<double *, 5> targets{&proposed.steps_per_mm[axis], &proposed.max_feed[axis],
                                      &proposed.acceleration[axis], &proposed.minimum[axis],
                                      &proposed.maximum[axis]};
      for (int c = 0; c < 5; ++c)
        if (motorFields[axis][c]->value() != initialMotors[axis][c])
          *targets[c] = motorFields[axis][c]->value();
    }
    proposed.soft_limits_enabled = limits->isChecked();
    for (int row = 0; row < 6; ++row) {
      auto value = original_config.get_work_offset(Fixtures[row]);
      for (int axis = 0; axis < 3; ++axis)
        if (offsets[row][axis]->value() != initialOffsets[row][axis])
          value[axis] = offsets[row][axis]->value();
      if (value != original_config.get_work_offset(Fixtures[row]))
        proposed.set_work_offset(value, Fixtures[row]);
    }
    proposed.tool_length_mode = toolMode->currentData().toString().toStdString();
    for (int i = 0; i < 32; ++i)
      if (toolLengths[i]->value() != initialTools[i])
        proposed.tool_lengths[std::to_string(i + 1)] = toolLengths[i]->value();
    if (rpm->value() != initialRpm)
      proposed.spindle_setup["spindle_max_rpm"] = rpm->value();
    auto mapping = mappingValues();
    if (mapping != initialMappingValues || adoptMapping) {
      if (mappingSnapshot.is_null())
        throw std::runtime_error("Connect PoKeys with motion disabled so its current configuration "
                                 "can be read before saving wiring changes.");
      mapping["fault_inputs_reviewed"] =
          true; // Apply is the explicit review of the visible mapping draft.
      if (status_.value("armed", false))
        throw std::runtime_error("Disable motion before saving controller mapping.");
      mapping["serial"] = config_.device_serial;
      mapping["axes"] = mappingSnapshot.at("axes");
      mapping["controlled_axes_mask"] = 7;
      mapping["slot_us"] = 1000;
      mapping["max_pulses_per_slot"] = 125;
      mapping["direction_invert_mask"] = reviewedDirection;
      const auto approved = controllers::prepared_pokeys_configuration(mappingSnapshot, mapping);
      mapping["fingerprint"] = approved.at("fingerprint");
      mapping["approval_snapshot"] = approved;
      mapping["approval_snapshot_schema"] = 1;
      proposed.hardware = mapping;
      for (const auto *key : {"pwm_channel", "pwm_pin_number", "enable_pe_output", "enable_pin",
                              "direction_pin", "enable_active_high", "cw_level", "spindle_max_rpm"})
        proposed.spindle_setup[key] = mapping.at(key);
      for (const auto *key : faultKeys)
        proposed.fault_input_setup[key] = mapping.at(key);
    }
    return proposed;
  };
  d.receive_mapping = [&](const Json &snapshot) {
    try {
      if (snapshot.value("simulation", false)) {
        mappingSummary->setText("Simulation: no physical wiring or controller settings to review.");
        return;
      }
      if (status_.value("armed", false))
        throw std::runtime_error("Disable motion before reviewing the controller mapping.");
      reviewedDirection = controllers::pokeys_review_direction_mask(snapshot, savedMapping);
      mappingSnapshot = snapshot;
      mappingSummary->setText(QString("PoKeys %1 · 3 axes used; controller has %2 motor channels. "
                                      "Current configuration loaded.")
                                  .arg(config_.device_serial)
                                  .arg(snapshot.at("axes").get<unsigned>()));
      if (snapshot.contains("pwm_pin_number"))
        for (int channel = 0;
             channel < pwm->count() && std::size_t(channel) < snapshot.at("pwm_pin_number").size();
             ++channel) {
          const auto pinNumber = snapshot.at("pwm_pin_number")[channel].get<unsigned>();
          pwm->setItemText(channel, QString("Pin %1 · PWM channel %2").arg(pinNumber).arg(channel));
          pwm->setItemData(channel, pinNumber);
        }
    } catch (const std::exception &e) {
      mappingSummary->setText(e.what());
      mappingSnapshot = Json();
    }
  };
  auto canReadFirmware = [&] {
    const auto phase = status_.value("phase", std::string{});
    return !d.property("probeMonitoring").toBool() && status_.value("connected", false) &&
           status_.value("physical", false) && !status_.value("armed", false) &&
           status_.value("spindle_rpm", 0.) == 0. &&
           status_.value("fault", std::string{}).empty() &&
           (phase == "Connected" || phase == "Prepared" || phase == "Ready" || phase == "Stopped" ||
            phase == "Idle");
  };
  std::uint64_t firmwareCommand = 0, readCommand = 0;
  bool automaticReadAttempted = false;
  std::string readBoot;
  std::uint64_t readGeneration = 0, readRevision = 0;
  connect(readMapping, &QPushButton::clicked, &d, [&] {
    if (!canReadFirmware()) {
      mappingSummary->setText("Connect PoKeys with motion disabled before reading its mapping.");
      return;
    }
    send({{"action", "configuration"}});
  });
  connect(importTuning, &QPushButton::clicked, &d, [&] {
    if (auto imported = import_mach3_profile(&d, original_config)) {
      for (int axis = 0; axis < 3; ++axis) {
        enabled[axis]->setChecked(imported->enabled_axes[axis]);
        motorFields[axis][0]->setValue(imported->steps_per_mm[axis]);
        motorFields[axis][1]->setValue(imported->max_feed[axis]);
        motorFields[axis][2]->setValue(imported->acceleration[axis]);
        motorFields[axis][3]->setValue(imported->minimum[axis]);
        motorFields[axis][4]->setValue(imported->maximum[axis]);
      }
      mappingSummary->setText(
          "Imported into this draft only. Review motor tuning, then choose Apply or OK.");
    }
  });
  const auto pendingSnapshot = property("setupControllerSnapshot").toByteArray();
  setProperty("setupControllerSnapshot", QVariant());
  if (!pendingSnapshot.isEmpty()) {
    try {
      d.receive_mapping(Json::parse(pendingSnapshot.toStdString()));
      adoptMapping = true;
    } catch (const std::exception &e) {
      mappingSummary->setText(e.what());
    }
  }
  auto *saveError = description("");
  saveError->setObjectName("setupSaveError");
  v->addWidget(saveError);
  auto *footer = new QHBoxLayout;
  auto *setupReset = new QPushButton("Reset");
  setupReset->setObjectName("setupReset");
  auto *setupStop = new QPushButton("Stop · Esc");
  setupStop->setObjectName("stop");
  footer->addWidget(setupReset);
  footer->addStretch();
  auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Apply |
                                       QDialogButtonBox::Cancel);
  buttons->button(QDialogButtonBox::Ok)->setObjectName("saveMachineProfile");
  buttons->button(QDialogButtonBox::Apply)->setObjectName("applySettings");
  footer->addWidget(buttons);
  footer->addSpacing(18);
  footer->addWidget(setupStop);
  v->addLayout(footer);
  connect(setupStop, &QPushButton::pressed, &d, [this] { stop_now(); });
  connect(setupReset, &QPushButton::pressed, &d, [this] { stop_now(); });
  QTimer setupState;
  setupState.setInterval(150);
  connect(&setupState, &QTimer::timeout, &d, [&] {
    setupReset->setEnabled(status_.value("armed", false));
    setupReset->setToolTip("Stop and disable. Close setup before enabling motion.");
  });
  setupState.start();
  setupReset->setEnabled(status_.value("armed", false));
  connect(tabs, &QTabWidget::currentChanged, &d, [&](int) { release_jog(); });
  for (auto *button : d.findChildren<QPushButton *>()) {
    button->setAutoDefault(false);
    button->setDefault(false);
  }
  bool requested = false;
  bool verified = config_.probe_setup.value("input_verified", false);
  bool monitoring = false;
  bool stopping_for_test = false, test_stop_acknowledged = false;
  std::uint64_t test_stop_command = 0;
  QElapsedTimer test_stop_timer;
  unsigned stage = 0, stable = 0;
  int lastActive = -1;
  std::uint64_t pending = 0, generation = 0;
  std::string boot;
  QElapsedTimer sentAt;
  QTimer poll;
  poll.setInterval(200);
  auto display = [&](const QString &text, const char *state) {
    indicator->setText(text);
    indicator->setProperty("state", state);
    indicator->style()->unpolish(indicator);
    indicator->style()->polish(indicator);
  };
  auto unavailable = [&]() -> QString {
    if (!status_.value("connected", false) || !status_.value("physical", false))
      return "Connect PoKeys to test its physical input. No Prepare or Reset is needed.";
    if (status_.value("armed", false) || status_.value("spindle_rpm", 0.) != 0.)
      return "Disable motion with Reset before touching the plate or clip.";
    if (!status_.value("fault", std::string{}).empty())
      return "Reconnect PoKeys to clear the controller fault before reading the input.";
    return {};
  };
  auto can_stop_for_test = [&] {
    return status_.value("connected", false) && status_.value("physical", false) &&
           status_.value("armed", false) && status_.value("spindle_rpm", 0.) == 0. &&
           status_.value("phase", std::string{}) == "Ready" &&
           status_.value("fault", std::string{}).empty();
  };
  auto controls = [&] {
    d.setProperty("probeMonitoring", monitoring || stopping_for_test);
    monitor->setEnabled(!stopping_for_test &&
                        (monitoring || unavailable().isEmpty() || can_stop_for_test()));
    monitor->setText(stopping_for_test     ? "Disabling motion…"
                     : monitoring          ? "Stop input test"
                     : can_stop_for_test() ? "Disable motion & start input test"
                                           : "Start input test");
    pin->setEnabled(!monitoring && !stopping_for_test);
    low->setEnabled(!monitoring && !stopping_for_test);
    const auto setupPhase = status_.value("phase", std::string{});
    const bool cycleActive = setupPhase == "Running" || setupPhase == "Planning" ||
                             setupPhase == "Pausing" || setupPhase == "Paused" ||
                             setupPhase == "Finishing";
    buttons->button(QDialogButtonBox::Ok)
        ->setEnabled(!stopping_for_test && !cycleActive && !firmwareCommand &&
                     !d.property("savingSettings").toBool());
    buttons->button(QDialogButtonBox::Apply)
        ->setEnabled(buttons->button(QDialogButtonBox::Ok)->isEnabled());
    QString why;
    if (monitoring || stopping_for_test)
      why = "Finish the input test before starting Z touch-off.";
    else if (passes->currentData().toInt() == 2 && secondTravel->value() <= retract->value())
      why = "The second search distance must exceed retraction.";
    else if (status_.value("physical", false) &&
             (firstFeed->value() > maxProbeFeed || firstTravel->value() > maxProbeTravel ||
              (passes->currentData().toInt() == 2 &&
               (secondFeed->value() > maxProbeFeed || secondTravel->value() > maxProbeTravel))))
      why = "Review probe rate and search distance on Sequence settings.";
    else if (thickness->value() <= 0)
      why = "Measure and enter the plate thickness before Z touch-off.";
    else if (!status_.value("armed", false))
      why = "Save settings, close this window and enable motion before Z touch-off.";
    else if (!config_.enabled_axes[2])
      why = "Enable the Z axis in motor settings before probing.";
    else if (!status_.value("run_blocker", std::string{}).empty())
      why = QString::fromStdString(status_.at("run_blocker").get<std::string>());
    run->setEnabled(why.isEmpty());
    runReason->setText(why);
  };
  auto showSequence = [&] {
    sequence->setText(
        verified     ? "Open → contact → open detected. Input settings can be saved."
        : stage == 0 ? "1 / 3  Keep the plate and clip apart for at least half a second."
        : stage == 1 ? "2 / 3  Touch the plate to the clip and hold for half a second."
                     : "3 / 3  Separate the plate and clip for half a second.");
  };
  auto stopMonitor = [&](const QString &reason, bool error) {
    poll.stop();
    monitoring = false;
    stopping_for_test = test_stop_acknowledged = false;
    test_stop_command = 0;
    pending = 0;
    monitor->setChecked(false);
    monitor->setText("Start input test");
    if (error) {
      verified = false;
      stage = stable = 0;
    }
    display(error ? "INPUT UNAVAILABLE" : "INPUT TEST IDLE", error ? "error" : "unknown");
    level->setText(reason);
    showSequence();
    controls();
  };
  auto beginMonitor = [&] {
    stopping_for_test = test_stop_acknowledged = false;
    test_stop_command = 0;
    monitoring = true;
    verified = false;
    stage = stable = 0;
    lastActive = -1;
    boot = status_.value("boot", std::string{});
    generation = status_.value("generation", 0ull);
    monitor->setChecked(true);
    display("READING INPUT…", "unknown");
    showSequence();
    controls();
    poll.start();
  };
  auto sample = [&] {
    if (stopping_for_test) {
      if (status_.value("boot", std::string{}) != boot ||
          status_.value("generation", 0ull) != generation) {
        stopMonitor("Connection changed while disabling motion. Restart the input test.", true);
        return;
      }
      if (test_stop_timer.elapsed() >= 3000) {
        stopMonitor("Motion disable was not confirmed. Check the controller before testing.", true);
        return;
      }
      if (!test_stop_acknowledged || !unavailable().isEmpty() ||
          !status_.value("stop_confirmed", false))
        return;
      beginMonitor();
    }
    const auto why = unavailable();
    if (!why.isEmpty()) {
      stopMonitor(why, true);
      return;
    }
    if (status_.value("boot", std::string{}) != boot ||
        status_.value("generation", 0ull) != generation) {
      stopMonitor("Connection changed. Start the input test again.", true);
      return;
    }
    if (pending) {
      if (sentAt.elapsed() >= 1000)
        stopMonitor(
            "No fresh input reading for one second. Check the connection and restart the test.",
            true);
      return;
    }
    try {
      // One request outstanding, at most five per second. No receipts/log files per sample.
      pending = client_.command(
          {{"action", "probe_input"},
           {"settings", {{"pin_number", pin->value()}, {"active_low", low->isChecked()}}}});
      sentAt.restart();
    } catch (const std::exception &error) {
      stopMonitor(QString::fromUtf8(error.what()), true);
    }
  };
  connect(&poll, &QTimer::timeout, &d, sample);
  connect(monitor, &QPushButton::clicked, &d, [&] {
    if (monitoring) {
      stopMonitor("Input monitoring stopped. The display is no longer live.", false);
      return;
    }
    if (can_stop_for_test()) {
      stopping_for_test = true;
      test_stop_acknowledged = false;
      boot = status_.value("boot", std::string{});
      generation = status_.value("generation", 0ull);
      test_stop_timer.restart();
      display("DISABLING MOTION…", "unknown");
      level->setText("Wait for OPEN or CONTACT before touching the plate or clip.");
      controls();
      test_stop_command = send({{"action", "stop"}}, true);
      if (!test_stop_command)
        stopMonitor("Could not request motion disable. Check the connection.", true);
      else
        poll.start();
      return;
    }
    if (!unavailable().isEmpty()) {
      stopMonitor(unavailable(), true);
      return;
    }
    beginMonitor();
    sample();
  });
  connect(&client_, &ipc::Client::received, &d, [&](const QByteArray &bytes) {
    try {
      auto envelope = Json::parse(bytes.toStdString());
      if (envelope.at("kind") == "telemetry") {
        controls();
        if (monitoring &&
            (!unavailable().isEmpty() || status_.value("boot", std::string{}) != boot ||
             status_.value("generation", 0ull) != generation))
          stopMonitor("Controller state changed. Keep motion disabled and restart the input test.",
                      true);
        return;
      }
      if (stopping_for_test && envelope.value("command", 0ull) == test_stop_command) {
        const auto &body = envelope.at("body");
        if (body.value("status", std::string{}) == "Accepted")
          return;
        if (body.value("status", std::string{}) != "Applied" ||
            !body.value("details", Json::object()).value("stop_confirmed", false))
          stopMonitor("Controller did not confirm motion disabled. Input test was not started.",
                      true);
        else
          test_stop_acknowledged = true;
        return;
      }
      if (!monitoring || !pending || envelope.value("command", 0ull) != pending)
        return;
      const auto &body = envelope.at("body");
      if (body.value("status", std::string{}) == "Accepted")
        return;
      if (sentAt.elapsed() >= 1000) {
        stopMonitor("The input reading arrived too late. Restart the test to get a fresh reading.",
                    true);
        return;
      }
      pending = 0;
      if (body.value("status", std::string{}) != "Applied") {
        stopMonitor(QString::fromStdString(body.value("message", std::string("Input read failed"))),
                    true);
        return;
      }
      const auto &input = body.at("details").at("input");
      if (input.at("pin").get<int>() != pin->value())
        throw std::runtime_error("Probe reading belongs to a different input; restart the test");
      const bool active = input.at("active").get<bool>();
      stable = lastActive == int(active) ? stable + 1 : 1;
      lastActive = int(active);
      if (stable >= 2) {
        if (stage == 0 && !active)
          stage = 1;
        else if (stage == 1 && active)
          stage = 2;
        else if (stage == 2 && !active) {
          stage = 3;
          verified = true;
        }
      }
      display(active ? "CONTACT" : "OPEN", active ? "contact" : "open");
      level->setText(QString("Pin %1 · physical %2 · controller inversion %3")
                         .arg(pin->value())
                         .arg(input.at("raw").get<int>() ? "HIGH" : "LOW")
                         .arg(input.value("pin_inverted", false) ? "enabled" : "disabled"));
      showSequence();
      controls();
    } catch (const std::exception &error) {
      if (monitoring || stopping_for_test)
        stopMonitor(QString::fromUtf8(error.what()), true);
    }
  });
  connect(&client_, &ipc::Client::connectionError, &d, [&](const QString &message) {
    if (monitoring || stopping_for_test)
      stopMonitor(message, true);
  });
  auto mappingChanged = [&] {
    verified = false;
    stage = stable = 0;
    showSequence();
    controls();
  };
  connect(pin, &QSpinBox::valueChanged, &d, mappingChanged);
  connect(low, &QCheckBox::toggled, &d, mappingChanged);
  connect(thickness, &QDoubleSpinBox::valueChanged, &d, controls);
  for (auto *n : {firstFeed, secondFeed, firstTravel, secondTravel, retract})
    connect(n, &QDoubleSpinBox::valueChanged, &d, controls);
  connect(passes, &QComboBox::currentIndexChanged, &d, controls);
  showSequence();
  controls();
  if (!unavailable().isEmpty())
    level->setText(can_stop_for_test()
                       ? "Start the input test below; motion will be disabled first."
                       : unavailable());
  auto displayedProbeValues = [&] {
    auto setup = original_config.probe_setup;
    setup["pin_number"] = pin->value();
    setup["plate_thickness"] = thickness->value() > 0 ? Json(thickness->value()) : Json();
    setup["active_low"] = low->isChecked();
    setup["input_verified"] = verified;
    setup["start_delay_s"] = startDelay->value();
    setup["require_contact_test"] = contactTest->isChecked();
    setup["passes"] = passes->currentData().toInt();
    setup["first_feed"] = firstFeed->value();
    setup["second_feed"] = secondFeed->value();
    setup["agreement"] = agreement->value();
    setup["first_travel"] = firstTravel->value();
    setup["second_travel"] = secondTravel->value();
    setup["retract"] = retract->value();
    setup["clearance"] = clearance->value();
    return setup;
  };
  auto initialProbeDisplay = displayedProbeValues();
  auto probeValues = [&] {
    auto setup = displayedProbeValues();
    for (auto it = original_config.probe_setup.begin(); it != original_config.probe_setup.end();
         ++it)
      if (initialProbeDisplay.contains(it.key()) &&
          setup.at(it.key()) == initialProbeDisplay.at(it.key()))
        setup[it.key()] = it.value();
    return setup;
  };
  auto initialProbeValues = probeValues();
  std::optional<MachineConfig> acceptedProfile;
  // Give immediate field feedback without importing the motion-service runtime.
  // The service retains authoritative validation for both save and execution.
  auto validateProbe = [](const Json &setup) {
    auto bounded = [&](const char *key, double low, double high) {
      const auto value = setup.at(key).get<double>();
      if (!std::isfinite(value) || value < low || value > high)
        throw std::runtime_error(std::string("Review probe setting: ") + key);
    };
    for (const auto *key : {"first_travel", "second_travel", "retract", "clearance"})
      bounded(key, .01, 100.);
    for (const auto *key : {"first_feed", "second_feed"})
      bounded(key, 1., 1000.);
    bounded("start_delay_s", 0., 120.);
    bounded("agreement", .001, 5.);
    if (setup.at("passes") == 2 &&
        setup.at("second_travel").get<double>() <= setup.at("retract").get<double>())
      throw std::runtime_error("Second probe travel must exceed the retract distance.");
    if (!setup.at("plate_thickness").is_null())
      bounded("plate_thickness", .001, 100.);
  };
  std::uint64_t profileCommand = 0;
  bool closeAfterSave = false, hardwareWasApplied = false;
  QTimer transactionTimer(&d);
  transactionTimer.setSingleShot(true);
  transactionTimer.setInterval(15000);
  QTimer readTimer(&d);
  readTimer.setSingleShot(true);
  readTimer.setInterval(10000);
  bool uncertainSave = false;
  auto saving = [&](bool on) {
    d.setProperty("savingSettings", on);
    tabs->setEnabled(!on);
    buttons->button(QDialogButtonBox::Cancel)->setEnabled(!on);
    controls();
  };
  auto finishSave = [&] {
    transactionTimer.stop();
    if (acceptedProfile) {
      original_config = *acceptedProfile;
      savedMapping = original_config.hardware;
      initialMappingValues = mappingValues();
      initialProbeDisplay = displayedProbeValues();
      initialProbeValues = probeValues();
      initialRpm = rpm->value();
      for (int axis = 0; axis < 3; ++axis)
        for (int c = 0; c < 5; ++c)
          initialMotors[axis][c] = motorFields[axis][c]->value();
      for (int row = 0; row < 6; ++row)
        for (int axis = 0; axis < 3; ++axis)
          initialOffsets[row][axis] = offsets[row][axis]->value();
      for (int i = 0; i < 32; ++i)
        initialTools[i] = toolLengths[i]->value();
    }
    adoptMapping = false;
    hardwareWasApplied = false;
    saving(false);
    try {
      const auto keys = collectKeys();
      if (keys.keys != savedKeys.keys) {
        persistence::durable_json(options_.data / "keyboard-bindings.json", keys.json());
        keyboard_input_.bindings(keys);
        savedKeys = keys;
      }
    } catch (const std::exception &e) {
      saveError->setText("Machine settings saved; keyboard shortcuts could not be saved: " +
                         QString::fromUtf8(e.what()));
      return;
    }
    saveError->setText("Settings saved.");
    if (closeAfterSave)
      d.accept();
  };
  std::function<void()> saveProfile = [&] {
    try {
      auto proposed = collectProfile();
      const auto probeDraft = probeValues();
      if (probeDraft != initialProbeValues) {
        validateProbe(probeDraft);
        proposed.probe_setup = probeDraft;
      }
      proposed.validate();
      acceptedProfile = proposed;
      if (proposed.to_json() == original_config.to_json()) {
        finishSave();
        return;
      }
      auto nonProbe = proposed;
      nonProbe.probe_setup = original_config.probe_setup;
      if (nonProbe.to_json() != original_config.to_json())
        profileCommand = send({{"action", "settings"},
                               {"config", proposed.to_json()},
                               {"expected_revision", revision}});
      else
        profileCommand = send({{"action", "probe_settings"},
                               {"settings", proposed.probe_setup},
                               {"expected_revision", revision}});
      if (!profileCommand)
        throw std::runtime_error("The motion service is unavailable. Settings were not saved.");
      transactionTimer.start();
      saveError->setText(hardwareWasApplied
                             ? "Controller changes verified. Saving the matching machine profile…"
                             : "Saving settings…");
    } catch (const std::exception &e) {
      saving(false);
      saveError->setText(
          QString(hardwareWasApplied
                      ? "Controller changes were applied, but the profile was not saved: "
                      : "") +
          QString::fromUtf8(e.what()));
    }
  };
  auto apply = [&](bool close) {
    try {
      if (d.property("savingSettings").toBool())
        return;
      if (uncertainSave)
        throw std::runtime_error(
            "The previous save was not confirmed. Close and reopen configuration to read the "
            "current settings; it will not be resent.");
      if (readCommand)
        throw std::runtime_error(
            "Wait for the controller settings readback before applying changes.");
      collectKeys(); // Validate local preferences before any controller/profile write.
      if (revision != status_.value("revision", 0ull))
        throw std::runtime_error("Machine settings changed outside this window. Cancel and reopen "
                                 "to load the current settings.");
      auto proposed = collectProfile();
      const auto probeDraft = probeValues();
      if (probeDraft != initialProbeValues) {
        validateProbe(probeDraft);
        proposed.probe_setup = probeDraft;
      }
      proposed.validate();
      auto nonProbe = proposed;
      nonProbe.probe_setup = original_config.probe_setup;
      if (nonProbe.to_json() != original_config.to_json() && status_.value("armed", false))
        throw std::runtime_error(
            "Disable motion with Reset before changing machine configuration.");
      auto firmware = d.collect_firmware ? d.collect_firmware(proposed) : std::optional<Json>{};
      if (firmware && !canReadFirmware())
        throw std::runtime_error(
            "Connect the same PoKeys with motion disabled before applying controller changes.");
      closeAfterSave = close;
      hardwareWasApplied = false;
      saving(true);
      if (firmware) {
        firmwareCommand = send({{"action", "controller_settings_apply"},
                                {"document", *firmware},
                                {"expected_revision", revision}});
        if (!firmwareCommand)
          throw std::runtime_error("Controller changes were not sent.");
        transactionTimer.start();
        saveError->setText("Applying controller changes and verifying readback…");
      } else
        saveProfile();
    } catch (const std::exception &e) {
      saving(false);
      saveError->setText(QString::fromUtf8(e.what()));
    }
  };
  connect(buttons, &QDialogButtonBox::accepted, &d, [&] { apply(true); });
  connect(buttons->button(QDialogButtonBox::Apply), &QPushButton::clicked, &d,
          [&] { apply(false); });
  auto interrupted = [&](const QString &message) {
    const bool writePending = firmwareCommand || profileCommand;
    readCommand = firmwareCommand = profileCommand = 0;
    transactionTimer.stop();
    readTimer.stop();
    uncertainSave = uncertainSave || writePending;
    saving(false);
    saveError->setText(writePending ? "Save acknowledgement was lost. No changes will be resent. "
                                      "Close and reopen configuration to check the saved values. " +
                                          message
                                    : message);
  };
  connect(&transactionTimer, &QTimer::timeout, &d,
          [&] { interrupted("The motion service did not respond in time."); });
  connect(&readTimer, &QTimer::timeout, &d, [&] {
    readCommand = 0;
    saveError->setText("Controller read timed out. Check the connection, then Refresh controller.");
  });
  connect(&client_, &ipc::Client::connectionError, &d, [&](const QString &message) {
    if (readCommand || firmwareCommand || profileCommand)
      interrupted(message);
  });
  connect(&client_, &ipc::Client::received, &d, [&](const QByteArray &packet) {
    try {
      const auto envelope = Json::parse(packet.toStdString());
      if (envelope.value("kind", std::string{}) != "result")
        return;
      const auto command = envelope.value("command", 0ull);
      const auto &body = envelope.at("body");
      const auto result = body.value("status", std::string{});
      if (result == "Accepted")
        return;
      if (readCommand && command == readCommand) {
        readCommand = 0;
        readTimer.stop();
        if (result != "Applied") {
          saveError->setText(QString::fromStdString(
              body.value("message", std::string("Could not read controller settings."))));
          return;
        }
        if (readBoot != status_.value("boot", std::string{}) ||
            readGeneration != status_.value("generation", 0ull) ||
            readRevision != status_.value("revision", 0ull)) {
          saveError->setText(
              "Connection or settings changed during readback. Refresh before editing.");
          return;
        }
        if (body.value("action", std::string{}) == "configuration") {
          d.receive_mapping(body.at("details").at("configuration"));
          saveError->clear();
        } else if (d.receive_firmware)
          d.receive_firmware(body.at("details").at("snapshot"));
      } else if (firmwareCommand && command == firmwareCommand) {
        firmwareCommand = 0;
        transactionTimer.stop();
        if (result != "Applied") {
          saving(false);
          saveError->setText(QString::fromStdString(
              body.value("message", std::string("Controller changes were not verified."))));
          return;
        }
        ++revision;
        hardwareWasApplied = true;
        adoptMapping = true;
        const auto fresh = body.at("details").at("snapshot");
        d.receive_mapping(fresh.at("configuration").at("core"));
        populate_pokeys_settings(&d, fresh, original_config);
        saveProfile();
      } else if (profileCommand && command == profileCommand) {
        profileCommand = 0;
        transactionTimer.stop();
        if (result != "Applied") {
          saving(false);
          saveError->setText(QString(hardwareWasApplied
                                         ? "Controller changes verified; profile save failed: "
                                         : "") +
                             QString::fromStdString(
                                 body.value("message", std::string("Settings were not saved."))));
          return;
        }
        ++revision;
        finishSave();
      }
    } catch (const std::exception &e) {
      interrupted(QString::fromUtf8(e.what()));
    }
  });
  connect(buttons, &QDialogButtonBox::rejected, &d, &QDialog::reject);
  connect(run, &QPushButton::clicked, &d, [&] {
    try {
      if (revision != status_.value("revision", 0ull))
        throw std::runtime_error(
            "Settings changed while probe review was open. Close and review again.");
      if (collectProfile().to_json() != original_config.to_json())
        throw std::runtime_error("Save other machine-setting changes before starting touch-off.");
      validateProbe(probeValues());
      requested = true;
      d.accept();
    } catch (const std::exception &e) {
      saveError->setText(QString::fromUtf8(e.what()));
    }
  });
  // Keep the existing profile controls alive, but put each setting in its
  // proper configuration window. There is only one draft and one Apply owner.
  auto *hidden = new QWidget(&d);
  hidden->hide();
  while (tabs->count()) {
    auto *w = tabs->widget(0);
    tabs->removeTab(0);
    w->setParent(hidden);
  }
  auto showPage = [&](QWidget *w, const QString &name) { tabs->addTab(w, name); };
  if (!pokeysPage) {
    showPage(machinePage, "Motors");
    showPage(homePage, "Homing / Soft limits");
    showPage(spindlePage, "Spindle");
    showPage(workPage, "Offsets / tools");
    showPage(probePage, "Probe");
    showPage(interfacePage, "Keyboard");
    machineBox->removeWidget(readMapping);
    readMapping->hide();
    mappingSummary->setText("X → Motor 1   ·   Y → Motor 2   ·   Z → Motor 3. Hardware signals are "
                            "in PoKeys57CNC configuration.");
    // Travel belongs with homing and soft limits, not motor acceleration.
    auto *travel = new QHBoxLayout;
    travel->setSpacing(16);
    for (int axis = 0; axis < 3; ++axis) {
      auto *card = new QGroupBox(QString("%1 travel").arg(QChar("XYZ"[axis])));
      auto *range = new QFormLayout(card);
      range->setVerticalSpacing(10);
      travel->addWidget(card);
      for (int col = 3; col < 5; ++col) {
        range->addRow(col == 3 ? "Minimum · mm" : "Maximum · mm", motorFields[axis][col]);
        motorFields[axis][col]->show();
      }
    }
    homeBox->addWidget(heading("Machine travel"));
    homeBox->addLayout(travel);
    homeBox->addWidget(limits);
    homeBox->addWidget(description(
        "Set Home here records the stationary machine reference. X/Y zero is the reference corner; "
        "Z zero is the top of travel. Switch-seeking homing is not implemented."));
    homeBox->addStretch();
    // The familiar control spindle page owns rates/waits; wiring is in PoKeys.
    spindleBox->itemAt(1)->widget()->hide();
    for (int row = 0; row < 2; ++row)
      for (int col = 0; col < 3; ++col)
        if (!(row == 0 && col == 2))
          if (auto *item = spindleGrid->itemAtPosition(row, col))
            item->widget()->hide();
    useSpindle->hide();
    runHigh->hide();
    cwHigh->hide();
    spindleVerified->hide();
    failsafeVerified->hide();
    auto *rpmCell = spindleGrid->itemAtPosition(0, 2)->widget();
    spindleGrid->removeWidget(rpmCell);
    spindleGrid->addWidget(rpmCell, 0, 0, Qt::AlignTop);
    auto readOnDisable = [&] {
      if (!automaticReadAttempted && canReadFirmware()) {
        automaticReadAttempted = true;
        readBoot = status_.value("boot", std::string{});
        readGeneration = status_.value("generation", 0ull);
        readRevision = status_.value("revision", 0ull);
        readCommand = send({{"action", "configuration"}});
        if (readCommand)
          readTimer.start();
      }
    };
    QTimer::singleShot(0, &d, readOnDisable);
    connect(&setupState, &QTimer::timeout, &d, readOnDisable);
  } else {
    tabs->setObjectName("pokeysConfigurationTabs");
    for (const auto &name : QStringList{"PoKeys mapping", "Pulse engine", "PoStep configuration",
                                        "Spindle", "Encoders", "Matrix keyboard", "Pendant",
                                        "Miscellaneous", "Import / export"}) {
      if (name == "Spindle") {
        showPage(spindlePage, name);
        continue;
      }
      auto *w = new QWidget;
      auto *box = new QVBoxLayout(w);
      box->setContentsMargins(10, 8, 10, 8);
      box->setSpacing(8);
      showPage(w, name);
      if (name == "Pulse engine") {
        auto *row = new QHBoxLayout;
        row->addWidget(new QLabel("Probing input"));
        auto *probeSelect = new SetupChoice;
        probeSelect->setObjectName("pulseProbeInput");
        probeSelect->setMinimumWidth(210);
        for (int n = 1; n <= 55; ++n)
          probeSelect->addItem(n == 19 ? "Dedicated PROBE · pin 19" : QString("Pin %1").arg(n), n);
        probeSelect->setCurrentIndex(probeSelect->findData(pin->value()));
        connect(probeSelect, &QComboBox::currentIndexChanged, &d,
                [&, probeSelect](int) { pin->setValue(probeSelect->currentData().toInt()); });
        connect(pin, &QSpinBox::valueChanged, probeSelect,
                [probeSelect](int n) { probeSelect->setCurrentIndex(probeSelect->findData(n)); });
        row->addWidget(probeSelect);
        row->addWidget(low);
        row->addWidget(monitor);
        row->addWidget(indicator);
        row->addStretch();
        box->addLayout(row);
        box->addWidget(level);
      }
      if (name == "Miscellaneous") {
        auto *checks = new QHBoxLayout;
        checks->addWidget(estop);
        checks->addWidget(scales);
        checks->addStretch();
        box->addLayout(checks);
      }
      auto *host = new QVBoxLayout;
      box->addLayout(host, 1);
      d.firmware_hosts[name] = host;
      host->addWidget(description(
          "Connect PoKeys with motion disabled to load these controller settings automatically."));
      host->addStretch();
    }
    ownerNote->setText("Saved spindle/probe settings are available offline. Connected controller "
                       "settings load automatically while motion is disabled.");
    auto *refresh = new QPushButton("Refresh controller");
    refresh->setObjectName("refreshControllerSettings");
    footer->insertWidget(1, refresh);
    auto *official = new QPushButton("Official PoKeys utility…");
    footer->insertWidget(2, official);
    connect(official, &QPushButton::clicked, &d, [&] { vendor_tools(); });
    d.receive_firmware = [&](const Json &snapshot) {
      if (!canReadFirmware()) {
        saveError->setText("Controller state changed. Disable motion before refreshing settings.");
        return;
      }
      const auto serial = snapshot.at("capabilities").at("serial").get<unsigned>();
      if (config_.device_serial && serial != config_.device_serial) {
        saveError->setText("The settings belong to a different controller.");
        return;
      }
      d.receive_mapping(snapshot.at("configuration").at("core"));
      populate_pokeys_settings(&d, snapshot, original_config);
      automaticReadAttempted = true;
      const auto prepared =
          controllers::prepared_pokeys_configuration(mappingSnapshot, mappingValues());
      adoptMapping =
          savedMapping.value("fingerprint", 0u) != prepared.at("fingerprint").get<unsigned>();
      saveError->clear();
      ownerNote->setText(QString("PoKeys %1 · current controller settings loaded. Apply verifies "
                                 "controller changes; Reset remains disabled.")
                             .arg(serial));
    };
    d.reload_firmware = [&] {
      if (!canReadFirmware()) {
        saveError->setText("Connect PoKeys and disable motion to read controller settings.");
        return;
      }
      if (d.property("savingSettings").toBool() || readCommand)
        return;
      automaticReadAttempted = true;
      try {
        if (d.collect_firmware && d.collect_firmware(collectProfile())) {
          saveError->setText("Apply or cancel your controller edits before refreshing.");
          return;
        }
      } catch (const std::exception &e) {
        saveError->setText(e.what());
        return;
      }
      readBoot = status_.value("boot", std::string{});
      readGeneration = status_.value("generation", 0ull);
      readRevision = status_.value("revision", 0ull);
      saveError->setText("Reading controller settings…");
      readCommand = send({{"action", "controller_settings_read"}});
      if (readCommand)
        readTimer.start();
      if (!readCommand)
        saveError->setText("The motion service is unavailable. Settings were not read.");
    };
    connect(refresh, &QPushButton::clicked, &d, [&] { d.reload_firmware(); });
    connect(&setupState, &QTimer::timeout, &d, [&] {
      if (!automaticReadAttempted && canReadFirmware())
        d.reload_firmware();
    });
    QTimer::singleShot(0, &d, [&] {
      const auto pending = property("setupFullControllerSnapshot").toByteArray();
      setProperty("setupFullControllerSnapshot", QVariant());
      if (!pending.isEmpty()) {
        try {
          d.receive_firmware(Json::parse(pending.toStdString()));
        } catch (const std::exception &e) {
          saveError->setText(e.what());
        }
      } else if (canReadFirmware())
        d.reload_firmware();
    });
  }
  const auto target = section == "Machine"        ? "Motors"
                      : section == "Work & tools" ? "Offsets / tools"
                      : section == "Interface"    ? "Keyboard"
                                                  : section;
  for (int i = 0; i < tabs->count(); ++i)
    if (tabs->tabText(i) == target)
      tabs->setCurrentIndex(i);
  for (auto *button : d.findChildren<QPushButton *>()) {
    button->setAutoDefault(false);
    button->setDefault(false);
  }
  const auto decision = d.exec();
  poll.stop();
  setupState.stop();
  if (decision == QDialog::Accepted && requested) {
    const auto command =
        send({{"action", "probe"}, {"settings", probeValues()}, {"expected_revision", revision}});
    if (command)
      probe_progress(command);
  }
}
void Console::probe_progress(std::uint64_t command) {
  QDialog dialog(this);
  dialog.setWindowTitle("Z touch-off · spindle off");
  dialog.setObjectName("probeProgress");
  dialog.setMinimumWidth(560);
  auto *layout = new QVBoxLayout(&dialog);
  layout->setSpacing(16);
  auto *phase = new QLabel("Starting selected probe sequence");
  phase->setObjectName("runState");
  layout->addWidget(phase);
  auto *message = new QLabel(
      "Keep clear of Z travel. Follow the selected precheck and approach-delay prompts.");
  message->setWordWrap(true);
  layout->addWidget(message);
  auto *position = new QLabel;
  position->setObjectName("machineValue");
  layout->addWidget(position);
  // Large lamp that turns green the moment the probe input sees contact.
  auto *contact = new QLabel;
  contact->setObjectName("probeContactLamp");
  contact->setAlignment(Qt::AlignCenter);
  contact->setMinimumHeight(48);
  auto show_contact = [contact](bool touching) {
    contact->setText(touching ? "PROBE CONTACT" : "Probe open");
    contact->setProperty("contact", touching);
    contact->setStyleSheet(theme_stylesheet(
        touching ? "background:#2A8F4F;color:#FFFFFF;border-radius:4px;font-weight:700;font-size:18px;"
                 : "background:#303A42;color:#C2CCD3;border-radius:4px;font-size:15px;"));
  };
  show_contact(false);
  layout->addWidget(contact);
  auto *stop = new QPushButton("STOP PROBING · Esc");
  stop->setObjectName("stop");
  stop->setMinimumHeight(44);
  layout->addWidget(stop);
  auto *close = new QPushButton("Close");
  close->setEnabled(false);
  layout->addWidget(close);
  bool finished = false;
  connect(stop, &QPushButton::pressed, &dialog, [this, message, &finished] {
    if (!finished) {
      stop_now();
      message->setText("Stopping probing… waiting for confirmation.");
    }
  });
  connect(close, &QPushButton::clicked, &dialog, &QDialog::accept);
  connect(&client_, &ipc::Client::received, &dialog, [&](const QByteArray &bytes) {
    try {
      const auto e = Json::parse(bytes.toStdString());
      const auto &body = e.at("body");
      if (e.at("kind") == "telemetry" && body.value("operation", 0ull) == command && !finished) {
        const auto progress = body.value("probe", Json::object());
        phase->setText(QString::fromStdString(progress.value("phase", std::string("Z touch-off"))));
        message->setText(QString::fromStdString(
            progress.value("message", body.value("message", std::string{}))));
        position->setText("Machine  " + xyz(body.value("machine", Vec3{})));
        if (progress.contains("active") && progress.at("active").is_boolean())
          show_contact(progress.at("active").get<bool>());
      } else if (e.at("kind") == "result" && e.value("command", 0ull) == command &&
                 body.value("status", std::string{}) != "Accepted") {
        finished = true;
        const bool complete = body.value("status", std::string{}) == "Applied" &&
                              body.value("details", Json::object()).contains("second_contact");
        phase->setText(complete ? "Work Z saved" : "Probing stopped");
        message->setText(QString::fromStdString(body.value("message", std::string{})) +
                         (complete ? "\nRemove the plate before jogging or running G-code."
                                   : "\nReview the displayed work Z before continuing."));
        stop->setEnabled(false);
        close->setEnabled(true);
      }
    } catch (const std::exception &error) {
      message->setText(QString::fromUtf8(error.what()));
    }
  });
  connect(&client_, &ipc::Client::connectionError, &dialog, [&](const QString &error) {
    phase->setText("Connection lost");
    message->setText(error + "\nUse the physical E-stop if needed. Work zero is unconfirmed.");
    close->setEnabled(true);
  });
  dialog.exec();
  if (!finished)
    stop_now();
}
void Console::controller_review() { machine_setup("PoKeys mapping"); }
void Console::recover() {
  release_jog();
  auto phase = status_.value("phase", std::string{});
  if (phase == "Running" || phase == "Pausing" || phase == "Paused" || phase == "Finishing" ||
      phase == "Planning") {
    log("Stop the active cycle before loading a previous job", true);
    return;
  }
  const auto root = options_.data;
  const auto engine = options_.engine;
  // Before connection, match the service's retained physical record; simulator
  // fixtures remain isolated. Current setup review still gates any later run.
  bool physical = status_.value("connected", false) ? status_.value("physical", false)
                                                    : !options_.simulation_only;
  auto *w = new QFutureWatcher<Json>(this);
  connect(w, &QFutureWatcher<Json>::finished, this, [this, w] {
    auto record = w->result();
    w->deleteLater();
    try {
      if (record.contains("error"))
        throw std::runtime_error(record.at("error").get<std::string>());
      auto phase = status_.value("phase", std::string{});
      if (phase == "Running" || phase == "Pausing" || phase == "Paused" || phase == "Finishing" ||
          phase == "Planning")
        throw std::runtime_error("A cycle started while recovery was loading; "
                                 "stop it before loading a previous job");
      std::optional<projects::Project> recoveredProject;
      std::size_t operationIndex{};
      if (record.contains("recovery_project")) {
        recoveredProject = projects::Project::from_json(record.at("recovery_project"));
        operationIndex = record.at("recovery_operation_index").get<std::size_t>();
      }
      const auto contextBlocker = [&] {
        auto reason = persistence::recovery_context_blocker(
            record, config_, status_.value("reference", Vec3{}), status_.value("physical", false),
            record.at("current_engine_hash").get<std::string>());
        auto add = [&](const std::string &why) {
          if (!why.empty()) {
            if (!reason.empty())
              reason += '\n';
            reason += why;
          }
        };
        add(record.value("project_recovery_blocker", std::string{}));
        if (recoveredProject) {
          const auto &operation = recoveredProject->operations.at(operationIndex);
          // Recovery may restore inhibition, never remove it to match a job.
          const bool effectiveAirRun =
              status_.value("air_run", true) || record.value("air_run", true);
          const Json context = {{"config_signature", planner::config_signature(config_)},
                                {"fixture", config_.active_fixture},
                                {"tool", operation.tool},
                                {"air_run", effectiveAirRun},
                                {"physical", status_.value("physical", false)},
                                {"reference", status_.at("reference")}};
          if (operation.context != context)
            add("The project operation's reviewed machine, fixture, tool, Home, controller mode or "
                "Air run context differs from the current setup");
        }
        return reason;
      };
      const auto reason = contextBlocker();
      const bool projectBound = reason.empty() && recoveredProject.has_value();
      auto progress = record.value("progress", Json::object());
      if (progress.empty())
        progress = {{"last_submitted_line", record.value("last_submitted_line", 0u)}};
      const auto suggested = std::max(1u, progress.value("suggested_restart_line", 1u));
      const auto progressReview =
          progress.contains("confirmed_complete_line")
              ? QString("Last submitted: L%1\nConfirmed complete through: L%2\n"
                        "Checkpoint: L%3 (%4)\nSuggested line for review: L%5\n\n"
                        "Confirmed completion uses consumed commanded-pulse evidence, not encoder "
                        "feedback. "
                        "A checkpoint can be partway through its source line. %6\n\n"
                        "Loading generates a preview only. Verify the physical position and review "
                        "the restart line before Cycle Start.")
                    .arg(progress.value("last_submitted_line",
                                        record.value("last_submitted_line", 0u)))
                    .arg(progress.value("confirmed_complete_line", 0u))
                    .arg(progress.value("checkpoint_line", 0u))
                    .arg(QString::fromStdString(
                        progress.value("checkpoint_kind", std::string("unknown"))))
                    .arg(suggested)
                    .arg(QString::fromStdString(progress.value("uncertainty", std::string{})))
              : QString("Last submitted only: L%1. This older record has no confirmed completion "
                        "or checkpoint evidence.\n\n"
                        "Loading generates a preview only. Verify physical position and explicitly "
                        "review a safe restart line. No motion starts now.")
                    .arg(progress.value("last_submitted_line", 0u));
      if (!reason.empty()) {
        auto decision = QMessageBox::question(
            this, "Previous job context changed",
            QString::fromStdString(reason) + "\n\n" + progressReview +
                "\n\nLoad the source as a new job using the current setup? "
                "It will be detached from the project operation. The project history "
                "and completion state stay unchanged, and the previous restart origin will not be "
                "applied.");
        if (decision != QMessageBox::Yes)
          return;
      } else if (projectBound) {
        const auto &operation = recoveredProject->operations.at(operationIndex);
        const auto review =
            QString("Project: %1\nInterrupted operation: %2\nOriginal program start: %3\n\n"
                    "Verify the stock side, pins, clamps, fixture and cutter before loading this "
                    "operation. "
                    "The saved project link and original program start will be retained for "
                    "restart review. "
                    "No motion starts now.\n\n%4")
                .arg(QString::fromStdString(recoveredProject->title),
                     QString::fromStdString(operation.title),
                     xyz(as_vec3(record.at("original_start"), "Original start")), progressReview);
        if (QMessageBox::question(this, "Review interrupted project operation", review) !=
            QMessageBox::Yes)
          return;
      } else if (QMessageBox::question(this, "Review previous job", progressReview) !=
                 QMessageBox::Yes)
        return;
      const auto currentPhase = status_.value("phase", std::string{});
      if (currentPhase == "Running" || currentPhase == "Planning" || currentPhase == "Paused" ||
          currentPhase == "Pausing" || currentPhase == "Finishing" || jog_command_ ||
          keyboard_step_command_)
        throw std::runtime_error(
            "Motion started during recovery review; stop it before loading the previous job");
      if (reason.empty() && !contextBlocker().empty())
        throw std::runtime_error("The setup changed during recovery review; load the previous job "
                                 "again to review its current context");
      // Recovery can enable inhibition, but never turns a current air run off.
      if (record.value("air_run", true))
        send({{"action", "air_run"}, {"enabled", true}});
      const auto originalStart =
          reason.empty()
              ? std::optional<Vec3>(as_vec3(record.at("original_start"), "Original start"))
              : std::nullopt;
      std::string operationId, operationFingerprint;
      std::uint64_t projectRevision{};
      if (projectBound) {
        project_ = *recoveredProject;
        project_file_ = path_from_utf8(record.at("project").at("path").get<std::string>());
        operationId = project_->operations.at(operationIndex).id;
        operationFingerprint = projects::operation_fingerprint(*project_, operationIndex);
        projectRevision = project_->revision;
      }
      load_file(QString::fromStdString(record.at("source_path").get<std::string>()), operationId,
                projectRevision, operationFingerprint, originalStart);
      recovery_line_ = reason.empty() ? suggested : 1u;
      recovery_progress_ = progress;
      recovery_label_->setPlainText(
          progress.contains("confirmed_complete_line")
              ? QString(
                    "Submitted L%1 · Confirmed complete through L%2\nCheckpoint L%3 may be inside "
                    "the line. Suggested review L%4.\nVerify physical position before Cycle Start.")
                    .arg(progress.value("last_submitted_line", 0u))
                    .arg(progress.value("confirmed_complete_line", 0u))
                    .arg(progress.value("checkpoint_line", 0u))
                    .arg(*recovery_line_)
              : QString("Last submitted only: L%1. Completion evidence unavailable.\nVerify "
                        "physical position and review a safe restart line.")
                    .arg(progress.value("last_submitted_line", 0u)));
      log(progress.contains("confirmed_complete_line")
              ? QString("Previous outcome: %1. Submitted L%2; confirmed complete through L%3. "
                        "Review restart L%4 before motion.")
                    .arg(QString::fromStdString(record.value("outcome", std::string{})))
                    .arg(progress.value("last_submitted_line",
                                        record.value("last_submitted_line", 0u)))
                    .arg(progress.value("confirmed_complete_line", 0u))
                    .arg(*recovery_line_)
              : QString("Previous job loaded. Last submitted only: L%1; completion evidence "
                        "unavailable. Review a safe restart line.")
                    .arg(progress.value("last_submitted_line", 0u)));
    } catch (const std::exception &error) {
      log(QString::fromUtf8(error.what()), true);
    }
  });
  w->setFuture(QtConcurrent::run([root, physical, engine] {
    try {
      auto folder = physical ? root : root / "simulation";
      auto record = persistence::read_json(folder / "last-program.json");
      if (record.is_null())
        record = persistence::read_json(folder / "recovery.json");
      if (record.is_null()) {
        record = persistence::legacy_recovery(root / "legacy");
        if (record.is_null())
          throw std::runtime_error("No previous job has been saved");
        auto file =
            root / "recovery-staged" / (record.at("source_hash").get<std::string>() + ".nc");
        persistence::durable_bytes(file, record.at("source").get<std::string>());
        record.erase("source");
        record["source_path"] = path_to_utf8(file);
      }
      auto file = record.at("source_path").get<std::string>();
      if (file.empty())
        throw std::runtime_error("The last operation was not a saved G-code file job");
      if (file_sha256(file) != record.at("source_hash").get<std::string>())
        throw std::runtime_error("Saved program checksum differs; recovery refused");
      record["current_engine_hash"] = file_sha256(path_to_utf8(engine));
      if (record.contains("project")) {
        try {
          const auto &binding = record.at("project");
          const auto path = path_from_utf8(binding.at("path").get<std::string>());
          auto project = projects::load_project(path);
          if (project.id != binding.at("id").get<std::string>())
            throw std::runtime_error("The saved project identity no longer matches this job");
          const auto operationId = binding.at("operation_id").get<std::string>();
          const auto operation =
              std::find_if(project.operations.begin(), project.operations.end(),
                           [&](const auto &candidate) { return candidate.id == operationId; });
          if (operation == project.operations.end())
            throw std::runtime_error("The saved project operation no longer exists");
          const auto index = std::size_t(operation - project.operations.begin());
          if (operation->status != projects::OperationStatus::Interrupted)
            throw std::runtime_error("The project operation is " +
                                     projects::status_name(operation->status) +
                                     ", not an unchanged interrupted operation");
          const auto fingerprint = binding.at("execution_fingerprint").get<std::string>();
          if (fingerprint.empty() || operation->execution_fingerprint != fingerprint ||
              projects::operation_fingerprint(project, index) != fingerprint)
            throw std::runtime_error(
                "The project execution context changed since this job was interrupted");
          if (operation->source.sha256 != record.at("source_hash").get<std::string>())
            throw std::runtime_error(
                "The project operation's source identity differs from the saved program");
          const auto blockers = projects::operation_blockers(project, index, path);
          if (!blockers.empty())
            throw std::runtime_error(blockers.front());
          record["recovery_project"] = project.to_json();
          record["recovery_operation_index"] = index;
        } catch (const std::exception &error) {
          record["project_recovery_blocker"] = error.what();
        }
      }
      return record;
    } catch (const std::exception &e) {
      return Json{{"error", e.what()}};
    }
  }));
}
void Console::restart_review() {
  if (!plan_) {
    log("Generate the original toolpath before reviewing a line restart", true);
    return;
  }
  release_jog();
  try {
    auto point =
        programs::restart_point(*plan_, from_line_->value(), config_, config_.get_work_offset());
    QString text = "Selected line " + QString::number(point.line) +
                   "\nRequired machine start: " + xyz(point.position) + "\n" +
                   QString::fromStdString(point.description) +
                   "\n\n" +
                   QString::fromStdString(
                       programs::restart_approach(*plan_, point, status_.value("machine", Vec3{}),
                                                  config_)
                           .description) +
                   "\nNothing moves until you press Cycle Start and confirm.";
    if (recovery_progress_.contains("confirmed_complete_line")) {
      text += QString("\n\nRetained evidence: submitted L%1; confirmed complete through L%2; "
                      "checkpoint L%3. "
                      "The checkpoint can be inside a line and is not encoder-verified position.")
                  .arg(recovery_progress_.value("last_submitted_line", 0u))
                  .arg(recovery_progress_.value("confirmed_complete_line", 0u))
                  .arg(recovery_progress_.value("checkpoint_line", 0u));
      if (recovery_progress_.contains("checkpoint_machine"))
        text += "\nCheckpoint machine position: " +
                xyz(as_vec3(recovery_progress_.at("checkpoint_machine"), "Checkpoint machine"));
    } else if (!recovery_progress_.empty())
      text += QString("\n\nLast submitted only: L%1. No confirmed completion or checkpoint "
                      "evidence is available.")
                  .arg(recovery_progress_.value("last_submitted_line", 0u));
    QMessageBox::information(this, "Line restart review", text);
  } catch (const std::exception &e) {
    log(e.what(), true);
  }
}
void Console::vendor_tools() {
  release_jog();
  if (status_.value("connected", false)) {
    QMessageBox::information(
        this, "PoKeys configuration utility",
        "Disconnect ContourCNC before opening the vendor utility. After "
        "configuration, reconnect and review the saved mapping before enabling "
        "motion.");
    return;
  }
  QStringList candidates;
  const auto preference = options_.data / "vendor-tools.json";
  try {
    const auto saved = persistence::read_json(preference);
    if (saved.is_object())
      candidates << QString::fromStdString(saved.value("pokeys", std::string{}));
  } catch (const std::exception &error) {
    log(error.what(), true);
  }
  for (const auto &base :
       {qEnvironmentVariable("ProgramW6432"), qEnvironmentVariable("ProgramFiles"),
        qEnvironmentVariable("ProgramFiles(x86)"), QString("C:/Program Files"),
        QString("C:/Program Files (x86)")}) {
    if (base.isEmpty())
      continue;
    candidates << QDir(base).filePath("PoLabs/PoKeys/PoKeys.exe")
               << QDir(base).filePath("PoKeys/PoKeys.exe");
  }
  QString candidate;
  for (const auto &path : candidates)
    if (QFileInfo(path).isFile() && QFileInfo(path).isExecutable()) {
      candidate = QFileInfo(path).absoluteFilePath();
      break;
    }
  if (candidate.isEmpty())
    candidate = QFileDialog::getOpenFileName(
        this, "Locate the official PoKeys configuration utility", {}, "Windows executable (*.exe)");
  if (candidate.isEmpty())
    return;
  if (!QFileInfo(candidate).isFile() || !QFileInfo(candidate).isExecutable() ||
      !QProcess::startDetached(candidate, {}, QFileInfo(candidate).absolutePath())) {
    log("Could not open the selected PoKeys utility: " + candidate, true);
    return;
  }
  try {
    persistence::durable_json(preference, {{"pokeys", candidate.toStdString()}});
  } catch (const std::exception &error) {
    log(error.what(), true);
  }
  log("Vendor utility opened. Close it before reconnecting ContourCNC.");
}
void Console::read_keyboard_preferences() {
  try {
    auto saved = persistence::read_json(options_.data / "keyboard-bindings.json");
    if (saved.is_object())
      keyboard_input_.bindings(KeyboardBindings::from_json(saved));
  } catch (const std::exception &e) {
    log(QString("Keyboard defaults restored: ") + e.what(), true);
  }
}
void Console::keyboard_settings() { machine_setup("Interface"); }
void Console::toolchange_dialog() {
  release_jog();
  QDialog d(this);
  d.setObjectName("toolChangeDialog");
  d.setWindowTitle("Manual tool change / park");
  auto *v = new QVBoxLayout(&d);
  auto *note = new QLabel(
      "Park raises Z to the entered machine clearance, then moves XY and leaves the spindle off. "
      "After changing the cutter, re-establish its work Z at the same datum. Return XY and lower Z "
      "are separate explicit actions.");
  note->setWordWrap(true);
  v->addWidget(note);
  auto *form = new QFormLayout;
  auto pos = status_.value("machine", Vec3{});
  auto *x = number(pos[0], -100000, 100000), *y = number(pos[1], -100000, 100000);
  auto *z = number(config_.maximum[2], -100000, 100000);
  auto *feed = number(std::min(1000., jog_feed_->value()), 1., 10000., 0);
  form->addRow("Park machine X · mm", x);
  form->addRow("Park machine Y · mm", y);
  form->addRow("Clearance machine Z · mm", z);
  form->addRow("Positioning feed · mm/min", feed);
  v->addLayout(form);
  auto *state = new QLabel;
  state->setWordWrap(true);
  v->addWidget(state);
  auto *park = new QPushButton("Park for tool change"),
       *xy = new QPushButton("Return XY at clearance"),
       *confirm = new QPushButton("Confirm tool Z re-established"),
       *lower = new QPushButton("Lower Z to departure work height");
  for (auto *b : {park, xy, confirm, lower})
    v->addWidget(b);
  auto *cancelReturn = new QPushButton("Discard saved return (no motion)");
  v->addWidget(cancelReturn);
  connect(cancelReturn, &QPushButton::clicked, &d, [&] {
    if (QMessageBox::question(
            &d, "Discard return",
            "Discard the saved tool-change return route? This does not move the machine.") ==
        QMessageBox::Yes)
      send({{"action", "toolchange_cancel"}});
  });
  auto *close = new QDialogButtonBox(QDialogButtonBox::Close);
  v->addWidget(close);
  connect(close, &QDialogButtonBox::rejected, &d, &QDialog::reject);
  auto refresh = [&] {
    auto tc = status_.value("toolchange", Json::object());
    state->setText(
        QString::fromStdString(tc.value("message", std::string("No saved tool-change departure"))));
    const bool idle =
        status_.value("phase", std::string{}) == "Ready" && status_.value("armed", false);
    const bool active = tc.value("active", false);
    park->setEnabled(idle && !active);
    xy->setEnabled(idle && active);
    confirm->setEnabled(active && (idle || !status_.value("armed", false)));
    lower->setEnabled(idle && active && tc.value("return_xy_complete", false) &&
                      tc.value("tool_z_reestablished", false));
  };
  connect(park, &QPushButton::clicked, &d, [&] {
    if (QMessageBox::question(&d, "Park tool",
                              "Move up to the specified machine Z, then to park XY? Confirm the "
                              "route clears the stock and clamps.") == QMessageBox::Yes)
      send({{"action", "toolchange_park"},
            {"safe_z_mm", z->value()},
            {"x_mm", x->value()},
            {"y_mm", y->value()},
            {"feed_mm_min", feed->value()}});
  });
  connect(xy, &QPushButton::clicked, &d, [&] {
    if (QMessageBox::question(&d, "Return XY",
                              "Raise to saved clearance and return XY? Z remains at clearance.") ==
        QMessageBox::Yes)
      send({{"action", "toolchange_return_xy"}});
  });
  connect(confirm, &QPushButton::clicked, &d, [&] {
    if (QMessageBox::question(&d, "Confirm tool Z",
                              "Have you re-established the new cutter's work Z at the same "
                              "physical datum? This confirmation does not perform touch-off.") ==
        QMessageBox::Yes)
      send({{"action", "toolchange_confirm_length"}, {"touch_off_confirmed", true}});
  });
  connect(lower, &QPushButton::clicked, &d, [&] {
    if (QMessageBox::question(&d, "Lower to departure work Z",
                              "Lower the new cutter to the saved departure work Z? Check the "
                              "cutter and clear the route before confirming.") == QMessageBox::Yes)
      send({{"action", "toolchange_return_z"}});
  });
  QTimer timer;
  timer.setInterval(200);
  connect(&timer, &QTimer::timeout, &d, refresh);
  refresh();
  timer.start();
  d.resize(570, 440);
  d.exec();
}
} // namespace contour::ui
