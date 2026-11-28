#include <contour/ui.hpp>
#include <QApplication>
#include <QBoxLayout>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSaveFile>
#include <QTabWidget>
#include <QMessageBox>
#include <QProgressBar>
#include <QToolButton>
#include <algorithm>
#include <string_view>

namespace contour::ui {
using namespace domain;
namespace {
QString value(const Json &j, const char *key, const QString &suffix = {}) {
  if (!j.contains(key) || j.at(key).is_null()) return "Unavailable";
  const auto &v = j.at(key);
  return QString::fromStdString(v.is_string() ? v.get<std::string>() : v.dump()) + suffix;
}
QString formatted(const Json &j) { return QString::fromStdString(j.dump(2)); }
void state_label(QLabel *label, const QString &text, const char *state) {
  label->setText(text);
  const QString style = std::string_view(state) == "ready" ?
    "background:#243B2E;color:#B7DCC1;" : std::string_view(state) == "error" ?
    "background:#4E2F32;color:#F4BBC1;" : std::string_view(state) == "warning" ?
    "background:#30281C;color:#EDCE99;" : "background:#303A42;color:#C2CCD3;";
  const bool light=qApp->property("contourLightTheme").toBool();
  if (label->property("state").toString() != state || label->property("lightTheme").toBool()!=light) {
    label->setProperty("state", state);
    label->setProperty("lightTheme",light);
    label->setStyleSheet(theme_stylesheet(style + "border-radius:3px;padding:5px 8px;"));
  }
}
}
void Console::diagnostics_dialog() {
  release_jog();
  QDialog d(this);
  d.setObjectName("diagnosticsDialog");
  d.setWindowTitle("Diagnostics · cached controller evidence");
  d.resize(820, 700);
  auto *layout = new QVBoxLayout(&d);
  auto *age = new QLabel;
  age->setObjectName("diagnosticsAge");
  age->setWordWrap(true);
  layout->addWidget(age);
  auto *tabs = new QTabWidget;
  layout->addWidget(tabs);
  auto *summary = new QWidget;
  auto *form = new QFormLayout(summary);
  std::map<std::string, QLabel *> fields;
  for (auto [key, title] : {std::pair{"identity", "Controller"}, {"connection", "Connection"},
       {"motion", "Motion"}, {"spindle", "Spindle"}, {"probe", "Probe"}, {"limits", "Limits"},
       {"buffer", "Motion ahead · host estimate"}, {"buffer_age", "Buffer sample"}, {"pc_margin", "PC timing margin"},
       {"feed", "Programmed / target feed"}, {"runtime", "Run time"}}) {
    auto *label = new QLabel;
    label->setWordWrap(true); label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    label->setObjectName(QString("diagnostics_%1").arg(key));
    fields.emplace(key, label); form->addRow(title, label);
  }
  auto *bufferGauge = new QProgressBar;
  bufferGauge->setObjectName("diagnosticsBufferGauge");
  bufferGauge->setRange(0, 1000);
  bufferGauge->setFormat("Host estimate · %v ms of 1,000 ms display scale");
  bufferGauge->setAccessibleName("Estimated acknowledged motion ahead, not controller occupancy");
  form->insertRow(7, bufferGauge);
  auto *explanation = new QLabel("Effective feed is the planner target after override, not encoder feedback. "
    "Buffer time is estimated from acknowledged movement; an empty display is not a zero reading.");
  explanation->setWordWrap(true); form->addRow(explanation);
  tabs->addTab(summary, "Overview");
  auto *inputPage = new QWidget;
  auto *inputLayout = new QVBoxLayout(inputPage);
  auto *lamps = new QGridLayout;
  auto *probeLamp = new QLabel("Unavailable"); probeLamp->setObjectName("diagnosticProbeLamp");
  lamps->addWidget(new QLabel("Probe · cached sample"),0,0); lamps->addWidget(probeLamp,0,1,1,3);
  std::array<std::array<QLabel *,3>,3> axisLamps{};
  for(int axis=0;axis<3;++axis) lamps->addWidget(new QLabel(QString(QChar("XYZ"[axis]))),1,axis+1);
  const char *inputNames[]{"Home", "Limit negative", "Limit positive"};
  for(int row=0;row<3;++row) {
    lamps->addWidget(new QLabel(inputNames[row]),row+2,0);
    for(int axis=0;axis<3;++axis) {
      auto *lamp=axisLamps[row][axis]=new QLabel("Unavailable");
      lamp->setObjectName(QString("diagnosticInput_%1_%2").arg(row).arg(axis));
      lamp->setAlignment(Qt::AlignCenter); lamps->addWidget(lamp,row+2,axis+1);
    }
  }
  inputLayout->addLayout(lamps);
  auto *inputAge = new QLabel; inputAge->setWordWrap(true); inputLayout->addWidget(inputAge);
  auto *inputs = new QPlainTextEdit;
  inputs->setReadOnly(true); inputs->setObjectName("diagnosticsInputs");
  auto *rawInputs = new QToolButton;
  rawInputs->setText("Raw input evidence"); rawInputs->setCheckable(true);
  rawInputs->setToolButtonStyle(Qt::ToolButtonTextBesideIcon); rawInputs->setArrowType(Qt::RightArrow);
  inputLayout->addWidget(rawInputs);
  inputs->hide(); inputLayout->addWidget(inputs,1);
  connect(rawInputs,&QToolButton::toggled,&d,[=](bool visible){inputs->setVisible(visible);rawInputs->setArrowType(visible?Qt::DownArrow:Qt::RightArrow);});
  tabs->addTab(inputPage, "Inputs");
  auto *timing = new QPlainTextEdit; timing->setReadOnly(true);
  auto *advanced = new QToolButton;
  advanced->setObjectName("diagnosticsAdvanced"); advanced->setText("Advanced · raw published snapshot");
  advanced->setCheckable(true); advanced->setArrowType(Qt::RightArrow);
  advanced->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  layout->addWidget(advanced); timing->hide(); timing->setMaximumHeight(210); layout->addWidget(timing);
  connect(advanced,&QToolButton::toggled,&d,[=](bool visible){timing->setVisible(visible);advanced->setArrowType(visible?Qt::DownArrow:Qt::RightArrow);});
  auto *events = new QPlainTextEdit; events->setReadOnly(true);
  events->setObjectName("diagnosticsEvents"); tabs->addTab(events, "Event history");
  auto *row = new QHBoxLayout;
  auto *sample = new QPushButton("Read idle inputs once");
  sample->setObjectName("diagnosticsReadInputs");
  sample->setToolTip("Explicit request to the motion service owner. Available only while connected, idle and disabled.");
  auto *exportReport = new QPushButton("Export support report");
  row->addWidget(sample); row->addStretch(); row->addWidget(exportReport); layout->addLayout(row);
  auto *close = new QDialogButtonBox(QDialogButtonBox::Close);
  connect(close, &QDialogButtonBox::rejected, &d, &QDialog::reject); layout->addWidget(close);
  auto refresh = [&] {
    const auto elapsed = telemetry_age_.isValid() ? telemetry_age_.elapsed() : -1;
    age->setText(elapsed < 0 ? "No telemetry received · values unavailable"
      : QString("Published snapshot age %1 ms · %2").arg(elapsed)
          .arg(elapsed > 1000 ? "STALE — reconnect/status updates required" : "cached snapshot"));
    const auto identity = status_.value("controller_identity",Json::object());
    const auto capabilities = status_.value("capabilities",Json::object());
    fields["identity"]->setText(!status_.value("connected",false) ? "No controller connected" :
      !status_.value("physical",false) ? "Simulator · no physical controller" :
      QString("PoKeys · serial %1 · firmware %2")
        .arg(value(identity,"serial"),value(capabilities,"firmware")));
    const bool current = elapsed >= 0 && elapsed <= 1000;
    const bool connected = status_.value("connected", false);
    const bool usable = current && connected;
    const auto phase = status_.value("phase", std::string{});
    state_label(fields["connection"], !current ? "Status unavailable or stale" : !connected ? "Disconnected" :
      status_.value("physical",false) ? "Controller connected" : "Simulator connected",
      !usable ? "warning" : "ready");
    const auto motion = !usable ? QString("Unavailable · latest state: ") + value(status_,"phase") :
      phase == "Running" ? "Running G-code" : phase == "Jogging" ? "Jogging" :
      phase == "Paused" ? "Paused · waiting for Resume" : phase == "Pausing" ? "Slowing to pause" :
      phase == "Finishing" ? "Finishing buffered motion" : phase == "Planning" ? "Preparing motion" :
      phase == "Fault" || phase == "Error" ? "Fault · inspect the event history" :
      phase == "Stopped" ? "Stopped · review before restarting" :
      status_.value("armed", false) ? "Enabled · ready for commands" : "Disabled";
    state_label(fields["motion"],motion,!usable ? "warning" : phase == "Fault" || phase == "Error" ? "error" :
      phase == "Paused" || phase == "Pausing" ? "warning" : status_.value("armed",false) ? "ready" : "neutral");
    const auto buffer = status_.value("buffer", Json::object());
    fields["buffer"]->setText(buffer.contains("estimated_horizon_us")
      ? QString("~%1 ms · not measured queue occupancy").arg(buffer.value("estimated_horizon_us", 0.) / 1000., 0, 'f', 1)
      : "Unavailable");
    fields["buffer_age"]->setText(buffer.contains("sample_age_us")
      ? QString("%1 ms%2").arg(buffer.value("sample_age_us", 0.) / 1000. + std::max<qint64>(0, elapsed), 0, 'f', 0)
          .arg(buffer.value("sample_age_us", 0.) / 1000. + elapsed > 250 ? " · STALE" : "") : "Unavailable");
    {
      // How close this PC came to the controller's two limits: its 300 ms communication
      // watchdog and the 128 ms of motion it can hold.
      const auto latency = status_.value("latency", Json::object());
      const double pause = latency.value("longest_pause_session_ms", 0.);
      const bool hasMargin = latency.contains("smallest_buffer_session_ms") &&
                             latency.at("smallest_buffer_session_ms").is_number();
      const double margin = hasMargin ? latency.at("smallest_buffer_session_ms").get<double>() : 0.;
      const bool watchdog = latency.contains("watchdog_ms") && latency.at("watchdog_ms").is_number();
      QString text = pause <= 0. && !hasMargin ? QString("No enabled motion yet in this connection")
        : QString("Longest PC pause %1 ms%2").arg(pause, 0, 'f', 0)
            .arg(watchdog ? " (controller stops at 300 ms)" : "");
      if (hasMargin)
        text += QString(" · smallest motion reserve %1 ms").arg(margin, 0, 'f', 0);
      if (latency.contains("high_priority") && !latency.value("high_priority", false))
        text += " · high priority refused by Windows";
      const bool tight = pause >= 150. || (hasMargin && margin <= 40.);
      state_label(fields["pc_margin"], text, tight ? "warning" : pause > 0. || hasMargin ? "ready" : "neutral");
      fields["pc_margin"]->setToolTip("Worst values since this controller connection. A long pause or a small "
                                      "reserve means other programs or the disk delayed ContourCNC.");
    }
    const bool bufferFresh = usable && buffer.contains("estimated_horizon_us") &&
      buffer.contains("sample_age_us") && buffer.value("sample_age_us",0.) / 1000. + elapsed <= 250.;
    bufferGauge->setEnabled(bufferFresh);
    bufferGauge->setValue(bufferFresh ? int(std::clamp(buffer.value("estimated_horizon_us",0.) / 1000.,0.,1000.)) : 0);
    bufferGauge->setFormat(!bufferFresh ? "Unavailable / stale · no live queue measurement" :
      buffer.value("estimated_horizon_us",0.) > 1000000. ? "Host estimate above 1,000 ms display scale" :
      "Host estimate · %v ms of 1,000 ms display scale");
    fields["feed"]->setText(value(status_, "feed_programmed", " mm/min") + " / " +
                            value(status_, "feed_effective", " mm/min (target)"));
    const bool measured = status_.contains("spindle_measured_rpm") && status_.at("spindle_measured_rpm").is_number();
    state_label(fields["spindle"],(!usable ? QString("Stale command · ") : QString()) +
      (status_.value("spindle_rpm",0.) > 0. ? QString("Commanded %1 rpm").arg(status_.value("spindle_rpm",0.)) : "Commanded off") +
      (measured ? " · measured " + value(status_,"spindle_measured_rpm"," rpm") : " · RPM feedback unavailable"),
      !usable ? "warning" : status_.value("spindle_rpm",0.) > 0. ? "warning" : "neutral");
    const auto runtime=status_.value("run_timing",Json::object());
    fields["runtime"]->setText(runtime.empty() ? "No program run in this session" :
      value(runtime,"elapsed_seconds"," s elapsed") + " · " +
      value(runtime,"remaining_seconds"," s remaining (estimate)") + (runtime.value("paused",false) ? " · paused" : ""));
    const auto diagnostics = status_.value("diagnostics", Json::object());
    const auto scan=diagnostics.value("inputs",Json::object());
    const double publishedAge=diagnostics.contains("input_sample_age_ms") &&
      diagnostics.at("input_sample_age_ms").is_number()
        ? diagnostics.at("input_sample_age_ms").get<double>() : -1.;
    const double sampleAge=publishedAge>=0 ? publishedAge+std::max<qint64>(0,elapsed) : -1.;
    const bool fresh=elapsed>=0 && elapsed<1000 && sampleAge>=0 && sampleAge<=1000. &&
      status_.value("connected",false);
    auto lamp=[&](QLabel *label,const QString &text,bool available,bool active) {
      label->setText(text);
      label->setStyleSheet(theme_stylesheet(!available ? "background:#303A42;color:#C2CCD3;border-radius:3px;padding:6px;"
        : active ? "background:#4E2F32;color:#F4BBC1;border-radius:3px;padding:6px;"
                 : "background:#243B2E;color:#B7DCC1;border-radius:3px;padding:6px;"));
    };
    lamp(probeLamp,"Unavailable",false,false);
    state_label(fields["probe"],"No fresh probe sample","neutral");
    const auto approval=config_.hardware.value("approval_snapshot",Json::object());
    const char *masks[]{"home","limits_negative","limits_positive"};
    const unsigned bits[]{4,1,2};
    int mappedLimits=0, sampledLimits=0, activeLimits=0;
    for(int row=0;row<3;++row)for(int axis=0;axis<3;++axis) {
      const bool mapped=approval.contains("switch_config")&&approval.at("switch_config").is_array()&&
        approval.at("switch_config").size()>unsigned(axis)&&(approval.at("switch_config")[axis].get<unsigned>()&bits[row]);
      const bool available=mapped&&fresh&&scan.contains(masks[row]);
      const bool active=available&&(scan.at(masks[row]).get<unsigned>()&(1u<<axis));
      if(row>0) { mappedLimits+=mapped;sampledLimits+=available;activeLimits+=active; }
      lamp(axisLamps[row][axis],!mapped?"Not configured":!fresh?"Stale / unavailable":!available?"Unavailable":active?"ACTIVE":"Clear",available,active);
    }
    state_label(fields["limits"],QString(config_.soft_limits_enabled ? "Soft limits ON · " : "Soft limits OFF · ")+
      (mappedLimits==0 ? "physical inputs not configured" : activeLimits>0 ? "physical limit ACTIVE" :
       sampledLimits<mappedLimits ? "physical input samples unavailable / stale" : "sampled physical inputs clear"),
       activeLimits ? "error" : !config_.soft_limits_enabled || sampledLimits<mappedLimits ? "warning" : "neutral");
    const QString ageText=sampleAge>=0 ? QString("%1 ms old").arg(sampleAge,0,'f',0) : "Unavailable";
    inputAge->setText("Input sample: "+ageText+
      (fresh?". Single scan; not continuous monitoring.":". Historical / unavailable; read idle inputs for a fresh sample."));
    QString inputSummary="Input sample: "+ageText+" · not continuous monitoring\n";
    const int probePin=config_.probe_setup.value("pin_number",19);
    QString probe="Unavailable · no sampled physical input";
    auto showProbe=[&](const Json &pin) {
      if(!pin.is_object() || !pin.contains("pin") || !pin.at("pin").is_number_integer() ||
         pin.at("pin").get<int>()!=probePin || !pin.contains("raw")) return;
      const auto &level=pin.at("raw");
      if(!level.is_boolean() && !(level.is_number_integer() && (level==0 || level==1))) return;
      // Both scan formats publish the physical level. Apply the current
      // configured polarity, never a prior contact-test interpretation.
      const bool raw=level.is_boolean()?level.get<bool>():level.get<int>()!=0;
      const bool active=config_.probe_setup.value("active_low",true)?!raw:raw;
      lamp(probeLamp, fresh ? (active?"CONTACT":"OPEN") : (active?"Stale: CONTACT":"Stale: OPEN"),fresh,active);
      state_label(fields["probe"],fresh ? (active?"Contact · sampled input":"Open · sampled input") : "Historical sample · current contact unknown",
        !fresh ? "neutral" : active ? "warning" : "ready");
      probe=QString("%1%2 · pin %3 · sampled physical level %4")
        .arg(fresh?"":"STALE: ").arg(active?"CONTACT":"OPEN").arg(probePin).arg(raw?"HIGH":"LOW");
    };
    // A contact read replaces the full scan with {probe: input}; absent home,
    // limit and GPIO readings must remain unavailable until sampled again.
    if(scan.is_object() && scan.contains("probe")) showProbe(scan.at("probe"));
    else if(scan.is_object()&&scan.contains("pins")&&scan.at("pins").is_array())
      for(const auto &pin:scan.at("pins")) showProbe(pin);
    inputSummary+="Probe: "+probe+"\n";
    inputSummary+="Controller home mask: "+value(scan,"home")+" / negative limit mask: "+value(scan,"limits_negative")+
      " / positive limit mask: "+value(scan,"limits_positive")+
      "\nMasks alone do not establish that an input is configured.\nE-stop circuit: no independent hardware feedback is claimed here. See configured input and controller fault details.\n";
    inputSummary+="\nSTALENESS: a completed scan stays a historical observation; use Read idle inputs once to request a fresh scan.\n";
    inputs->setPlainText(inputSummary+"\nPublished controller status:\n" + formatted(status_.value("controller_status", Json())) +
      "\nRaw scan / mapping evidence:\n" + formatted(scan));
    if(advanced->isChecked()) timing->setPlainText("Published cache only; this view never polls the controller.\n" + formatted(status_));
    QString history;
    for (const auto &event : event_history_)
      history += value(event, "time") + "  " + (event.value("error", false) ? "ERROR  " : "") + value(event, "message") + '\n';
    if (events->toPlainText() != history) events->setPlainText(history);
    sample->setEnabled(elapsed >= 0 && elapsed < 1000 && status_.value("connected", false) &&
      !status_.value("armed", false) && status_.value("spindle_rpm", 0.) == 0. &&
      (phase == "Connected" || phase == "Stopped" || phase == "Ready" || phase == "Prepared" || phase == "Idle" || phase == "Disabled"));
  };
  connect(sample, &QPushButton::clicked, this, [this] { send({{"action", "diagnostics_read"}}); });
  connect(exportReport, &QPushButton::clicked, &d, [&] {
    auto filename = QFileDialog::getSaveFileName(&d, "Export cached support report", "ContourCNC-support.json", "JSON (*.json)");
    if (filename.isEmpty()) return;
    Json report = {{"schema", 1}, {"captured_utc", QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs).toStdString()},
      {"source", "published cache only; export performs no device calls"},
      {"snapshot_age_ms", telemetry_age_.isValid() ? telemetry_age_.elapsed() : -1},
      {"snapshot", status_}, {"events", event_history_}};
    QSaveFile file(filename); const auto bytes = QByteArray::fromStdString(report.dump(2));
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit())
      QMessageBox::warning(&d, "Export failed", file.errorString());
  });
  QTimer timer; timer.setInterval(500); connect(&timer, &QTimer::timeout, &d, refresh);
  refresh(); timer.start(); d.exec();
}
void Console::retained_position_review() {
  release_jog();
  if (!status_.value("reference_restore", Json::object()).value("can_confirm_retained_position", false)) return;
  const auto restore=status_.at("reference_restore");
  const auto saved=restore.value("saved_machine",Vec3{});
  const auto evidence=QString("Saved machine position: X %1, Y %2, Z %3 mm\nSaved controller counts: %4\nCurrent controller counts: %5\n\n")
    .arg(saved[0],0,'f',3).arg(saved[1],0,'f',3).arg(saved[2],0,'f',3)
    .arg(value(restore,"saved_counts"),value(status_,"counts"));
  if (QMessageBox::question(this, "Confirm retained physical position", evidence+
    "Only confirm if the machine is physically at that saved position and has not moved while disconnected.\n\n"
    "This restores a retained coordinate mapping. It does not move axes or seek switches. "
    "If physical position is uncertain, cancel and establish Home at your actual reference.") == QMessageBox::Yes)
    send({{"action", "confirm_retained_position"}, {"physical_position_unchanged", true}});
}
} // namespace contour::ui
