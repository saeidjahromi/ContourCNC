#include <contour/ui/pokeys_settings.hpp>
#include <contour/ui/setup_dialog.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QFile>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSaveFile>
#include <QTimer>
#include <climits>
#include <cmath>

namespace contour::ui {
using domain::Json;
namespace {
// This object owns the draft, not a hardware handle. All writes still go through
// the motion service's identity/revision checks, backup and verified readback.
class PoKeysPages final : public QObject {
  MachineSetupDialog *dialog_;
  Json before_, draft_;
  domain::MachineConfig profile_;
  std::vector<std::function<void()>> collect_;
  QLabel *notice_{};
  Json &core() { return draft_["configuration"]["core"]; }
  Json &ext() { return draft_["configuration"]["extended"]; }
  unsigned cap(const char *name) const {
    return before_.at("capabilities").at(name).get<unsigned>();
  }
  QString motor(unsigned i) const {
    return i < 3 ? QString("%1 / Motor %2").arg(QChar("XYZ"[i])).arg(i + 1)
                 : QString("Motor %1").arg(i + 1);
  }
  static QLabel *label(const QString &value) {
    auto *w = new QLabel(value);
    w->setWordWrap(true);
    return w;
  }
  QVBoxLayout *page(const QString &name) {
    auto *host = dialog_->firmware_hosts.at(name);
    auto *w = new QWidget;
    w->setObjectName("firmwarePageContent");
    auto *l = new QVBoxLayout(w);
    l->setContentsMargins(0, 0, 0, 0);
    l->setSpacing(8);
    host->addWidget(w, 1);
    return l;
  }
  SetupRecords *records(QVBoxLayout *layout, const QStringList &headers, unsigned rows,
                        const char *name, int splitAfter = 0, const QStringList &groups = {}) {
    auto *editor = new SetupRecords(headers, int(rows), nullptr, splitAfter, groups);
    editor->setObjectName(name);
    layout->addWidget(editor, 1);
    return editor;
  }
  void text(SetupRecords *editor, int row, int column, const QString &value) {
    editor->setText(row, column, value);
  }
  QCheckBox *flag(unsigned value, unsigned bit, std::function<void(bool)> set) {
    auto *w = new SetupToggle;
    w->setChecked((value & bit) != 0);
    collect_.push_back([w, set] { set(w->isChecked()); });
    return w;
  }
  void flagCell(SetupRecords *t, int row, int col, const char *key, unsigned bit) {
    const std::string name(key);
    auto *w = flag(core()[name][row].get<unsigned>(), bit, [this, name, row, bit](bool on) {
      auto n = core()[name][row].get<unsigned>();
      core()[name][row] = (n & ~bit) | (on ? bit : 0u);
    });
    w->setAccessibleName(motor(row) + " " + t->fieldName(col));
    auto *holder = new QWidget;
    auto *box = new QHBoxLayout(holder);
    box->setContentsMargins(0, 0, 0, 0);
    box->addWidget(w, 0, Qt::AlignLeft);
    t->setCellWidget(row, col, holder);
  }
  QSpinBox *integer(const Json &value, int low, int high, std::function<void(int)> set) {
    auto *w = new SetupInteger;
    const int original=value.get<int>();
    // Firmware may retain values outside the editor's supported range for a
    // disabled peripheral (e.g. 16 matrix columns with scanning off). Opening
    // and applying a review must not clamp those values into a device write.
    w->setRange(std::min(low,original),std::max(high,original));
    w->setValue(original);
    if(original<low || original>high)
      w->setToolTip(QString("Saved controller value: %1. To change it, choose %2–%3.")
                        .arg(original).arg(low).arg(high));
    collect_.push_back([w, set, original, low, high] {
      const int n=w->value();
      if(n!=original && (n<low || n>high))
        throw std::runtime_error("Choose a value from "+std::to_string(low)+" to "+std::to_string(high)+
                                 ", or retain the controller's saved value "+std::to_string(original)+".");
      set(n);
    });
    return w;
  }
  QComboBox *pin(unsigned value, bool dedicated, std::function<void(unsigned)> set) {
    auto *w = new SetupChoice;
    w->setFixedWidth(160);
    if (dedicated)
      w->addItem("Dedicated", 0u);
    else
      w->addItem("Unassigned", 256u);
    for (unsigned i = 1; i <= core()["pin_count"].get<unsigned>(); ++i)
      w->addItem(QString("Pin %1").arg(i), i);
    if (w->findData(value) < 0)
      w->addItem(value == 256 ? "Unassigned" : QString("Saved %1").arg(value), value);
    w->setCurrentIndex(w->findData(value));
    collect_.push_back([w, set] { set(w->currentData().toUInt()); });
    return w;
  }
  QString roles(unsigned n) const {
    const auto &c = before_.at("configuration").at("core");
    const auto &h = profile_.hardware;
    QStringList result;
    if (profile_.probe_setup.value("pin_number", 19u) == n)
      result << "Probe";
    if (h.value("pwm_channel", -1) >= 0 && h.value("pwm_pin_number", 0u) == n)
      result << "Spindle speed";
    if (h.value("enable_pin", 0u) == n)
      result << "Spindle run";
    if (h.value("direction_pin", 0u) == n)
      result << "Spindle direction";
    if (c.at("emergency_pin") == 1 && n == 52)
      result << "E-stop";
    for (unsigned i = 0; i < c.at("axes").get<unsigned>(); ++i) {
      const auto flags = c.at("switch_config")[i].get<unsigned>();
      if ((flags & 4) && c.at("home_pin")[i] == n)
        result << motor(i) + " Home";
      if ((flags & 1) && c.at("limit_negative_pin")[i] == n)
        result << motor(i) + " Limit −";
      if ((flags & 2) && c.at("limit_positive_pin")[i] == n)
        result << motor(i) + " Limit +";
      if (c.at("enable_pin")[i] == n)
        result << motor(i) + " Enable";
    }
    return result.isEmpty() ? "Unassigned" : result.join(", ");
  }
  void mapping() {
    auto *l = page("PoKeys mapping");
    auto *t = records(l, {"Pin", "Function", "Invert", "Available functions", "CNC assignment"},
                      core()["pin_count"].get<unsigned>(), "controllerPinRoles");
    const std::vector<std::pair<unsigned, QString>> modes{
        {0, "Unused"},         {2, "Digital input"},    {4, "Digital output"}, {8, "Analog input"},
        {16, "Analog output"}, {32, "Triggered input"}, {64, "Counter"}};
    for (int i = 0; i < t->rowCount(); ++i) {
      const auto f = core()["pin_function"][i].get<unsigned>(),
                 available = before_["capabilities"]["pin_capabilities"][i].get<unsigned>();
      text(t, i, 0, QString::number(i + 1));
      auto *mode = new SetupChoice;
      mode->setFixedWidth(180);
      QStringList names;
      for (const auto &[v, name] : modes)
        if (v == 0 || (available & v) || (f & 127u) == v) {
          names << name;
          if ((v != 4 && v != 16) || (f & 127u) == v)
            mode->addItem(name, v);
        }
      if (mode->findData(f & 127u) < 0)
        mode->addItem(QString("Reserved (%1)").arg(f & 127u), f & 127u);
      mode->setCurrentIndex(mode->findData(f & 127u));
      mode->setEnabled((f & 4u) == 0);
      t->setCellWidget(i, 1, mode);
      auto *invert = new SetupToggle;
      invert->setChecked(f & 128u);
      invert->setEnabled((f & 4u) == 0);
      t->setCellWidget(i, 2, invert);
      text(t, i, 3, names.join(", "));
      text(t, i, 4, roles(i + 1));
      collect_.push_back([this, i, mode, invert] {
        core()["pin_function"][i] =
            mode->currentData().toUInt() | (invert->isChecked() ? 128u : 0u);
      });
    }
    l->addWidget(label("Output assignments used by the spindle are on Spindle. Input inversion is "
                       "edited here or on Pulse engine."));
  }
  void pulse() {
    auto *l = page("Pulse engine");
    auto *top = new QHBoxLayout;
    auto *engine = new QGroupBox("Pulse engine");
    auto *form = new QFormLayout(engine);
    form->addRow("Generator", label("PoKeys57CNC · external with I/O"));
    form->addRow("Motion", label(QString("XYZ controlled · %1 controller channels")
                                     .arg(core()["axes"].get<unsigned>())));
    form->addRow("Buffer", label("Managed automatically by motion service"));
    engine->setMinimumWidth(350);
    top->addWidget(engine);
    auto *safety = new QGroupBox("Emergency stop / probe filtering");
    auto *s = new QFormLayout(safety);
    auto *inv = flag(core()["emergency_polarity"].get<unsigned>(), 1,
                     [this](bool on) { core()["emergency_polarity"] = on ? 1u : 0u; });
    inv->setObjectName("emergencyPolarity");
    inv->setText("Invert emergency stop input");
    s->addRow(inv);
    const auto selector = core()["emergency_pin"].get<unsigned>();
    s->addRow("E-stop source", label(selector == 0   ? "Disabled in controller"
                                     : selector == 1 ? "Dedicated input (pin 52)"
                                                     : "Custom routing · official utility"));
    s->addRow("Probe filter (SDK)", integer(core()["probe_filter"], 0, 255,
                                            [this](int n) { core()["probe_filter"] = n; }));
    top->addWidget(safety, 1);
    l->addWidget(label(
        QString(
            "XYZ controlled · %1 controller channels · buffered motion is managed automatically")
            .arg(core()["axes"].get<unsigned>())));
    auto *sub = new QTabWidget;
    sub->setObjectName("pulseEngineDetails");
    l->addWidget(sub, 1);
    auto subpage = [sub](const QString &name) {
      auto *w = new QWidget;
      auto *box = new QVBoxLayout(w);
      box->setContentsMargins(6, 6, 6, 6);
      sub->addTab(w, name);
      return box;
    };
    auto *motorSignals = subpage("Motor signals");
    const auto axes = core()["axes"].get<unsigned>();
    auto *t = records(motorSignals,
                      {"Motor", "Enable output", "Invert enable output", "Invert step signal",
                       "Stop on driver fault", "Invert driver fault", "Negative limit input",
                       "Invert negative limit", "Positive limit input", "Invert positive limit",
                       "Home input", "Invert Home input"},
                      axes, "pulseMotorSignals", 5,
                      {"Drive outputs and feedback", "Limit and Home inputs"});
    for (unsigned i = 0; i < axes; ++i) {
      text(t, i, 0, motor(i));
      t->setCellWidget(i, 1,
                       pin(core()["enable_pin"][i].get<unsigned>(), true,
                           [this, i](unsigned n) { core()["enable_pin"][i] = n; }));
      flagCell(t, i, 2, "enable_inverted", 1);
      flagCell(t, i, 3, "signal_options", 1);
      const char *keys[]{"limit_negative_pin", "limit_positive_pin", "home_pin"};
      const unsigned enabled[]{1, 2, 4}, inverted[]{32, 64, 128};
      for (int j = 0; j < 3; ++j) {
        const std::string key(keys[j]);
        auto *p = pin(core()[key][i].get<unsigned>(), true, [](unsigned) {});
        p->insertItem(0, "Disabled", -1);
        p->setCurrentIndex(p->findData((core()["switch_config"][i].get<unsigned>() & enabled[j])
                                           ? int(core()[key][i].get<unsigned>())
                                           : -1));
        t->setCellWidget(i, 6 + j * 2, p);
        flagCell(t, i, 7 + j * 2, "switch_config", inverted[j]);
        collect_.push_back([this, i, p, key, bit = enabled[j]] {
          auto f = core()["switch_config"][i].get<unsigned>();
          const int n = p->currentData().toInt();
          core()["switch_config"][i] = n < 0 ? (f & ~bit) : (f | bit);
          if (n >= 0)
            core()[key][i] = n;
        });
      }
      for (int j = 0; j < 2; ++j) {
        const auto name = QString("fault_%1_%2")
                              .arg(j ? "driver_error_active_low_mask" : "driver_error_mask")
                              .arg(i);
        if (auto *source = dialog_->findChild<QCheckBox *>(name)) {
          auto *check = new SetupToggle;
          check->setChecked(source->isChecked());
          connect(check, &QCheckBox::toggled, source, &QCheckBox::setChecked);
          connect(source, &QCheckBox::toggled, check, &QCheckBox::setChecked);
          t->setCellWidget(i, 4 + j, check);
        }
      }
    }
    auto *general = subpage("E-stop / controller");
    general->addLayout(top);
    general->addStretch();
    auto *feedback = subpage("Auxiliary feedback");
    feedback->addWidget(label("Monitor only inputs connected to a driver or fault source. These "
                              "settings control whether ContourCNC stops on auxiliary feedback."));
    auto *faults = records(feedback, {"Motor", "Monitor auxiliary fault", "Invert auxiliary fault"},
                           axes, "pulseAuxiliaryFaults");
    for (unsigned i = 0; i < axes; ++i) {
      text(faults, i, 0, motor(i));
      for (int j = 0; j < 2; ++j) {
        const auto name =
            QString("fault_%1_%2").arg(j ? "misc_error_active_low_mask" : "misc_error_mask").arg(i);
        if (auto *source = dialog_->findChild<QCheckBox *>(name)) {
          auto *check = new SetupToggle;
          check->setChecked(source->isChecked());
          connect(check, &QCheckBox::toggled, source, &QCheckBox::setChecked);
          connect(source, &QCheckBox::toggled, check, &QCheckBox::setChecked);
          faults->setCellWidget(i, j + 1, check);
        }
      }
    }
    auto *homing = subpage("Homing / input filters");
    auto *h = records(homing,
                      {"Motor", "Search %", "Return %", "Back-off pulses", "Home filter\n× 0.1 ms",
                       "Limit − filter\n× 0.1 ms", "Limit + filter\n× 0.1 ms", "Home shares"},
                      axes, "pulseHomingSettings");
    for (unsigned i = 0; i < axes; ++i) {
      text(h, i, 0, motor(i));
      const char *keys[]{"home_speed",  "home_return_speed", "home_backoff",
                         "filter_home", "filter_negative",   "filter_positive"};
      for (int j = 0; j < 6; ++j) {
        const std::string k(keys[j]);
        if (ext()[k][i].get<std::uint64_t>() > INT_MAX) {
          text(h, i, j + 1, QString::fromStdString(ext()[k][i].dump()));
          continue;
        }
        h->setCellWidget(i, j + 1,
                         integer(ext()[k][i], 0,
                                 j < 2    ? 100
                                 : j == 2 ? INT_MAX
                                          : 255,
                                 [this, k, i](int n) { ext()[k][i] = n; }));
      }
      auto *shares = new SetupChoice;
      shares->addItem("Separate", 0);
      shares->addItem("Limit −", 8);
      shares->addItem("Limit +", 16);
      const auto f = core()["switch_config"][i].get<unsigned>() & 24u;
      if (shares->findData(f) < 0)
        shares->addItem("Saved combination", f);
      shares->setCurrentIndex(shares->findData(f));
      h->setCellWidget(i, 7, shares);
      collect_.push_back([this, i, shares] {
        auto f = core()["switch_config"][i].get<unsigned>();
        core()["switch_config"][i] = (f & ~24u) | shares->currentData().toUInt();
      });
    }
    homing->addWidget(label("Stored controller homing settings. ContourCNC currently establishes "
                            "Home in place; automatic switch homing is not available."));
    auto *advanced = subpage("Advanced motor timing");
    auto *a = records(advanced,
                      {"Motor", "Reverse\naxis", "Reverse\nhoming", "Invert\ndirection",
                       "Max pulses/ms", "Accel. pulses/ms²", "Decel. pulses/ms²", "Home algorithm",
                       "Min counts", "Max counts"},
                      axes, "pulseAdvancedMotors");
    for (unsigned i = 0; i < axes; ++i) {
      text(a, i, 0, motor(i));
      flagCell(a, i, 1, "axis_config", 2);
      flagCell(a, i, 2, "axis_config", 16);
      flagCell(a, i, 3, "signal_options", 2);
      const char *keys[]{"max_speed", "max_acceleration", "max_deceleration"};
      for (int j = 0; j < 3; ++j) {
        const std::string k(keys[j]);
        auto *n = new SetupNumber;
        n->setFixedWidth(132);
        n->setDecimals(8);
        n->setRange(0, j == 0 ? 125 : 1000000);
        n->setValue(core()[k][i].get<double>());
        a->setCellWidget(i, j + 4, n);
        const auto original = core()[k][i].get<double>(), display = n->value();
        collect_.push_back([this, k, i, n, original, display] {
          core()[k][i] = n->value() == display ? original : double(float(n->value()));
        });
      }
      a->setCellWidget(i, 7, integer(ext()["home_algorithm"][i], 0, 255, [this, i](int n) {
                         ext()["home_algorithm"][i] = n;
                       }));
      for (int j = 0; j < 2; ++j) {
        const std::string k(j ? "soft_max" : "soft_min");
        a->setCellWidget(i, 8 + j, integer(core()[k][i], INT_MIN, INT_MAX, [this, k, i](int n) {
                           core()[k][i] = n;
                         }));
      }
    }
    advanced->addWidget(
        label("Firmware timing only. Normal steps/mm, feed and acceleration are in Control "
              "configuration → Motors. Direction changes require a fresh machine Home."));
    auto *backlash = subpage("Backlash readback");
    const auto inventory = before_.value("backlash", Json::object());
    auto *status = label(!inventory.value("available", false)
        ? "Backlash state unknown · " + QString::fromStdString(inventory.value("reason", std::string("read controller settings to check")))
        : inventory.at("enabled_raw")==0 ? "Firmware backlash compensation: off"
        : QString("Firmware backlash compensation: enabled (firmware value %1)").arg(inventory.at("enabled_raw").get<unsigned>()));
    status->setObjectName("backlashReadbackStatus");
    backlash->addWidget(status);
    if(inventory.value("available", false)) {
      backlash->addWidget(label(QString("Maximum compensation speed · firmware value %1")
          .arg(inventory.at("max_speed_raw").get<unsigned>())));
      auto *values = records(backlash, {"Motor", "Width · pulses", "Width · mm",
          "Acceleration · pulses/ms²", "Current register · pulses"}, 8, "backlashReadbackAxes");
      for(unsigned i=0;i<8;++i) {
        const auto width=2u*inventory.at("half_width_pulses")[i].get<unsigned>();
        text(values,i,0,motor(i));
        text(values,i,1,QString::number(width));
        text(values,i,2,i<3 ? QString::number(width/profile_.steps_per_mm[i], 'f', 4) : "—");
        text(values,i,3,QString::number(inventory.at("acceleration_pulses_ms2")[i].get<unsigned>()));
        text(values,i,4,QString::number(inventory.at("register_pulses")[i].get<int>()));
      }
    }
    backlash->addWidget(label("Read-only snapshot while disabled. No compensation settings are changed. "
        "Buffered-mode compensation behavior still needs verification. The register is firmware "
        "state, not measured tool position. Use the official PoKeys utility to configure compensation."));
  }
  void encoders() {
    auto *root = page("Encoders");
    auto *tabs = new QTabWidget;
    root->addWidget(tabs, 1);
    auto *w = new QWidget;
    auto *l = new QVBoxLayout(w);
    tabs->addTab(w, "Encoder inputs");
    auto *t = records(l, {"Encoder", "Enabled", "Sampling", "A input", "B input"},
                      cap("basic_encoders"), "controllerEncoders");
    for (int i = 0; i < t->rowCount(); ++i) {
      text(t, i, 0, QString::number(i + 1));
      const auto opt = ext()["encoder_options"][i].get<unsigned>();
      t->setCellWidget(i, 1, flag(opt, 1, [this, i](bool on) {
                         auto n = ext()["encoder_options"][i].get<unsigned>();
                         ext()["encoder_options"][i] = (n & ~1u) | (on ? 1u : 0u);
                       }));
      auto *rate = new SetupChoice;
      rate->addItem("1×", 0);
      rate->addItem("4×", 2);
      rate->addItem("2×", 4);
      if (rate->findData(opt & 6u) < 0)
        rate->addItem("Reserved", opt & 6u);
      rate->setCurrentIndex(rate->findData(opt & 6u));
      t->setCellWidget(i, 2, rate);
      collect_.push_back([this, i, rate] {
        auto n = ext()["encoder_options"][i].get<unsigned>();
        ext()["encoder_options"][i] = (n & ~6u) | rate->currentData().toUInt();
      });
      for (int j = 0; j < 2; ++j) {
        const std::string k(j ? "encoder_b" : "encoder_a");
        t->setCellWidget(i, j + 3,
                         pin(ext()[k][i].get<unsigned>() + 1, false,
                             [this, k, i](unsigned n) { ext()[k][i] = n - 1; }));
      }
    }
    l->addWidget(label("Basic encoder configuration. CNC MPG actions and spindle-synchronized "
                       "motion are not implemented."));
    if (cap("keyboard_mapping")) {
      auto *keysPage = new QWidget;
      auto *keysBox = new QVBoxLayout(keysPage);
      tabs->addTab(keysPage, "USB key mapping");
      keysBox->addWidget(label("USB HID key codes and modifiers are device settings; they do not "
                               "assign CNC actions. Macro IDs refer to existing device macros."));
      auto *keys = records(keysBox,
                           {"Encoder", "A key", "A macro", "A code / ID", "A modifiers", "B key",
                            "B macro", "B code / ID", "B modifiers"},
                           cap("basic_encoders"), "encoderUsbKeys");
      for (int i = 0; i < keys->rowCount(); ++i) {
        text(keys, i, 0, QString::number(i + 1));
        for (int direction = 0; direction < 2; ++direction) {
          for (int kind = 0; kind < 2; ++kind) {
            const auto bit = 1u << (4 + direction * 2 + kind);
            keys->setCellWidget(
                i, 1 + direction * 4 + kind,
                flag(ext()["encoder_options"][i].get<unsigned>(), bit, [this, i, bit](bool on) {
                  auto n = ext()["encoder_options"][i].get<unsigned>();
                  ext()["encoder_options"][i] = (n & ~bit) | (on ? bit : 0u);
                }));
          }
          const std::string key(direction ? "encoder_b_key" : "encoder_a_key"),
              modifier(direction ? "encoder_b_modifier" : "encoder_a_modifier");
          keys->setCellWidget(
              i, 3 + direction * 4,
              integer(ext()[key][i], 0, 255, [this, i, key](int n) { ext()[key][i] = n; }));
          keys->setCellWidget(i, 4 + direction * 4,
                              integer(ext()[modifier][i], 0, 255,
                                      [this, i, modifier](int n) { ext()[modifier][i] = n; }));
        }
      }
    }
  }
  void matrix() {
    auto *root = page("Matrix keyboard");
    if (!cap("matrix_supported")) {
      root->addWidget(label("Matrix keyboard is not supported by this controller."));
      root->addStretch();
      return;
    }
    auto *tabs = new QTabWidget;
    root->addWidget(tabs, 1);
    auto *w = new QWidget;
    auto *l = new QVBoxLayout(w);
    tabs->addTab(w, "Matrix wiring");
    auto *form = new QFormLayout;
    l->addLayout(form);
    auto *enabled = flag(ext()["matrix_configuration"].get<unsigned>(), 1,
                         [this](bool on) { ext()["matrix_configuration"] = on ? 1 : 0; });
    enabled->setText("Enable matrix scanning");
    form->addRow(enabled);
    form->addRow("Rows",
                 integer(ext()["matrix_rows"], 1, 16, [this](int n) { ext()["matrix_rows"] = n; }));
    form->addRow("Columns", integer(ext()["matrix_columns"], 1, 8,
                                    [this](int n) { ext()["matrix_columns"] = n; }));
    form->addRow("Scan decimation", integer(ext()["matrix_scan_decimation"], 0, 255, [this](int n) {
                   ext()["matrix_scan_decimation"] = n;
                 }));
    auto *t = records(l, {"Index", "Row input", "Column input"}, 16, "controllerMatrix");
    for (int i = 0; i < 16; ++i) {
      text(t, i, 0, QString::number(i + 1));
      for (int j = 0; j < 2; ++j) {
        if (j && i >= 8)
          continue;
        const std::string k(j ? "matrix_column_pin" : "matrix_row_pin");
        t->setCellWidget(i, j + 1,
                         pin(ext()[k][i].get<unsigned>() + 1, false,
                             [this, k, i](unsigned n) { ext()[k][i] = n - 1; }));
      }
    }
    l->addWidget(label(
        cap("keyboard_mapping")
            ? "USB key codes are on the USB key mapping tab."
            : "Ethernet does not provide USB key-code mapping. Existing mappings are preserved."));
    if (cap("keyboard_mapping")) {
      auto *keyPage = new QWidget;
      auto *keyBox = new QVBoxLayout(keyPage);
      tabs->addTab(keyPage, "USB key mapping");
      keyBox->addWidget(label("USB HID key codes and modifier bytes. These device mappings do not "
                              "create ContourCNC action bindings."));
      auto *keys = records(keyBox,
                           {"Row / column", "Macro", "Down code / ID", "Down modifiers",
                            "Triggered", "Up key", "Up modifiers"},
                           128, "matrixUsbKeys");
      for (int i = 0; i < 128; ++i) {
        text(keys, i, 0, QString("%1 / %2").arg(i / 8 + 1).arg(i % 8 + 1));
        keys->setCellWidget(i, 1,
                            flag(ext()["matrix_macro"][i].get<unsigned>(), 1,
                                 [this, i](bool on) { ext()["matrix_macro"][i] = on ? 1 : 0; }));
        const char *fields[]{"matrix_key", "matrix_modifier", "matrix_key_up",
                             "matrix_modifier_up"};
        const int columns[]{2, 3, 5, 6};
        for (int j = 0; j < 4; ++j) {
          const std::string key(fields[j]);
          if (j >= 2 && !cap("matrix_triggered_mapping")) {
            text(keys, i, columns[j], "Unavailable");
            continue;
          }
          keys->setCellWidget(i, columns[j], integer(ext()[key][i], 0, 255, [this, i, key](int n) {
                                ext()[key][i] = n;
                              }));
        }
        if (cap("matrix_triggered_mapping"))
          keys->setCellWidget(
              i, 4, flag(ext()["matrix_triggered"][i].get<unsigned>(), 1, [this, i](bool on) {
                ext()["matrix_triggered"][i] = on ? 1 : 0;
              }));
        else
          text(keys, i, 4, "Unavailable");
      }
    }
  }
  void miscellaneous() {
    auto *root = page("Miscellaneous");
    auto *tabs = new QTabWidget;
    root->addWidget(tabs, 1);
    auto *w = new QWidget;
    auto *l = new QVBoxLayout(w);
    tabs->addTab(w, "Connection watchdog");
    auto *watch = new QGroupBox("Connection watchdog");
    auto *form = new QFormLayout(watch);
    l->addWidget(watch);
    auto *ticks =
        integer(core()["failsafe_ticks"], 0, 255, [this](int n) { core()["failsafe_ticks"] = n; });
    ticks->setSuffix(" × 100 ms");
    ticks->setFixedWidth(150);
    form->addRow("Communication timeout", ticks);
    const char *names[]{"Reset digital outputs", "Reset PoExtBus outputs", "Reset PWM outputs",
                        "Stop pulse engine"};
    for (unsigned i = 0; i < 4; ++i) {
      const auto bit = 1u << i;
      auto *w = flag(core()["failsafe_peripherals"].get<unsigned>(), bit, [this, bit](bool on) {
        auto n = core()["failsafe_peripherals"].get<unsigned>();
        core()["failsafe_peripherals"] = (n & ~bit) | (on ? bit : 0u);
      });
      w->setText(names[i]);
      form->addRow(w);
    }
    form->addRow(label("Motion STOP must remain within 300 ms. Controller changes are volatile; no "
                       "flash write is performed."));
    l->addStretch();
    auto *pwmPage = new QWidget;
    auto *pwmBox = new QVBoxLayout(pwmPage);
    tabs->addTab(pwmPage, "PWM outputs");
    auto *t =
        records(pwmBox, {"PWM", "Pin", "Enabled", "Duty counts", "Period counts", "Failsafe %"}, 6,
                "controllerPwm");
    for (int i = 0; i < 6; ++i) {
      text(t, i, 0, QString::number(i));
      text(t, i, 1, QString::fromStdString(core()["pwm_pin_number"][i].dump()));
      text(t, i, 2, core()["pwm_enabled"][i].get<unsigned>() ? "Yes" : "No");
      text(t, i, 3, QString::fromStdString(core()["pwm_duty"][i].dump()));
      text(t, i, 4, QString::fromStdString(core()["pwm_period"].dump()));
      text(t, i, 5, QString::fromStdString(core()["failsafe_pwm"][i].dump()));
    }
    pwmBox->addWidget(
        label("Spindle output assignment is on Spindle. Other PWM levels are preserved."));
    auto *fallbackPage = new QWidget;
    auto *fallback = new QVBoxLayout(fallbackPage);
    tabs->addTab(fallbackPage, "Output fallback bytes");
    fallback->addWidget(label("Advanced firmware values used on communication loss. Protected "
                              "spindle outputs must remain OFF."));
    const auto count = core()["failsafe_io"].size() + core()["failsafe_poextbus"].size();
    auto *bytes = records(fallback, {"Output group", "Byte", "Value (0–255)"}, unsigned(count),
                          "controllerFallbackBytes");
    int row = 0;
    for (const auto &key : {std::string("failsafe_io"), std::string("failsafe_poextbus")})
      for (std::size_t i = 0; i < core()[key].size(); ++i, ++row) {
        text(bytes, row, 0,
             QString("%1 · byte %2").arg(key == "failsafe_io" ? "Digital I/O" : "PoExtBus").arg(i));
        text(bytes, row, 1, QString::number(i));
        bytes->setCellWidget(
            row, 2, integer(core()[key][i], 0, 255, [this, key, i](int n) { core()[key][i] = n; }));
      }
  }
  void files() {
    auto *l = page("Import / export");
    notice_ = label(
        "Export the complete readback, or import a compatible settings file into this draft.");
    l->addWidget(notice_);
    auto *row = new QHBoxLayout;
    auto *save = new QPushButton("Export settings…"), *load = new QPushButton("Import settings…");
    row->addWidget(save);
    row->addWidget(load);
    row->addStretch();
    l->addLayout(row);
    l->addStretch();
    connect(save, &QPushButton::clicked, this, [this] {
      const auto path = QFileDialog::getSaveFileName(dialog_, "Export PoKeys settings", {},
                                                     "PoKeys settings (*.json)");
      if (path.isEmpty())
        return;
      try {
        const auto bytes = controllers::export_pokeys_settings(before_);
        QSaveFile f(path);
        if (!f.open(QIODevice::WriteOnly) ||
            f.write(bytes.data(), qint64(bytes.size())) != qint64(bytes.size()) || !f.commit())
          throw std::runtime_error("Could not save settings export");
        notice_->setText("Controller readback exported.");
      } catch (const std::exception &e) {
        notice_->setText(e.what());
      }
    });
    connect(load, &QPushButton::clicked, this, [this] {
      const auto path = QFileDialog::getOpenFileName(dialog_, "Import PoKeys settings", {},
                                                     "PoKeys settings (*.json)");
      if (path.isEmpty())
        return;
      try {
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly) || f.size() > 131072)
          throw std::runtime_error("Cannot read settings file (maximum 128 KiB)");
        const auto bytes = f.readAll();
        auto imported = controllers::import_pokeys_settings(
            std::string_view(bytes.constData(), std::size_t(bytes.size())), before_);
        auto mapping = profile_.hardware;
        mapping["probe_pin"] = profile_.probe_setup.value("pin_number", 19u);
        draft_ = controllers::validate_pokeys_settings_edit(before_, imported, mapping);
        // Rebuild after the click callback returns; no sender is deleted mid-event.
        QTimer::singleShot(0, this, [this] {
          build();
          notice_->setText("Imported into this draft. Apply saves changes; Cancel leaves the "
                           "controller unchanged.");
        });
      } catch (const std::exception &e) {
        notice_->setText(e.what());
      }
    });
  }
  void build() {
    collect_.clear();
    for (const auto &[name, host] : dialog_->firmware_hosts) {
      while (auto *item = host->takeAt(0)) {
        if (auto *w = item->widget())
          delete w;
        delete item;
      }
    }
    mapping();
    pulse();
    encoders();
    matrix();
    miscellaneous();
    files();
    auto *postep = page("PoStep configuration");
    postep->addWidget(label(
        "PoStep driver current, microstepping and thermal configuration require an identified "
        "PoStep driver and the official utility. No accessory scan is performed here."));
    postep->addStretch();
    auto *pendant = page("Pendant");
    pendant->addWidget(label(QString("PoNET support: %1. Pendant input-to-jog actions are not "
                                     "implemented in ContourCNC. Configure supported accessories "
                                     "with the official utility after disconnecting ContourCNC.")
                                 .arg(cap("ponet_supported") ? "available" : "unavailable")));
    pendant->addStretch();
  }

public:
  PoKeysPages(MachineSetupDialog *dialog, const Json &snapshot,
              const domain::MachineConfig &profile)
      : QObject(dialog), dialog_(dialog), before_(snapshot), draft_(snapshot), profile_(profile) {
    setObjectName("pokeysPageController");
    build();
  }
  std::optional<Json> transaction(const domain::MachineConfig &profile) {
    for (const auto &fn : collect_)
      fn();
    auto mapping = profile.hardware;
    mapping["probe_pin"] = profile.probe_setup.value("pin_number", 19u);
    const auto after = controllers::validate_pokeys_settings_edit(before_, draft_, mapping);
    if (controllers::pokeys_settings_diff(before_, after).empty())
      return std::nullopt;
    return Json{{"before", before_}, {"after", after}};
  }
};
} // namespace
void populate_pokeys_settings(MachineSetupDialog *dialog, const Json &snapshot,
                              const domain::MachineConfig &profile) {
  controllers::export_pokeys_settings(snapshot);
  dialog->collect_firmware = {};
  if (auto *old = dialog->findChild<QObject *>("pokeysPageController"))
    delete old;
  auto *pages = new PoKeysPages(dialog, snapshot, profile);
  dialog->collect_firmware = [pages](const domain::MachineConfig &current) {
    return pages->transaction(current);
  };
}
} // namespace contour::ui
