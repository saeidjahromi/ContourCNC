#include <QDialog>
#include <QDialogButtonBox>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QVBoxLayout>
#include <contour/controllers/pokeys_configuration.hpp>
#include <contour/ui.hpp>
#include <contour/ui/setup_dialog.hpp>
#include <algorithm>
#include <map>

namespace contour::ui {
using namespace domain;
void Console::controller_snapshot(const Json &snapshot) {
  if (auto *setup=active_machine_setup(this)) {
    if (setup->receive_mapping) setup->receive_mapping(snapshot);
    return;
  }
  // A service response opens the same setup window, never a competing editor.
  // This snapshot is consumed once by that window's revision-bound draft.
  setProperty("setupControllerSnapshot",QByteArray::fromStdString(snapshot.dump()));
  machine_setup("PoKeys mapping");
}
namespace {
// "/configuration/core/switch_config/1", 68, 0 -> "Y  limit and home switch setup: 68 -> 0"
QString restore_line(const Json &item) {
  static const std::map<std::string, const char *> names{
      {"switch_config", "limit and home switch setup"},
      {"signal_options", "step and direction signal options"},
      {"home_pin", "home switch pin"},
      {"limit_negative_pin", "negative limit pin"},
      {"limit_positive_pin", "positive limit pin"},
      {"enable_pin", "motor enable pin"},
      {"enable_inverted", "motor enable polarity"},
      {"soft_min", "soft limit minimum"},
      {"soft_max", "soft limit maximum"},
      {"max_speed", "maximum speed"},
      {"max_acceleration", "maximum acceleration"},
      {"max_deceleration", "maximum deceleration"},
      {"probe_filter", "probe input filter"},
      {"emergency_polarity", "E-stop input polarity"}};
  const auto path = item.at("path").get<std::string>();
  const std::string prefix = "/configuration/core/";
  auto field = path.rfind(prefix, 0) == 0 ? path.substr(prefix.size()) : path;
  QString axis;
  if (const auto slash = field.find('/'); slash != std::string::npos) {
    const auto index = std::stoul(field.substr(slash + 1));
    axis = index < 3 ? QString(QChar("XYZ"[index])) : QString("Slot %1").arg(index + 1);
    field.erase(slash);
  }
  auto value = [](const Json &v) {
    return v.is_number_float() ? QString::number(v.get<double>(), 'g', 7)
                               : QString::fromStdString(v.dump());
  };
  const auto name = names.find(field);
  return QString("%1%2: %3  →  %4")
      .arg(axis.isEmpty() ? QString() : axis + "  ",
           name == names.end() ? QString::fromStdString(field) : QString(name->second),
           value(item.at("before")), value(item.at("after")));
}
} // namespace
// One purpose: put the controller values another program changed back to the approved ones.
// Reads the controller, shows every change, and writes only after the operator confirms, through
// the same verified apply (with backup) the Controller mapping page uses. Never enables motion.
void Console::restore_controller_settings() {
  QDialog d(this);
  d.setObjectName("restoreControllerSettings");
  d.setWindowTitle("Restore approved controller settings");
  d.setMinimumWidth(560);
  auto *layout = new QVBoxLayout(&d);
  auto *note = new QLabel(&d);
  note->setObjectName("restoreNote");
  note->setWordWrap(true);
  auto *changes = new QPlainTextEdit(&d);
  changes->setObjectName("restoreChanges");
  changes->setReadOnly(true);
  changes->setLineWrapMode(QPlainTextEdit::NoWrap);
  changes->setMinimumHeight(190);
  changes->setVisible(false);
  auto *buttons = new QDialogButtonBox(&d);
  auto *apply = buttons->addButton("Restore", QDialogButtonBox::ActionRole);
  apply->setObjectName("restoreApply");
  apply->setEnabled(false);
  apply->setAutoDefault(false);
  auto *close = buttons->addButton(QDialogButtonBox::Cancel);
  close->setDefault(true);
  layout->addWidget(note);
  layout->addWidget(changes, 1);
  layout->addWidget(buttons);
  connect(close, &QPushButton::clicked, &d, &QDialog::reject);

  std::uint64_t readCommand = 0, applyCommand = 0;
  Json before, draft;
  QTimer timeout;
  timeout.setSingleShot(true);
  timeout.setInterval(8000);
  auto track = [&] {
    d.setProperty("readCommand", QVariant::fromValue<qulonglong>(readCommand));
    d.setProperty("applyCommand", QVariant::fromValue<qulonglong>(applyCommand));
  };
  auto say = [&](const QString &text) {
    note->setText(text);
    layout->activate();
    d.resize(d.width(), std::max(d.height(), layout->totalHeightForWidth(d.width())));
  };
  auto finished = [&](const QString &text) {
    readCommand = applyCommand = 0;
    track();
    timeout.stop();
    apply->setVisible(false);
    close->setEnabled(true);
    close->setText("Close");
    say(text);
  };
  connect(&timeout, &QTimer::timeout, &d, [&] {
    finished(applyCommand ? "The motion service did not confirm the restore in time, so the "
                            "outcome is not known. Nothing will be sent again. Reconnect the "
                            "controller, then press Reset: it reports whether the settings match."
                          : "The controller settings could not be read in time. Nothing was "
                            "changed. Check the connection and try again.");
  });
  connect(&client_, &ipc::Client::connectionError, &d, [&](const QString &message) {
    if (readCommand || applyCommand)
      finished(QString(applyCommand ? "The connection to the motion service was lost during the "
                                      "restore, so the outcome is not known. Nothing will be "
                                      "sent again. "
                                    : "Nothing was changed. ") +
               message);
  });
  connect(apply, &QPushButton::clicked, &d, [&] {
    apply->setEnabled(false);
    close->setEnabled(false); // The write cannot be cancelled once sent; wait for its result.
    applyCommand = send({{"action", "controller_settings_apply"},
                         {"document", {{"before", before}, {"after", draft}}},
                         {"expected_revision", status_.value("revision", 0ull)}});
    track();
    if (!applyCommand) {
      finished("The motion service is unavailable. Nothing was changed.");
      return;
    }
    say("Writing the approved values and reading them back…");
    timeout.start();
  });
  connect(&client_, &ipc::Client::received, &d, [&](const QByteArray &packet) {
    try {
      const auto envelope = Json::parse(packet.toStdString());
      if (envelope.value("kind", std::string{}) != "result")
        return;
      const auto command = envelope.value("command", 0ull);
      const auto &body = envelope.at("body");
      const auto result = body.value("status", std::string{});
      if (result == "Accepted" || !command)
        return;
      const auto reason = QString::fromStdString(body.value("message", std::string{}));
      if (command == readCommand) {
        if (result != "Applied") {
          finished("The controller settings could not be read. Nothing was changed.\n\n" + reason);
          return;
        }
        readCommand = 0;
        track();
        timeout.stop();
        before = body.at("details").at("snapshot");
        auto mapping = config_.hardware;
        mapping["probe_pin"] = config_.probe_setup.value("pin_number", 19u);
        draft = controllers::pokeys_restore_approved_settings(before, mapping);
        const auto diff = controllers::pokeys_settings_diff(before, draft);
        if (diff.empty()) {
          finished("The controller already has the approved settings. Nothing needs to be "
                   "restored. Close this window and press Reset.");
          return;
        }
        QStringList lines;
        for (const auto &item : diff)
          lines << restore_line(item);
        changes->setPlainText(lines.join('\n'));
        changes->setVisible(true);
        say(QString("The controller differs from the approved settings in %1 value%2, listed "
                    "below as controller now  →  approved.\n\nRestore writes the approved "
                    "values back, verifies them and keeps a backup of the current ones. Motor "
                    "directions and steps are not changed, and motion stays disabled.")
                .arg(diff.size())
                .arg(diff.size() == 1 ? "" : "s"));
        apply->setEnabled(true);
      } else if (command == applyCommand) {
        if (result != "Applied") {
          finished(QString(result == "Rejected"
                               ? "The restore was refused. No settings were written.\n\n"
                               : "The restore could not be verified, so the controller may be "
                                 "partly changed. Reconnect the controller, then press Reset: it "
                                 "reports whether the settings match.\n\n") +
                   reason);
          return;
        }
        finished("Approved settings restored and verified on the controller. Close this window "
                 "and press Reset.");
        log("Approved controller settings restored and verified. Press Reset.");
      }
    } catch (const std::exception &e) {
      finished(QString(applyCommand ? "The restore result could not be read, so the outcome is "
                                      "not known. Nothing will be sent again.\n\n"
                                    : "The approved settings cannot be restored automatically. "
                                      "Nothing was changed.\n\n") +
               QString::fromUtf8(e.what()));
    }
  });
  say("Reading the controller settings…");
  readCommand = send({{"action", "controller_settings_read"}});
  track();
  if (readCommand)
    timeout.start();
  else
    finished("The motion service is unavailable. Nothing was changed.");
  d.exec();
}
} // namespace contour::ui
