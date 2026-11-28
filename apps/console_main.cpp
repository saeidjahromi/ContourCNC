#include <contour/ui.hpp>
#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QFileInfo>
#include <QIcon>
#include <QMessageBox>
#include <QTimer>
#include <QLockFile>
#include <contour/fusion.hpp>
#include <contour/build_options.hpp>
#include <contour/platform/dynamic_library.hpp>
#include <contour/platform/names.hpp>
int main(int argc, char **argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName("ContourCNC Native");
  QApplication::setOrganizationName("ContourCNC");
  QCommandLineParser p;
  p.addHelpOption();
  for (auto name :
       {"data", "resources", "engine", "dll", "service", "load", "screenshot", "exit-after", "size"})
    p.addOption(QCommandLineOption(QStringList(name), name, "value"));
  p.addOption(QCommandLineOption("simulation-only", "Disable physical providers"));
  p.addOption(QCommandLineOption("no-auto-connect", "Do not connect to the last controller on start"));
  p.process(app);
  try {
    QString appdir = QCoreApplication::applicationDirPath();
    QString project = QDir(appdir + "/../../../..").absolutePath();
    // A build inside a source checkout (build/msvc/bin/<config>) uses the checkout's resources
    // and keeps its data in <checkout>/data. An installed copy has neither file four levels up.
    bool development = QFileInfo::exists(project + "/CMakeLists.txt") &&
                       QFileInfo::exists(project + "/resources/theme.qss");
    auto pick = [&](const QString &key, const QString &fallback) {
      return p.isSet(key) ? p.value(key) : fallback;
    };
    QString resource =
        pick("resources", development ? project + "/resources" : appdir + "/resources");
    contour::ui::apply_theme(app, resource);
    QApplication::setWindowIcon(QIcon(resource + "/contour.ico"));
    contour::service::Options o;
    o.data = pick("data", development ? project + "/data" : appdir + "/data").toStdWString();
    QDir().mkpath(QString::fromStdWString(o.data.wstring()));
    QLockFile guiLock(contour::fusion::gui_lock(QString::fromStdWString(o.data.wstring())));
    guiLock.setStaleLockTime(0);
    if(!guiLock.tryLock(0)) {
      QMessageBox::information(nullptr,"ContourCNC","ContourCNC is already open for this profile. Use the existing window.");
      return 0;
    }
    const QString engine_file = contour::platform::executable_file_name("contour-engine");
    const QString bridge_file = QString::fromStdWString(
        contour::platform::shared_library_file_name("ContourPoKeys").wstring());
    o.engine = pick("engine", development ? project + "/bin/" + engine_file
                                          : appdir + "/" + engine_file)
                   .toStdWString();
    o.dll = pick("dll", development ? project + "/native/bin/" + bridge_file
                                    : appdir + "/" + bridge_file)
                .toStdWString();
    // A simulation-only build behaves as if --simulation-only were always given.
    o.simulation_only = p.isSet("simulation-only") || contour::build::simulation_only;
    // Auto-connect (1.12.0) is for the operator's installed app only: never in a development
    // checkout, a screenshot or a timed check run, which must not reach the real controller.
    o.auto_connect = !development && !p.isSet("no-auto-connect") && !p.isSet("screenshot") &&
                     !p.isSet("exit-after");
    contour::ui::Console window(o, pick("service", appdir + "/" + contour::platform::executable_file_name(
                                                              "ContourMotionService")), resource);
    if (p.isSet("size")) {
      const auto parts = p.value("size").split('x');
      if (parts.size() == 2) window.resize(parts[0].toInt(), parts[1].toInt());
    }
    window.show();
    if (p.isSet("load"))
      QTimer::singleShot(400, &window, [&] { window.load_file(p.value("load")); });
    if (p.isSet("screenshot"))
      QTimer::singleShot(1800, &window, [&] { window.smoke_screenshot(p.value("screenshot")); });
    if (p.isSet("exit-after"))
      QTimer::singleShot(p.value("exit-after").toInt(), &window, &QWidget::close);
    return app.exec();
  } catch (const std::exception &e) {
    QMessageBox::critical(nullptr, "ContourCNC Native", QString::fromUtf8(e.what()));
    return 1;
  }
}
