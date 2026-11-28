#include <contour/ipc/client.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QTemporaryDir>
#include <iostream>
#include <windows.h>

using namespace contour;
static void check(bool value, const char *why) {
  if (!value) throw std::runtime_error(why);
}
template <class Predicate> static bool until(Predicate predicate, int timeout) {
  QElapsedTimer timer; timer.start();
  do {
    QCoreApplication::processEvents();
    if (predicate()) return true;
    QThread::msleep(5);
  } while (timer.elapsed() < timeout);
  return predicate();
}

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  const auto arguments = app.arguments();
  if (arguments.contains("--endpoint")) {
    // Self-contained child fixture: no SDK, hardware, or controller pipes.
    const auto root = arguments.at(arguments.indexOf("--data") + 1);
    QFile ready(root + "/ready");
    if (!ready.open(QIODevice::WriteOnly)) return 31;
    ready.write(QByteArray::number(app.applicationPid())); ready.close();
    if (QFile::exists(root + "/exit")) {
      QThread::msleep(120); // Let the parent acquire a process query handle.
      return 23;
    }
    const auto cancel_index = arguments.indexOf("--startup-cancel");
    const auto cancel_name = cancel_index < 0 ? QString{} : arguments.at(cancel_index + 1);
    HANDLE cancel = cancel_name.isEmpty() ? nullptr : OpenEventW(SYNCHRONIZE, FALSE,
                         reinterpret_cast<LPCWSTR>(cancel_name.utf16()));
    until([&] { return QFile::exists(root + "/release") ||
                       (cancel && WaitForSingleObject(cancel, 0) == WAIT_OBJECT_0); }, 15000);
    if (cancel) CloseHandle(cancel);
    return 0;
  }
  try {
    bool cancellation = false, quiet = false, early_exit = false;
    QString exit_message;
    for (const bool exits : {false, true}) {
      QTemporaryDir scratch;
      check(scratch.isValid(), "Cannot create isolated startup fixture");
      if (exits) {
        QFile marker(scratch.path() + "/exit");
        check(marker.open(QIODevice::WriteOnly), "Cannot create fixture mode");
      }
      ipc::Client client;
      QString error;
      QObject::connect(&client, &ipc::Client::connectionError, &app,
                       [&](const QString &message) { error = message; });
      service::Options options;
      options.data = std::filesystem::path(scratch.path().toStdWString());
      options.simulation_only = true;
      client.launch(app.applicationFilePath(), options);
      check(until([&] { return QFile::exists(scratch.path() + "/ready"); }, 5000),
            "Startup fixture did not launch");
      if (exits) {
        early_exit = until([&] { return !client.isRunning(); }, 2000);
        if (!early_exit) client.wait(12000); // Let a broken baseline exit safely.
        QCoreApplication::processEvents();
        exit_message = error;
      } else {
        QFile ready(scratch.path() + "/ready"); ready.open(QIODevice::ReadOnly);
        const auto pid = ready.readAll().toULong();
        HANDLE child = OpenProcess(SYNCHRONIZE, FALSE, pid);
        client.finish();
        cancellation = client.wait(1500);
        if (!cancellation) client.wait(12000);
        QCoreApplication::processEvents();
        quiet = error.isEmpty();
        QFile release(scratch.path() + "/release");
        check(release.open(QIODevice::WriteOnly), "Cannot release owned fixture child");
        release.close();
        if (child) { WaitForSingleObject(child, 2000); CloseHandle(child); }
      }
    }
    std::cout << "cancel_prompt=" << cancellation << " cancel_quiet=" << quiet
              << " early_exit_prompt=" << early_exit
              << " exit_message=" << exit_message.toStdString() << '\n';
    check(cancellation, "Closing during startup did not promptly join the client thread");
    check(quiet, "Intentional startup cancellation reported an error");
    check(early_exit, "An already-exited child waited the full startup timeout");
    check(exit_message.contains("code 23"), "Actual service exit code was not reported");
    check(argc == 3, "Expected real service and engine for isolated reopen checks");
    QTemporaryDir profile;
    check(profile.isValid(), "Cannot create isolated rapid-reopen profile");
    service::Options real_options;
    real_options.data = std::filesystem::path(profile.path().toStdWString());
    real_options.engine = domain::path_from_utf8(argv[2]);
    real_options.simulation_only = true;
    for (int delay : {0, 1, 5, 10, 20, 30, 50, 0}) {
      {
        ipc::Client cancelled;
        cancelled.launch(QString::fromLocal8Bit(argv[1]), real_options);
        if (delay) QThread::msleep(delay);
        cancelled.finish();
        check(cancelled.wait(2500), "Cancelled real startup did not release promptly");
      }
      ipc::Client reopened;
      reopened.launch(QString::fromLocal8Bit(argv[1]), real_options);
      check(until([&] { return reopened.state().contains("phase"); }, 2500),
            "Immediate reopen could not reacquire the machine profile");
      check(!reopened.state().value("connected", true), "Reopen connected a controller");
      reopened.finish();
      check(reopened.wait(2500), "Reopened service did not close cleanly");
    }
    std::cout << "4 client startup checks and 8 immediate profile reopen cycles passed; "
                 "isolated simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
