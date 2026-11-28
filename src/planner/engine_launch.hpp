#pragma once

#include "contour/planner/plan.hpp"
#include <contour/platform/child_process.hpp>
#include <contour/platform/scheduling.hpp>

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QString>
#include <QStringList>
#include <QTemporaryDir>
#include <QThread>
#include <QtGlobal>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace contour::planner {

struct EngineLaunchRequest {
  QString engine;          // contour-engine executable
  QString scratch_pattern; // QTemporaryDir template, ending in XXXXXX
  std::string code;        // prepared program written as program.nc
  QStringList arguments;   // everything after the input path
  bool states_file{};      // append the parser-state path as the last argument
  unsigned long priority_flags{}; // extra CreateProcess flags (priority class)
  bool high_qos{};
  const char *start_error{"Cannot start the native planner"};
  const char *folder_error{"Could not create a private planner working directory"};
  const char *write_error{"Could not write the immutable planner source"};
};

struct EngineLaunch {
  // Declared in this order so the process is destroyed first, then its folder, and the
  // helper thread is released last (see launch_engine).
  std::shared_ptr<void> helper;
  std::unique_ptr<QTemporaryDir> scratch;
  std::unique_ptr<QProcess> process;
  QString states_path;
};

// Creating the working folder, writing the program and CreateProcess can each block for
// hundreds of milliseconds on a busy disk or under a virus scan. A caller that owns the
// controller must keep servicing it during that time (the PoKeys stops itself after 300 ms
// of silence), so the blocking work runs on a helper thread while `service` keeps running
// on the caller. The started process is handed to the calling thread before this returns.
// If `service` throws (Stop, controller fault), the launch is abandoned and the helper
// retires whatever it started.
//
// Windows cancels a thread's pending overlapped I/O when that thread exits, and the first
// reads of the engine's output pipes are issued by the thread that starts the process.
// The helper therefore stays parked until the returned EngineLaunch (its `helper` member)
// is destroyed; letting it exit earlier silently breaks the pipes.
inline EngineLaunch launch_engine(EngineLaunchRequest request,
                                  const std::function<void()> &service) {
  struct Shared {
    std::mutex mutex;
    std::condition_variable ready;
    bool finished{}, abandoned{}, released{};
    EngineLaunch result;
    std::string error;
  };
  auto shared = std::make_shared<Shared>();
  const std::string start_error = request.start_error;
  std::thread([shared, owner = QThread::currentThread(), request = std::move(request)] {
    EngineLaunch made;
    std::string error;
    try {
      // Test hook: stands in for a slow disk or a virus scan during the launch. The
      // delay happens on this helper thread, exactly where a real one would.
      if (const int delay = qEnvironmentVariableIntValue("CONTOUR_ENGINE_LAUNCH_DELAY_MS");
          delay > 0)
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min(delay, 5000)));
      const QFileInfo pattern(request.scratch_pattern);
      if (!QDir().mkpath(pattern.absolutePath()))
        throw PlanError(request.folder_error);
      made.scratch = std::make_unique<QTemporaryDir>(request.scratch_pattern);
      if (!made.scratch->isValid())
        throw PlanError(request.folder_error);
      const auto input_path = made.scratch->filePath("program.nc");
      {
        QFile file(input_path);
        if (!file.open(QIODevice::WriteOnly) ||
            file.write(request.code.data(), static_cast<qint64>(request.code.size())) !=
                static_cast<qint64>(request.code.size()))
          throw PlanError(request.write_error);
        file.close();
        if (file.error() != QFile::NoError)
          throw PlanError(request.write_error);
      }
      QStringList arguments{input_path};
      arguments << request.arguments;
      if (request.states_file) {
        made.states_path = made.scratch->filePath("parser-states.jsonl");
        arguments << made.states_path;
      }
      made.process = std::make_unique<QProcess>();
      made.process->setWorkingDirectory(made.scratch->path());
      made.process->setProgram(request.engine);
      made.process->setArguments(arguments);
      made.process->setProcessChannelMode(QProcess::SeparateChannels);
      {
        platform::ChildProcessPolicy child;
        child.extra_creation_flags = request.priority_flags;
        platform::start_without_console_window(*made.process, child);
      }
      made.process->start();
      if (!made.process->waitForStarted(5000))
        throw PlanError(std::string(request.start_error) + ": " +
                        made.process->errorString().toStdString());
      if (request.high_qos)
        platform::request_high_qos_for_process(std::uint64_t(made.process->processId()));
    } catch (const std::exception &e) {
      error = e.what();
      if (error.empty())
        error = request.start_error;
    }
    bool retire = false;
    {
      std::lock_guard lock(shared->mutex);
      retire = shared->abandoned || !error.empty();
      if (!retire) {
        // QProcess belongs to one thread; give it to the caller before it is used there.
        made.process->moveToThread(owner);
        shared->result = std::move(made);
      }
      shared->error = std::move(error);
      shared->finished = true;
    }
    shared->ready.notify_all();
    if (retire) {
      made.process.reset(); // kills a started engine nobody is waiting for
      made.scratch.reset();
      return;
    }
    // Stay alive for as long as the engine's pipes are in use.
    std::unique_lock lock(shared->mutex);
    shared->ready.wait(lock, [&] { return shared->released; });
  }).detach();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  auto abandon = [&] {
    EngineLaunch unused;
    {
      std::lock_guard lock(shared->mutex);
      shared->abandoned = true;
      unused = std::move(shared->result);
    }
    // `unused` (a process that finished starting just now) is destroyed here; then the
    // parked helper may go.
    unused = EngineLaunch{};
    {
      std::lock_guard lock(shared->mutex);
      shared->released = true;
    }
    shared->ready.notify_all();
  };
  try {
    std::unique_lock lock(shared->mutex);
    while (!shared->finished) {
      shared->ready.wait_for(lock, std::chrono::milliseconds(2));
      if (shared->finished)
        break;
      lock.unlock();
      if (service)
        service();
      if (std::chrono::steady_clock::now() >= deadline)
        throw PlanError(start_error + ": the engine did not start in time");
      lock.lock();
    }
  } catch (...) {
    abandon();
    throw;
  }
  std::lock_guard lock(shared->mutex);
  if (!shared->error.empty())
    throw PlanError(shared->error);
  EngineLaunch result = std::move(shared->result);
  result.helper = std::shared_ptr<void>(nullptr, [shared](void *) {
    {
      std::lock_guard release(shared->mutex);
      shared->released = true;
    }
    shared->ready.notify_all();
  });
  return result;
}

} // namespace contour::planner
