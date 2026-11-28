#include "contour/planner/engine_client.hpp"
#include "engine_launch.hpp"
#include <contour/platform/scheduling.hpp>

#include <QDir>
#include <QFile>
#include <QProcess>
#include <QTemporaryDir>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <thread>

namespace contour::planner {
namespace {
constexpr std::size_t reply_bytes = 52;
constexpr std::size_t diagnostic_limit = 16'384;
std::uint32_t u32(const char *data) {
  const auto *p = reinterpret_cast<const unsigned char *>(data);
  return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}
std::uint64_t u64(const char *data) {
  return u32(data) | (static_cast<std::uint64_t>(u32(data + 4)) << 32);
}
std::int32_t i32(const char *data) { return std::bit_cast<std::int32_t>(u32(data)); }
float f32(const char *data) { return std::bit_cast<float>(u32(data)); }
void append32(QByteArray &result, std::uint32_t value) {
  for (unsigned shift = 0; shift < 32; shift += 8)
    result.append(static_cast<char>((value >> shift) & 0xff));
}
QString qpath(const std::filesystem::path &path) {
#ifdef _WIN32
  return QString::fromStdWString(path.wstring());
#else
  return QString::fromStdString(path.string());
#endif
}
void spindle_valid(std::uint32_t state, float rpm) {
  if ((state & ~3u) != 0 || !std::isfinite(rpm) || rpm < 0 || rpm > 24000)
    throw PlanError("Invalid spindle event in native plan");
}
} // namespace

Frame decode_frame(const char *data) {
  Frame frame{
      {i32(data), i32(data + 4), i32(data + 8)}, u32(data + 12), u32(data + 16), f32(data + 20)};
  spindle_valid(frame.spindle, frame.rpm);
  for (auto delta : frame.delta)
    if (delta < -125 || delta > 125)
      throw PlanError("Pulse rate exceeds the conservative per-slot hardware limit");
  return frame;
}

LiveBatch decode_reply(const std::string &header, const std::string &payload, unsigned quota,
                       const Counts3 &previous, std::uint64_t previous_frames) {
  if (header.size() != reply_bytes || header.compare(0, 4, "RSP2") != 0 ||
      u32(header.data() + 4) != 1)
    throw PlanError("Invalid grblHAL stream response header");
  const auto count = u32(header.data() + 8);
  const auto flags = u32(header.data() + 12);
  if (quota < 1 || quota > 64 || count > quota || count > 64 || (flags & ~15u) ||
      ((flags & Held) && (flags & Holding)) || payload.size() != count * frame_record_bytes)
    throw PlanError("Invalid grblHAL stream response quota, flags or length");
  LiveBatch batch;
  batch.flags = flags;
  for (unsigned axis = 0; axis < 3; ++axis)
    batch.position[axis] = i32(header.data() + 16 + axis * 4);
  batch.line = u32(header.data() + 28);
  batch.feed = u32(header.data() + 32);
  batch.spindle = u32(header.data() + 36);
  batch.rpm = f32(header.data() + 40);
  batch.emitted_frames = u64(header.data() + 44);
  if (batch.feed < 10 || batch.feed > 200)
    throw PlanError("Invalid grblHAL stream feed override");
  spindle_valid(batch.spindle, batch.rpm);
  Counts3 position = previous;
  batch.frames.reserve(count);
  for (unsigned n = 0; n < count; ++n) {
    Frame frame = decode_frame(payload.data() + n * frame_record_bytes);
    for (unsigned axis = 0; axis < 3; ++axis) {
      // A controller-compatible stream cannot wrap its signed 32-bit counters.
      if (position[axis] < INT32_MIN || position[axis] > INT32_MAX)
        throw PlanError("Native planner initial counters exceed the signed 32-bit range");
      position[axis] += frame.delta[axis];
      if (position[axis] < INT32_MIN || position[axis] > INT32_MAX)
        throw PlanError("Native planner counters exceed the signed 32-bit range");
    }
    batch.frames.push_back(frame);
  }
  if (position != batch.position || previous_frames > UINT64_MAX - count ||
      previous_frames + count != batch.emitted_frames)
    throw PlanError("grblHAL frame/counter accounting differs from its output");
  return batch;
}

struct EngineClient::Impl {
  // Declared in this order so the process is destroyed first, then its folder, and the
  // launch helper thread is released last.
  std::shared_ptr<void> launch_helper;
  std::unique_ptr<QTemporaryDir> scratch;
  std::unique_ptr<QProcess> process;
  Counts3 initial{}, position{};
  std::uint64_t emitted{};
  bool closed{}, done{}, handshake{};
  std::string stderr_text;
  std::thread::id owner{std::this_thread::get_id()};
  std::set<std::uint32_t> source_lines;
  std::array<bool, 3> enabled_axes{};

  void require_owner() const {
    if (owner != std::this_thread::get_id())
      throw PlanError("Planner client accessed outside its owning thread");
  }
  void collect_diagnostics() {
    process->setReadChannel(QProcess::StandardError);
    while (process->bytesAvailable() > 0) {
      auto part = process->read(4096);
      if (stderr_text.size() < diagnostic_limit)
        stderr_text.append(part.constData(),
                           std::min<std::size_t>(static_cast<std::size_t>(part.size()),
                                                 diagnostic_limit - stderr_text.size()));
    }
    process->setReadChannel(QProcess::StandardOutput);
  }
  [[noreturn]] void failure(const std::string &reason) {
    collect_diagnostics();
    throw PlanError(stderr_text.empty() ? reason : reason + ": " + stderr_text);
  }
  QByteArray exact(std::size_t length, const PullRequest &request,
                   std::chrono::steady_clock::time_point deadline,
                   std::chrono::steady_clock::time_point &next_service) {
    if (length > 64 * frame_record_bytes)
      throw PlanError("Unbounded native planner read rejected");
    QByteArray output;
    output.reserve(static_cast<qsizetype>(length));
    while (static_cast<std::size_t>(output.size()) < length) {
      if (request.cancelled && request.cancelled())
        throw PlanError("Stopped while waiting for the planner");
      auto now = std::chrono::steady_clock::now();
      if (now >= deadline)
        failure("grblHAL did not return the requested motion batch before its deadline");
      if (request.on_wait && now >= next_service) {
        request.on_wait();
        next_service = std::chrono::steady_clock::now() + request.service_interval;
      }
      collect_diagnostics();
      if (process->bytesAvailable() > static_cast<qint64>(reply_bytes + 64 * frame_record_bytes + 8))
        failure("grblHAL returned unsolicited or oversized output");
      auto part =
          process->read(static_cast<qint64>(length - static_cast<std::size_t>(output.size())));
      if (!part.isEmpty()) {
        output.append(part);
        continue;
      }
      if (process->state() == QProcess::NotRunning)
        failure("grblHAL stream ended before a complete response");
      const auto remain =
          std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
      process->waitForReadyRead(static_cast<int>(std::clamp<std::int64_t>(remain, 1, 10)));
    }
    return output;
  }
};

EngineClient::EngineClient(const std::filesystem::path &engine_path, std::string_view source,
                           const MachineConfig &config, const Vec3 &initial, const Vec3 &offset,
                           unsigned feed, std::string_view restore, std::string_view prepared_code,
                           std::function<void()> startup_service,
                           const std::filesystem::path &scratch_root)
    : impl_(std::make_unique<Impl>()) {
  config.validate();
  if (feed < 10 || feed > 200)
    throw PlanError("Feed override must be 10-200 percent");
  impl_->initial = planner::initial_counts(initial, config);
  impl_->position = impl_->initial;
  impl_->enabled_axes = config.enabled_axes;
  auto next_service = std::chrono::steady_clock::now();
  auto service = [&] {
    if (startup_service && std::chrono::steady_clock::now() >= next_service) {
      startup_service();
      next_service = std::chrono::steady_clock::now() + std::chrono::milliseconds(25);
    }
  };
  service();
  const auto prepared = prepare_program(source, config, offset, restore, service);
  std::size_t line_index = 0;
  for (auto line : prepared.normalized.source_lines) {
    if (line_index++ % 2048 == 0)
      service();
    impl_->source_lines.insert(line);
  }
  impl_->source_lines.insert(0);
  if (!prepared_code.empty() && prepared_code != prepared.code)
    throw PlanError("Prepared engine source differs from the immutable source/configuration");
  EngineLaunchRequest request;
  request.engine = qpath(engine_path);
  // Scratch files stay on the data drive when the caller names a folder there.
  request.scratch_pattern = scratch_root.empty()
                                ? QDir::tempPath() + "/contour-native-live-XXXXXX"
                                : qpath(scratch_root) + "/live-XXXXXX";
  request.code = prepared.code;
  request.arguments << "-";
  for (const auto &values : {config.steps_per_mm, config.max_feed, config.acceleration})
    for (double value : values)
      request.arguments << QString::number(value, 'g', 17);
  for (auto count : impl_->initial)
    request.arguments << QString::number(static_cast<qlonglong>(count));
  request.arguments << QString::number(feed);
  // Live planning runs at high priority so other programs cannot starve it; previews
  // remain normal priority. All motion reserve/watchdog deadlines remain unchanged.
  request.priority_flags = 0x00000080ul; // HIGH_PRIORITY_CLASS
  request.high_qos = true;
  // The launch itself runs on a helper thread: this caller keeps servicing the
  // controller (startup_service) until the engine is running.
  auto launched = launch_engine(std::move(request), service);
  impl_->launch_helper = std::move(launched.helper);
  impl_->scratch = std::move(launched.scratch);
  impl_->process = std::move(launched.process);
}

EngineClient::~EngineClient() { close(); }

LiveBatch EngineClient::pull(const PullRequest &request) {
  impl_->require_owner();
  if (impl_->closed || impl_->done)
    throw PlanError("Planner session is closed or complete");
  if (request.frames < 1 || request.frames > 64 || request.feed < 10 || request.feed > 200 ||
      static_cast<unsigned>(request.action) > 3 || request.timeout.count() <= 0 ||
      request.timeout > std::chrono::seconds(30) || request.service_interval.count() < 1 ||
      request.service_interval > std::chrono::seconds(1))
    throw PlanError("Invalid live planner request");
  try {
    const auto deadline = std::chrono::steady_clock::now() + request.timeout;
    auto next_service = std::chrono::steady_clock::now() + request.service_interval;
    if (!impl_->handshake) {
      if (impl_->exact(8, request, deadline, next_service) != "CTSTRM02")
        throw PlanError("Incompatible grblHAL streaming engine");
      impl_->handshake = true;
    }
    QByteArray command("CMD2", 4);
    append32(command, request.frames);
    append32(command, static_cast<std::uint32_t>(request.action));
    append32(command, request.feed);
    if (impl_->process->write(command) != command.size())
      impl_->failure("Cannot submit native planner request");
    while (impl_->process->bytesToWrite() > 0) {
      if (request.cancelled && request.cancelled())
        throw PlanError("Stopped while sending a planner request");
      if (std::chrono::steady_clock::now() >= deadline)
        impl_->failure("Native planner request write timed out");
      impl_->process->waitForBytesWritten(10);
    }
    if (request.action == Action::Abort) {
      close();
      throw PlanError("Planner operation aborted");
    }
    const auto header = impl_->exact(reply_bytes, request, deadline, next_service);
    if (header.left(4) != "RSP2" || u32(header.data() + 4) != 1 ||
        u32(header.data() + 8) > request.frames)
      throw PlanError("Invalid grblHAL stream response header or quota");
    const auto payload =
        impl_->exact(u32(header.data() + 8) * frame_record_bytes, request, deadline, next_service);
    auto batch = decode_reply(header.toStdString(), payload.toStdString(), request.frames,
                              impl_->position, impl_->emitted);
    if (!impl_->source_lines.contains(batch.line))
      throw PlanError("Native planner reported an unknown source line");
    for (const auto &frame : batch.frames) {
      if (!impl_->source_lines.contains(frame.line))
        throw PlanError("Native frame reported an unknown source line");
      for (unsigned axis = 0; axis < 3; ++axis)
        if (frame.delta[axis] != 0 && !impl_->enabled_axes[axis])
          throw PlanError("Program moves a disabled motor");
    }
    impl_->position = batch.position;
    impl_->emitted = batch.emitted_frames;
    impl_->done = (batch.flags & Done) != 0;
    return batch;
  } catch (...) {
    close();
    throw;
  }
}

void EngineClient::close() noexcept {
  try {
    close({});
  } catch (...) {
  }
}
void EngineClient::close(const std::function<void()> &service) {
  if (!impl_ || impl_->closed)
    return;
  impl_->closed = true;
  // Close is intentionally bounded and never requests controller activity.
  // Qt has no portable graceful console shutdown; kill this disposable worker.
  if (!impl_->process)
    return; // The engine never started.
  if (impl_->process->state() != QProcess::NotRunning) {
    impl_->process->kill();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    std::exception_ptr servicing_error;
    while (impl_->process->state() != QProcess::NotRunning &&
           std::chrono::steady_clock::now() < deadline) {
      if (service && !servicing_error) {
        try {
          service();
        } catch (...) {
          servicing_error = std::current_exception();
        }
      }
      impl_->process->waitForFinished(25);
    }
    impl_->collect_diagnostics();
    impl_->process->close();
    if (servicing_error)
      std::rethrow_exception(servicing_error);
    return;
  }
  impl_->collect_diagnostics();
  impl_->process->close();
}
bool EngineClient::complete() const noexcept { return impl_ && impl_->done; }
Counts3 EngineClient::initial_position() const noexcept { return impl_->initial; }
std::string EngineClient::diagnostics() const { return impl_->stderr_text; }

} // namespace contour::planner
