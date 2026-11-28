#include <QCoreApplication>
#include <QLibrary>
#include <QSysInfo>
#include <algorithm>
#include <atomic>
#include <contour/controllers/controller.hpp>
#include <contour/persistence.hpp>
#include <contour/planner/engine_client.hpp>
#include <exception>
#include <fstream>
#include <functional>
#include <iostream>
#include <thread>
#include <windows.h>
using namespace contour;
using Clock = std::chrono::steady_clock;
struct FailureSnapshot {
  std::function<void()> capture;
  ~FailureSnapshot() {
    if (std::uncaught_exceptions())
      try {
        capture();
      } catch (...) {
      }
  }
};
static std::uint64_t quantile(std::vector<std::uint64_t> values, double p) {
  if (values.empty())
    return 0;
  std::sort(values.begin(), values.end());
  return values[std::min(values.size() - 1, std::size_t(p * values.size()))];
}
static std::uint64_t us(Clock::duration d) {
  return std::chrono::duration_cast<std::chrono::microseconds>(d).count();
}
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  auto process_started = Clock::now();
  domain::Json report = {{"hardware_accessed", false},
                         {"scope", "Native planner and rebuilt C bridge, six-slot real-time mock"}};
  try {
    if (argc < 5)
      throw std::runtime_error("Expected mock directory, engine, seconds, report");
    int seconds = std::stoi(argv[3]);
    if (seconds < 1 || seconds > 7200)
      throw std::runtime_error("Stress duration outside 1..7200 seconds");
    auto root = std::filesystem::absolute(argv[1]);
    if (!std::filesystem::exists(root / "PoKeysMock.dll"))
      throw std::runtime_error("Mock DLL missing");
    QLibrary mock(QString::fromStdWString((root / "PoKeysMock.dll").wstring()));
    if (!mock.load())
      throw std::runtime_error("Mock load failed");
    auto reset = reinterpret_cast<void (*)()>(mock.resolve("pkm_reset"));
    auto buffered = reinterpret_cast<void (*)(int)>(mock.resolve("pkm_buffered_mode"));
    auto axes = reinterpret_cast<void (*)(int)>(mock.resolve("pkm_axes"));
    if (!reset || !buffered || !axes)
      throw std::runtime_error("Required mock fixtures missing");
    reset();
    auto card = controllers::make_pokeys(root / "ContourPoKeysMock.dll");
    card->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
    axes(6);
    buffered(128);
    auto snapshot = card->configuration();
    domain::MachineConfig cfg;
    cfg.minimum = {-100., -100., -100.};
    cfg.maximum = {100., 100., 100.};
    cfg.device_serial = 12345;
    cfg.steps_per_mm = {160., 160., 160.};
    cfg.max_feed = {4000., 4000., 4000.};
    cfg.acceleration = {150., 150., 150.};
    cfg.hardware = {{"serial", 12345},
                    {"fingerprint", snapshot.at("fingerprint")},
                    {"axes", 6},
                    {"controlled_axes_mask", 7},
                    {"slot_us", 1000},
                    {"max_pulses_per_slot", 125},
                    {"physical_estop_verified", true},
                    {"direction_and_scale_verified", true},
                    {"fault_inputs_reviewed", true},
                    {"pwm_channel", -1},
                    {"enable_pe_output", -1},
                    {"pwm_pin_number", 0},
                    {"enable_pin", 0},
                    {"direction_pin", 0},
                    {"enable_active_high", true},
                    {"cw_level", 1},
                    {"spindle_verified", false},
                    {"pe_output_failsafe_verified", false},
                    {"pwm_frequency_hz", 20000},
                    {"spindle_max_rpm", 18000}};
    if (!SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL))
      throw std::runtime_error("Cannot set motion owner priority");
    card->prepare(cfg);
    card->arm();
    std::string source = "G21G91G94\nG1X.1Y.05Z-.02F2500\n";
    for (int i = 0; i < 150000; ++i)
      source += "X-.1Y-.05Z.02\nX.1Y.05Z-.02\n";
    source += "M2\n";
    planner::EngineClient engine(std::filesystem::absolute(argv[2]), source, cfg, {0, 0, 0},
                                 {0, 0, 0}, 100, {}, {}, [&] { card->status(); });
    std::atomic<bool> pressure_stop{}, disk_failed{};
    std::atomic<std::uint64_t> disk_flushes{};
    std::atomic<std::uint64_t> pressure_ops{};
    std::vector<std::thread> pressure;
    for (int k = 0; k < 2; ++k)
      pressure.emplace_back([&] {
        std::uint64_t v = 1;
        while (!pressure_stop) {
          for (int i = 0; i < 100000; ++i)
            v = v * 6364136223846793005ull + 1442695040888963407ull;
          pressure_ops.fetch_add(v & 1023);
          std::this_thread::yield();
        }
      });
    const auto disk_file = std::filesystem::absolute(argv[4]).parent_path() /
                           ("pressure-" + domain::unique_id() + ".tmp");
    pressure.emplace_back([&] {
      try {
        std::string payload(2 * 1024 * 1024, 'p');
        while (!pressure_stop) {
          persistence::durable_bytes(disk_file, payload);
          ++disk_flushes;
          for (int i = 0; i < 20 && !pressure_stop; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
      } catch (...) {
        disk_failed = true;
      }
    });
    struct Join {
      std::atomic<bool> &stop;
      std::vector<std::thread> &threads;
      ~Join() {
        stop = true;
        for (auto &t : threads)
          t.join();
      }
    } join{pressure_stop, pressure};
    HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, 0x00000002, TIMER_ALL_ACCESS);
    if (!timer)
      throw std::runtime_error("High-resolution wait unavailable");
    struct Handle {
      HANDLE h;
      ~Handle() { CloseHandle(h); }
    } handle{timer};
    auto wait = [&](long long micros) {
      LARGE_INTEGER due;
      due.QuadPart = -micros * 10;
      SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE);
      WaitForSingleObject(timer, 20);
    };
    std::vector<std::uint64_t> pulls, submits, gaps;
    pulls.reserve(seconds * 20);
    submits.reserve(seconds * 40);
    gaps.reserve(seconds * 40);
    auto started = Clock::now(), last = started;
    std::uint64_t accepted = 0, max_pull = 0, max_submit = 0, max_gap = 0, min_horizon = UINT64_MAX;
    domain::Counts3 counts{};
    bool streaming = false;
    FailureSnapshot failure{[&] {
      report["fault_snapshot"] = {
          {"elapsed_seconds", std::chrono::duration<double>(Clock::now() - started).count()},
          {"accepted_slots", accepted},
          {"max_pull_us", max_pull},
          {"max_submit_us", max_submit},
          {"max_gap_us", max_gap},
          {"min_horizon_us", min_horizon},
          {"counts_accepted", counts},
          {"disk_flushes", disk_flushes.load()}};
      try {
        auto diagnostic = card->diagnostics();
        report["fault_snapshot"]["adapter"] = diagnostic.details;
      } catch (const std::exception &error) {
        report["fault_snapshot"]["diagnostic_error"] = error.what();
      }
    }};
    while (std::chrono::duration<double>(Clock::now() - started).count() < seconds) {
      planner::PullRequest request;
      request.frames = 64;
      request.on_wait = [&] { card->status(); };
      if (streaming) {
        auto h = card->diagnostics().horizon_us;
        min_horizon = std::min(min_horizon, h);
        if (h <= 20000)
          throw std::runtime_error("Stress planner reserve fell below 20 ms");
        request.timeout =
            std::chrono::milliseconds(std::min<std::uint64_t>(100, (h - 20000) / 1000));
      }
      auto before = Clock::now();
      auto batch = engine.pull(request);
      auto pull_time = us(Clock::now() - before);
      max_pull = std::max(max_pull, pull_time);
      if (streaming)
        pulls.push_back(pull_time);
      std::size_t offset = 0;
      while (offset < batch.frames.size()) {
        auto n = std::min<std::size_t>(37, batch.frames.size() - offset);
        while (streaming && card->diagnostics().horizon_us > (128 - n) * 1000)
          wait(1000);
        before = Clock::now();
        if (streaming) {
          auto gap = us(before - last);
          max_gap = std::max(max_gap, gap);
          gaps.push_back(gap);
        }
        auto count = card->submit(std::span(batch.frames).subspan(offset, n));
        auto submit_time = us(Clock::now() - before);
        max_submit = std::max(max_submit, submit_time);
        submits.push_back(submit_time);
        last = Clock::now();
        for (std::size_t i = 0; i < count; ++i)
          for (int a = 0; a < 3; ++a)
            counts[a] += batch.frames[offset + i].delta[a];
        offset += count;
        accepted += count;
        streaming |= count > 0;
        if (!count)
          wait(1000);
      }
      if (counts != batch.position)
        throw std::runtime_error("Accepted/planner counter mismatch");
      if (batch.flags & planner::Done)
        break;
    }
    while (!card->finish_step())
      wait(1000);
    auto final = card->status();
    if (final.counts != counts)
      throw std::runtime_error("Final counters disagree");
    engine.close();
    card->stop();
    card->disconnect();
    if (disk_failed)
      throw std::runtime_error("Pressure writer failed");
    report["host"] = {{"os", QSysInfo::prettyProductName().toStdString()},
                      {"architecture", QSysInfo::currentCpuArchitecture().toStdString()},
                      {"logical_threads", std::thread::hardware_concurrency()},
                      {"msvc", _MSC_FULL_VER}};
    report["engine_sha256"] =
        domain::file_sha256(domain::path_to_utf8(std::filesystem::absolute(argv[2])));
    report["owner_priority"] = "THREAD_PRIORITY_ABOVE_NORMAL";
    report["bridge_sha256"] =
        domain::file_sha256(domain::path_to_utf8(root / "ContourPoKeysMock.dll"));
    report["disk_pressure"] = {
        {"bytes_per_flush", 2097152}, {"cadence_ms", 200}, {"flushes", disk_flushes.load()}};
    auto metrics = [&](const auto &rows) {
      return domain::Json{{"samples", rows.size()},
                          {"p50_us", quantile(rows, .50)},
                          {"p95_us", quantile(rows, .95)},
                          {"p99_us", quantile(rows, .99)}};
    };
    report["active_pull"] = metrics(pulls);
    report["submit"] = metrics(submits);
    report["submit_gap"] = metrics(gaps);
    report.update({{"passed", true},
                   {"wall_seconds", std::chrono::duration<double>(Clock::now() - started).count()},
                   {"requested_seconds", seconds},
                   {"accepted_slots", accepted},
                   {"max_pull_us", max_pull},
                   {"max_submit_us", max_submit},
                   {"max_submit_gap_us", max_gap},
                   {"min_pre_pull_horizon_us", min_horizon},
                   {"cpu_pressure_threads", 2},
                   {"pressure_checksum", pressure_ops.load()},
                   {"final_counts", counts}});
  } catch (const std::exception &e) {
    report["passed"] = false;
    report["error"] = e.what();
    report["elapsed_wall_seconds"] =
        std::chrono::duration<double>(Clock::now() - process_started).count();
  }
  std::cout << report.dump(2) << '\n';
  if (argc >= 5)
    persistence::durable_json(argv[4], report);
  return report.value("passed", false) ? 0 : 1;
}
