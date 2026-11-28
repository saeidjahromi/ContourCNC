#include <contour/controllers/controller.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <QCoreApplication>
#include <QLibrary>
#include <future>
#include <iostream>
#include <fstream>
#include <thread>
#include <windows.h>
using namespace contour;
// The bridge and the mock both time with QueryPerformanceCounter in microseconds.
static std::uint64_t qpc_us() {
  LARGE_INTEGER counter, frequency;
  QueryPerformanceCounter(&counter);
  QueryPerformanceFrequency(&frequency);
  return std::uint64_t(counter.QuadPart / frequency.QuadPart) * 1000000ull +
         std::uint64_t(counter.QuadPart % frequency.QuadPart) * 1000000ull / std::uint64_t(frequency.QuadPart);
}
static int checks = 0;
void check(bool v, const char *why) {
  ++checks;
  if (!v)
    throw std::runtime_error(why);
}
template <class F> void rejects(F f) {
  try {
    f();
  } catch (const std::exception &) {
    ++checks;
    return;
  }
  throw std::runtime_error("Expected failure");
}
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  try {
    auto root = std::filesystem::absolute(argv[1]);
    if (argc > 2) {
      std::ifstream input(argv[2]);
      auto golden = domain::Json::parse(input);
      check(controllers::prepared_pokeys_configuration(
                golden.at("snapshot"), golden.at("mapping")) == golden.at("projected"),
            "Native preparation differs from the frozen Python approval projection");
    }
    auto controller = controllers::make_pokeys(root / "ContourPoKeysMock.dll");
    QLibrary mock(QString::fromStdWString((root / "PoKeysMock.dll").wstring()));
    if (!mock.load())
      throw std::runtime_error(mock.errorString().toStdString());
#define GET(type, n)                                                                               \
  auto n = reinterpret_cast<type>(mock.resolve(#n));                                               \
  if (!n)                                                                                          \
  throw std::runtime_error("Missing mock " #n)
    GET(void (*)(), pkm_reset);
    GET(int (*)(), pkm_writes);
    GET(int (*)(), pkm_submits);
    GET(int (*)(), pkm_status_reads);
    GET(void (*)(int), pkm_fail_status_once);
    GET(void (*)(int), pkm_accept);
    GET(void (*)(int), pkm_fail_submit);
    GET(std::uint16_t (*)(int), pkm_word);
    GET(void (*)(int), pkm_fail_after_accept);
    GET(void (*)(int), pkm_submit_delay);
    GET(std::uint64_t (*)(), pkm_motion_ready_deadline);
    GET(std::uint32_t (*)(), pkm_submit_timeout);
    GET(void (*)(int, int), pkm_submit_delay_at);
    GET(void (*)(), pkm_prepare_fixture);
    GET(void (*)(int), pkm_axes);
    GET(void (*)(int, int), pkm_axisconfig_at);
    GET(int (*)(), pkm_max_enable_mask);
    GET(void (*)(int, int, int, int, int), pkm_probe_setup);
    GET(void (*)(int), pkm_state);
    GET(void (*)(int), pkm_probe_open_on_finish);
    GET(int (*)(), pkm_probe_polarity);
    GET(void (*)(int), pkm_probe_pin_function);
    GET(void (*)(int), pkm_probe_level);
    GET(void (*)(int), pkm_probe_status_mask);
    GET(void (*)(int, int), pkm_probe_latch_error);
    GET(void (*)(int), pkm_buffered_mode);
    GET(int (*)(), pkm_probe_leftovers_at_finish);
    GET(int (*)(), pkm_queued);
    GET(void (*)(int), pkm_fail_axis_set);
    GET(void (*)(int), pkm_refuse_stop);
    GET(void (*)(int), pkm_position);
    GET(int (*)(), pkm_axis_writes);
    GET(void (*)(std::uint32_t), pkm_minimum_read_timeout);
    GET(std::uint32_t (*)(), pkm_timeout);
    GET(std::uint32_t (*)(int), pkm_status_timeout_at);
    GET(int (*)(), pkm_command_timeout_violations);
    GET(int (*)(), pkm_retry_violations);
#undef GET
    const auto check_stop_certainty = [&](bool expected, const char *why) {
      const auto status_reads = pkm_status_reads(), writes = pkm_writes(), submits = pkm_submits();
      const auto status = controller->status();
      const auto diagnostics = controller->diagnostics();
      check(status.stop_confirmed == expected &&
                status.stop_confirmed == diagnostics.stop_confirmed, why);
      check(pkm_status_reads() == status_reads + 1 && pkm_writes() == writes &&
                pkm_submits() == submits,
            "Stop certainty added device I/O beyond the existing status read");
    };
    pkm_reset();
    // The observed reconnect had 26 ms RTT. Model replies that cannot arrive
    // within 20 ms, without accessing Ethernet or enabling the mock motors.
    pkm_minimum_read_timeout(30);
    const auto connected = controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
    check(!connected.stop_confirmed, "Read-only connect fabricated confirmed STOP/OFF");
    check_stop_certainty(false, "Connected status disagrees with unconfirmed stop evidence");
    auto snapshot = controller->configuration();
    check(pkm_status_timeout_at(0)==100, "Initial read-only connection still has a 20 ms deadline");
    check(pkm_timeout()==1000, "Commands do not wait 1 s for the controller's reply like Mach3");
    pkm_minimum_read_timeout(0);
    check(pkm_writes() == 0, "Read-only connection wrote outputs");
    auto before = pkm_writes(), reads = pkm_status_reads();
    check(std::async(std::launch::async,
                     [&] {
                       try {
                         controller->status();
                         return false;
                       } catch (...) {
                         return true;
                       }
                     })
              .get(),
          "Cross-thread access was not rejected");
    check(pkm_writes() == before, "Cross-thread access wrote outputs");
    check(pkm_status_reads() == reads, "Cross-thread check ran after SDK access");
    domain::MachineConfig c;
    c.device_serial = 12345;
    c.hardware = {{"serial", 12345},
                  {"fingerprint", snapshot.at("fingerprint")},
                  {"axes", snapshot.at("axes")},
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
    {
      auto unsupported = c;
      unsupported.hardware["max_pulses_per_slot"] = 1;
      const auto status_reads = pkm_status_reads(), writes = pkm_writes(), submits = pkm_submits();
      rejects([&] { controller->prepare(unsupported); });
      rejects([&] { controller->arm(); });
      check(pkm_status_reads() == status_reads && pkm_writes() == writes &&
                pkm_submits() == submits && pkm_max_enable_mask() == 0,
            "Unsupported pulse ceiling performed I/O or enabled motion before rejection");
      check(unsupported.hardware.at("max_pulses_per_slot") == 1,
            "Unsupported pulse ceiling was silently raised");
    }
    controller->prepare(c);
    controller->arm();
    check_stop_certainty(false, "Armed status fabricated confirmed STOP/OFF");
    {
      const auto statusReads = pkm_status_reads(), settingsWrites = pkm_writes();
      rejects([&] { controller->settings_snapshot(); });
      rejects([&] { controller->idle_diagnostics(); });
      check(pkm_status_reads() == statusReads && pkm_writes() == settingsWrites,
            "Settings or idle input scan performed I/O while armed");
    }
    {
      // One missed status reply while the controller is known idle is asked again;
      // the connection stays up and the retry is counted for diagnostics.
      const auto before = controller->diagnostics().details.at("read_retries").get<unsigned>();
      pkm_fail_status_once(1);
      const auto idle = controller->status();
      check(idle.connected && idle.armed && !idle.fault &&
                controller->diagnostics().details.at("read_retries").get<unsigned>() == before + 1,
            "A single missed idle status reply dropped the controller");
      // Like PoLabs' library: wait 1 s for a reply, and while still ask up to three times.
      pkm_fail_status_once(2);
      const auto twice = controller->status();
      check(twice.connected && twice.armed && !twice.fault &&
                controller->diagnostics().details.at("read_retries").get<unsigned>() == before + 3 &&
                pkm_status_timeout_at(pkm_status_reads() - 1) > 900 &&
                pkm_status_timeout_at(pkm_status_reads() - 1) <= 1000 && pkm_timeout() == 1000,
            "Two quickly failed idle status reads were not asked again within the 1 s wait");
    }
    std::vector<planner::Frame> frames(2);
    frames[0].delta = {125, -125, 0};
    frames[1].delta = {1, 2, 3};
    before = pkm_submits();
    bool cancelled = false;
    try {
      controller->submit_interruptible(frames, [] { return true; });
    } catch (const controllers::SubmissionCancelled &) {
      cancelled = true;
    }
    check(cancelled && pkm_submits() == before, "Cancellation before transmit submitted motion");
    check(!controller->diagnostics().uncertain, "Unsent motion became uncertain");
    pkm_accept(1);
    check(controller->submit(frames) == 1, "Partial acceptance not honored");
    check(pkm_word(0) == 125 && pkm_word(1) == 0x807d, "Signed pulse encoding changed");
    while (!controller->finish_step())
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    check(controller->status().counts == domain::Counts3({125, -125, 0}),
          "Unaccepted suffix advanced counters");
    pkm_accept(-1);
    before = pkm_submits();
    pkm_submit_delay(5);
    cancelled = false;
    try {
      controller->submit_interruptible(frames, [&] { return pkm_submits() > before; });
    } catch (const controllers::SubmissionCancelled &) {
      cancelled = true;
    }
    check(cancelled && pkm_submits() == before + 1, "Post-send cancellation replayed motion");
    check(controller->diagnostics().uncertain && !controller->status().fault,
          "Deliberate Stop must retain uncertainty without a controller-fault latch");
    rejects([&] { controller->submit(frames); });
    controller->stop();
    check(controller->diagnostics().stop_confirmed && controller->diagnostics().uncertain,
          "Stop did not preserve independent acknowledgement uncertainty");
    check_stop_certainty(true, "Verified Stop was not reflected in status");
    pkm_submit_delay(0);
    controller->arm();
    check_stop_certainty(false, "Rearm retained stale confirmed-stop status");
    check(controller->status().armed && !controller->diagnostics().uncertain,
          "Explicit rearm failed after confirmed Stop without reconnect");
    {
      // Mach3's way: with motion queued, a status read waits 1 s; a motion reply is awaited 1 s.
      // A motion packet is never resent.
      std::vector<planner::Frame> still(74);
      check(controller->submit(std::span<const planner::Frame>(still.data(), 60)) == 60,
            "Could not queue the timing fixture");
      controller->status();
      check(pkm_status_timeout_at(pkm_status_reads() - 1) == 1000 && pkm_timeout() == 1000,
            "A status read with motion queued does not wait 1 s");
      const auto submits_before = pkm_submits();
      const auto before_submit = qpc_us();
      controller->submit(std::span<const planner::Frame>(still.data(), 1));
      const auto deadline = pkm_motion_ready_deadline();
      check(deadline >= before_submit + 1000000ull && deadline <= qpc_us() + 1000000ull &&
                pkm_submit_timeout() == 1000 && pkm_submits() == submits_before + 1,
            "Motion reply is not awaited 1 s, or was resent");
      // The queue runs empty (a late reply, a short stall): the machine pauses, and the next
      // packet and status read continue the job instead of stopping it.
      std::this_thread::sleep_for(std::chrono::milliseconds(120));
      const auto paused = controller->status();
      check(paused.armed && !paused.fault && !controller->diagnostics().uncertain,
            "An empty queue stopped the job instead of pausing it");
      const auto resend_check = pkm_submits();
      check(controller->submit(std::span<const planner::Frame>(still.data(), 30)) == 30 &&
                pkm_submits() == resend_check + 1 && !controller->diagnostics().uncertain,
            "Motion after a pause was refused or sent twice");
      const auto horizon = controller->diagnostics().horizon_us;
      check(horizon <= 31000, "After a pause more time was counted as queued than was sent");
      while (!controller->finish_step())
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      check(controller->status().armed && !controller->diagnostics().uncertain &&
                pkm_status_timeout_at(pkm_status_reads() - 1) == 1000,
            "The job did not finish cleanly after a pause");
    }
    pkm_fail_after_accept(1);
    before = pkm_submits();
    rejects([&] { controller->submit(frames); });
    check(pkm_submits() == before + 1, "Unknown ACK resent a motion packet");
    check(!controller->status().armed, "Fault left axes armed");
    controller->stop();
    check(controller->diagnostics().stop_confirmed && controller->diagnostics().uncertain,
          "Confirmed Stop must remain distinct from uncertain prior motion");
    controller->disconnect();

    {
      // Mach3's way, with the simulated controller's real queue, clock and 300 ms watchdog:
      // a late reply lets the queue run empty, the machine pauses, and the job continues to the
      // exact final position; a stall past the watchdog stops it instead.
      pkm_reset();
      controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
      controller->prepare(c);
      controller->arm();
      pkm_buffered_mode(128);
      std::vector<planner::Frame> move(30);
      for (auto &frame : move) frame.delta = {2, 0, 0};
      const auto x0 = controller->status().all_counts[0];
      check(controller->submit(move) == 30, "Could not queue the pause fixture");
      std::this_thread::sleep_for(std::chrono::milliseconds(120)); // The queue runs empty.
      const auto paused = controller->status();
      check(paused.armed && !paused.fault && !controller->diagnostics().uncertain,
            "An empty queue stopped the job instead of pausing it");
      pkm_submit_delay_at(0, 150); // This packet's reply arrives 150 ms late.
      const auto sent = pkm_submits();
      check(controller->submit(move) == 30 && pkm_submits() == sent + 1 &&
                !controller->diagnostics().uncertain && controller->status().armed,
            "A 150 ms late reply stopped the job or resent motion");
      while (!controller->finish_step())
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      check(controller->status().all_counts[0] == x0 + 120 && !controller->status().fault,
            "The paused job did not finish at its exact final position");
      // A stall longer than the controller's 300 ms watchdog: the controller stops itself, and
      // the job stops (it does not keep sending into a stopped controller).
      check(controller->submit(move) == 30, "Could not queue the watchdog fixture");
      pkm_submit_delay_at(0, 450);
      rejects([&] { controller->submit(move); });
      check(!controller->status().armed, "A stall past the watchdog did not stop the job");
      try { controller->stop(); } catch (const std::exception &) {}
      controller->disconnect();
    }

    // A failed STOP acknowledgement must remain unconfirmed in both accessors.
    pkm_reset();
    controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
    controller->prepare(c);
    controller->arm();
    pkm_refuse_stop(1);
    rejects([&] { controller->stop(); });
    check_stop_certainty(false, "Failed Stop was published as confirmed");
    pkm_refuse_stop(0);
    controller->stop();
    check_stop_certainty(true, "Recovered verified Stop was not reflected in status");
    controller->disconnect();

    // Reproduce power-up settings differing only in the permitted preparation.
    pkm_reset();
    controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
    pkm_axes(6);
    pkm_prepare_fixture();
    c.hardware["axes"] = 6;
    c.hardware["pwm_channel"] = 5;
    c.hardware["pwm_pin_number"] = 17;
    c.hardware["enable_pe_output"] = 2;
    c.hardware["spindle_verified"] = true;
    c.hardware["pe_output_failsafe_verified"] = true;
    snapshot = controller->configuration();
    const auto projected = controllers::prepared_pokeys_configuration(snapshot, c.hardware);
    check(projected.at("fingerprint") != snapshot.at("fingerprint"), "Fixture is already prepared");
    c.hardware["fingerprint"] = projected.at("fingerprint");
    auto counters = controller->status().all_counts;
    const auto approved = c.to_json();
    check(controller->prepare(c) == projected, "Prepared result differs from approved projection");
    check(controller->configuration() == projected, "Projection differs from bridge readback");
    check(c.to_json() == approved, "Prepare mutated saved approval");
    check(!controller->status().armed && pkm_max_enable_mask() == 0 && pkm_submits() == 0,
          "Prepare enabled axes or submitted motion");
    check(controller->status().all_counts == counters, "Prepare changed counters");
    check(controller->prepare(c) == projected, "Repeated prepare rejected a canonical approval");

    // Starting the spindle during a verified hold must never release axes or
    // replay buffered motion. Pending deceleration still rejects spindle ON.
    controller->arm();
    auto hold_target = controller->status().counts;
    ++hold_target[0];
    std::vector<planner::Frame> held_frames(21);
    held_frames.front().delta = {1, 0, 0};
    check(controller->submit(held_frames) == held_frames.size(), "Hold fixture prefix rejected");
    controller->hold_start(hold_target);
    rejects([&] { controller->spindle(9000., 1); });
    while (!controller->hold_step())
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const auto held_counts = controller->status().all_counts;
    const auto held_submissions = pkm_submits();
    controller->spindle(9000., 1);
    check(controller->status().held && controller->status().all_counts == held_counts &&
              pkm_submits() == held_submissions,
          "Spindle start while held released or submitted axis motion");
    controller->spindle(0., 0);
    check(controller->status().held, "Spindle OFF released the hold");
    controller->resume();
    check(controller->status().all_counts == held_counts && pkm_submits() == held_submissions,
          "Resume replayed held movement");
    controller->stop();
    check(controller->prepare(c) == projected, "Hold spindle test did not return to prepared outputs OFF");

    // An unrelated direction change is rejected before any output write; a
    // failed re-Prepare must also revoke the wrapper's previous arm readiness.
    const auto old_flags = projected.at("axis_config").at(0).get<int>();
    pkm_axisconfig_at(0, old_flags ^ 2);
    before = pkm_writes();
    rejects([&] { controller->prepare(c); });
    rejects([&] { controller->arm(); });
    check(pkm_writes() == before, "Changed direction was approved or wrote outputs");
    pkm_axisconfig_at(0, old_flags);
    check(controller->prepare(c) == projected, "Restored reviewed mapping cannot prepare");

    // A hash-only legacy approval cannot authorize newly enabled extra motors.
    pkm_axes(8);
    before = pkm_writes();
    try {
      controller->prepare(c);
      throw std::runtime_error("Changed axis slots were accepted");
    } catch (const std::exception &e) {
      check(std::string(e.what()).find("Controller settings need review:") != std::string::npos,
            "Changed extra motor mapping was not reported for review");
    }
    check(pkm_writes() == before, "Axis-slot mismatch wrote outputs");
    snapshot = controller->configuration();
    c.hardware["axes"] = 8;
    c.hardware["fingerprint"] =
        controllers::prepared_pokeys_configuration(snapshot, c.hardware).at("fingerprint");
    check(controller->prepare(c).at("axes") == 8,
          "Explicitly reviewed eight-slot controller rejected");
    controller->disconnect();

    // A new connection after a simulated reboot still accepts the stable
    // canonical approval, even though OFF/watchdog settings reverted at boot.
    pkm_reset();
    controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
    pkm_axes(6);
    pkm_prepare_fixture();
    c.hardware["axes"] = 6;
    c.hardware["fingerprint"] = projected.at("fingerprint");
    check(controller->prepare(c) == projected, "Boot-time settings blocked the saved approval");
    controller->disconnect();

    // Backward compatibility only when the complete reviewed raw hash matches.
    pkm_reset();
    controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
    pkm_axes(6);
    pkm_prepare_fixture();
    snapshot = controller->configuration();
    c.hardware["fingerprint"] = snapshot.at("fingerprint");
    check(controller->prepare(c) == projected, "Exact reviewed raw approval cannot migrate");
    auto malformed = snapshot;
    malformed.erase("max_speed");
    rejects([&] { controllers::prepared_pokeys_configuration(malformed, c.hardware); });
    malformed = snapshot;
    malformed["axis_config"][0] = 999;
    rejects([&] { controllers::prepared_pokeys_configuration(malformed, c.hardware); });
    malformed = snapshot;
    malformed["soft_min"][0] = 4294967296ull;
    rejects([&] { controllers::prepared_pokeys_configuration(malformed, c.hardware); });
    controller->disconnect();
    // The startup regression: a stable XYZ mapping with six/eight transport
    // slots and internal-planner bits left by power-up or another application.
    // Exercise both already-buffered and explicitly reviewed internal modes.
    for (const int saved_slots : {6, 8})
      for (const int live_slots : {6, 8})
        for (const bool reviewed_internal : {false, true}) {
          pkm_reset();
          controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
          pkm_axes(8); // Same external pulse generator in both formats.
          pkm_axes(saved_slots);
          for (int i = 3; i < 8; ++i) pkm_axisconfig_at(i, 0);
          pkm_prepare_fixture();
          if (reviewed_internal) {
            pkm_axisconfig_at(0, 5);
            pkm_axisconfig_at(1, 7);
            pkm_axisconfig_at(2, 11); // Position-mode bit must also be cleared.
          }
          auto startup = c;
          startup.hardware["axes"] = saved_slots;
          const auto saved_snapshot = controller->configuration();
          startup.hardware["fingerprint"] = saved_snapshot.at("fingerprint");
          startup.hardware["approval_snapshot"] = saved_snapshot;
          const auto canonical = controllers::prepared_pokeys_configuration(saved_snapshot, startup.hardware);
          pkm_axes(live_slots);
          for (int i = 3; i < 8; ++i) pkm_axisconfig_at(i, 0);
          pkm_axisconfig_at(0, 5);
          pkm_axisconfig_at(1, 7);
          pkm_axisconfig_at(2, 11);
          pkm_position(1234);
          const auto initial_counts = controller->status().all_counts;
          check(controller->prepare(startup) == canonical,
                "Power-up transport/mode change rejected the retained XYZ approval");
          check(controller->status().axes == unsigned(live_slots) &&
                    controller->capabilities().axes == unsigned(live_slots),
                "Native session did not use the live packet width");
          const auto readback = controller->configuration();
          check(readback.at("axis_config").at(0) == 1 && readback.at("axis_config").at(1) == 3 &&
                    readback.at("axis_config").at(2) == 3,
                "Startup did not select buffered XYZ while retaining direction");
          check(controller->status().all_counts == initial_counts &&
                    !controller->status().armed && pkm_max_enable_mask() == 0 && pkm_submits() == 0,
                "Startup setup moved, enabled or submitted axes");
          check(controller->prepare(startup) == canonical, "Repeated startup changed approval");
          pkm_axisconfig_at(live_slots - 1, 1);
          before = pkm_writes();
          rejects([&] { controller->prepare(startup); });
          rejects([&] { controller->arm(); });
          check(pkm_writes() == before, "Extra active motor was silently approved");
          pkm_axisconfig_at(live_slots - 1, 0);
          check(controller->prepare(startup) == canonical, "Restored unused slot did not prepare");
          controller->arm();
          check(controller->status().armed, "Prepared XYZ did not arm in its live format");
          controller->stop();
          check(controller->prepare(startup) == canonical &&
                    controller->status().all_counts == initial_counts,
                "Reset/Stop/startup lost the saved configuration or counters");
          controller->disconnect();
        }
    // A lost mode-setting acknowledgement must leave motion unavailable even
    // when the setting reached the mocked firmware. Never retry the operation.
    pkm_reset();
    controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
    pkm_axes(6);
    pkm_prepare_fixture();
    pkm_axisconfig_at(0, 5);
    auto failed_startup = c;
    failed_startup.hardware["axes"] = 6;
    failed_startup.hardware["approval_snapshot"] = controller->configuration();
    failed_startup.hardware["fingerprint"] = failed_startup.hardware.at("approval_snapshot").at("fingerprint");
    pkm_fail_axis_set(1);
    rejects([&] { controller->prepare(failed_startup); });
    rejects([&] { controller->arm(); });
    check(!controller->status().armed && pkm_max_enable_mask() == 0 && pkm_submits() == 0,
          "Unacknowledged mode setup enabled or submitted movement");
    check(pkm_axis_writes() == 1, "Unacknowledged mode setup was replayed");
    controller->disconnect();
    for (int scenario = 0; scenario < 7; ++scenario)
      for (const int direction : {-1, 1})
      for (const bool pin_inverted : {false, true}) {
        const bool active_low = scenario != 1;
        pkm_reset();
        controller->connect({{"ip", "192.168.1.2"}, {"serial", 12345}});
        pkm_axes(8);
        pkm_buffered_mode(128);
        pkm_probe_setup(19, active_low ? 1 : 0, 8, 2, 2);
        pkm_probe_pin_function(pin_inverted ? 130 : 2);
        pkm_probe_open_on_finish(scenario == 3);
        if (scenario == 4)
          pkm_probe_status_mask(0); // A released pin must not manufacture a Z latch.
        if (scenario == 5)
          pkm_probe_latch_error(2, -direction * 8); // Claimed contact at search start.
        auto probe_config = c;
        auto &h = probe_config.hardware;
        h["axes"] = 8;
        h["pwm_channel"] = 5;
        h["pwm_pin_number"] = 17;
        h["enable_pe_output"] = 2;
        h["spindle_verified"] = true;
        h["pe_output_failsafe_verified"] = true;
        h["fingerprint"] = controller->configuration().at("fingerprint");
        controller->prepare(probe_config);
        controller->arm();
        domain::Json mapping{{"pin_number", 19},
                             {"active_low", active_low},
                             {"input_verified", true},
                             {"raw_z_direction", direction}};
        const auto input_writes = pkm_writes();
        const auto open_input = controller->probe_input(mapping);
        check(!open_input.at("active").get<bool>() &&
                  open_input.at("raw").get<int>() == (active_low ? 1 : 0),
              "OPEN input changed meaning with the controller inversion setting");
        pkm_probe_level(active_low ? 0 : 1);
        const auto closed_input = controller->probe_input(mapping);
        check(closed_input.at("active").get<bool>() &&
                  closed_input.at("raw").get<int>() == (active_low ? 0 : 1),
              "CONTACT input changed meaning with the controller inversion setting");
        pkm_probe_level(active_low ? 1 : 0);
        check(pkm_writes() == input_writes, "Contact monitoring wrote to the controller");
        std::vector<planner::Frame> search(128);
        for (std::size_t i = 3; i < search.size(); i += 4)
          search[i].delta[2] = direction;
        auto wrong_direction = search;
        wrong_direction[3].delta[2] = -direction;
        before = pkm_writes();
        rejects([&] { controller->probe_start(mapping, wrong_direction, 32); });
        check(pkm_writes() == before, "Wrong probe direction wrote outputs");
        controller->probe_start(mapping, search, 32);
        check(pkm_probe_polarity() == ((active_low ? 0 : 1) ^ int(pin_inverted)),
              "Capture level differs from the contact level after pin inversion");
        // 1.12.0: one status reply that fails during the probe is asked again (read-only) instead
        // of dropping the connection; three in a row still stop the probe.
        if (scenario == 0)
          pkm_fail_status_once(1);
        if (scenario == 6) {
          pkm_fail_status_once(3);
          bool stopped = false;
          try {
            for (int i = 0; i < 2000; ++i)
              if (controller->probe_step().at("pending") != true) break;
          } catch (const std::exception &e) {
            stopped = std::string(e.what()).find("status failed") != std::string::npos;
          }
          check(stopped && !controller->status().armed,
                "Three failed status replies during a probe did not stop it");
          controller->disconnect();
          continue;
        }
        if (scenario == 2) {
          pkm_state(41); // Firmware reports a contact before any buffered approach.
          const auto submissions = pkm_submits();
          bool rejected = false;
          try {
            controller->probe_step();
          } catch (const std::exception &e) {
            rejected = std::string(e.what()).find("before approach frames") != std::string::npos;
          }
          check(rejected && pkm_submits() == submissions && !controller->status().armed,
                "Immediate false contact was accepted or caused motion/rearm");
          controller->disconnect();
          continue;
        }
        domain::Json result;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        bool invalid_capture_rejected = false;
        do {
          check(std::chrono::steady_clock::now() < deadline, "Signed probe did not finish");
          try {
            result = controller->probe_step();
          } catch (const std::exception &e) {
            const std::string message = e.what();
            if (!((scenario == 4 && message.find("confirm the Z latch") != std::string::npos) ||
                  (scenario == 5 && message.find("without Z approach") != std::string::npos)))
              throw;
            invalid_capture_rejected = true;
            break;
          }
          if (result.at("pending") == true)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (result.at("pending") == true);
        if (scenario >= 4) {
          check(invalid_capture_rejected && !controller->status().armed && pkm_queued() == 0,
                "Invalid capture did not reject and stop");
          const auto capture = controller->diagnostics().details.at("last_probe");
          check(capture.at("error_code").get<int>() < 0 &&
                    capture.at("positions_verified") == false &&
                    capture.at("accepted_frames").get<unsigned>() > 0,
                "Rejected capture lost its diagnostic evidence or was marked verified");
          controller->disconnect();
          continue;
        }
        check(result.at("triggered") == true && result.at("stop_confirmed") == true &&
                  result.at("latched").at(2) == direction * 8 &&
                  result.at("stopped").at(2) == direction * 10,
              "Signed probe latch/stop position is wrong");
        if (scenario == 0)
          check(controller->diagnostics().details.value("read_retries", 0) > 0,
                "A failed probe status reply was not asked again");
        check(pkm_probe_leftovers_at_finish() == 0 && pkm_queued() == 0,
              "Unused probe frames remain after contact");
        check(result.at("input_after_capture").at("active") == (scenario != 3) &&
                  controller->diagnostics().details.at("last_probe") == result,
              "Later GPIO state was not retained independently of the hardware latch");
        controller->arm();
        check(controller->status().armed, "Probe cannot rearm for retract");
        controller->stop();
        controller->disconnect();
      }
    std::cout << checks << " adapter checks passed; native mock DLL only\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
