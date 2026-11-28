#include <contour/controllers/controller.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include "pokeys_configuration.hpp"
#define PKC_API
#include "pokeys_bridge.h"
#include <contour/build_options.hpp>
#include <contour/platform/dynamic_library.hpp>
#include <algorithm>
#include <climits>
#include <sstream>

namespace contour::controllers {
static_assert(sizeof(std::int32_t) == 4 && sizeof(double) == 8 && PKC_ABI == 10);
static_assert(sizeof(pkc_discovered) == 12);
static_assert(sizeof(pkc_identity) == 44);
static_assert(offsetof(pkc_status, positions) == 76);
namespace {
class NativeLibrary {
  platform::DynamicLibrary library_;

public:
  void load(const std::filesystem::path &path) {
    if (!path.is_absolute() || !std::filesystem::is_regular_file(path))
      throw std::runtime_error("A complete local PoKeys SDK installation is required");
    switch (library_.load(path)) {
    case platform::DynamicLibrary::Load::existing_unverifiable:
      throw std::runtime_error("Cannot verify the existing PoKeys SDK module");
    case platform::DynamicLibrary::Load::existing_differs:
      throw std::runtime_error("Another PoKeys SDK with the same DLL name is already loaded");
    case platform::DynamicLibrary::Load::failed:
      throw std::runtime_error("Cannot load the adjacent x64 PoKeys SDK/DLL; " +
                               library_.error_text());
    case platform::DynamicLibrary::Load::loaded:
      break;
    }
  }
  void *resolve(const char *name) const { return library_.resolve(name); }
};
} // namespace
class PoKeys final : public Controller {
  NativeLibrary sdk_, library_;
  void *ctx_{};
  std::thread::id owner_ = std::this_thread::get_id();
  pkc_expectation expected_{};
  std::array<std::int32_t, 8> inactive_{};
  bool prepared_{};
  std::string firmware_{"Unknown"};
  Json identity_ = Json::object();
  Json probe_mapping_ = Json::object(), last_probe_ = Json::object();
  Json settings_mapping_ = Json::object(), cached_idle_inputs_ = Json::object();
#define FN(n) decltype(&::n) n##_{};
  FN(pkc_abi)
  FN(pkc_create)
  FN(pkc_destroy)
  FN(pkc_submit_interruptible)
  FN(pkc_discover)
  FN(pkc_connect_ethernet)
  FN(pkc_get_identity)
  FN(pkc_get_settings) FN(pkc_apply_settings) FN(pkc_get_idle_inputs) FN(pkc_get_backlash)
  FN(pkc_get_status)
  FN(pkc_get_diagnostics) FN(pkc_get_config) FN(pkc_verify) FN(pkc_prepare) FN(pkc_reset_fault) FN(pkc_arm)
      FN(pkc_submit) FN(pkc_finish_motion_step) FN(pkc_hold_start) FN(pkc_hold_step)
          FN(pkc_resume_from_hold) FN(pkc_disarm) FN(pkc_spindle) FN(pkc_disconnect) FN(pkc_error)
              FN(pkc_get_probe_input) FN(pkc_probe_start_signed) FN(pkc_probe_step)
#undef FN
                  void owned() const {
    if (owner_ != std::this_thread::get_id())
      throw std::runtime_error("PoKeys SDK may only be called by its owner thread");
  }
  int checked(int result) {
    owned();
    if (result < 0) {
      const char *text = pkc_error_(ctx_);
      throw std::runtime_error("PoKeys " + std::to_string(result) + ": " +
                               (text ? text : "Unknown error"));
    }
    return result;
  }
  Json backlash_snapshot() {
    owned();
    pkc_backlash b{};
    if (pkc_get_backlash_(ctx_, &b, sizeof b) < 0)
      return {{"available", false}, {"reason", std::string(pkc_error_(ctx_))}};
    return {{"available", true}, {"enabled_raw", b.enabled_raw}, {"max_speed_raw", b.max_speed_raw},
            {"half_width_pulses", b.half_width_pulses},
            {"acceleration_pulses_ms2", b.acceleration_pulses_ms2}, {"register_pulses", b.register_pulses}};
  }
  static pkc_probe_mapping mapping(const Json &j) {
    return {PKC_ABI, j.at("pin_number").get<unsigned>(), unsigned(j.at("active_low").get<bool>()),
            unsigned(j.at("input_verified").get<bool>())};
  }
  std::vector<std::int32_t> pack(std::span<const planner::Frame> frames) {
    std::vector<std::int32_t> data(frames.size() * expected_.axes);
    for (std::size_t k = 0; k < frames.size(); ++k)
      for (int i = 0; i < 3; ++i)
        data[k * expected_.axes + i] = frames[k].delta[i];
    return data;
  }

public:
  explicit PoKeys(const std::filesystem::path &dll) {
    if (!dll.is_absolute())
      throw std::runtime_error("PoKeys DLL path must be absolute");
    const bool mock = platform::same_file_name(
        dll.filename(), platform::shared_library_file_name("ContourPoKeysMock"));
#if CONTOUR_SIMULATION_ONLY
    // This build can only run the simulator: the code that loads the real PoKeys library is
    // not compiled in. The test mock (which opens no connection) is still allowed.
    if (!mock)
      throw std::runtime_error("This build runs the simulator only; connecting to a real "
                               "controller is not included");
    sdk_.load(dll.parent_path() / platform::shared_library_file_name("PoKeysMock"));
#else
    sdk_.load(dll.parent_path() /
              platform::shared_library_file_name(mock ? "PoKeysMock" : "PoKeysLib"));
#endif
    library_.load(dll);
#define RESOLVE(n)                                                                                 \
  n##_ = reinterpret_cast<decltype(n##_)>(library_.resolve(#n));                                   \
  if (!n##_)                                                                                       \
    throw std::runtime_error("PoKeys ABI missing " #n);
    RESOLVE(pkc_abi)
    RESOLVE(pkc_create)
    RESOLVE(pkc_destroy)
    RESOLVE(pkc_submit_interruptible)
    RESOLVE(pkc_discover)
    RESOLVE(pkc_connect_ethernet)
    RESOLVE(pkc_get_identity)
    RESOLVE(pkc_get_settings) RESOLVE(pkc_apply_settings) RESOLVE(pkc_get_idle_inputs) RESOLVE(pkc_get_backlash)
    RESOLVE(pkc_get_status)
    RESOLVE(pkc_get_diagnostics) RESOLVE(pkc_get_config) RESOLVE(pkc_verify) RESOLVE(pkc_prepare) RESOLVE(pkc_reset_fault)
        RESOLVE(pkc_arm) RESOLVE(pkc_submit) RESOLVE(pkc_finish_motion_step) RESOLVE(pkc_hold_start)
            RESOLVE(pkc_hold_step) RESOLVE(pkc_resume_from_hold) RESOLVE(pkc_disarm)
                RESOLVE(pkc_spindle) RESOLVE(pkc_disconnect) RESOLVE(pkc_error)
                    RESOLVE(pkc_get_probe_input) RESOLVE(pkc_probe_start_signed)
                        RESOLVE(pkc_probe_step)
#undef RESOLVE
                            if (pkc_abi_() !=
                                PKC_ABI) throw std::runtime_error("Wrong PoKeys ABI; expected 10");
    ctx_ = pkc_create_();
    if (!ctx_)
      throw std::bad_alloc();
  }
  ~PoKeys() override {
    owned();
    if (ctx_)
      pkc_destroy_(ctx_);
  }
  Capabilities capabilities() const override {
    owned();
    Capabilities c;
    c.provider = "PoKeys57CNC Ethernet";
    c.axes = expected_.axes ? expected_.axes : 6;
    c.hybrid_probe = true;
    c.spindle = prepared_ && expected_.spindle_verified && expected_.pwm_channel >= 0;
    c.reverse_spindle = c.spindle && expected_.direction_pin != 0;
    c.firmware = firmware_;
    return c;
  }
  Json discover() override {
    owned();
    pkc_discovered list[PKC_MAX_DEVICES]{};
    int n = pkc_discover_(list, PKC_MAX_DEVICES, 500);
    if (n < 0)
      throw std::runtime_error("PoKeys discovery failed");
    Json out = Json::array();
    for (int i = 0; i < n; ++i) {
      const auto &d = list[i];
      std::string ip = std::to_string(d.ip[0]) + "." + std::to_string(d.ip[1]) + "." +
                       std::to_string(d.ip[2]) + "." + std::to_string(d.ip[3]);
      out.push_back({{"serial", d.serial},
                     {"ip", ip},
                     {"firmware_major", d.firmware_major},
                     {"firmware_minor", d.firmware_minor},
                     {"hardware", d.hardware_type}});
    }
    return out;
  }
  Status connect(const Json &j) override {
    owned();
    probe_mapping_ = Json::object();
    last_probe_ = Json::object();
    cached_idle_inputs_ = Json::object();
    auto serial = j.at("serial").get<std::uint32_t>();
    if (!serial)
      throw std::runtime_error("Select controller by serial");
    std::istringstream in(j.at("ip").get<std::string>());
    std::uint8_t ip[4]{};
    for (int i = 0; i < 4; ++i) {
      int n;
      char dot;
      if (!(in >> n) || n < 0 || n > 255)
        throw std::runtime_error("Invalid IPv4 address");
      ip[i] = std::uint8_t(n);
      if (i < 3 && (!(in >> dot) || dot != '.'))
        throw std::runtime_error("Invalid IPv4 address");
    }
    if (in.peek() != EOF)
      throw std::runtime_error("Invalid IPv4 suffix");
    checked(pkc_connect_ethernet_(ctx_, ip, serial));
    pkc_identity identity{};
    checked(pkc_get_identity_(ctx_, &identity, sizeof identity));
    identity_ = {{"abi", identity.abi},
                 {"serial", identity.serial},
                 {"device_type", identity.device_type},
                 {"firmware_major", identity.firmware_major},
                 {"firmware_minor", identity.firmware_minor},
                 {"secondary_firmware_major", identity.secondary_firmware_major},
                 {"secondary_firmware_minor", identity.secondary_firmware_minor},
                 {"hardware_type", identity.hardware_type},
                 {"firmware_type", identity.firmware_type},
                 {"product_id", identity.product_id},
                 {"bootloader", identity.bootloader}};
    firmware_ = (identity.firmware_major || identity.firmware_minor)
                    ? std::to_string((identity.firmware_major >> 4) + 1) + "." +
                          std::to_string(identity.firmware_major & 15) + "." +
                          std::to_string(identity.firmware_minor)
                    : "Unknown";
    prepared_ = false;
    return status();
  }
  void disconnect() override {
    owned();
    checked(pkc_disconnect_(ctx_));
    prepared_ = false;
  }
  Json configuration() override {
    owned();
    pkc_config c{};
    checked(pkc_get_config_(ctx_, &c, sizeof c));
    return pokeys_configuration_json(c);
  }
  Json settings_snapshot() override {
    owned();
    pkc_settings s{};
    checked(pkc_get_settings_(ctx_, &s, sizeof s));
    auto result = pokeys_settings_json(s, identity_);
    result["backlash"] = backlash_snapshot();
    return result;
  }
  Json apply_settings(const Json &document) override {
    owned();
    if (!document.is_object() || document.size() != 2 || document.dump().size() > 262144)
      throw std::runtime_error("Invalid controller settings transaction");
    const auto &before = document.at("before");
    // Pure validation, including pin conflicts, precedes all SDK I/O.
    const auto after = validate_pokeys_settings_edit(before, document.at("after"), settings_mapping_);
    auto previous = checked_pokeys_settings(before), desired = checked_pokeys_settings(after);
    pkc_settings result{};
    prepared_ = false;
    cached_idle_inputs_ = Json::object();
    // PKC_STATE is returned only by the stopped/disabled guards that run before the first
    // write, so the controller is unchanged. Every later failure stays an uncertain outcome.
    if (const auto code = pkc_apply_settings_(ctx_, &previous, &desired, &result, sizeof result);
        code == PKC_STATE) {
      const char *text = pkc_error_(ctx_);
      throw SettingsRefused(text ? text : "Controller refused the settings change");
    } else
      checked(code);
    auto snapshot = pokeys_settings_json(result, identity_);
    snapshot["backlash"] = backlash_snapshot();
    return snapshot;
  }
  Json idle_diagnostics() override {
    owned();
    pkc_idle_inputs s{};
    checked(pkc_get_idle_inputs_(ctx_, &s, sizeof s));
    Json pins = Json::array();
    for (unsigned i = 0; i < s.pin_count; ++i)
      pins.push_back({{"pin",i+1},{"configured_level",s.pin_value[i]},
                     {"raw",s.pin_value[i] ^ unsigned(bool(s.pin_function[i]&128u))},
                     {"function",s.pin_function[i]},{"inverted",bool(s.pin_function[i]&128u)}});
    cached_idle_inputs_ = {{"source","explicit_disabled_scan"},{"read_at",utc_now()},
        {"identity",identity_},{"firmware",firmware_},{"pins",pins},{"home",s.home},
        {"limits_negative",s.limit_negative},{"limits_positive",s.limit_positive},
        {"soft_limits",s.soft_limits},{"driver_errors_raw",s.driver_errors_raw},
        {"misc_inputs_raw",s.misc_inputs_raw},{"probe_status_cached",s.probe_status},
        {"emergency_pin",s.emergency_pin},{"emergency_polarity",s.emergency_polarity},
        {"engine_state",s.engine_state},
        {"probe_input_cached",s.probe_input},{"probe_polarity_cached",s.probe_polarity},
        {"probe_filter_cached",s.probe_filter},
        {"axis_states",std::vector<unsigned>(s.axis_states,s.axis_states+8)},
        {"all_counts",std::vector<std::int32_t>(s.positions,s.positions+8)}};
    return cached_idle_inputs_;
  }
  Json prepare(const MachineConfig &c) override {
    owned();
    prepared_ = false;
    c.validate();
    expected_ = {};
    expected_.abi = PKC_ABI;
    auto h = c.hardware;
    settings_mapping_ = h;
    if(c.probe_setup.contains("pin_number"))
      settings_mapping_["probe_pin"] = c.probe_setup.at("pin_number");
#define FIELD(k) expected_.k = h.at(#k).get<decltype(expected_.k)>()
    FIELD(serial);
    FIELD(fingerprint);
    FIELD(axes);
    FIELD(controlled_axes_mask);
    FIELD(slot_us);
    FIELD(max_pulses_per_slot);
    FIELD(pwm_channel);
    FIELD(enable_pe_output);
    FIELD(pwm_pin_number);
    FIELD(enable_pin);
    FIELD(direction_pin);
    FIELD(cw_level);
    FIELD(pwm_frequency_hz);
    FIELD(spindle_max_rpm);
#undef FIELD
#define FLAG(k) expected_.k = h.at(#k).get<bool>() ? 1u : 0u
    FLAG(physical_estop_verified);
    FLAG(direction_and_scale_verified);
    FLAG(fault_inputs_reviewed);
    FLAG(enable_active_high);
    FLAG(spindle_verified);
    FLAG(pe_output_failsafe_verified);
#undef FLAG
#define MASK(k) expected_.k = h.value(#k, 0u)
    MASK(driver_error_mask);
    MASK(driver_error_active_low_mask);
    MASK(misc_error_mask);
    MASK(misc_error_active_low_mask);
#undef MASK
    if (expected_.serial != c.device_serial || expected_.axes < 3 || expected_.axes > 8 ||
        expected_.controlled_axes_mask != 7)
      throw std::runtime_error("Reviewed controller identity/topology mismatch");
    if (const auto stopped = status(); !stopped.armed && !stopped.streaming && !stopped.held &&
                                       !stopped.pending && stopped.fault) {
      // Reset after a controller stop on this connection (watchdog state 101, a reported fault):
      // the guarded outputs-OFF reset a Disconnect and Connect used to be needed for. The bridge
      // checks identity, inputs and protection itself; motion stays disabled.
      const auto current = configuration();
      expected_.fingerprint = current.at("fingerprint").get<std::uint32_t>();
      expected_.axes = current.at("axes").get<unsigned>();
      checked(pkc_reset_fault_(ctx_, &expected_, sizeof expected_));
    }
    const auto before = status();
    if (before.armed || before.streaming || before.held || before.pending || before.fault)
      throw std::runtime_error("Prepare requires a stopped, disabled controller");
    if (before.details.at("serial").get<std::uint32_t>() != expected_.serial)
      throw std::runtime_error("Connected PoKeys serial differs from the reviewed controller");
    const auto current = configuration();
    const auto projected = prepared_pokeys_configuration(current, h);
    const auto current_hash = current.at("fingerprint").get<std::uint32_t>();
    const auto projected_hash = projected.at("fingerprint").get<std::uint32_t>();
    const auto approval = match_pokeys_approval(current, h, h.value("approval_snapshot", Json()));
    if (!approval)
      throw std::runtime_error("Controller settings need review: motor or input/output settings "
                               "differ from the saved configuration. Open Controller mapping "
                               "to review the change. No outputs were changed.");
    // The C bridge rechecks this exact fresh precondition before any writes.
    // Use the reported packet width. The retained approval remains a stable
    // machine-configuration basis when only unused slots differ.
    expected_.axes = current.at("axes").get<unsigned>();
    expected_.fingerprint = current_hash;
    checked(pkc_prepare_(ctx_, &expected_, sizeof expected_));
    try {
      if (configuration() != projected)
        throw std::runtime_error("Controller changed during preparation; review its settings");
      expected_.fingerprint = projected_hash;
      checked(pkc_verify_(ctx_, &expected_, sizeof expected_));
      const auto after = status();
      if (after.all_counts != before.all_counts || after.armed || after.fault || after.pending ||
          after.details.at("engine_state").get<unsigned>() != 0 ||
          after.details.at("axis_enabled_mask").get<unsigned>() != 0)
        throw std::runtime_error(
            "Preparation did not confirm stopped axes with unchanged counters");
      inactive_ = after.all_counts;
      prepared_ = true;
      // The retained approval is independent of our volatile output gating.
      // Native preconditions above still use the exact fresh device snapshots.
      return *approval;
    } catch (const std::exception &error) {
      const std::string cause = error.what();
      if (pkc_disarm_(ctx_) < 0)
        throw std::runtime_error(cause +
                                 ". STOP/OFF could not be confirmed; use the physical E-stop.");
      throw;
    }
  }
  void arm() override {
    owned();
    if (!prepared_)
      throw std::runtime_error("Prepare the reviewed configuration first");
    checked(pkc_verify_(ctx_, &expected_, sizeof expected_));
    checked(pkc_arm_(ctx_));
  }
  Status status() override {
    owned();
    pkc_status s{};
    if (const auto code = pkc_get_status_(ctx_, &s, sizeof s); code == PKC_FAULT) {
      // The reply arrived and reported a controller fault/stop (PKC_TRANSFER is a lost link).
      const char *text = pkc_error_(ctx_);
      throw ControllerStopped("PoKeys " + std::to_string(code) + ": " +
                              (text ? text : "PoKeys reported a fault"));
    } else
      checked(code);
    // The bridge accessor reads cached evidence only; no additional device I/O.
    pkc_diagnostics d{};
    checked(pkc_get_diagnostics_(ctx_, &d, sizeof d));
    Status out;
    out.connected = s.connected;
    out.armed = s.armed;
    out.fault = s.faulted;
    out.streaming = s.streaming;
    out.held = s.held;
    out.pending = s.pending_motion;
    out.stop_confirmed = d.stop_confirmed;
    out.axes = s.axes;
    out.max_batch = s.max_batch;
    for (int i = 0; i < 8; ++i)
      out.all_counts[i] = s.positions[i];
    for (int i = 0; i < 3; ++i)
      out.counts[i] = s.positions[i];
    out.details = {{"serial", s.serial},
                   {"identity", identity_},
                   {"engine_state", s.engine_state},
                   {"verified", s.verified},
                   {"axis_enabled_mask", s.axis_enabled_mask},
                   {"limits_positive", s.limit_positive},
                   {"limits_negative", s.limit_negative},
                   {"home", s.home},
                   {"soft_limits", s.soft_limits},
                   {"driver_errors_raw", s.driver_errors_raw},
                   {"misc_inputs_raw", s.misc_inputs_raw},
                   {"axis_states", std::vector<unsigned>(s.axis_states,s.axis_states+8)},
                   {"firmware", firmware_},
                   {"driver_faults", s.driver_faults},
                   {"misc_faults", s.misc_faults},
                   {"all_counts", out.all_counts}};
    return out;
  }
  Diagnostics diagnostics() override {
    owned();
    pkc_diagnostics d{};
    checked(pkc_get_diagnostics_(ctx_, &d, sizeof d));
    Diagnostics out;
    out.horizon_us = d.motion_horizon_us;
    out.accepted_slots = d.accepted_slots;
    out.submitted_batches = d.submitted_batches;
    out.capacity = d.buffer_capacity_slots;
    out.uncertain = d.motion_ack_uncertain;
    out.stop_confirmed = d.stop_confirmed;
    out.details = {
        {"estimated_horizon_us", d.motion_horizon_us},
        {"queue_occupancy_known", false},
        {"last_transfer_us", d.last_transfer_us},
        {"max_transfer_us", d.max_transfer_us},
        {"read_retries", d.read_retries},
        {"last_accepted_slots", d.last_accepted_slots},
        {"last_requested_slots", d.last_requested_slots},
        {"reference_invalidated", d.reference_invalidated},
        {"fault_code", d.fault_code},
        {"last_positions", std::vector<std::int32_t>(d.last_positions, d.last_positions + 8)}};
    if (!last_probe_.empty())
      out.details["last_probe"] = last_probe_;
    if (!cached_idle_inputs_.empty())
      out.details["idle_inputs_read_at"] = cached_idle_inputs_.at("read_at");
    return out;
  }
  std::size_t submit(std::span<const planner::Frame> frames) override {
    return submit_interruptible(frames, {});
  }
  std::size_t submit_interruptible(std::span<const planner::Frame> frames,
                                   const std::function<bool()> &cancelled) override {
    owned();
    auto data = pack(frames);
    std::uint32_t accepted = 0;
    const auto probe = [](void *user) noexcept -> int32_t {
      try {
        const auto &fn = *static_cast<const std::function<bool()> *>(user);
        return fn && fn();
      } catch (...) {
        return 1;
      }
    };
    const int result = pkc_submit_interruptible_(ctx_, data.data(), unsigned(frames.size()),
                                                 expected_.axes, &accepted, probe,
                                                 const_cast<std::function<bool()> *>(&cancelled));
    if (result == PKC_CANCELLED)
      throw SubmissionCancelled{};
    checked(result);
    if (accepted > frames.size())
      throw std::runtime_error("Invalid accepted prefix");
    return accepted;
  }
  bool finish_step() override {
    owned();
    return checked(pkc_finish_motion_step_(ctx_)) == 0;
  }
  void hold_start(const Counts3 &target) override {
    owned();
    auto raw = inactive_;
    for (int i = 0; i < 3; ++i) {
      if (target[i] < INT32_MIN || target[i] > INT32_MAX)
        throw std::runtime_error("Hold counter overflow");
      raw[i] = std::int32_t(target[i]);
    }
    checked(pkc_hold_start_(ctx_, raw.data(), expected_.axes));
  }
  bool hold_step() override {
    owned();
    return checked(pkc_hold_step_(ctx_)) == 0;
  }
  void resume() override {
    owned();
    checked(pkc_resume_from_hold_(ctx_));
  }
  void stop() override {
    owned();
    checked(pkc_disarm_(ctx_));
  }
  void spindle(double rpm, int direction) override {
    owned();
    checked(pkc_spindle_(ctx_, rpm, direction));
  }
  Json probe_input(const Json &j) override {
    owned();
    auto m = mapping(j);
    pkc_probe_input out{};
    checked(pkc_get_probe_input_(ctx_, &m, sizeof m, &out, sizeof out));
    return {{"pin", out.pin_number},
            {"active", bool(out.active)},
            {"raw", out.raw_input},
            {"pin_function", out.pin_function},
            {"pin_inverted", bool(out.pin_function & 128u)},
            {"capture_level", unsigned(!m.active_low) ^ unsigned(bool(out.pin_function & 128u))},
            {"filter", out.probe_filter}};
  }
  void probe_start(const Json &j, std::span<const planner::Frame> frames,
                   unsigned max_pulses) override {
    owned();
    probe_mapping_ = j;
    last_probe_ = Json::object();
    auto m = mapping(j);
    auto data = pack(frames);
    probe_mapping_["input_before_capture"] = probe_input(j);
    checked(pkc_probe_start_signed_(ctx_, &m, sizeof m, data.data(), unsigned(frames.size()),
                                    expected_.axes, max_pulses,
                                    j.at("raw_z_direction").get<int>()));
  }
  Json probe_step() override {
    owned();
    pkc_probe_result r{};
    int pending = pkc_probe_step_(ctx_, &r, sizeof r);
    Json result{{"pending", pending > 0},
            {"triggered", bool(r.triggered)},
            {"stop_confirmed", bool(r.stop_confirmed)},
            {"positions_verified", bool(r.positions_verified)},
            {"accepted_frames", r.accepted_frames},
            {"probe_status", r.probe_status},
            {"latched", std::vector<std::int32_t>(r.latched_positions, r.latched_positions + 8)},
            {"stopped", std::vector<std::int32_t>(r.stopped_positions, r.stopped_positions + 8)}};
    if (pending < 0) {
      last_probe_ = result;
      last_probe_["error_code"] = pending;
      last_probe_["mapping"] = probe_mapping_;
      checked(pending);
    }
    if (!pending) {
      last_probe_ = result;
      last_probe_["mapping"] = probe_mapping_;
      try {
        // This is a later observation after capture and confirmed STOP. OPEN
        // does not undo the hardware contact; store both facts independently.
        last_probe_["input_after_capture"] = probe_input(probe_mapping_);
      } catch (const std::exception &e) {
        last_probe_["input_read_error"] = e.what();
        throw; // An actual transport/configuration error still aborts the sequence.
      }
      result = last_probe_;
    }
    return result;
  }
};
std::unique_ptr<Controller> make_pokeys(const std::filesystem::path &dll) {
  return std::make_unique<PoKeys>(dll);
}
} // namespace contour::controllers
