#ifndef CONTOUR_POKEYS_BRIDGE_H
#define CONTOUR_POKEYS_BRIDGE_H
#include <stdint.h>
#ifndef PKC_API
#ifdef _WIN32
#define PKC_API __declspec(dllexport)
#else
#define PKC_API
#endif
#endif
#ifdef __cplusplus
extern "C" {
#endif
#define PKC_ABI 10
#define PKC_FIRST_JOG_MAX_FRAMES 60000u
#define PKC_FIRST_JOG_MAX_PULSES 3200u
#define PKC_MAX_AXES 8
#define PKC_CONTROLLED_AXES_MASK 7u
#define PKC_MAX_DEVICES 16
enum { PKC_OK=0, PKC_ARGUMENT=-1000, PKC_NOT_CONNECTED=-1001,
       PKC_TRANSFER=-1002, PKC_CONFIG=-1003, PKC_STATE=-1004,
       PKC_FAULT=-1005, PKC_UNDERRUN=-1006, PKC_POSITION=-1007, PKC_CANCELLED=-1008 };
typedef struct {
    uint32_t serial;
    uint8_t ip[4], firmware_major, firmware_minor, dhcp, hardware_type;
} pkc_discovered;
/* Additive ABI-10 accessor: connection-time SDK identity, no device I/O.
   Firmware bytes are raw vendor encoding, not a decimal version guess. */
typedef struct {
    uint32_t abi, serial, device_type, firmware_major, firmware_minor,
             secondary_firmware_major, secondary_firmware_minor,
             hardware_type, firmware_type, product_id, bootloader;
} pkc_identity;
typedef struct {
    uint32_t abi, serial, device_type, connected, verified, armed, faulted;
    uint32_t engine_state, activated, axes, limit_positive, limit_negative,
             soft_limits, errors, home, axis_enabled_mask, slot_timing_raw,
             max_frequency_raw, buffer_depth_raw;
    int32_t positions[8];
    uint32_t axis_states[8];
    uint32_t pending_motion, streaming, max_batch;
    uint32_t driver_errors_raw, misc_inputs_raw, driver_faults, misc_faults, fault_inputs_reviewed;
    uint32_t first_jog_active, first_jog_used;
    uint32_t held, hold_pending, probe_active;
} pkc_status;

/* Cached host diagnostics. This entry point performs no device I/O.
   motion_horizon_us is a conservative host estimate, never queue occupancy. */
typedef struct {
    uint32_t abi, connected, armed, faulted, held, hold_pending;
    int32_t fault_code;
    uint32_t buffer_capacity_slots, slot_us, queue_occupancy_known;
    uint64_t accepted_slots, submitted_batches, motion_horizon_us,
             last_transfer_us, max_transfer_us;
    uint32_t last_requested_slots, last_accepted_slots, trailing_zero_slots,
             continuation_valid, reference_invalidated, stop_confirmed,
             motion_ack_uncertain;
    int32_t target_positions[8], last_positions[8];
    /* Read-only requests that were asked a second time while nothing was queued. */
    uint32_t read_retries;
} pkc_diagnostics;
typedef struct {
    uint32_t abi, axes, generator, charge_pump, emergency_pin,
             emergency_polarity, enable_state_mask, failsafe_ticks,
             failsafe_peripherals, pin_count, pwm_count, pwm_period;
    uint32_t axis_config[8], switch_config[8], signal_options[8],
             enable_pin[8], enable_inverted[8], home_pin[8],
             limit_negative_pin[8], limit_positive_pin[8];
    int32_t soft_min[8], soft_max[8];
    float max_speed[8], max_acceleration[8], max_deceleration[8];
    uint32_t pin_function[55], pwm_enabled[6], pwm_pin_number[6], pwm_duty[6];
    uint32_t failsafe_io[7], failsafe_pwm[6], failsafe_poextbus[10];
    uint32_t pwm_clock_hz, pe_relay_outputs, pe_oc_outputs, probe_filter;
    uint32_t fingerprint;
} pkc_config;
/* Additive settings ABI; the motion ABI and pkc_config layout stay unchanged.
   This is an explicit disabled/STOPPED snapshot, never a motion poll. SDK pin
   numbers are retained as documented; matrix/encoder pin IDs are ZERO-based.
   core.emergency_pin is a firmware selector (0 disabled, 1 default); it is
   read-only here and must not be interpreted as a physical pin number.
   Arrays include unused slots to preserve complete readback without guessing. */
#define PKC_SETTINGS_SCHEMA 1u
#define PKC_SETTINGS_ENCODERS 25u
typedef struct {
    uint32_t abi, schema, serial, basic_encoders, fast_encoders, ultra_encoders,
             matrix_supported, keyboard_mapping, matrix_triggered_mapping,
             ponet_supported, postep_available, pin_capabilities[55];
    pkc_config core;
    uint32_t home_speed[8], home_return_speed[8], home_algorithm[8],
             home_backoff[8], filter_home[8], filter_negative[8], filter_positive[8],
             mpg_encoder[8], mpg_divider[8];
    int32_t mpg_multiplier[8];
    uint32_t encoder_options[25], encoder_a[25], encoder_b[25],
             encoder_a_key[25], encoder_a_modifier[25], encoder_b_key[25], encoder_b_modifier[25];
    uint32_t fast_configuration, fast_options, ultra_configuration, ultra_options, ultra_filter;
    uint32_t matrix_configuration, matrix_rows, matrix_columns, matrix_scan_decimation,
             matrix_row_pin[16], matrix_column_pin[8], matrix_macro[128],
             matrix_key[128], matrix_modifier[128], matrix_triggered[128],
             matrix_key_up[128], matrix_modifier_up[128];
    uint32_t fingerprint;
} pkc_settings;
typedef struct {
    uint32_t abi, pin_count, pin_value[55], pin_function[55],
             home, limit_negative, limit_positive, soft_limits, driver_errors_raw,
             misc_inputs_raw, probe_status, probe_input, probe_polarity, probe_filter,
             emergency_pin, emergency_polarity, engine_state, axis_states[8];
    int32_t positions[8];
} pkc_idle_inputs;
PKC_API int32_t pkc_get_settings(void *ctx, pkc_settings *out, uint32_t size);
/* Additive read-only ABI-10 inventory. Never queried during motion and never
   written by this bridge. Registers are runtime state, not configuration or
   encoder feedback; keep them outside the retained motion approval hash. */
typedef struct {
    uint32_t abi, enabled_raw, max_speed_raw, half_width_pulses[8], acceleration_pulses_ms2[8];
    int32_t register_pulses[8];
} pkc_backlash;
PKC_API int32_t pkc_get_backlash(void *ctx, pkc_backlash *out, uint32_t size);
/* Exact fresh before snapshot required. Entire request is validated before any
   writes, then changed groups only are applied and read back. No motion,
   position reset, retry/replay, firmware operation or SaveConfiguration call.
   Partial failure invalidates approval and requires explicit re-read/review. */
PKC_API int32_t pkc_apply_settings(void *ctx, const pkc_settings *before,
    const pkc_settings *after, pkc_settings *readback, uint32_t size);
PKC_API int32_t pkc_get_idle_inputs(void *ctx, pkc_idle_inputs *out, uint32_t size);
/* Expectations are an operator-reviewed, exact configuration fingerprint.
   Pin numbers are human-facing one-based; channel numbers are zero-based.
   A disabled spindle mapping uses pwm_channel=-1 and enable_pin=0. */
typedef struct {
    uint32_t abi, serial, fingerprint, axes, controlled_axes_mask, slot_us, max_pulses_per_slot;
    uint32_t physical_estop_verified, direction_and_scale_verified;
    uint32_t fault_inputs_reviewed, driver_error_mask, driver_error_active_low_mask,
             misc_error_mask, misc_error_active_low_mask;
    int32_t pwm_channel, enable_pe_output;
    uint32_t pwm_pin_number, enable_pin, direction_pin,
             enable_active_high, cw_level, spindle_verified,
             pe_output_failsafe_verified, pwm_frequency_hz;
    double spindle_max_rpm;
} pkc_expectation;
/* Only explicitly verified ordinary digital inputs are accepted, with either
   configured pin inversion. active_low and raw_input describe physical levels.
   Human pin numbers are one-based; no Mach3 logical-port translation occurs. */
typedef struct {
    uint32_t abi, pin_number, active_low, input_verified;
} pkc_probe_mapping;
typedef struct {
    uint32_t abi, pin_number, raw_input, active, pin_function, probe_filter;
} pkc_probe_input;
typedef struct {
    uint32_t abi, triggered, probe_status, stop_confirmed, positions_verified;
    int32_t latched_positions[8], stopped_positions[8];
    uint32_t accepted_frames;
} pkc_probe_result;
PKC_API uint32_t pkc_abi(void);
PKC_API void *pkc_create(void);
PKC_API void pkc_destroy(void *ctx);
PKC_API int32_t pkc_discover(pkc_discovered *out, uint32_t capacity, uint32_t timeout_ms);
PKC_API int32_t pkc_connect_ethernet(void *ctx, const uint8_t ip[4], uint32_t expected_serial);
PKC_API int32_t pkc_connect_usb(void *ctx, uint32_t serial);
PKC_API int32_t pkc_get_identity(void *ctx, pkc_identity *out, uint32_t size);
PKC_API int32_t pkc_get_status(void *ctx, pkc_status *out, uint32_t size);
PKC_API int32_t pkc_get_diagnostics(void *ctx, pkc_diagnostics *out, uint32_t size);
PKC_API int32_t pkc_get_config(void *ctx, pkc_config *out, uint32_t size);
PKC_API int32_t pkc_verify(void *ctx, const pkc_expectation *expected, uint32_t size);
PKC_API int32_t pkc_prepare(void *ctx, const pkc_expectation *expected, uint32_t size);
/* Reset after a controller stop on this same connection (Reset button): what Disconnect, Connect
   and Prepare would otherwise do. Motion stays disabled; Prepare/verify/arm follow as usual. */
PKC_API int32_t pkc_reset_fault(void *ctx, const pkc_expectation *expected, uint32_t size);
PKC_API int32_t pkc_arm(void *ctx);
/* Separate one-shot commissioning path; no ordinary arm permission is granted. */
PKC_API int32_t pkc_first_jog_start(void *ctx, const pkc_expectation *expected, uint32_t size,
    const int32_t *counts, uint32_t frames, uint32_t axes, uint32_t axis, uint32_t saved_setup_reviewed,
    uint32_t pulse_limit, uint32_t frame_limit, uint32_t min_pulse_spacing);
PKC_API int32_t pkc_first_jog_step(void *ctx);
PKC_API int32_t pkc_submit(void *ctx, const int32_t *counts, uint32_t frames, uint32_t axes, uint32_t *accepted);
/* Additive ABI-10 export; clients require this symbol to detect support.
   Owner-thread callback: nonzero requests cancellation. It must not throw,
   perform controller I/O, consume controls, or reenter this bridge. A sent
   request canceled before its ACK remains uncertain; caller must issue Stop.
   Callback/user are borrowed only for this call, never retained afterward.
   Ethernet waits poll in <=2ms select slices; USB checks before submission. */
typedef int32_t (*pkc_cancel_probe)(void *user);
PKC_API int32_t pkc_submit_interruptible(void *ctx, const int32_t *counts,
    uint32_t frames, uint32_t axes, uint32_t *accepted, pkc_cancel_probe probe, void *user);
PKC_API int32_t pkc_finish_motion(void *ctx);
/* Nonblocking drain: 1 = pending, 0 = verified complete, negative = fault. */
PKC_API int32_t pkc_finish_motion_step(void *ctx);
/* Host-planned hold only: >=20 acknowledged zero-tail slots, exact endpoint,
   then drain/count verification. The firmware remains RUNNING while held. */
PKC_API int32_t pkc_hold_start(void *ctx, const int32_t *expected_positions, uint32_t axes);
PKC_API int32_t pkc_hold_step(void *ctx);
PKC_API int32_t pkc_resume_from_hold(void *ctx);
PKC_API int32_t pkc_get_probe_input(void *ctx, const pkc_probe_mapping *mapping,
    uint32_t mapping_size, pkc_probe_input *out, uint32_t size);
/* Normally commissioned armed-idle only. The complete negative-Z approach is
   retained and bounded before HybridStart. 1..3200 exact pulses, <=60000 slots,
   <=1 pulse per slot, all other axes zero. Every result is STOPPED/disarmed. */
PKC_API int32_t pkc_probe_start(void *ctx, const pkc_probe_mapping *mapping,
    uint32_t size, const int32_t *counts, uint32_t frames, uint32_t axes, uint32_t max_pulses);
/* Additive ABI-10 entry point. Same bounded Z-only contract, with explicit
   raw pulse direction (+1/-1) supplied from the host's axis calibration. */
PKC_API int32_t pkc_probe_start_signed(void *ctx, const pkc_probe_mapping *mapping,
    uint32_t size, const int32_t *counts, uint32_t frames, uint32_t axes,
    uint32_t max_pulses, int32_t raw_z_direction);
PKC_API int32_t pkc_probe_step(void *ctx, pkc_probe_result *out, uint32_t size);
PKC_API int32_t pkc_disarm(void *ctx);
PKC_API int32_t pkc_spindle(void *ctx, double rpm, int32_t direction);
/* One supervised commissioning attempt: fixed 50% CW, <=5000 ms,
   STOPPED engine and zero axis-enable mask throughout. No arm permission. */
PKC_API int32_t pkc_spindle_test_start(void *ctx, const pkc_expectation *expected,
    uint32_t size, uint32_t duration_ms, uint32_t operator_ready);
PKC_API int32_t pkc_spindle_test_step(void *ctx);
PKC_API int32_t pkc_disconnect(void *ctx);
PKC_API const char *pkc_error(void *ctx);
#ifdef __cplusplus
}
#endif
#endif
