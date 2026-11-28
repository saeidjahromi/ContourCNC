"""Explicit PoKeys57CNC hardware adapter. Importing this module is inert.

Use discover()/connect_*() only following an operator's deliberate selection.
This transport has no automatic reconnect or motion retry. Resumable holds
require host-planned deceleration and a verified drained checkpoint. Output
ownership requires a reviewed configuration and an explicit operator action.
"""
from __future__ import annotations

import ctypes as C
from dataclasses import dataclass, asdict
import ipaddress
import math
import operator
import os
from pathlib import Path
import threading
import time
from typing import Callable, Iterable, Protocol, Sequence

ABI = 10
MAX_AXES = 8
CONTROLLED_AXES_MASK = 7
PKC_UNDERRUN = -1006


class PoKeysError(RuntimeError):
    def __init__(self, message: str, code: int = -1005):
        super().__init__(message)
        self.code = code


class MotionStopped(PoKeysError):
    """An explicit stop interrupted a job. The job cannot simply be resumed."""


@dataclass(frozen=True)
class ProbeMapping:
    """Verified physical PoKeys pin; no saved Mach3 logical-pin inference."""
    pin_number: int = 0
    active_low: bool = True
    input_verified: bool = False

    def validate(self, require_verified: bool = False) -> None:
        if (isinstance(self.pin_number, bool) or not isinstance(self.pin_number, int) or
                not 1 <= self.pin_number <= 55 or type(self.active_low) is not bool or
                type(self.input_verified) is not bool or (require_verified and not self.input_verified)):
            raise PoKeysError("Select and physically verify the probe input pin and polarity", -1003)


@dataclass(frozen=True)
class ProbeResult:
    triggered: bool
    latched_positions: tuple[int, ...] | None
    stopped_positions: tuple[int, ...]
    probe_status: int
    stop_confirmed: bool
    positions_verified: bool
    accepted_frames: int


@dataclass(frozen=True)
class DiscoveredDevice:
    serial: int
    ip: str
    firmware_major: int
    firmware_minor: int
    dhcp: bool
    hardware_type: int


@dataclass(frozen=True)
class Commissioning:
    """Operator-reviewed fields, never inferred from a connected controller.

    fingerprint comes from configuration(); obtaining it is not verification.
    Pin numbers are one-based labels, PWM channel is zero-based. A spindle
    mapping of -1 means that spindle commands are unavailable.
    """
    serial: int
    fingerprint: int
    axes: int = 3
    controlled_axes_mask: int = CONTROLLED_AXES_MASK
    slot_us: int = 1000
    max_pulses_per_slot: int = 125
    physical_estop_verified: bool = False
    direction_and_scale_verified: bool = False
    fault_inputs_reviewed: bool = False
    driver_error_mask: int = 0
    driver_error_active_low_mask: int = 0
    misc_error_mask: int = 0
    misc_error_active_low_mask: int = 0
    pwm_channel: int = -1
    enable_pe_output: int = -1
    pwm_pin_number: int = 0
    enable_pin: int = 0
    direction_pin: int = 0
    enable_active_high: bool = True
    cw_level: int = 1
    spindle_verified: bool = False
    pe_output_failsafe_verified: bool = False
    pwm_frequency_hz: int = 20000
    spindle_max_rpm: float = 0.0
    spindle_start_delay: float = 1.0
    spindle_stop_delay: float = 1.0

    def validate(self, for_prepare: bool = False) -> None:
        if not (0 < self.serial <= 0xFFFFFFFF and 0 <= self.fingerprint <= 0xFFFFFFFF):
            raise PoKeysError("A controller serial and reviewed fingerprint are required", -1003)
        if (type(self.axes) is not int or not 3 <= self.axes <= 8 or
                type(self.controlled_axes_mask) is not int or not 1 <= self.controlled_axes_mask <= CONTROLLED_AXES_MASK):
            raise PoKeysError("Select at least one XYZ motor (mask 1–7) in 3–8 controller slots", -1003)
        if self.slot_us != 1000 or not 1 <= self.max_pulses_per_slot <= 125:
            raise PoKeysError("Expected 1 ms slots and at most 125 pulses per slot", -1003)
        masks=(self.driver_error_mask, self.driver_error_active_low_mask,
               self.misc_error_mask, self.misc_error_active_low_mask)
        if (not self.fault_inputs_reviewed or
                any(isinstance(m, bool) or not isinstance(m, int) or m < 0 for m in masks) or
                self.driver_error_mask & ~CONTROLLED_AXES_MASK or
                self.driver_error_active_low_mask & ~self.driver_error_mask or
                self.misc_error_mask & ~128 or self.misc_error_active_low_mask & ~self.misc_error_mask):
            raise PoKeysError("External fault input mapping and polarity must be explicitly reviewed", -1003)
        if not for_prepare and (not self.physical_estop_verified or not self.direction_and_scale_verified):
            raise PoKeysError("Hardware has not been commissioned: verify E-stop, directions and axis calibration", -1003)
        if any(not math.isfinite(delay) or not 0 <= delay <= 60
               for delay in (self.spindle_start_delay, self.spindle_stop_delay)):
            raise PoKeysError("Spindle start/stop delays must be between 0 and 60 seconds", -1003)
        if self.pwm_channel == -1:
            if (self.enable_pin or self.direction_pin or self.spindle_verified or self.pwm_pin_number
                    or self.enable_pe_output != -1 or self.pe_output_failsafe_verified):
                raise PoKeysError("Spindle configuration is incomplete", -1003)
        else:
            gpio = self.enable_pe_output == -1 and 1 <= self.enable_pin <= 55
            dedicated = 0 <= self.enable_pe_output <= 7 and self.enable_pin == 0
            if not (0 <= self.pwm_channel < 6 and (gpio or dedicated) and
                    1 <= self.pwm_pin_number <= 55 and 0 <= self.direction_pin <= 55 and
                    (not self.enable_pin or self.enable_pin != self.direction_pin) and
                    self.pwm_pin_number not in (self.enable_pin, self.direction_pin) and
                    self.enable_active_high in (False, True) and self.cw_level in (0, 1) and
                    self.pwm_frequency_hz == 20000 and math.isfinite(self.spindle_max_rpm) and self.spindle_max_rpm > 0):
                raise PoKeysError("Spindle mapping, off state and maximum speed are invalid", -1003)
            if not for_prepare and not self.spindle_verified:
                raise PoKeysError("Spindle mapping and operation must be verified", -1003)
            if not for_prepare and dedicated and not self.pe_output_failsafe_verified:
                raise PoKeysError("Dedicated output watchdog fail-off must be physically verified", -1003)


class _Discovered(C.Structure):
    _fields_ = [("serial", C.c_uint32), ("ip", C.c_uint8 * 4),
                ("firmware_major", C.c_uint8), ("firmware_minor", C.c_uint8),
                ("dhcp", C.c_uint8), ("hardware_type", C.c_uint8)]


class _Status(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in (
        "abi", "serial", "device_type", "connected", "verified", "armed", "faulted",
        "engine_state", "activated", "axes", "limit_positive", "limit_negative",
        "soft_limits", "errors", "home", "axis_enabled_mask", "slot_timing_raw",
        "max_frequency_raw", "buffer_depth_raw")]
    _fields_ += [("positions", C.c_int32 * 8), ("axis_states", C.c_uint32 * 8)]
    _fields_ += [(n, C.c_uint32) for n in ("pending_motion", "streaming", "max_batch")]
    _fields_ += [(n, C.c_uint32) for n in ("driver_errors_raw", "misc_inputs_raw", "driver_faults",
                                         "misc_faults", "fault_inputs_reviewed")]
    _fields_ += [(n, C.c_uint32) for n in ("first_jog_active", "first_jog_used")]
    _fields_ += [(n, C.c_uint32) for n in ("held", "hold_pending", "probe_active")]


class _Diagnostics(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in ("abi", "connected", "armed", "faulted", "held", "hold_pending")]
    _fields_ += [("fault_code", C.c_int32)]
    _fields_ += [(n, C.c_uint32) for n in ("buffer_capacity_slots", "slot_us", "queue_occupancy_known")]
    _fields_ += [(n, C.c_uint64) for n in ("accepted_slots", "submitted_batches", "motion_horizon_us",
                                         "last_transfer_us", "max_transfer_us")]
    _fields_ += [(n, C.c_uint32) for n in ("last_requested_slots", "last_accepted_slots", "trailing_zero_slots",
        "continuation_valid", "reference_invalidated", "stop_confirmed", "motion_ack_uncertain")]
    _fields_ += [(n, C.c_int32 * 8) for n in ("target_positions", "last_positions")]


class _Config(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in (
        "abi", "axes", "generator", "charge_pump", "emergency_pin", "emergency_polarity",
        "enable_state_mask", "failsafe_ticks", "failsafe_peripherals", "pin_count", "pwm_count", "pwm_period")]
    _fields_ += [(n, C.c_uint32 * 8) for n in (
        "axis_config", "switch_config", "signal_options", "enable_pin", "enable_inverted", "home_pin",
        "limit_negative_pin", "limit_positive_pin")]
    _fields_ += [(n, C.c_int32 * 8) for n in ("soft_min", "soft_max")]
    _fields_ += [(n, C.c_float * 8) for n in ("max_speed", "max_acceleration", "max_deceleration")]
    _fields_ += [("pin_function", C.c_uint32 * 55)]
    _fields_ += [(n, C.c_uint32 * 6) for n in ("pwm_enabled", "pwm_pin_number", "pwm_duty")]
    _fields_ += [("failsafe_io", C.c_uint32 * 7), ("failsafe_pwm", C.c_uint32 * 6),
                 ("failsafe_poextbus", C.c_uint32 * 10)]
    _fields_ += [(n, C.c_uint32) for n in ("pwm_clock_hz", "pe_relay_outputs", "pe_oc_outputs", "probe_filter", "fingerprint")]


class _Expectation(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in (
        "abi", "serial", "fingerprint", "axes", "controlled_axes_mask", "slot_us", "max_pulses_per_slot",
        "physical_estop_verified", "direction_and_scale_verified")]
    _fields_ += [(n, C.c_uint32) for n in ("fault_inputs_reviewed", "driver_error_mask",
        "driver_error_active_low_mask", "misc_error_mask", "misc_error_active_low_mask")]
    _fields_ += [("pwm_channel", C.c_int32), ("enable_pe_output", C.c_int32)]
    _fields_ += [(n, C.c_uint32) for n in (
        "pwm_pin_number", "enable_pin", "direction_pin", "enable_active_high", "cw_level", "spindle_verified",
        "pe_output_failsafe_verified", "pwm_frequency_hz")]
    _fields_ += [("spindle_max_rpm", C.c_double)]


class _ProbeMapping(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in ("abi", "pin_number", "active_low", "input_verified")]


class _ProbeInput(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in ("abi", "pin_number", "raw_input", "active", "pin_function", "probe_filter")]


class _ProbeResult(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in ("abi", "triggered", "probe_status", "stop_confirmed", "positions_verified")]
    _fields_ += [(n, C.c_int32 * 8) for n in ("latched_positions", "stopped_positions")]
    _fields_ += [("accepted_frames", C.c_uint32)]


def _structure_dict(value: C.Structure) -> dict:
    return {name: list(field) if isinstance(field := getattr(value, name), C.Array) else field
            for name, *_ in value._fields_}


class Transport(Protocol):
    def discover(self, timeout_ms: int = 500) -> list[DiscoveredDevice]: ...
    def connect_ethernet(self, ip: str, serial: int) -> None: ...
    def connect_usb(self, serial: int) -> None: ...
    def status(self) -> dict: ...
    def diagnostics(self) -> dict: ...
    def configuration(self) -> dict: ...
    def verify(self, expected: Commissioning) -> None: ...
    def prepare(self, expected: Commissioning) -> dict: ...
    def first_jog_start(self, expected: Commissioning, frames: Sequence[Sequence[int]],
                        axis: int, saved_setup_reviewed: bool,
                        pulse_limit: int = 16, frame_limit: int = 2000,
                        min_pulse_spacing: int = 10) -> None: ...
    def first_jog_step(self) -> bool: ...
    def arm(self) -> None: ...
    def submit(self, frames: Sequence[Sequence[int]], axes: int) -> int: ...
    def finish_motion(self) -> None: ...
    def finish_motion_step(self) -> bool: ...
    def hold_start(self, expected_positions: Sequence[int]) -> None: ...
    def hold_step(self) -> bool: ...
    def resume_from_hold(self) -> None: ...
    def probe_input(self, mapping: ProbeMapping) -> dict: ...
    def probe_start(self, mapping: ProbeMapping, frames: Sequence[Sequence[int]], axes: int, max_pulses: int) -> None: ...
    def probe_step(self) -> ProbeResult | None: ...
    def disarm(self) -> None: ...
    def spindle(self, rpm: float, direction: int) -> None: ...
    def disconnect(self) -> None: ...
    def close(self) -> None: ...


class CtypesTransport:
    """Flat ABI wrapper. Constructing it only loads the DLL and allocates RAM."""
    def __init__(self, dll_path: str | Path | None = None):
        if os.name != "nt":
            raise PoKeysError("The PoKeys transport requires Windows x64", -1003)
        path = Path(dll_path) if dll_path else Path(__file__).resolve().parents[2] / "native/bin/ContourPoKeys.dll"
        # src/contourcnc -> project root is parents[2]. Installed frozen apps can
        # pass their explicit bundled DLL path.
        path = path.resolve()
        if not path.is_file():
            raise PoKeysError(f"PoKeys bridge not built: {path}", -1003)
        self._dll_directory = os.add_dll_directory(str(path.parent))
        self._dll = C.CDLL(str(path))
        self._configure_abi()
        if self._dll.pkc_abi() != ABI:
            raise PoKeysError("Incompatible PoKeys bridge ABI", -1003)
        self._ctx = self._dll.pkc_create()
        if not self._ctx:
            raise MemoryError("Cannot allocate PoKeys context")

    def _configure_abi(self) -> None:
        p, u, i = C.c_void_p, C.c_uint32, C.c_int32
        signatures = {
            "pkc_abi": ([], u), "pkc_create": ([], p), "pkc_destroy": ([p], None),
            "pkc_error": ([p], C.c_char_p),
            "pkc_discover": ([C.POINTER(_Discovered), u, u], i),
            "pkc_connect_ethernet": ([p, C.POINTER(C.c_uint8), u], i),
            "pkc_connect_usb": ([p, u], i),
            "pkc_get_status": ([p, C.POINTER(_Status), u], i),
            "pkc_get_diagnostics": ([p, C.POINTER(_Diagnostics), u], i),
            "pkc_get_config": ([p, C.POINTER(_Config), u], i),
            "pkc_verify": ([p, C.POINTER(_Expectation), u], i),
            "pkc_prepare": ([p, C.POINTER(_Expectation), u], i),
            "pkc_first_jog_start": ([p, C.POINTER(_Expectation), u, C.POINTER(i), u, u, u, u, u, u, u], i),
            "pkc_first_jog_step": ([p], i),
            "pkc_arm": ([p], i), "pkc_submit": ([p, C.POINTER(i), u, u, C.POINTER(u)], i),
            "pkc_finish_motion": ([p], i), "pkc_disarm": ([p], i),
            "pkc_finish_motion_step": ([p], i),
            "pkc_hold_start": ([p, C.POINTER(i), u], i),
            "pkc_hold_step": ([p], i), "pkc_resume_from_hold": ([p], i),
            "pkc_get_probe_input": ([p, C.POINTER(_ProbeMapping), u, C.POINTER(_ProbeInput), u], i),
            "pkc_probe_start": ([p, C.POINTER(_ProbeMapping), u, C.POINTER(i), u, u, u], i),
            "pkc_probe_step": ([p, C.POINTER(_ProbeResult), u], i),
            "pkc_spindle": ([p, C.c_double, i], i), "pkc_disconnect": ([p], i),
            "pkc_spindle_test_start": ([p, C.POINTER(_Expectation), u, u, u], i),
            "pkc_spindle_test_step": ([p], i),
        }
        for name, (args, result) in signatures.items():
            method = getattr(self._dll, name)
            method.argtypes, method.restype = args, result

    def _check(self, code: int) -> None:
        if code != 0:
            raw = self._dll.pkc_error(self._ctx)
            raise PoKeysError(raw.decode("utf-8", errors="replace") if raw else f"PoKeys error {code}", code)

    def discover(self, timeout_ms: int = 500) -> list[DiscoveredDevice]:
        devices = (_Discovered * 16)()
        count = self._dll.pkc_discover(devices, 16, timeout_ms)
        if count < 0:
            raise PoKeysError("PoKeys network discovery failed", count)
        return [DiscoveredDevice(d.serial, ".".join(map(str, d.ip)), d.firmware_major,
                                 d.firmware_minor, bool(d.dhcp), d.hardware_type) for d in devices[:count]]

    def connect_ethernet(self, ip: str, serial: int) -> None:
        octets = (C.c_uint8 * 4)(*ipaddress.IPv4Address(ip).packed)
        self._check(self._dll.pkc_connect_ethernet(self._ctx, octets, serial))

    def connect_usb(self, serial: int) -> None:
        self._check(self._dll.pkc_connect_usb(self._ctx, serial))

    def status(self) -> dict:
        result = _Status()
        self._check(self._dll.pkc_get_status(self._ctx, C.byref(result), C.sizeof(result)))
        return _structure_dict(result)

    def diagnostics(self) -> dict:
        """Cached host state and timing estimates; sends no device command."""
        result = _Diagnostics()
        self._check(self._dll.pkc_get_diagnostics(self._ctx, C.byref(result), C.sizeof(result)))
        return _structure_dict(result)

    def configuration(self) -> dict:
        result = _Config()
        self._check(self._dll.pkc_get_config(self._ctx, C.byref(result), C.sizeof(result)))
        return _structure_dict(result)

    def verify(self, expected: Commissioning) -> None:
        value = self._expectation(expected)
        self._check(self._dll.pkc_verify(self._ctx, C.byref(value), C.sizeof(value)))

    @staticmethod
    def _expectation(expected: Commissioning) -> _Expectation:
        fields = asdict(expected)
        return _Expectation(abi=ABI, **{name: fields[name] for name, _ in _Expectation._fields_ if name != "abi"})

    def prepare(self, expected: Commissioning) -> dict:
        value = self._expectation(expected)
        self._check(self._dll.pkc_prepare(self._ctx, C.byref(value), C.sizeof(value)))
        return self.configuration()

    def first_jog_start(self, expected: Commissioning, frames: Sequence[Sequence[int]],
                        axis: int, saved_setup_reviewed: bool,
                        pulse_limit: int = 16, frame_limit: int = 2000,
                        min_pulse_spacing: int = 10) -> None:
        _validate_first_jog_budget(pulse_limit, frame_limit, len(frames), min_pulse_spacing)
        value = self._expectation(expected)
        counts = (C.c_int32 * (len(frames) * expected.axes))(*(v for row in frames for v in row))
        self._check(self._dll.pkc_first_jog_start(self._ctx, C.byref(value), C.sizeof(value),
            counts, len(frames), expected.axes, axis, saved_setup_reviewed, pulse_limit, frame_limit,
            min_pulse_spacing))

    def first_jog_step(self) -> bool:
        code = self._dll.pkc_first_jog_step(self._ctx)
        if code == 1:
            return False
        self._check(code)
        return True

    def arm(self) -> None:
        self._check(self._dll.pkc_arm(self._ctx))

    def submit(self, frames: Sequence[Sequence[int]], axes: int) -> int:
        counts = (C.c_int32 * (len(frames) * axes))(*(v for frame in frames for v in frame))
        accepted = C.c_uint32()
        self._check(self._dll.pkc_submit(self._ctx, counts, len(frames), axes, C.byref(accepted)))
        return accepted.value

    def finish_motion(self) -> None:
        self._check(self._dll.pkc_finish_motion(self._ctx))

    def finish_motion_step(self) -> bool:
        code = self._dll.pkc_finish_motion_step(self._ctx)
        if code == 1:
            return False
        self._check(code)
        return True

    def hold_start(self, expected_positions: Sequence[int]) -> None:
        positions = (C.c_int32 * len(expected_positions))(*expected_positions)
        self._check(self._dll.pkc_hold_start(self._ctx, positions, len(expected_positions)))

    def hold_step(self) -> bool:
        code = self._dll.pkc_hold_step(self._ctx)
        if code == 1:
            return False
        self._check(code)
        return True

    def resume_from_hold(self) -> None:
        self._check(self._dll.pkc_resume_from_hold(self._ctx))

    def probe_input(self, mapping: ProbeMapping) -> dict:
        mapping.validate()
        value = _ProbeMapping(abi=ABI, **asdict(mapping))
        out = _ProbeInput()
        self._check(self._dll.pkc_get_probe_input(self._ctx, C.byref(value), C.sizeof(value),
                                                C.byref(out), C.sizeof(out)))
        return _structure_dict(out)

    def probe_start(self, mapping: ProbeMapping, frames: Sequence[Sequence[int]], axes: int,
                    max_pulses: int) -> None:
        mapping.validate(require_verified=True)
        value = _ProbeMapping(abi=ABI, **asdict(mapping))
        counts = (C.c_int32 * (len(frames) * axes))(*(v for row in frames for v in row))
        self._check(self._dll.pkc_probe_start(self._ctx, C.byref(value), C.sizeof(value),
                                             counts, len(frames), axes, max_pulses))

    def probe_step(self) -> ProbeResult | None:
        out = _ProbeResult()
        code = self._dll.pkc_probe_step(self._ctx, C.byref(out), C.sizeof(out))
        if code == 1:
            return None
        self._check(code)
        return ProbeResult(bool(out.triggered), tuple(out.latched_positions) if out.triggered else None,
                           tuple(out.stopped_positions), out.probe_status, bool(out.stop_confirmed),
                           bool(out.positions_verified), out.accepted_frames)

    def disarm(self) -> None:
        self._check(self._dll.pkc_disarm(self._ctx))

    def spindle(self, rpm: float, direction: int) -> None:
        self._check(self._dll.pkc_spindle(self._ctx, rpm, direction))

    def spindle_test_start(self, expected: Commissioning, duration_ms: int = 5000,
                           operator_ready: bool = False) -> None:
        if type(duration_ms) is not int or not 1 <= duration_ms <= 5000 or operator_ready is not True:
            raise PoKeysError("Review readiness for the bounded 1..5000 ms spindle test", -1000)
        expected.validate(for_prepare=True)
        value = self._expectation(expected)
        self._check(self._dll.pkc_spindle_test_start(self._ctx, C.byref(value), C.sizeof(value),
                                                   duration_ms, int(operator_ready)))

    def spindle_test_step(self) -> bool:
        code = self._dll.pkc_spindle_test_step(self._ctx)
        if code == 1:
            return False
        self._check(code)
        return True

    def disconnect(self) -> None:
        self._check(self._dll.pkc_disconnect(self._ctx))

    def close(self) -> None:
        if getattr(self, "_ctx", None):
            self._dll.pkc_destroy(self._ctx)
            self._ctx = None
            self._dll_directory.close()


def _validate_first_jog_budget(pulse_limit: int, frame_limit: int, frames: int,
                             min_pulse_spacing: int) -> None:
    if (isinstance(pulse_limit, bool) or not isinstance(pulse_limit, int) or
            isinstance(frame_limit, bool) or not isinstance(frame_limit, int) or
            isinstance(min_pulse_spacing, bool) or not isinstance(min_pulse_spacing, int) or
            min_pulse_spacing not in (1,10) or
            not 1 <= pulse_limit <= 3200 or not 1 <= frame_limit <= 60000 or
            not 1 <= frames <= frame_limit):
        raise PoKeysError("First jog requires integer budgets of 1..3200 pulses, 1..60000 slots and 1 or 10 ms spacing", -1000)


def validate_frames(frames: Sequence[Sequence[int]], axes: int, maximum: int = 125) -> list[tuple[int, ...]]:
    """Reject malformed/rate-exceeding counts before constructing a C array."""
    if not 1 <= axes <= 8 or not 1 <= maximum <= 125:
        raise PoKeysError("Invalid buffered-motion format", -1000)
    checked = []
    for frame in frames:
        if len(frame) != axes:
            raise PoKeysError(f"Each motion frame must contain all {axes} axes", -1000)
        values = []
        for value in frame:
            try:
                if isinstance(value, bool):
                    raise TypeError
                value = operator.index(value)
            except TypeError as exc:
                raise PoKeysError("Motion frames require integer pulse counts", -1000) from exc
            if not -maximum <= value <= maximum:
                raise PoKeysError("Motion frame exceeds the commissioned pulse-rate limit", -1000)
            values.append(value)
        checked.append(tuple(values))
    return checked


class PoKeysBackend:
    """Stateful hardware API; every entry point is serialized.

    Stop is a hard stop and invalidates the current job. Reconnect/reverify
    after a transport failure; rejected commands are never automatically sent
    again. Deliberate discovery and connection are separate from arming.
    """
    def __init__(self, transport: Transport | None = None):
        self.transport = transport if transport is not None else CtypesTransport()
        self._lock = threading.RLock()
        # Stop requests must become visible before waiting for an in-flight
        # native call's I/O lock. Tokens also bind worker loops to one session.
        self._cancellation_lock = threading.Lock()
        self._generation = 0
        self._pending_stops = 0
        self.connected = False
        self.armed = False
        self.faulted = False
        self.commissioning: Commissioning | None = None
        self._max_batch = 0
        self._first_jog_active = False
        self.held = False
        self._hold_pending = False
        self._probe_active = False
        self._owns_outputs = False
        self._spindle_mapping = None
        self._spindle_command = None
        self._spindle_off_since = None
        self.last_disconnect_error = ""

    @property
    def session_generation(self) -> int:
        """Read-only worker identity; no controller I/O.

        Capture after arming and pass to motion/spindle commands. Stop,
        disconnect, faults and each new arm invalidate earlier generations.
        """
        with self._cancellation_lock:
            return self._generation

    def _operation_token(self, session_generation: int | None = None) -> int:
        with self._cancellation_lock:
            if self._pending_stops:
                raise MotionStopped("A Stop/disconnect request is pending")
            if session_generation is not None and session_generation != self._generation:
                raise MotionStopped("This worker belongs to an obsolete controller session")
            return self._generation

    def _operation_current(self, token: int) -> bool:
        with self._cancellation_lock:
            return token == self._generation and not self._pending_stops

    def _check_operation(self, token: int) -> None:
        if not self._operation_current(token):
            raise MotionStopped("Operation was cancelled by Stop or a session change; it cannot resume")

    def _invalidate_operations(self, stop_pending: bool = False) -> None:
        with self._cancellation_lock:
            self._generation += 1
            if stop_pending:
                self._pending_stops += 1

    def _new_arm_token(self, token: int) -> int:
        with self._cancellation_lock:
            if token != self._generation or self._pending_stops:
                raise MotionStopped("Arming was cancelled by Stop or a session change")
            self._generation += 1
            return self._generation

    def _end_stop(self) -> None:
        with self._cancellation_lock:
            self._pending_stops -= 1

    @staticmethod
    def _spindle_mapping_key(expected: Commissioning):
        if expected.pwm_channel < 0:
            return None
        return (expected.pwm_channel, expected.pwm_pin_number, expected.enable_pin,
                expected.enable_pe_output, expected.enable_active_high,
                expected.direction_pin, expected.cw_level)

    def _forget_spindle(self) -> None:
        self._spindle_command = None
        self._spindle_off_since = None

    def _use_spindle_mapping(self, expected: Commissioning) -> None:
        mapping = self._spindle_mapping_key(expected)
        if mapping != self._spindle_mapping:
            self._forget_spindle()
            self._spindle_mapping = mapping

    def _acknowledge_spindle_off(self) -> None:
        if self._spindle_mapping is not None:
            if self._spindle_command != (0.0, 0) or self._spindle_off_since is None:
                self._spindle_off_since = time.monotonic()
            self._spindle_command = (0.0, 0)

    def _stop_locked(self) -> None:
        """Caller owns the I/O lock. Native read-only Stop sends no outputs."""
        try:
            self.transport.disarm()
            # Native read-only disarm can be a no-op. Only an owned mapped
            # STOP/OFF acknowledgement establishes a spindle coast-down clock.
            if self._owns_outputs and not self.faulted:
                self._acknowledge_spindle_off()
        except Exception:
            self._forget_spindle()
            self.faulted = True
            raise
        finally:
            self.armed = self.held = self._hold_pending = False
            self._first_jog_active = self._probe_active = False
            self.commissioning = None

    def _fail_operation(self, token: int, error: Exception) -> None:
        # The I/O lock is held. An old worker must never touch a replacement
        # connection/arm session, including through its cleanup path.
        if self._operation_current(token):
            if isinstance(error, MotionStopped):
                self.disarm()
            else:
                self._trip()

    def discover(self, timeout_ms: int = 500) -> list[DiscoveredDevice]:
        with self._lock:
            if self.armed:
                raise PoKeysError("Disarm before network discovery", -1004)
            if not 10 <= timeout_ms <= 5000:
                raise ValueError("Discovery timeout must be 10–5000 ms")
            return self.transport.discover(timeout_ms)

    def _serial(self, serial: int) -> int:
        if isinstance(serial, bool) or not isinstance(serial, int) or not 0 < serial <= 0xFFFFFFFF:
            raise ValueError("Select a nonzero controller serial number")
        return serial

    def connect_ethernet(self, ip: str, serial: int) -> dict:
        address = ipaddress.IPv4Address(ip)
        if address.is_unspecified or address.is_multicast or address.is_loopback:
            raise ValueError("Specify the controller's unicast IPv4 address")
        serial = self._serial(serial)
        return self._connect(lambda: self.transport.connect_ethernet(str(address), serial), serial)

    def _clear_connection_state(self) -> None:
        self._forget_spindle(); self._spindle_mapping = None; self._owns_outputs = False
        self.connected = self.armed = False
        self.held = self._hold_pending = False
        self._first_jog_active = self._probe_active = False
        self.commissioning = None
        self._max_batch = 0

    def _connect(self, open_connection: Callable[[], None], serial: int) -> dict:
        """Commit a connection only after its first status read succeeds.

        A failed handshake/status must release its socket immediately. Otherwise
        the UI reports a failed connection while the backend still requires a
        second Disconnect action. This is one attempt, never an I/O retry.
        """
        token = self._operation_token()
        with self._lock:
            self._check_operation(token)
            if self.connected:
                raise PoKeysError("Disconnect before reconnecting", -1004)
            self._clear_connection_state()
            self._invalidate_operations()
            token = self._operation_token()
            try:
                open_connection()
                self._check_operation(token)
                self.connected, self.faulted = True, False
                status = self.status(session_generation=token)
                if status.get("serial") != serial:
                    raise PoKeysError("Connected controller serial number does not match the selected device", -1003)
                self._check_operation(token)
                status["session_generation"] = token
                return status
            except Exception:
                # No output ownership is acquired by Connect. Cleanup must not
                # replace the original handshake/status/cancellation error.
                try:
                    self.transport.disconnect()
                except Exception as cleanup_error:
                    self.last_disconnect_error = str(cleanup_error)
                finally:
                    self._clear_connection_state()
                    self.faulted = True
                    self._invalidate_operations()
                raise

    def connect_discovered(self, device: DiscoveredDevice) -> dict:
        return self.connect_ethernet(device.ip, device.serial)

    def connect_usb(self, serial: int) -> dict:
        serial = self._serial(serial)
        return self._connect(lambda: self.transport.connect_usb(serial), serial)

    def reconnect_discovered(self, device: DiscoveredDevice) -> dict:
        """One deliberate recovery attempt for the selected faulted controller.

        The old socket is retired even if its final STOP was unacknowledged.
        That uncertainty is returned to the caller and does not become a new
        machine reference. Nothing is armed, submitted or replayed here.
        """
        # Reject bad selection before retiring an existing connection.
        address = ipaddress.IPv4Address(device.ip)
        if address.is_unspecified or address.is_multicast or address.is_loopback:
            raise ValueError("Specify the controller's unicast IPv4 address")
        self._serial(device.serial)
        token = self._operation_token()
        with self._lock:
            self._check_operation(token)
            if self.armed or (self.connected and not self.faulted):
                raise PoKeysError("Recovery reconnect requires a faulted or disconnected controller", -1004)
            warning = self.last_disconnect_error
            if self.connected:
                try:
                    self.disconnect()
                except Exception as error:
                    warning = str(error)
            result = self.connect_discovered(device)
            if warning:
                result["previous_disconnect_error"] = warning
            return result

    def _require_connection(self) -> None:
        if not self.connected:
            raise PoKeysError("No PoKeys controller is connected", -1001)

    def _require_armed(self) -> None:
        self._require_connection()
        if not self.armed or self.faulted or self.commissioning is None:
            raise PoKeysError("The commissioned controller must be explicitly armed", -1004)

    def _trip(self) -> None:
        self._forget_spindle()
        self._invalidate_operations()
        self.faulted = True
        if self.armed:
            try:
                self.transport.disarm()
            except Exception:
                pass  # The original fault remains authoritative; no replay.
        self.armed = False
        self.held = False
        self._hold_pending = False
        self._first_jog_active = self._probe_active = False
        self.commissioning = None

    def diagnostics(self) -> dict:
        """Return cached diagnostics even after a transport fault; never poll I/O.

        motion_horizon_us is a host estimate, not measured queue occupancy.
        continuation_valid does not certify physical or absolute position.
        """
        with self._lock:
            method = getattr(self.transport, "diagnostics", None)
            if method is None:
                return {"available": False, "armed": self.armed, "faulted": self.faulted,
                        "held": self.held, "hold_pending": self._hold_pending,
                        "queue_occupancy_known": False, "motion_horizon_us": None}
            result = method()
            result["available"] = True
            # Python may reject a plan before calling the native transport.
            # A successful native STOP does not erase that session fault.
            result["backend_faulted"] = self.faulted
            result["faulted"] = bool(result.get("faulted") or self.faulted)
            result["continuation_valid"] = bool(result.get("continuation_valid") and
                                                self.armed and not self.faulted)
            result["reference_invalidated"] = bool(result.get("reference_invalidated") or self.faulted)
            return result

    def status(self, *, session_generation: int | None = None) -> dict:
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_connection()
            try:
                status = self.transport.status()
                self._check_operation(token)
                allowed_states = (3,40,41) if self._probe_active else (3,)
                if self.armed and (status.get("faulted") or status.get("engine_state") not in allowed_states):
                    raise PoKeysError("Controller fault or unexpected state during operation")
                return status
            except Exception as error:
                self._fail_operation(token,error)
                raise

    def configuration(self) -> dict:
        with self._lock:
            self._require_connection()
            if self.armed:
                raise PoKeysError("Disarm before inspecting configuration", -1004)
            return self.transport.configuration()

    def verify_configuration(self, expected: Commissioning, *, session_generation: int | None = None) -> None:
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_connection()
            if self.armed or self.faulted:
                raise PoKeysError("Disconnect after faults; disarm before verification", -1004)
            self.commissioning = None
            expected.validate()
            try:
                self.transport.verify(expected)
            except Exception:
                self._forget_spindle()
                raise
            # Verification changes the native mapping but does not own or
            # command outputs. It may preserve existing OFF knowledge only.
            self._use_spindle_mapping(expected)
            if not self._operation_current(token):
                self._stop_locked()
                raise MotionStopped("Verification cancelled by Stop; no arm approval was retained")
            self.commissioning = expected

    def prepare_configuration(self, expected: Commissioning, *, session_generation: int | None = None) -> dict:
        """Explicit OFF/protection/reset action. Never called by connect or arm.

        Success returns a new snapshot for review; it does not commission the
        actuators. Failure leaves the connection faulted until disconnected.
        """
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_connection()
            if self.armed or self.faulted:
                raise PoKeysError("Prepare requires a fresh disarmed connection", -1004)
            self.commissioning = None
            expected.validate(for_prepare=True)
            try:
                result = self.transport.prepare(expected)
                self._use_spindle_mapping(expected)
                self._owns_outputs = True
                self._acknowledge_spindle_off()
                self._check_operation(token)
                return result
            except Exception as error:
                self._forget_spindle(); self._spindle_mapping = None
                self._fail_operation(token,error)
                raise

    def arm(self, *, session_generation: int | None = None) -> dict:
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_connection()
            if self.faulted or self.armed or self.commissioning is None:
                raise PoKeysError("A freshly verified configuration is required", -1004)
            token = self._new_arm_token(token)
            try:
                self.transport.arm()
                self._owns_outputs = True
                self._acknowledge_spindle_off()
                self.armed = True
                if not self._operation_current(token):
                    self._stop_locked()
                    raise MotionStopped("Arming cancelled by Stop; controller was disarmed")
                self.held = self._hold_pending = False
                status = self.status()
                self._max_batch = status["max_batch"]
                if self._max_batch < 1:
                    raise PoKeysError("Invalid device packet capacity", -1003)
                if not self._operation_current(token):
                    self._stop_locked()
                    raise MotionStopped("Arming cancelled before completion; controller was disarmed")
                status['session_generation'] = token
                return status
            except Exception:
                self._forget_spindle()
                if self._operation_current(token):
                    self._trip()
                raise

    def first_jog(self, expected: Commissioning, frames: Sequence[Sequence[int]], *,
                  axis: int, saved_setup_reviewed: bool,
                  stop_event: threading.Event | None = None,
                  pulse_limit: int = 16, frame_limit: int = 2000,
                  min_pulse_spacing: int = 10) -> dict:
        """One bounded commissioning move; native code owns the exact finite plan.

        Default: exactly 16 pulses within 2000 slots. An explicitly selected
        budget may request 1..3200 pulses within 1..60000 slots. Native code
        enforces exact total pulses, one XYZ axis/direction, <=1 pulse per slot,
        >=10 ms spacing by default (1 ms only when explicitly selected), and
        one attempt per connection.
        Outputs are stopped and approvals invalidated on every exit. This does
        not certify direction/scale, spindle operation or communication-loss stop.
        """
        token = self._operation_token()
        with self._lock:
            self._check_operation(token)
            self._require_connection()
            if self.armed or self.faulted:
                raise PoKeysError("First jog requires a fresh disarmed connection", -1004)
            expected.validate(for_prepare=True)
            if (saved_setup_reviewed is not True or not expected.physical_estop_verified or
                    expected.pwm_channel < 0 or isinstance(axis, bool) or axis not in (0,1,2)):
                raise PoKeysError("Review saved setup, physical E-stop, spindle OFF mapping and selected XYZ axis", -1003)
            if not expected.controlled_axes_mask & (1 << axis):
                raise PoKeysError("Selected first-jog motor is disabled in Machine settings", -1003)
            _validate_first_jog_budget(pulse_limit, frame_limit, len(frames), min_pulse_spacing)
            checked = validate_frames(frames, expected.axes, maximum=1)
            if stop_event is not None and stop_event.is_set():
                raise MotionStopped("First jog cancelled before taking control of outputs")
            self.commissioning = None
            # First-jog native code owns a separate mapping and final stop.
            # It cannot lend cached spindle evidence to a later normal arm.
            self._forget_spindle(); self._spindle_mapping = None
            try:
                self._check_operation(token)
                token = self._new_arm_token(token)
                self.transport.first_jog_start(expected, checked, axis, saved_setup_reviewed,
                                               pulse_limit, frame_limit, min_pulse_spacing)
                self.armed = self._first_jog_active = True
                if not self._operation_current(token):
                    self._stop_locked()
                    raise MotionStopped("First jog cancelled while taking control of outputs")
            except Exception as error:
                self._fail_operation(token,error)
                raise
        try:
            while True:
                with self._lock:
                    self._check_operation(token)
                    if not self.armed or (stop_event is not None and stop_event.is_set()):
                        raise MotionStopped("First jog stopped; disconnect and review before another test")
                    if self.transport.first_jog_step():
                        self._check_operation(token)
                        # Native code already confirmed STOPPED and mapped OFF.
                        self.armed = self._first_jog_active = False
                        if stop_event is not None and stop_event.is_set():
                            raise MotionStopped("First jog cancelled at final stop; review the final counters")
                        result = self.transport.status()
                        if result.get("armed") or result.get("engine_state") != 0 or result.get("faulted"):
                            raise PoKeysError("First-jog final STOPPED state could not be confirmed")
                        self._check_operation(token)
                        return result
                if stop_event is not None:
                    stop_event.wait(.001)
                else:
                    time.sleep(.001)
        except Exception as error:
            with self._lock:
                self._fail_operation(token,error)
            raise
        finally:
            with self._lock:
                if self._operation_current(token):
                    if self.armed:
                        self.disarm()
                    self._first_jog_active = False
                    self.commissioning = None

    def submit_frames(self, frames: Sequence[Sequence[int]], *, session_generation: int | None = None) -> int:
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_armed()
            expected = self.commissioning
            assert expected is not None
            try:
                if self.held or self._hold_pending:
                    raise PoKeysError("Resume explicitly before submitting motion from a hold", -1004)
                if not 1 <= len(frames) <= self._max_batch:
                    raise PoKeysError(f"Submit 1–{self._max_batch} frames per batch", -1000)
                checked = validate_frames(frames, expected.axes, expected.max_pulses_per_slot)
                if any(value for row in checked for axis, value in enumerate(row)
                       if not expected.controlled_axes_mask & (1 << axis)):
                    raise PoKeysError("Nonzero motion on an uncontrolled axis is prohibited", -1000)
                self._check_operation(token)
                accepted = self.transport.submit(checked, expected.axes)
                if not self._operation_current(token):
                    self._stop_locked()
                    raise MotionStopped("Motion submission cancelled by Stop")
                if not 0 <= accepted <= len(checked):
                    raise PoKeysError("Controller returned an invalid acceptance count", -1002)
                return accepted
            except Exception as error:
                self._fail_operation(token,error)
                raise

    def finish_motion(self, stop_event: threading.Event | None = None, *,
                      session_generation: int | None = None) -> None:
        self._finish_motion(self._operation_token(session_generation),stop_event)

    def _finish_motion(self, token: int, stop_event: threading.Event | None) -> None:
        while True:
            with self._lock:
                self._check_operation(token)
                if stop_event is not None and stop_event.is_set():
                    self.disarm()
                    raise MotionStopped("Stopped by operator during final motion drain")
                if not self.armed:
                    raise MotionStopped("Controller was stopped during final motion drain")
                self._require_armed()
                try:
                    if self.held or self._hold_pending:
                        raise PoKeysError("Use the explicit hold API while held or draining a hold", -1004)
                    step = getattr(self.transport, "finish_motion_step", None)
                    if step is None:
                        # Test transports predating the step ABI complete their
                        # immediate mock drain in this call.
                        self.transport.finish_motion()
                        self._check_operation(token)
                        return
                    if step():
                        self._check_operation(token)
                        return
                except Exception as error:
                    self._fail_operation(token,error)
                    raise
            # Operator Stop can acquire the backend lock during every wait.
            # A poll itself can still take the configured transport timeout.
            if stop_event is not None:
                stop_event.wait(0.005)
            else:
                time.sleep(0.005)

    def hold_at_rest(self, expected_positions: Sequence[int],
                     stop_event: threading.Event | None = None, *,
                     session_generation: int | None = None) -> dict:
        """Establish a resumable checkpoint after host-planned deceleration.

        Requires >=20 acknowledged zero-count tail slots. Native code drains,
        verifies every configured counter and retains RUNNING/motor enables.
        The spindle stays in its preceding state. Poll status during the hold.
        """
        token = self._operation_token(session_generation)
        try:
            with self._lock:
                self._check_operation(token)
                self._require_armed()
                expected = self.commissioning
                assert expected is not None
                if self.held or self._hold_pending:
                    raise PoKeysError("A hold is already pending or established", -1004)
                if len(expected_positions) != expected.axes:
                    raise PoKeysError("Hold checkpoint must include every controller slot", -1000)
                positions = []
                for value in expected_positions:
                    if isinstance(value, bool):
                        raise PoKeysError("Hold checkpoint requires integer counters", -1000)
                    try:
                        count = operator.index(value)
                    except TypeError as exc:
                        raise PoKeysError("Hold checkpoint requires integer counters", -1000) from exc
                    if not -(1 << 31) <= count < (1 << 31):
                        raise PoKeysError("Hold checkpoint exceeds controller counter range", -1007)
                    positions.append(count)
                if stop_event is not None and stop_event.is_set():
                    raise MotionStopped("Stopped before establishing a hold")
                self.transport.hold_start(positions)
                self._check_operation(token)
                self._hold_pending = True
            while True:
                with self._lock:
                    self._check_operation(token)
                    if not self.armed or (stop_event is not None and stop_event.is_set()):
                        raise MotionStopped("Hold was interrupted by Stop; continuation is invalid")
                    if self.transport.hold_step():
                        self._check_operation(token)
                        self.held, self._hold_pending = True, False
                        if stop_event is not None and stop_event.is_set():
                            raise MotionStopped("Stopped at the hold checkpoint; continuation is invalid")
                        result = self.status()
                        self._check_operation(token)
                        return result
                if stop_event is not None:
                    stop_event.wait(.005)
                else:
                    time.sleep(.005)
        except Exception as error:
            with self._lock:
                self._fail_operation(token,error)
            raise

    def resume_from_hold(self, *, session_generation: int | None = None) -> dict:
        """Explicitly leave a verified hold; does not send motion or rearm."""
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_armed()
            if not self.held or self._hold_pending:
                raise PoKeysError("Only an established hold can resume", -1004)
            try:
                self.transport.resume_from_hold()
                if not self._operation_current(token):
                    self._stop_locked()
                    raise MotionStopped("Hold resume cancelled by Stop")
                self.held = False
                result = self.status()
                self._check_operation(token)
                return result
            except Exception as error:
                self._fail_operation(token,error)
                raise

    def probe_input(self, mapping: ProbeMapping, *, session_generation: int | None = None) -> dict:
        """Read an explicitly selected digital input without any output writes.

        Verification may be false here so an operator can perform a manual
        touch/release check. This call never configures a pin or arms motion.
        """
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_connection()
            mapping.validate()
            result = self.transport.probe_input(mapping)
            self._check_operation(token)
            return result

    def probe_z(self, mapping: ProbeMapping, frames: Sequence[Sequence[int]], *, max_pulses: int,
                stop_event: threading.Event | None = None,
                session_generation: int | None = None) -> ProbeResult:
        """Run one bounded negative-Z approach with a firmware contact latch.

        Requires the ordinary commissioning/arm gates, verified input mapping
        and a mapped spindle already OFF. The entire approach is retained by
        native code; contact stops it in firmware, independently of input polling.
        Every returned result is STOPPED/disarmed. A retract requires a separate
        explicit verify/arm; no-contact returns triggered=False and no latch.
        """
        token = self._operation_token(session_generation)
        try:
            with self._lock:
                self._check_operation(token)
                self._require_armed()
                mapping.validate(require_verified=True)
                expected = self.commissioning
                assert expected is not None
                if not expected.controlled_axes_mask & 4:
                    raise PoKeysError("Z motor is disabled; probing is unavailable", -1004)
                if self.held or self._hold_pending or self._probe_active:
                    raise PoKeysError("Probe requires an armed-idle controller", -1004)
                if (isinstance(max_pulses, bool) or not isinstance(max_pulses, int) or
                        not 1 <= max_pulses <= 3200 or not 1 <= len(frames) <= 60000):
                    raise PoKeysError("Probe requires 1..3200 exact pulses and 1..60000 finite slots", -1000)
                checked = []
                pulses = 0
                heartbeat = time.monotonic()
                for index in range(0, len(frames), 256):
                    self._check_operation(token)
                    chunk = validate_frames(frames[index:index+256], expected.axes, maximum=1)
                    for row in chunk:
                        if row[2] > 0 or any(v for axis,v in enumerate(row) if axis != 2):
                            raise PoKeysError("Probe accepts negative Z only; other axes must remain zero", -1000)
                        pulses -= row[2]
                    checked.extend(chunk)
                    if stop_event is not None and stop_event.is_set():
                        raise MotionStopped("Probe stopped before approach")
                    if time.monotonic()-heartbeat >= .05:
                        self.status()
                        heartbeat = time.monotonic()
                if pulses != max_pulses:
                    raise PoKeysError("Probe plan differs from its exact declared pulse budget", -1000)
                self.transport.probe_start(mapping, checked, expected.axes, max_pulses)
                if not self._operation_current(token):
                    self._stop_locked()
                    raise MotionStopped("Probe cancelled before approach")
                self._probe_active = True
            while True:
                with self._lock:
                    self._check_operation(token)
                    if not self.armed or (stop_event is not None and stop_event.is_set()):
                        raise MotionStopped("Probe stopped; no work offset may be committed")
                    result = self.transport.probe_step()
                    if result is not None:
                        self._check_operation(token)
                        self.armed = self._probe_active = False
                        self.commissioning = None
                        if stop_event is not None and stop_event.is_set():
                            raise MotionStopped("Probe cancelled at final stop; result must not set work zero")
                        if (not result.stop_confirmed or not result.positions_verified or
                                len(result.stopped_positions) != 8 or
                                (result.triggered and (result.latched_positions is None or
                                                       len(result.latched_positions) != 8))):
                            raise PoKeysError("Probe result lacks a confirmed stop and all controller counts", -1007)
                        return result
                if stop_event is not None:
                    stop_event.wait(.001)
                else:
                    time.sleep(.001)
        except Exception as error:
            with self._lock:
                self._fail_operation(token,error)
            raise
        finally:
            with self._lock:
                if self._operation_current(token):
                    self._probe_active = False

    def stream_frames(self, frames: Sequence[Sequence[int]], *,
                      stop_event: threading.Event | None = None,
                      on_progress: Callable[[int, int], None] | None = None) -> int:
        """Run in a worker thread. Feeds only the acknowledged unaccepted suffix.

        A known final segment must be supplied; for spindle barriers, call this
        once per segment. The callback must return promptly (post to a GUI
        queue); it must never block on UI interaction.
        """
        token = self._operation_token()
        with self._lock:
            self._check_operation(token)
            self._require_armed()
        cursor = 0
        last_accept = time.monotonic()
        try:
            while cursor < len(frames):
                with self._lock:
                    self._check_operation(token)
                    if stop_event is not None and stop_event.is_set():
                        self.disarm()
                        raise MotionStopped("Stopped by operator; re-establish position before another job")
                    end = min(cursor + self._max_batch, len(frames))
                    accepted = self.submit_frames(frames[cursor:end])
                cursor += accepted
                if accepted:
                    last_accept = time.monotonic()
                elif time.monotonic() - last_accept > 0.100:
                    raise PoKeysError("Motion buffer stopped accepting frames", PKC_UNDERRUN)
                # Last-slot status belongs after finish_motion(): it is normal
                # for a short final segment to drain before the ACK returns.
                if on_progress is not None and cursor < len(frames):
                    on_progress(cursor, len(frames))
                if accepted < end - (cursor - accepted):
                    time.sleep(0.001)
            self._finish_motion(token,stop_event)
            with self._lock:
                self._check_operation(token)
                if stop_event is not None and stop_event.is_set():
                    self.disarm()
                    raise MotionStopped("Stopped by operator during final motion drain")
            if on_progress is not None:
                on_progress(cursor, len(frames))
            return cursor
        except Exception as error:
            with self._lock:
                self._fail_operation(token,error)
            raise

    def spindle(self, rpm: float, direction: int = 1, *, session_generation: int | None = None) -> None:
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_armed()
            if not math.isfinite(rpm) or rpm < 0 or direction not in (-1, 0, 1):
                raise ValueError("Invalid spindle command")
            if rpm and (self.held or self._hold_pending):
                raise PoKeysError("Resume explicitly before requesting spindle ON from a hold", -1004)
            expected = self.commissioning
            assert expected is not None
            if expected.pwm_channel < 0 or not expected.spindle_verified:
                raise PoKeysError("Spindle is not mapped and commissioned", -1003)
            try:
                self._check_operation(token)
                if rpm:
                    # Even a lost ON acknowledgement may have energized it.
                    self._forget_spindle()
                self.transport.spindle(float(rpm), direction)
                if not self._operation_current(token):
                    self._stop_locked()
                    raise MotionStopped("Spindle command cancelled by Stop")
                if rpm:
                    self._spindle_command = (float(rpm), direction)
                else:
                    self._acknowledge_spindle_off()
            except Exception as error:
                self._forget_spindle()
                self._fail_operation(token,error)
                raise

    def spindle_stop_remaining(self, *, session_generation: int | None = None) -> float:
        """Remaining commissioned OFF delay; cached evidence, no controller I/O.

        This does not command OFF or prove physical spindle standstill. Call
        spindle(0, 0) first. Unknown/ON state requires the entire delay; neither
        this query nor an unowned disarm bypasses mapping/commissioning gates.
        """
        token = self._operation_token(session_generation)
        with self._lock:
            self._check_operation(token)
            self._require_armed()
            expected = self.commissioning
            assert expected is not None
            if expected.pwm_channel < 0 or not expected.spindle_verified:
                raise PoKeysError("Spindle is not mapped and commissioned", -1003)
            remaining = expected.spindle_stop_delay
            if (self._spindle_mapping == self._spindle_mapping_key(expected) and
                    self._spindle_command == (0.0, 0) and self._spindle_off_since is not None):
                remaining = max(0.0, remaining-max(0.0, time.monotonic()-self._spindle_off_since))
            self._check_operation(token)
            return float(remaining)

    def disarm(self) -> None:
        self._invalidate_operations(stop_pending=True)
        try:
            with self._lock:
                self._require_connection()
                self._stop_locked()
        finally:
            self._end_stop()

    stop = disarm

    def disarm_if_current(self, session_generation: int) -> bool:
        """Stop one worker's session; an obsolete worker never stops a new arm.

        The comparison and cancellation request are atomic. Returns False,
        without controller I/O, if Stop or a session change already won.
        """
        with self._cancellation_lock:
            if session_generation != self._generation or self._pending_stops:
                return False
            self._generation += 1
            self._pending_stops += 1
        try:
            with self._lock:
                self._require_connection()
                self._stop_locked()
            return True
        finally:
            self._end_stop()

    def disconnect(self) -> None:
        self._invalidate_operations(stop_pending=True)
        try:
            with self._lock:
                try:
                    self.transport.disconnect()
                    self.last_disconnect_error = ""
                except Exception as error:
                    self.last_disconnect_error = str(error)
                    self.faulted = True
                    raise
                finally:
                    self._clear_connection_state()
        finally:
            self._end_stop()

    def close(self) -> None:
        self._invalidate_operations(stop_pending=True)
        try:
            with self._lock:
                try:
                    self.disconnect()
                finally:
                    self.transport.close()
        finally:
            self._end_stop()
