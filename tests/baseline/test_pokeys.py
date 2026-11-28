"""Controller-independent tests. Never enumerate/connect a real device."""
from __future__ import annotations
from dataclasses import replace
import threading
import time
import unittest

from contourcnc.pokeys import (Commissioning, DiscoveredDevice, MotionStopped,
                              PoKeysBackend, PoKeysError, validate_frames)


class MockTransport:
    def __init__(self):
        self.calls = []
        self.armed = False
        self.verified = False
        self.accepts = []
        self.error = None
        self.positions = [0, 0, 0]
        self.state = 0
        self.serial = 12345
        self.fingerprint = 42
        self.spindle_value = (0, 0)

    def discover(self, timeout_ms=500):
        self.calls.append(("discover", timeout_ms))
        return [DiscoveredDevice(self.serial, "192.168.1.2", 1, 2, True, 32)]

    def connect_ethernet(self, ip, serial):
        self.calls.append(("connect", ip, serial))
        if serial != self.serial:
            raise PoKeysError("Serial mismatch", -1003)

    def connect_usb(self, serial):
        self.calls.append(("usb", serial))

    def status(self):
        self.calls.append(("status",))
        return {"serial": self.serial, "armed": self.armed, "faulted": False,
                "engine_state": self.state, "max_batch": 3, "positions": self.positions.copy()}

    def configuration(self):
        self.calls.append(("configuration",))
        return {"fingerprint": self.fingerprint, "axes": 3}

    def verify(self, expected):
        self.calls.append(("verify",))
        if expected.fingerprint != self.fingerprint:
            raise PoKeysError("Configuration changed", -1003)
        self.verified = True

    def prepare(self, expected):
        self.calls.append(("prepare",))
        if self.error:
            raise self.error
        self.fingerprint += 1
        self.verified = False
        return self.configuration()

    def arm(self):
        self.calls.append(("arm",))
        self.armed, self.state = True, 3

    def submit(self, frames, axes):
        self.calls.append(("submit", tuple(frames)))
        if self.error:
            raise self.error
        n = self.accepts.pop(0) if self.accepts else len(frames)
        for row in frames[:n]:
            for i, value in enumerate(row):
                self.positions[i] += value
        return n

    def finish_motion(self):
        self.calls.append(("finish",))

    def disarm(self):
        self.calls.append(("disarm",))
        self.armed, self.state = False, 0

    def spindle(self, rpm, direction):
        self.calls.append(("spindle", rpm, direction))
        self.spindle_value = (rpm, direction)

    def disconnect(self):
        self.calls.append(("disconnect",))
        self.armed = False

    def close(self):
        self.calls.append(("close",))


class PoKeysTests(unittest.TestCase):
    def setUp(self):
        self.transport = MockTransport()
        self.backend = PoKeysBackend(self.transport)
        self.expected = Commissioning(12345, 42, physical_estop_verified=True,
                                       direction_and_scale_verified=True, fault_inputs_reviewed=True)

    def prepare(self):
        self.backend.connect_ethernet("192.168.1.2", 12345)
        self.backend.verify_configuration(self.expected)
        self.backend.arm()

    def test_construction_is_inert(self):
        self.assertEqual(self.transport.calls, [])

    def test_discovery_selects_serial_with_dynamic_ip(self):
        device = self.backend.discover()[0]
        self.backend.connect_discovered(device)
        self.assertIn(("connect", "192.168.1.2", 12345), self.transport.calls)
        self.assertFalse(self.backend.armed)

    def test_connect_never_arms_or_moves(self):
        self.backend.connect_usb(12345)
        self.assertEqual([x[0] for x in self.transport.calls], ["usb", "status"])
        with self.assertRaises(PoKeysError):
            self.backend.submit_frames([(1, 0, 0)])

    def test_uncommissioned_configuration_rejected(self):
        self.backend.connect_usb(12345)
        with self.assertRaisesRegex(PoKeysError, "not been commissioned"):
            self.backend.verify_configuration(Commissioning(12345, 42, fault_inputs_reviewed=True))
        self.assertNotIn(("verify",), self.transport.calls)

    def test_prepare_is_explicit_and_does_not_commission_or_arm(self):
        self.backend.connect_usb(12345)
        self.assertNotIn(("prepare",), self.transport.calls)
        result = self.backend.prepare_configuration(Commissioning(12345, 42, fault_inputs_reviewed=True))
        self.assertEqual(result["fingerprint"], 43)
        self.assertFalse(self.backend.armed)
        self.assertIsNone(self.backend.commissioning)
        self.assertNotIn(("arm",), self.transport.calls)

    def test_prepare_failure_latches_fault_and_drops_commissioning(self):
        self.backend.connect_usb(12345)
        self.backend.verify_configuration(self.expected)
        self.transport.error = PoKeysError("Partial preparation failure")
        with self.assertRaisesRegex(PoKeysError, "Partial preparation"):
            self.backend.prepare_configuration(self.expected)
        self.assertTrue(self.backend.faulted)
        self.assertIsNone(self.backend.commissioning)
        with self.assertRaises(PoKeysError): self.backend.prepare_configuration(self.expected)

    def test_prepare_does_not_bypass_mapping_validation(self):
        dedicated = replace(self.expected, pwm_channel=5, pwm_pin_number=17,
                            enable_pe_output=2, spindle_max_rpm=18000)
        dedicated.validate(for_prepare=True)
        with self.assertRaises(PoKeysError): dedicated.validate()
        with self.assertRaisesRegex(PoKeysError, "fail-off"):
            replace(dedicated, spindle_verified=True).validate()
        for kwargs in ({"enable_pin": 5}, {"enable_pe_output": 8}, {"pwm_frequency_hz": 1000}):
            with self.subTest(kwargs=kwargs), self.assertRaises(PoKeysError):
                replace(dedicated, **kwargs).validate(for_prepare=True)

    def test_spindle_delays_are_finite_and_bounded(self):
        for delay in (-1, 60.1, float("inf"), float("nan")):
            with self.subTest(delay=delay), self.assertRaisesRegex(PoKeysError, "delays"):
                replace(self.expected, spindle_start_delay=delay).validate()

    def test_external_fault_input_policy_requires_review_even_for_prepare(self):
        for for_prepare in (False,True):
            with self.subTest(for_prepare=for_prepare), self.assertRaisesRegex(PoKeysError,"explicitly reviewed"):
                replace(self.expected,fault_inputs_reviewed=False).validate(for_prepare=for_prepare)
        replace(self.expected,driver_error_mask=7,driver_error_active_low_mask=7,
                misc_error_mask=128,misc_error_active_low_mask=128).validate()
        for values in ({"driver_error_mask":8}, {"driver_error_mask":-1},
                       {"driver_error_mask":1.5}, {"driver_error_active_low_mask":1},
                       {"misc_error_mask":1}, {"misc_error_active_low_mask":128}):
            with self.subTest(values=values), self.assertRaises(PoKeysError):
                replace(self.expected,**values).validate(for_prepare=True)

    def test_controlled_mask_selects_only_nonempty_xyz_subsets(self):
        for mask in range(1,8):
            replace(self.expected, axes=8, controlled_axes_mask=mask).validate()
        for mask in (0,-1,8,15,255,True,3.0):
            with self.subTest(mask=mask), self.assertRaises(PoKeysError):
                replace(self.expected, axes=8, controlled_axes_mask=mask).validate()

    def test_python_rejects_nonzero_unused_slot_before_transport(self):
        self.expected=replace(self.expected, axes=8)
        self.prepare()
        with self.assertRaisesRegex(PoKeysError, "uncontrolled"):
            self.backend.submit_frames([(1,2,3,0,0,0,0,1)])
        self.assertFalse(any(c[0]=="submit" for c in self.transport.calls))

    def test_changed_fingerprint_rejected(self):
        self.backend.connect_usb(12345)
        self.transport.fingerprint += 1
        with self.assertRaisesRegex(PoKeysError, "changed"):
            self.backend.verify_configuration(self.expected)
        with self.assertRaises(PoKeysError):
            self.backend.arm()

    def test_partial_ack_only_sends_unaccepted_suffix(self):
        self.prepare()
        self.transport.accepts = [1, 0, 2, 1]
        frames = [(1, 2, 3), (4, -5, 6), (7, 8, 9), (-1, 0, -3)]
        self.assertEqual(self.backend.stream_frames(frames), 4)
        sent = [v[1] for v in self.transport.calls if v[0] == "submit"]
        self.assertEqual(sent, [tuple(frames[:3]), tuple(frames[1:4]), tuple(frames[1:4]), tuple(frames[3:])])
        self.assertEqual(self.transport.positions, [11, 5, 15])
        self.assertEqual(self.transport.calls[-1], ("finish",))

    def test_missing_ack_never_replays_motion(self):
        self.prepare()
        self.transport.error = PoKeysError("ACK missing", -1002)
        with self.assertRaisesRegex(PoKeysError, "ACK missing"):
            self.backend.stream_frames([(1, 0, 0)] * 9)
        self.assertEqual(sum(x[0] == "submit" for x in self.transport.calls), 1)
        self.assertTrue(self.backend.faulted)
        self.assertFalse(self.backend.armed)
        with self.assertRaises(PoKeysError):
            self.backend.arm()

    def test_invalid_ack_faults(self):
        self.prepare()
        self.transport.accepts = [4]
        with self.assertRaisesRegex(PoKeysError, "invalid acceptance"):
            self.backend.submit_frames([(1, 2, 3)])
        self.assertTrue(self.backend.faulted)

    def test_limits_or_emergency_state_trip(self):
        self.prepare()
        self.transport.state = 101
        with self.assertRaisesRegex(PoKeysError, "unexpected state"):
            self.backend.status()
        self.assertFalse(self.backend.armed)
        self.assertIn(("disarm",), self.transport.calls)

    def test_unknown_spindle_mapping_cannot_write(self):
        self.prepare()
        with self.assertRaisesRegex(PoKeysError, "not mapped"):
            self.backend.spindle(1000)
        self.assertFalse(any(x[0] == "spindle" for x in self.transport.calls))

    def test_explicit_spindle_mapping(self):
        self.expected = replace(self.expected, pwm_channel=2, pwm_pin_number=20,
                                enable_pin=5, direction_pin=6, spindle_verified=True,
                                spindle_max_rpm=24000)
        self.prepare()
        self.backend.spindle(10000, 1)
        self.assertEqual(self.transport.spindle_value, (10000, 1))

    def test_stop_prevents_next_motion_batch(self):
        self.prepare()
        stop = threading.Event()
        stop.set()
        with self.assertRaises(MotionStopped):
            self.backend.stream_frames([(1, 0, 0)], stop_event=stop)
        self.assertFalse(any(x[0] == "submit" for x in self.transport.calls))
        self.assertFalse(self.backend.armed)

    def test_all_axes_required_and_nonintegers_rejected(self):
        for frame in [(1, 2), (1, 0, 0.1), (True, 0, 0), (126, 0, 0)]:
            with self.subTest(frame=frame), self.assertRaises(PoKeysError):
                validate_frames([frame], 3)
        self.assertEqual(validate_frames([(-125, 0, 125)], 3), [(-125, 0, 125)])

    def test_invalid_frame_trips_before_transmission(self):
        self.prepare()
        with self.assertRaises(PoKeysError):
            self.backend.submit_frames([(1, 2, 1000)])
        self.assertFalse(any(x[0] == "submit" for x in self.transport.calls))
        self.assertFalse(self.backend.armed)

    def test_invalid_ip_and_serial_never_connect(self):
        for address in ("127.0.0.1", "0.0.0.0", "224.0.0.1", "garbage"):
            with self.assertRaises(ValueError):
                self.backend.connect_ethernet(address, 12345)
        with self.assertRaises(ValueError):
            self.backend.connect_usb(0)
        self.assertEqual(self.transport.calls, [])

    def test_disconnect_clears_authority(self):
        self.prepare()
        self.backend.disconnect()
        self.assertFalse(self.backend.connected)
        self.assertFalse(self.backend.armed)
        self.assertIsNone(self.backend.commissioning)

    def test_stop_takes_lock_between_pending_drain_polls(self):
        self.prepare()
        pending = threading.Event()
        errors = []
        polls = []
        def drain_step():
            polls.append(time.monotonic())
            pending.set()
            return False
        self.transport.finish_motion_step = drain_step
        def drain():
            try:
                self.backend.finish_motion()
            except Exception as exc:
                errors.append(exc)
        worker = threading.Thread(target=drain)
        worker.start()
        self.assertTrue(pending.wait(1))
        self.backend.disarm()
        worker.join(0.2)
        self.assertFalse(worker.is_alive(), "Stop could not interrupt pending drain")
        self.assertIsInstance(errors[0], MotionStopped)
        self.assertFalse(self.backend.armed)
        self.assertEqual(sum(c[0] == "arm" for c in self.transport.calls), 1)


if __name__ == "__main__":
    unittest.main()
