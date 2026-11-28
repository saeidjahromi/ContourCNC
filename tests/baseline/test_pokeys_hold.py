"""ABI hold/buffer/loss tests against the compiled simulated PoKeys device only."""
from __future__ import annotations

import ctypes as C
from dataclasses import replace
from pathlib import Path
import threading
import time
import unittest

from contourcnc.pokeys import Commissioning, CtypesTransport, MotionStopped, PoKeysBackend, PoKeysError

ROOT = Path(__file__).resolve().parents[1]
MOCK = ROOT / "native/bin/ContourPoKeysMock.dll"
ZERO = (0,) * 8


@unittest.skipUnless(MOCK.exists(), "Build the mock DLL before running these tests")
class PoKeysHoldTests(unittest.TestCase):
    def setUp(self):
        self.transport = CtypesTransport(MOCK)
        self.mock = C.CDLL(str(ROOT / "native/bin/PoKeysMock.dll"))
        self.mock.pkm_reset()
        self.transport.connect_ethernet("192.168.1.2", 12345)
        self.mock.pkm_axes(8)
        self.expected = Commissioning(12345, self.transport.configuration()["fingerprint"], axes=8,
            physical_estop_verified=True, direction_and_scale_verified=True, fault_inputs_reviewed=True)
        self.backend = PoKeysBackend(self.transport)
        self.backend.connected = True

    def tearDown(self):
        self.mock.pkm_fail_status(0)
        self.backend.close()

    def arm(self, buffered=False, spindle=False):
        if buffered:
            self.mock.pkm_buffered_mode(128)
        if spindle:
            self.expected = replace(self.expected, pwm_channel=2, pwm_pin_number=20,
                enable_pin=5, direction_pin=6, spindle_verified=True, spindle_max_rpm=24000)
        self.backend.verify_configuration(self.expected)
        self.backend.arm()

    def feed(self, frames):
        cursor = 0
        while cursor < len(frames):
            batch = frames[cursor:cursor+28]
            n = self.backend.submit_frames(batch)
            cursor += n
            if n < len(batch):
                time.sleep(.001)

    def rest_segment(self, pulses=1):
        return [(pulses, 0, 0, 0, 0, 0, 0, 0)] + [ZERO] * 27

    def establish_hold(self, buffered=False, spindle=False):
        self.arm(buffered, spindle)
        self.feed(self.rest_segment())
        return self.backend.hold_at_rest([1, 0, 0, 0, 0, 0, 0, 0])

    def timeouts_since(self, first):
        return [self.mock.pkm_status_timeout_at(i)
                for i in range(first, self.mock.pkm_status_reads())]

    def test_confirmed_idle_status_uses_100ms_and_restores_20ms(self):
        self.assertEqual(self.mock.pkm_status_timeout_at(0), 100)  # Read-only connection handshake.
        self.assertEqual(self.mock.pkm_status_timeout_at(1), 100)
        for state, deadline in ((0,100), (100,100), (101,100), (3,20), (21,20)):
            with self.subTest(state=state):
                self.mock.pkm_state(state)
                self.backend.status()
                self.assertEqual(self.mock.pkm_status_timeout_at(self.mock.pkm_status_reads()-1), deadline)
                self.assertEqual(self.mock.pkm_timeout(), 20)
        self.assertEqual(self.mock.pkm_writes(), 0)
        self.assertEqual(self.mock.pkm_retry_violations(), 0)

    def test_stream_and_drain_keep_20ms_until_verified_empty(self):
        self.arm()
        self.backend.status()
        self.assertEqual(self.mock.pkm_status_timeout_at(self.mock.pkm_status_reads()-1), 100)
        self.feed(self.rest_segment())
        first = self.mock.pkm_status_reads()
        self.backend.status()
        self.backend.finish_motion()
        deadlines = self.timeouts_since(first)
        self.assertGreater(len(deadlines), 1)
        self.assertEqual(set(deadlines), {20})
        self.backend.status()
        self.assertEqual(self.mock.pkm_status_timeout_at(self.mock.pkm_status_reads()-1), 100)
        self.assertEqual(self.mock.pkm_submit_timeout(), 20)
        self.assertEqual(self.mock.pkm_command_timeout_violations(), 0)
        self.assertEqual(self.mock.pkm_retry_violations(), 0)
        self.assertEqual(self.mock.pkm_timeout(), 20)

    def test_idle_status_failure_restores_20ms_before_stop_cleanup(self):
        self.arm()
        self.mock.pkm_fail_status(1)
        first = self.mock.pkm_status_reads()
        with self.assertRaisesRegex(PoKeysError, "status_ms=100"):
            self.backend.status()
        deadlines = self.timeouts_since(first)
        self.assertGreater(len(deadlines), 1)
        self.assertEqual(deadlines[0], 100)
        self.assertEqual(set(deadlines[1:]), {20})
        self.assertEqual(self.mock.pkm_timeout(), 20)
        self.assertEqual(self.mock.pkm_command_timeout_violations(), 0)
        self.assertEqual(self.mock.pkm_retry_violations(), 0)
        self.assertFalse(self.backend.armed)

    def test_idle_runtime_fault_restores_20ms_before_stop_cleanup(self):
        self.arm()
        self.mock.pkm_slot(11)
        first = self.mock.pkm_status_reads()
        with self.assertRaisesRegex(PoKeysError, "motion format"):
            self.backend.status()
        deadlines = self.timeouts_since(first)
        self.assertEqual(deadlines[0], 100)
        self.assertEqual(set(deadlines[1:]), {20})
        self.assertEqual(self.mock.pkm_timeout(), 20)
        self.assertEqual(self.mock.pkm_command_timeout_violations(), 0)
        self.assertFalse(self.backend.armed)

    def test_diagnostics_are_cached_and_do_not_poll_device(self):
        reads, writes = self.mock.pkm_status_reads(), self.mock.pkm_writes()
        info = self.backend.diagnostics()
        self.assertTrue(info["available"])
        self.assertEqual((info["buffer_capacity_slots"], info["slot_us"]), (128, 1000))
        self.assertEqual(info["queue_occupancy_known"], 0)
        self.assertEqual((self.mock.pkm_status_reads(), self.mock.pkm_writes()), (reads, writes))

    def test_partial_acceptance_counts_only_acknowledged_zero_tail(self):
        self.arm()
        frames = self.rest_segment()
        self.mock.pkm_accept(10)
        self.assertEqual(self.backend.submit_frames(frames), 10)
        self.assertEqual(self.backend.diagnostics()["trailing_zero_slots"], 9)
        self.mock.pkm_accept(5)
        self.assertEqual(self.backend.submit_frames(frames[10:]), 5)
        self.assertEqual(self.backend.diagnostics()["trailing_zero_slots"], 14)
        self.mock.pkm_accept(-1)
        self.assertEqual(self.backend.submit_frames(frames[15:]), 13)
        self.backend.hold_at_rest([1] + [0]*7)
        info = self.backend.diagnostics()
        self.assertEqual((info["accepted_slots"], info["last_accepted_slots"], info["trailing_zero_slots"]), (28, 13, 27))
        self.assertEqual(info["target_positions"], [1] + [0]*7)

    def test_unaccepted_tail_cannot_establish_hold(self):
        self.arm(); self.mock.pkm_accept(10)
        self.backend.submit_frames(self.rest_segment())
        with self.assertRaisesRegex(PoKeysError, "20 acknowledged"):
            self.backend.hold_at_rest([1] + [0]*7)
        info = self.backend.diagnostics()
        self.assertEqual((info["accepted_slots"], info["held"], info["reference_invalidated"]), (10, 0, 1))
        self.assertFalse(self.backend.armed)

    def test_nonzero_slot_resets_zero_tail(self):
        self.arm(); self.feed([ZERO]*28)
        self.feed(self.rest_segment()[:18])
        self.assertEqual(self.backend.diagnostics()["trailing_zero_slots"], 17)
        with self.assertRaises(PoKeysError): self.backend.hold_at_rest([1] + [0]*7)

    def test_hold_resume_preserves_running_without_state_writes_or_replay(self):
        self.arm(buffered=True); self.feed(self.rest_segment())
        writes = self.mock.pkm_writes()
        result = self.backend.hold_at_rest([1] + [0]*7)
        self.assertEqual((result["engine_state"], result["armed"], result["held"]), (3, 1, 1))
        self.assertEqual(self.mock.pkm_writes(), writes)
        for _ in range(6):
            time.sleep(.05)
            self.assertEqual(self.backend.status()["held"], 1)
            self.assertEqual(self.mock.pkm_status_timeout_at(self.mock.pkm_status_reads()-1), 100)
        self.backend.resume_from_hold()
        self.assertEqual(self.mock.pkm_timeout(), 20)
        self.assertEqual(self.mock.pkm_writes(), writes)
        time.sleep(.03)  # Next segment has a fresh horizon, not the previous exhausted horizon.
        self.feed(self.rest_segment(2)); self.backend.finish_motion()
        self.assertEqual(self.backend.status()["positions"], [3] + [0]*7)
        self.assertEqual(self.backend.diagnostics()["accepted_slots"], 56)

    def test_wrong_checkpoint_aborts_instead_of_establishing_hold(self):
        self.arm(); self.feed(self.rest_segment())
        with self.assertRaisesRegex(PoKeysError, "differs from acknowledged"):
            self.backend.hold_at_rest([2] + [0]*7)
        self.assertEqual(self.backend.diagnostics()["fault_code"], -1007)

    def test_changed_counter_while_held_invalidates_resume(self):
        self.establish_hold(); self.mock.pkm_extra_position(1)
        with self.assertRaisesRegex(PoKeysError, "changed while held"):
            self.backend.status()
        info = self.backend.diagnostics()
        self.assertEqual((info["held"], info["continuation_valid"], info["reference_invalidated"]), (0, 0, 1))
        with self.assertRaises(PoKeysError): self.backend.resume_from_hold()

    def test_hold_preserves_spindle_and_allows_only_off_until_resume(self):
        self.arm(spindle=True); self.backend.spindle(9000)
        duty = self.mock.pkm_pwm_value(2)
        self.feed(self.rest_segment()); writes = self.mock.pkm_writes()
        self.backend.hold_at_rest([1] + [0]*7)
        self.assertEqual((self.mock.pkm_pwm_value(2), self.mock.pkm_gpio_value(5)), (duty, 1))
        self.assertEqual(self.mock.pkm_writes(), writes)
        with self.assertRaises(PoKeysError): self.backend.spindle(9000)
        self.assertTrue(self.backend.held)
        self.backend.spindle(0)
        self.assertEqual((self.mock.pkm_pwm_value(2), self.mock.pkm_gpio_value(5)), (0, 0))
        self.backend.resume_from_hold()
        self.assertEqual(self.mock.pkm_gpio_value(5), 0)  # Resume does not restart it.

    def test_stop_interrupts_pending_hold_drain(self):
        self.arm(); self.feed(self.rest_segment())
        started = threading.Event(); failures = []
        original = self.transport.hold_step
        def hold_step():
            result = original(); started.set(); return result
        self.transport.hold_step = hold_step
        def run():
            try: self.backend.hold_at_rest([1] + [0]*7)
            except Exception as exc: failures.append(exc)
        worker = threading.Thread(target=run)
        worker.start(); self.assertTrue(started.wait(1))
        before = time.monotonic(); self.backend.stop(); elapsed = time.monotonic()-before
        worker.join(1)
        self.assertFalse(worker.is_alive()); self.assertLess(elapsed, .1)
        self.assertTrue(failures and isinstance(failures[0], MotionStopped))
        self.assertEqual(self.backend.diagnostics()["reference_invalidated"], 1)
        with self.assertRaises(PoKeysError): self.backend.resume_from_hold()

    def test_failed_drain_counter_check_never_becomes_held(self):
        self.arm(); self.mock.pkm_bad_position(1); self.feed(self.rest_segment())
        with self.assertRaisesRegex(PoKeysError, "Final hardware counts"):
            self.backend.hold_at_rest([1] + [0]*7)
        self.assertFalse(self.backend.held)
        self.assertEqual(self.backend.diagnostics()["fault_code"], -1007)

    def test_link_failure_while_held_preserves_fault_diagnostics_without_io(self):
        self.establish_hold(); self.mock.pkm_fail_status(1)
        with self.assertRaises(PoKeysError): self.backend.status()
        reads = self.mock.pkm_status_reads()
        info = self.backend.diagnostics()
        self.assertEqual((info["fault_code"], info["continuation_valid"], info["reference_invalidated"]), (-1002, 0, 1))
        self.assertEqual(info["stop_confirmed"], 0)
        self.assertEqual(self.mock.pkm_status_reads(), reads)
        self.mock.pkm_fail_status(0)
        self.assertTrue(self.backend.status()["faulted"])
        with self.assertRaises(PoKeysError): self.backend.resume_from_hold()

    def test_lost_ack_after_device_acceptance_never_replays(self):
        self.arm(); self.mock.pkm_fail_after_accept(1)
        with self.assertRaisesRegex(PoKeysError, "no frames may be replayed"):
            self.backend.submit_frames(self.rest_segment())
        info = self.backend.diagnostics()
        self.assertEqual(self.mock.pkm_enqueued(), 28)
        self.assertEqual(self.mock.pkm_submits(), 1)
        self.assertEqual((info["accepted_slots"], info["motion_ack_uncertain"], info["reference_invalidated"]), (0, 1, 1))
        with self.assertRaises(PoKeysError): self.backend.submit_frames(self.rest_segment())
        self.assertEqual(self.mock.pkm_submits(), 1)
        self.assertEqual(self.mock.pkm_submit_timeout(), 20)
        self.assertEqual(self.mock.pkm_retry_violations(), 0)
        self.assertEqual(self.mock.pkm_command_timeout_violations(), 0)
        self.assertEqual(self.mock.pkm_timeout(), 20)

    def test_timed_fifo_applies_backpressure_and_drains_exactly(self):
        self.arm(buffered=True)
        frames = [(1 if i%10==0 else 0, 0, 0, 0, 0, 0, 0, 0) for i in range(320)] + [ZERO]*20
        self.feed(frames)
        self.assertLess(self.mock.pkm_consumed(), len(frames))
        self.assertGreater(self.mock.pkm_queued(), 0)
        self.assertLessEqual(self.mock.pkm_queued(), 128)
        self.backend.hold_at_rest([32] + [0]*7)
        self.assertEqual(self.mock.pkm_consumed(), len(frames))
        self.assertEqual(self.mock.pkm_queued(), 0)
        self.assertEqual(self.backend.status()["positions"], [32] + [0]*7)

    def test_watchdog_expiry_while_held_aborts_without_resume(self):
        self.establish_hold(buffered=True)
        time.sleep(.225)  # This fixture uses a 200 ms configured watchdog.
        with self.assertRaisesRegex(PoKeysError, "reported a fault"):
            self.backend.status()
        self.assertEqual(self.backend.diagnostics()["reference_invalidated"], 1)
        with self.assertRaises(PoKeysError): self.backend.resume_from_hold()

    def test_motion_cannot_bypass_explicit_resume(self):
        self.establish_hold()
        before = self.mock.pkm_submits()
        with self.assertRaises(PoKeysError): self.transport.submit([ZERO], 8)
        self.assertEqual(self.mock.pkm_submits(), before)
        self.assertEqual(self.transport.diagnostics()["reference_invalidated"], 1)

    def test_python_checkpoint_rejection_remains_faulted_in_cached_diagnostics(self):
        self.arm(); self.feed(self.rest_segment())
        with self.assertRaises(PoKeysError): self.backend.hold_at_rest([1, 0, 0])
        info = self.backend.diagnostics()
        self.assertTrue(info["backend_faulted"])
        self.assertTrue(info["faulted"])
        self.assertFalse(info["continuation_valid"])
        self.assertTrue(info["reference_invalidated"])


if __name__ == "__main__":
    unittest.main()
