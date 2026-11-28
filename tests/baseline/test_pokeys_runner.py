"""Exercise spindle barriers and stop races without network or USB traffic."""
from dataclasses import replace
import itertools
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from contourcnc.planner import RECORD
from contourcnc.pokeys import Commissioning, PoKeysBackend
from contourcnc.runner import run_hardware, FrameSlice
from test_pokeys import MockTransport


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.transport = MockTransport()
        self.backend = PoKeysBackend(self.transport)
        self.backend.connect_usb(12345)
        self.expected = Commissioning(12345, 42, physical_estop_verified=True,
            direction_and_scale_verified=True, fault_inputs_reviewed=True, pwm_channel=2, pwm_pin_number=20,
            enable_pin=5, direction_pin=6, spindle_verified=True, spindle_max_rpm=24000,
            spindle_start_delay=0, spindle_stop_delay=0)
        self.backend.verify_configuration(self.expected)
        self.backend.arm()
        self.stop = threading.Event()

    def tearDown(self):
        self.backend.close()
        self.temp.cleanup()

    def plan(self, rows):
        path = Path(self.temp.name) / "test.ctplan"
        path.write_bytes(b"CTPLAN01" + b"".join(RECORD.pack(*row) for row in rows))
        end = tuple(sum(row[i] for row in rows) for i in range(3))
        return SimpleNamespace(path=path, frame_count=len(rows), start=(0., 0., 0.), end=end,
                               spindle_used=any(row[4]&1 for row in rows),
                               limits_checked=True, limit_violations=[])

    def run_plan(self, plan):
        return run_hardware(plan, self.backend, (1,1,1), (0,0,0), self.stop, lambda *args: None)

    def test_preview_only_plan_cannot_send_motion_or_spindle_commands(self):
        job=self.plan([(1,0,0,0,1,1000)])
        job.limits_checked=False
        self.transport.calls.clear()
        with self.assertRaisesRegex(RuntimeError, 'Preview-only'):
            self.run_plan(job)
        self.assertFalse(any(c[0] in ('submit','spindle') for c in self.transport.calls))

    def test_prior_manual_spindle_is_stopped_before_spindle_free_job(self):
        self.backend.spindle(1000)
        self.transport.calls.clear()
        self.run_plan(self.plan([(1,0,0,0,0,0)]))
        relevant = [c for c in self.transport.calls if c[0] in ("spindle", "submit")]
        self.assertEqual(relevant[0], ("spindle", 0.0, 0))
        self.assertEqual(relevant[1][0], "submit")

    def test_next_spindle_state_follows_previous_motion_drain(self):
        self.run_plan(self.plan([(1,0,0,0,1,1000), (2,0,0,0,3,2000)]))
        sequence = [c[0] for c in self.transport.calls if c[0] in ("submit", "finish", "spindle")]
        self.assertEqual(sequence, ["spindle", "spindle", "submit", "finish",
                                    "spindle", "spindle", "submit", "finish", "spindle"])

    def test_stop_during_drain_cannot_start_next_spindle(self):
        original = self.transport.finish_motion
        def finish_and_stop():
            original()
            self.stop.set()
        self.transport.finish_motion = finish_and_stop
        with self.assertRaises(RuntimeError):
            self.run_plan(self.plan([(1,0,0,0,0,0), (2,0,0,0,1,1000)]))
        self.assertFalse(any(c[0] == "spindle" and c[1] > 0 for c in self.transport.calls))
        self.assertFalse(self.backend.armed)

    def test_scan_heartbeats_before_first_motion(self):
        plan = self.plan([(0,0,0,0,0,0)] * 2049)
        clock = itertools.count(0, 0.1)
        with patch("contourcnc.runner.time.monotonic", side_effect=lambda: next(clock)):
            self.run_plan(plan)
        first_submit = next(i for i,c in enumerate(self.transport.calls) if c[0] == "submit")
        reads = [c for c in self.transport.calls[:first_submit] if c[0] == "status"]
        self.assertGreaterEqual(len(reads), 5)

    def test_later_invalid_rate_rejected_before_any_pulse(self):
        plan = self.plan([(1,0,0,0,0,0), (126,0,0,0,0,0)])
        with self.assertRaisesRegex(RuntimeError, "pulse rate"):
            self.run_plan(plan)
        self.assertFalse(any(c[0] == "submit" for c in self.transport.calls))

    def test_later_reverse_without_direction_rejected_before_any_pulse(self):
        self.backend.commissioning=replace(self.expected,direction_pin=0)
        with self.assertRaisesRegex(RuntimeError, "Counterclockwise"):
            self.run_plan(self.plan([(1,0,0,0,1,1000), (1,0,0,0,3,1000)]))
        self.assertFalse(any(c[0] == "submit" for c in self.transport.calls))
        self.assertFalse(any(c[0] == "spindle" and c[1] > 0 for c in self.transport.calls))

    def test_stop_during_spindle_start_delay_prevents_first_pulse(self):
        self.backend.commissioning=replace(self.expected,spindle_start_delay=1)
        original=self.transport.status
        def status():
            if self.transport.spindle_value[0]>0: self.stop.set()
            return original()
        self.transport.status=status
        with self.assertRaises(RuntimeError):
            self.run_plan(self.plan([(1,0,0,0,1,1000)]))
        self.assertFalse(any(c[0] == "submit" for c in self.transport.calls))
        self.assertFalse(self.backend.armed)

    def test_stop_during_reverse_coast_delay_cannot_start_reverse(self):
        self.backend.commissioning=replace(self.expected,spindle_stop_delay=.001)
        original=self.transport.status
        def status():
            if any(c[0]=="submit" for c in self.transport.calls) and self.transport.spindle_value[0]==0:
                self.stop.set()
            return original()
        self.transport.status=status
        with self.assertRaises(RuntimeError):
            self.run_plan(self.plan([(1,0,0,0,1,1000),(1,0,0,0,3,1000)]))
        self.assertFalse(any(c[0]=="spindle" and c[1]>0 and c[2]==-1 for c in self.transport.calls))

    def test_spindle_delay_polls_status_before_motion(self):
        self.backend.commissioning=replace(self.expected,spindle_start_delay=.06)
        self.run_plan(self.plan([(1,0,0,0,1,1000)]))
        started=next(i for i,c in enumerate(self.transport.calls) if c[0]=="spindle" and c[1]>0)
        sent=next(i for i,c in enumerate(self.transport.calls) if c[0]=="submit")
        self.assertGreaterEqual(sum(c[0]=="status" for c in self.transport.calls[started:sent]),2)

    def test_preexisting_stop_prevents_all_outputs(self):
        self.stop.set()
        with self.assertRaises(RuntimeError):
            self.run_plan(self.plan([(1,0,0,0,1,1000)]))
        self.assertFalse(any(c[0] == "spindle" for c in self.transport.calls))
        self.assertFalse(any(c[0] == "submit" for c in self.transport.calls))

    def test_eight_slot_runner_pads_xyz_and_preserves_other_counts(self):
        self.backend.disarm()
        self.transport.positions=[0,0,0,11,22,33,44,55]
        self.expected=replace(self.expected,axes=8)
        self.backend.verify_configuration(self.expected); self.backend.arm()
        self.run_plan(self.plan([(1,2,3,0,0,0),(4,-5,6,0,0,0)]))
        sent=[c[1] for c in self.transport.calls if c[0]=="submit"]
        self.assertEqual(sent,[((1,2,3,0,0,0,0,0),(4,-5,6,0,0,0,0,0))])
        self.assertEqual(self.transport.positions,[5,-3,9,11,22,33,44,55])

    def test_eight_slot_runner_detects_unused_counter_movement(self):
        self.backend.disarm(); self.transport.positions=[0]*8
        self.expected=replace(self.expected,axes=8)
        self.backend.verify_configuration(self.expected); self.backend.arm()
        original=self.transport.finish_motion
        def unexpected_movement():
            original(); self.transport.positions[7]=1
        self.transport.finish_motion=unexpected_movement
        with self.assertRaisesRegex(RuntimeError,"uncontrolled axis counter"):
            self.run_plan(self.plan([(1,0,0,0,0,0)]))
        self.assertFalse(self.backend.armed)

    def test_frame_slice_keeps_xyz_order_in_all_supported_widths(self):
        data=b"CTPLAN01"+RECORD.pack(-1,2,3,0,0,0)
        for slots in range(3,9):
            self.assertEqual(FrameSlice(data,0,1,RECORD,slots)[0],(-1,2,3)+(0,)*(slots-3))


if __name__ == "__main__":
    unittest.main()
