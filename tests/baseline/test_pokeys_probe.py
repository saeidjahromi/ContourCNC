"""Hardware-latched probe contract, using the compiled simulated device only."""
from __future__ import annotations

import ctypes as C
from dataclasses import replace
from pathlib import Path
import threading
import time
import unittest

from contourcnc.pokeys import (Commissioning, CtypesTransport, MotionStopped,
                              PoKeysBackend, PoKeysError, ProbeMapping)

ROOT = Path(__file__).resolve().parents[1]
MOCK = ROOT / "native/bin/ContourPoKeysMock.dll"


def approach(pulses=32, spacing=4):
    return [(0,0,-1 if i % spacing == spacing-1 else 0,0,0,0,0,0)
            for i in range(pulses*spacing)]


@unittest.skipUnless(MOCK.exists(), "Build the mock DLL first")
class PoKeysProbeTests(unittest.TestCase):
    def setUp(self):
        self.transport = CtypesTransport(MOCK)
        self.mock = C.CDLL(str(ROOT / "native/bin/PoKeysMock.dll"))
        self.mock.pkm_reset()
        self.transport.connect_ethernet("192.168.1.2", 12345)
        self.mock.pkm_axes(8)
        self.mock.pkm_extra_position(456)
        self.mock.pkm_probe_setup(19,1,5,2,10)
        self.mapping = ProbeMapping(19, True, True)
        self.expected = Commissioning(12345, self.transport.configuration()["fingerprint"], axes=8,
            physical_estop_verified=True, direction_and_scale_verified=True, fault_inputs_reviewed=True,
            pwm_channel=2, pwm_pin_number=20, enable_pin=5, direction_pin=6,
            spindle_verified=True, spindle_max_rpm=24000)
        self.backend = PoKeysBackend(self.transport)
        self.backend.connected = True

    def tearDown(self):
        self.mock.pkm_fail_status(0)
        self.backend.close()

    def arm(self):
        self.mock.pkm_buffered_mode(128)
        self.backend.verify_configuration(self.expected)
        self.backend.arm()

    def probe(self, pulses=32):
        return self.backend.probe_z(self.mapping, approach(pulses), max_pulses=pulses)

    def test_mapping_default_is_unconfigured_and_polling_is_read_only(self):
        with self.assertRaises(PoKeysError):
            self.backend.probe_input(ProbeMapping())
        before = self.mock.pkm_writes()
        proposed = replace(self.mapping, input_verified=False)
        self.assertEqual(self.backend.probe_input(proposed)["active"], 0)
        self.mock.pkm_probe_level(0)
        self.assertEqual(self.backend.probe_input(proposed)["active"], 1)
        self.mock.pkm_probe_level(1)
        self.assertEqual(self.backend.probe_input(proposed)["active"], 0)
        self.mock.pkm_probe_input_failure(1)
        with self.assertRaises(PoKeysError):
            self.backend.probe_input(proposed)
        self.assertEqual(self.mock.pkm_writes(), before)

    def test_inverted_pin_configuration_is_not_silently_double_inverted(self):
        self.mock.pkm_probe_pin_function(130)
        before = self.mock.pkm_writes()
        with self.assertRaisesRegex(PoKeysError, "inversion disabled"):
            self.backend.probe_input(self.mapping)
        self.assertEqual(self.mock.pkm_writes(), before)

    def test_contact_uses_hardware_latch_and_clears_unused_queue_before_finish(self):
        self.arm()
        result = self.probe()
        self.assertTrue(result.triggered and result.stop_confirmed and result.positions_verified)
        self.assertEqual(result.latched_positions, (0,0,-5,0,0,0,0,456))
        self.assertEqual(result.stopped_positions, (0,0,-7,0,0,0,0,456))
        self.assertGreater(self.mock.pkm_probe_discarded(), 0)
        self.assertEqual(self.mock.pkm_probe_leftovers_at_finish(), 0)
        self.assertEqual(self.mock.pkm_queued(), 0)
        events = [self.mock.pkm_event(i) for i in range(self.mock.pkm_event_count())]
        finish = events.index(11)
        self.assertEqual(events[finish-1], 8)
        self.assertIn(3, events[finish+1:])
        self.assertFalse(self.backend.armed)
        self.assertIsNone(self.backend.commissioning)
        self.assertEqual(self.backend.status()["engine_state"], 0)
        self.assertEqual(self.mock.pkm_gpio_value(5), 0)
        self.assertEqual(self.mock.pkm_pwm_value(2), 0)
        self.assertLessEqual(self.mock.pkm_max_enable_mask(), 7)

    def test_active_high_mapping_is_explicit_and_works_in_mock(self):
        self.mock.pkm_probe_setup(19,0,5,0,10)
        self.mapping = ProbeMapping(19, False, True)
        self.arm()
        self.assertTrue(self.probe().triggered)

    def test_no_contact_returns_no_latch_and_exact_stopped_endpoint(self):
        self.mock.pkm_probe_setup(19,1,0,0,10)
        self.arm()
        result = self.probe(8)
        self.assertFalse(result.triggered)
        self.assertIsNone(result.latched_positions)
        self.assertEqual(result.stopped_positions, (0,0,-8,0,0,0,0,456))
        self.assertEqual(result.accepted_frames, 32)
        self.assertFalse(self.backend.armed)

    def test_active_input_prevents_first_motion_frame(self):
        self.arm(); self.mock.pkm_probe_level(0)
        with self.assertRaisesRegex(PoKeysError, "inactive"):
            self.probe()
        self.assertEqual(self.mock.pkm_submits(), 0)
        self.assertFalse(self.backend.armed)

    def test_native_plan_boundary_rejects_unsafe_axes_direction_rate_and_budget(self):
        self.arm()
        cases = [([(1,0,0,0,0,0,0,0)],1),
                 ([(0,0,1,0,0,0,0,0)],1),
                 ([(0,0,-2,0,0,0,0,0)],2),
                 ([(0,0,-1,0,0,0,0,1)],1),
                 (approach(2),1), (approach(1),3201), (approach(1),0)]
        for frames,budget in cases:
            with self.subTest(frames=frames[:1],budget=budget), self.assertRaises(PoKeysError):
                self.transport.probe_start(self.mapping,frames,8,budget)
        self.assertEqual(self.mock.pkm_submits(), 0)
        self.assertNotIn(10,[self.mock.pkm_event(i) for i in range(self.mock.pkm_event_count())])

    def test_missing_normal_commissioning_cannot_use_probe(self):
        with self.assertRaises(PoKeysError):
            self.probe()
        with self.assertRaises(PoKeysError):
            self.backend.verify_configuration(replace(self.expected, spindle_verified=False))
        self.assertEqual(self.mock.pkm_submits(), 0)

    def test_unverified_mapping_cannot_use_armed_probe(self):
        self.arm()
        with self.assertRaises(PoKeysError):
            self.backend.probe_z(replace(self.mapping,input_verified=False),approach(),max_pulses=32)
        self.assertEqual(self.mock.pkm_submits(), 0)

    def test_latch_other_axis_or_missing_z_status_is_not_accepted(self):
        self.arm(); self.mock.pkm_probe_latch_error(7,1)
        with self.assertRaisesRegex(PoKeysError, "outside"):
            self.probe()
        self.assertTrue(self.backend.faulted)

    def test_missing_z_completion_bit_rejects_stale_latch(self):
        self.arm(); self.mock.pkm_probe_status_mask(0)
        with self.assertRaisesRegex(PoKeysError, "Z latch"):
            self.probe()
        self.assertFalse(self.backend.armed)

    def test_partial_acceptance_submits_only_the_unaccepted_suffix(self):
        self.arm(); self.mock.pkm_accept(12)
        self.transport.probe_start(self.mapping,approach(),8,32)
        self.assertIsNone(self.transport.probe_step())
        self.mock.pkm_accept(-1)
        result = None
        while result is None:
            time.sleep(.001)
            result = self.transport.probe_step()
        self.assertEqual(result.latched_positions[2], -5)
        self.assertEqual(result.stopped_positions[2], -7)
        self.assertEqual(result.accepted_frames,self.mock.pkm_enqueued())

    def test_enabled_controller_soft_limit_rejects_whole_approach_before_start(self):
        self.mock.pkm_axisconfig_at(2,33)
        self.mock.pkm_soft_range(2,-4,10)
        self.expected = replace(self.expected,fingerprint=self.transport.configuration()["fingerprint"])
        self.arm()
        with self.assertRaisesRegex(PoKeysError,"soft limits"):
            self.probe()
        self.assertEqual(self.mock.pkm_submits(),0)

    def test_unexpected_spindle_on_readback_stops_before_probe(self):
        self.arm(); self.mock.pkm_pwm(2,1,100,1250)
        with self.assertRaisesRegex(PoKeysError,"OFF readback"):
            self.probe()
        self.assertEqual(self.mock.pkm_submits(),0)
        self.assertEqual(self.mock.pkm_pwm_value(2),0)

    def test_running_spindle_command_requires_separate_off_before_probe(self):
        self.arm(); self.backend.spindle(1000,1)
        with self.assertRaisesRegex(PoKeysError,"already be OFF"):
            self.probe()
        self.assertEqual(self.mock.pkm_submits(),0)

    def test_final_stop_counter_change_invalidates_result(self):
        self.arm(); self.mock.pkm_counter_on_stop(1)
        with self.assertRaisesRegex(PoKeysError,"changed during final STOP"):
            self.probe()
        self.assertTrue(self.backend.faulted)

    def test_status_link_loss_during_probe_returns_no_trusted_result(self):
        self.arm()
        self.transport.probe_start(self.mapping,approach(),8,32)
        self.assertIsNone(self.transport.probe_step())
        self.mock.pkm_fail_status(1)
        with self.assertRaisesRegex(PoKeysError,"status failed"):
            self.transport.probe_step()
        info = self.transport.diagnostics()
        self.assertTrue(info["faulted"] and info["reference_invalidated"])
        self.assertFalse(info["armed"] or info["stop_confirmed"])

    def test_dedicated_relay_stays_off_and_unrelated_outputs_are_preserved(self):
        self.mock.pkm_outputs(0x5A,0xA0)
        expected = replace(self.expected,fingerprint=self.transport.configuration()["fingerprint"],
                           pwm_channel=5,pwm_pin_number=17,enable_pin=0,direction_pin=0,
                           enable_pe_output=2,pe_output_failsafe_verified=True)
        snap = self.backend.prepare_configuration(expected)
        self.expected = replace(expected,fingerprint=snap["fingerprint"])
        self.arm()
        self.assertTrue(self.probe().triggered)
        self.assertEqual((self.mock.pkm_relay(),self.mock.pkm_oc()),(0x5A,0xA0))
        self.assertEqual(self.mock.pkm_pwm_value(5),0)

    def test_cancel_event_before_approach_never_starts_capture(self):
        self.arm()
        stop = threading.Event(); stop.set()
        with self.assertRaises(MotionStopped):
            self.backend.probe_z(self.mapping,approach(),max_pulses=32,stop_event=stop)
        self.assertEqual(self.mock.pkm_submits(),0)
        events = [self.mock.pkm_event(i) for i in range(self.mock.pkm_event_count())]
        self.assertNotIn(10,events)

    def test_stop_overshoot_outside_finite_plan_faults(self):
        self.mock.pkm_probe_setup(19,1,5,40,10)
        self.arm()
        with self.assertRaisesRegex(PoKeysError, "bounds"):
            self.probe()
        self.assertTrue(self.backend.faulted)

    def test_unknown_motion_ack_never_replays_probe(self):
        self.arm(); self.mock.pkm_fail_after_accept(1)
        with self.assertRaisesRegex(PoKeysError, "acknowledgement"):
            self.probe()
        self.assertEqual(self.mock.pkm_submits(), 1)
        self.assertFalse(self.backend.armed)
        self.assertTrue(self.backend.diagnostics()["motion_ack_uncertain"])

    def test_probe_finish_failure_returns_no_position_result(self):
        self.arm(); self.mock.pkm_fail_event(11)
        with self.assertRaisesRegex(PoKeysError, "Latched probe"):
            self.probe()
        self.assertFalse(self.backend.armed)

    def test_stop_during_firmware_deceleration_is_prompt_and_never_rearms(self):
        self.mock.pkm_probe_setup(19,1,5,2,400)
        self.arm()
        errors = []
        worker = threading.Thread(target=lambda: self._capture_probe(errors))
        worker.start()
        deadline = time.monotonic()+1
        while time.monotonic()<deadline:
            if self.backend.status()["engine_state"] == 40:
                break
            time.sleep(.002)
        start = time.monotonic()
        self.backend.disarm()
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertLess(time.monotonic()-start,.2)
        self.assertTrue(errors and isinstance(errors[0],MotionStopped))
        self.assertFalse(self.backend.armed)
        events = [self.mock.pkm_event(i) for i in range(self.mock.pkm_event_count())]
        self.assertEqual(events.count(9),1)

    def _capture_probe(self, errors):
        try:
            self.probe()
        except Exception as exc:
            errors.append(exc)

    def test_firmware_stopping_timeout_aborts_without_offset_result(self):
        self.mock.pkm_probe_never_complete(1)
        self.arm()
        with self.assertRaisesRegex(PoKeysError, "500 ms"):
            self.probe()
        self.assertFalse(self.backend.armed)


if __name__ == "__main__":
    unittest.main()
