"""Execute the actual native wrapper against a C mock, never real PoKeysLib."""
from __future__ import annotations
import ctypes as C
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from dataclasses import replace

from contourcnc.pokeys import CtypesTransport, Commissioning, PoKeysError, PoKeysBackend

ROOT = Path(__file__).resolve().parents[1]
MOCK = ROOT / "native/bin/ContourPoKeysMock.dll"


@unittest.skipUnless(MOCK.exists(), "Build native/pokeys_build.py --mock to run native tests")
class NativePoKeysTests(unittest.TestCase):
    def setUp(self):
        self.transport = CtypesTransport(MOCK)
        self.mock = C.CDLL(str(ROOT / "native/bin/PoKeysMock.dll"))
        self.mock.pkm_word.argtypes = [C.c_int]
        self.mock.pkm_word.restype = C.c_uint16
        self.mock.pkm_reset()
        self.transport.connect_ethernet("192.168.1.2", 12345)
        self.cfg = self.transport.configuration()
        self.expected = Commissioning(12345, self.cfg["fingerprint"],
            physical_estop_verified=True, direction_and_scale_verified=True, fault_inputs_reviewed=True)

    def tearDown(self):
        self.transport.close()

    def arm(self):
        self.transport.verify(self.expected)
        self.transport.arm()

    def eight_slots(self):
        self.mock.pkm_axes(8)
        self.cfg=self.transport.configuration()
        self.expected=replace(self.expected, axes=8, fingerprint=self.cfg["fingerprint"])
        return self.cfg["axis_config"]

    def test_read_only_connect_and_configuration(self):
        self.assertEqual(self.mock.pkm_writes(), 0)
        self.assertEqual(self.cfg["axes"], 3)
        self.assertEqual(self.transport.status()["max_batch"], 74)
        self.transport.disconnect()
        self.assertEqual(self.mock.pkm_writes(), 0)

    def test_discover_returns_stable_serial(self):
        result = self.transport.discover()
        self.assertEqual((result[0].serial, result[0].ip), (12345, "192.168.1.2"))
        self.assertEqual(self.mock.pkm_writes(), 0)

    def test_native_rejects_uncommissioned_and_unarmed(self):
        with self.assertRaises(PoKeysError):
            self.transport.verify(Commissioning(12345, self.cfg["fingerprint"]))
        with self.assertRaises(PoKeysError):
            self.transport.arm()
        with self.assertRaises(PoKeysError):
            self.transport.submit([(1, 0, 0)], 3)
        self.assertEqual(self.mock.pkm_writes(), 0)

    def test_native_sign_magnitude_wire_format(self):
        self.arm()
        self.assertEqual(self.transport.submit([(125, -125, 0)], 3), 1)
        self.assertEqual([self.mock.pkm_word(i) for i in range(3)], [125, 0x807D, 0])
        self.transport.finish_motion()
        self.assertEqual(self.transport.status()["positions"][:3], [125, -125, 0])

    def test_native_partial_ack_targets_only_accepted_counts(self):
        self.arm()
        self.mock.pkm_accept(1)
        self.assertEqual(self.transport.submit([(1, 2, 3), (4, 5, 6)], 3), 1)
        self.transport.finish_motion()
        self.assertEqual(self.transport.status()["positions"][:3], [1, 2, 3])

    def test_late_read_budget_requires_previously_acknowledged_motion(self):
        self.arm()
        self.mock.pkm_motion_ready_deadline.restype=C.c_uint64
        self.transport.submit([(0,0,0)]*74,3)
        self.assertEqual(self.mock.pkm_motion_ready_deadline(),0)
        self.transport.submit([(0,0,0)]*50,3)
        self.assertEqual(self.mock.pkm_motion_ready_deadline(),0)
        # 124 ms previously acknowledged, reserving74 ms (one full packet)
        # and20 ms (one response) leaves a bounded opportunity to read an
        # already-complete response. New requested slots do not fund it.
        before=time.perf_counter_ns()//1000
        self.transport.submit([(0,0,0)],3)
        deadline=self.mock.pkm_motion_ready_deadline()
        self.assertGreater(deadline,before+20000)
        self.assertLessEqual(deadline,before+30000)
        self.assertEqual(self.mock.pkm_submit_timeout(),20)

    def test_ack_after_old_horizon_expired_stops_without_continuation(self):
        self.arm()
        self.transport.submit([(1,0,0)]*74,3)
        self.mock.pkm_submit_delay(90)
        with self.assertRaisesRegex(PoKeysError,'run dry during acknowledgement'):
            self.transport.submit([(1,0,0)],3)
        self.assertEqual(self.mock.pkm_submits(),2)
        self.assertFalse(self.transport.status()['armed'])
        with self.assertRaises(PoKeysError): self.transport.submit([(1,0,0)],3)
        self.assertEqual(self.mock.pkm_submits(),2)

    def test_native_step_drain_can_be_disarmed_while_pending(self):
        self.arm()
        self.transport.submit([(1, 2, 3)], 3)
        self.assertFalse(self.transport.finish_motion_step())
        self.transport.disarm()
        with self.assertRaisesRegex(PoKeysError, "not armed"):
            self.transport.finish_motion_step()
        self.assertEqual(self.transport.status()["armed"], 0)

    def test_native_missing_ack_faults_without_replay(self):
        self.arm()
        self.mock.pkm_fail_submit(1)
        with self.assertRaisesRegex(PoKeysError, "acknowledgement missing"):
            self.transport.submit([(1, 2, 3)], 3)
        self.assertEqual(self.mock.pkm_submits(), 1)
        self.assertEqual(self.transport.status()["armed"], 0)
        with self.assertRaises(PoKeysError):
            self.transport.arm()

    def test_motion_ack_diagnostic_survives_successful_stop_cleanup(self):
        self.arm()
        writes=self.mock.pkm_writes()
        self.mock.pkm_fail_submit(1)
        with self.assertRaises(PoKeysError) as failure:
            self.transport.submit([(1,2,3)],3)
        message=str(failure.exception)
        self.assertIn('sdk=-10; timeout_ms=20; requested=1; horizon_us=0',message)
        self.assertIn('tcp stage=mock_motion_timeout us=19399 rx_us=19390',message)
        self.assertIn('tx=1/512',message)
        self.mock.pkm_diagnostic.restype=C.c_char_p
        self.assertNotIn(b'mock_motion_timeout',self.mock.pkm_diagnostic())
        self.assertGreater(self.mock.pkm_writes(),writes)  # STOP actually overwrote TLS.
        diagnostic=self.transport.diagnostics()
        self.assertEqual(diagnostic['motion_ack_uncertain'],1)
        self.assertEqual(diagnostic['stop_confirmed'],1)
        self.assertEqual(diagnostic['accepted_slots'],0)
        with self.assertRaises(PoKeysError): self.transport.submit([(1,2,3)],3)
        self.assertEqual(self.mock.pkm_submits(),1)

    def test_motion_ack_diagnostic_survives_unconfirmed_stop_cleanup(self):
        self.arm()
        self.mock.pkm_refuse_stop(1)
        self.mock.pkm_fail_submit(1)
        with self.assertRaisesRegex(PoKeysError,'tcp stage=mock_motion_timeout'):
            self.transport.submit([(1,2,3)],3)
        diagnostic=self.transport.diagnostics()
        self.assertEqual(diagnostic['motion_ack_uncertain'],1)
        self.assertEqual(diagnostic['stop_confirmed'],0)
        self.assertEqual(diagnostic['continuation_valid'],0)
        self.assertEqual(self.mock.pkm_submits(),1)
        self.mock.pkm_refuse_stop(0)

    def test_native_invalid_ack_faults(self):
        self.arm()
        self.mock.pkm_accept(100)
        with self.assertRaisesRegex(PoKeysError, "Invalid accepted"):
            self.transport.submit([(1, 2, 3)], 3)
        self.assertEqual(self.transport.status()["faulted"], 1)

    def test_native_bad_final_position_faults(self):
        self.arm()
        self.mock.pkm_bad_position(1)
        self.transport.submit([(1, 2, 3)], 3)
        with self.assertRaisesRegex(PoKeysError, "Final hardware counts"):
            self.transport.finish_motion()

    def test_native_rate_and_overflow_rejected_before_send(self):
        self.mock.pkm_position(0x7FFFFFFF)
        self.arm()
        with self.assertRaisesRegex(PoKeysError, "would be exceeded"):
            self.transport.submit([(1, 0, 0)], 3)
        self.assertEqual(self.mock.pkm_submits(), 0)

    def test_native_underrun_does_not_resume(self):
        self.arm()
        self.transport.submit([(1, 2, 3)], 3)
        time.sleep(0.02)
        with self.assertRaisesRegex(PoKeysError, "run dry"):
            self.transport.submit([(1, 2, 3)], 3)
        self.assertEqual(self.mock.pkm_submits(), 1)

    def test_native_watchdog_configuration_required(self):
        self.mock.pkm_failsafe(0)
        cfg = self.transport.configuration()
        with self.assertRaisesRegex(PoKeysError, "failsafe"):
            self.transport.verify(replace(self.expected, fingerprint=cfg["fingerprint"]))

    def test_native_buffer_mode_required(self):
        self.mock.pkm_axisconfig(5)
        cfg = self.transport.configuration()
        with self.assertRaisesRegex(PoKeysError, "buffered motion"):
            self.transport.verify(replace(self.expected, fingerprint=cfg["fingerprint"]))

    def test_native_slot_period_must_match_planner(self):
        self.mock.pkm_slot(1)
        with self.assertRaisesRegex(PoKeysError, "timing"):
            self.transport.verify(self.expected)

    def test_native_config_change_before_arm_rejected(self):
        self.transport.verify(self.expected)
        self.mock.pkm_failsafe(3)
        with self.assertRaisesRegex(PoKeysError, "changed since verification"):
            self.transport.arm()

    def test_native_spindle_requires_full_mapping(self):
        self.arm()
        before = self.mock.pkm_writes()
        with self.assertRaisesRegex(PoKeysError, "not been commissioned"):
            self.transport.spindle(5000, 1)
        self.assertEqual(self.mock.pkm_writes(), before)

    def test_native_spindle_reversal_requires_stop(self):
        self.expected = replace(self.expected, pwm_channel=2, pwm_pin_number=20,
            enable_pin=5, direction_pin=6, spindle_verified=True, spindle_max_rpm=24000)
        self.arm()
        self.transport.spindle(5000, 1)
        with self.assertRaisesRegex(PoKeysError, "before reversing"):
            self.transport.spindle(5000, -1)
        self.transport.spindle(0, 0)
        self.transport.spindle(5000, -1)

    def test_eight_slot_arm_enables_only_xyz_and_restores_original_flags(self):
        original=self.eight_slots()
        self.assertEqual(original, [1,3,3,1,1,1,1,1])
        self.arm()
        state=self.transport.status()
        self.assertEqual((state["axes"],state["max_batch"],state["axis_enabled_mask"]),(8,28,7))
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)
        self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(3)],[129,131,131])
        self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(3,8)],[128]*5)
        self.transport.disarm()
        self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(8)],original)
        self.assertEqual(self.transport.configuration()["fingerprint"],self.cfg["fingerprint"])
        self.assertEqual(self.mock.pkm_unsafe_restore(),0)
        self.arm()  # The original reviewed fingerprint remains reusable.
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)

    def test_eight_slot_wire_padding_and_all_final_counts(self):
        self.eight_slots()
        self.mock.pkm_extra_position(456)
        self.arm()
        self.transport.submit([(12,-34,56,0,0,0,0,0)],8)
        self.assertEqual([self.mock.pkm_word(i) for i in range(8)],[12,0x8022,56,0,0,0,0,0])
        self.transport.finish_motion()
        self.assertEqual(self.transport.status()["positions"],[12,-34,56,0,0,0,0,456])
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)

    def test_eight_slot_full_runner_python_native_pipeline(self):
        from contourcnc.planner import RECORD
        from contourcnc.runner import run_hardware
        self.eight_slots(); self.mock.pkm_extra_position(456)
        backend=PoKeysBackend(self.transport)
        backend.connected=True  # The fixture already opened this mock context.
        backend.verify_configuration(self.expected); backend.arm()
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"mock-eight-slot.ctplan"
            path.write_bytes(b"CTPLAN01"+RECORD.pack(1,-2,3,0,0,0)+RECORD.pack(4,5,-6,0,0,0))
            plan=SimpleNamespace(path=path,frame_count=2,start=(0,0,0),end=(5,3,-3),spindle_used=False,
                                 limits_checked=True,limit_violations=[])
            run_hardware(plan,backend,(1,1,1),(0,0,0),threading.Event(),lambda *args:None)
        self.assertEqual(backend.status()["positions"],[5,3,-3,0,0,0,0,456])
        self.assertEqual([self.mock.pkm_word(i) for i in range(3,8)],[0]*5)
        self.assertEqual([self.mock.pkm_word(i) for i in range(11,16)],[0]*5)
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)
        backend.disarm()
        self.assertEqual(self.transport.configuration()["fingerprint"],self.cfg["fingerprint"])

    def test_eight_slot_native_rejects_nonzero_uncontrolled_counts(self):
        self.eight_slots(); self.arm()
        with self.assertRaisesRegex(PoKeysError,"uncontrolled"):
            self.transport.submit([(0,0,0,1,0,0,0,0)],8)
        self.assertEqual(self.mock.pkm_submits(),0)
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)

    def test_eight_slot_native_rejects_extra_enable_mask(self):
        self.eight_slots()
        with self.assertRaisesRegex(PoKeysError,"mask 1-7"):
            self.transport.verify(replace(self.expected,controlled_axes_mask=255))
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_eight_slot_extra_position_change_is_a_fault(self):
        self.eight_slots(); self.arm()
        self.transport.submit([(1,0,0,0,0,0,0,0)],8)
        self.mock.pkm_extra_position(1)
        with self.assertRaisesRegex(PoKeysError,"Final hardware counts"):
            self.transport.finish_motion()

    def test_failed_partial_gating_restores_only_after_stopped(self):
        original=self.eight_slots()
        self.mock.pkm_fail_axis_set(4)
        self.transport.verify(self.expected)
        with self.assertRaisesRegex(PoKeysError,"output gating"):
            self.transport.arm()
        self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(8)],original)
        self.assertEqual(self.mock.pkm_unsafe_restore(),0)
        self.assertEqual(self.mock.pkm_max_enable_mask(),0)

    def test_failed_arm_state_restores_original_flags(self):
        original=self.eight_slots()
        self.mock.pkm_fail_arm_state(1)
        self.transport.verify(self.expected)
        with self.assertRaisesRegex(PoKeysError,"Arm acknowledgement"):
            self.transport.arm()
        self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(8)],original)
        self.assertEqual(self.mock.pkm_unsafe_restore(),0)
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)

    def test_unconfirmed_stop_never_restores_enabled_flags(self):
        self.eight_slots(); self.arm()
        self.mock.pkm_refuse_stop(1)
        writes_before=self.mock.pkm_axis_writes()
        try:
            with self.assertRaises(PoKeysError): self.transport.disarm()
            self.assertEqual(self.mock.pkm_axis_writes(),writes_before)
            self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(3,8)],[128]*5)
            self.assertEqual(self.mock.pkm_unsafe_restore(),0)
        finally:
            self.mock.pkm_refuse_stop(0)

    def test_unused_axes_with_stop_power_are_rejected_before_gating(self):
        self.eight_slots(); self.mock.pkm_stop_power(1)
        cfg=self.transport.configuration()
        with self.assertRaisesRegex(PoKeysError,"power enabled"):
            self.transport.verify(replace(self.expected,fingerprint=cfg["fingerprint"]))
        self.assertEqual(self.mock.pkm_axis_writes(),0)

    def test_disconnect_restores_reviewed_flags(self):
        original=self.eight_slots(); self.arm()
        self.transport.disconnect()
        self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(8)],original)
        self.assertEqual(self.mock.pkm_unsafe_restore(),0)

    def relay_prepare_case(self):
        self.eight_slots(); self.mock.pkm_prepare_fixture()
        self.cfg=self.transport.configuration()
        self.expected=replace(self.expected, fingerprint=self.cfg["fingerprint"],
            physical_estop_verified=False, direction_and_scale_verified=False,
            pwm_channel=5, pwm_pin_number=17, enable_pe_output=2,
            spindle_max_rpm=18000)

    def events(self):
        return [self.mock.pkm_event(i) for i in range(self.mock.pkm_event_count())]

    def refresh_expected(self):
        self.cfg=self.transport.configuration()
        self.expected=replace(self.expected,fingerprint=self.cfg["fingerprint"])

    def test_prepare_eight_slots_off_before_pwm_and_watchdog(self):
        self.relay_prepare_case()
        before=self.cfg
        result=self.transport.prepare(self.expected)
        # 1=dedicated OFF, 2=duty zero, 3=STOPPED, 8=clear buffer,
        # 4=PWM setup, 5=stage targets with watchdog disabled, 6=enable.
        self.assertEqual(self.events(),[1,2,3,8,4,5,6])
        self.assertEqual((result["pwm_clock_hz"],result["pwm_period"]),(25000000,1250))
        self.assertEqual(result["pwm_enabled"],[0,0,0,0,0,1])
        self.assertEqual(result["pwm_duty"],[0]*6)
        self.assertEqual((result["failsafe_ticks"],result["failsafe_peripherals"]),(3,12))
        self.assertEqual((result["pe_relay_outputs"],result["pe_oc_outputs"]),(0x5A,0xA0))
        self.assertEqual(result["axis_config"],before["axis_config"])
        self.assertEqual(self.mock.pkm_max_enable_mask(),0)
        self.assertEqual(self.mock.pkm_axis_writes(),0)
        self.assertEqual(self.mock.pkm_submits(),0)
        status=self.transport.status()
        self.assertEqual((status["armed"],status["verified"],status["engine_state"]),(0,0,0))
        self.assertNotEqual(result["fingerprint"],before["fingerprint"])
        changed={k for k in before if before[k]!=result[k]}
        self.assertEqual(changed,{"pwm_enabled","pwm_period","failsafe_ticks","failsafe_peripherals","pe_oc_outputs","fingerprint"})
        with self.assertRaises(PoKeysError): self.transport.arm()

    def test_prepare_requires_fresh_exact_fingerprint_before_any_write(self):
        self.relay_prepare_case()
        self.mock.pkm_outputs(0x5A,0xA0)
        with self.assertRaisesRegex(PoKeysError,"Configuration changed"):
            self.transport.prepare(self.expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_prepare_preserves_unrelated_outputs_and_existing_safe_targets(self):
        self.relay_prepare_case()
        self.mock.pkm_pwm(2,1,700,1250)
        self.mock.pkm_safe_pwm(2,60); self.mock.pkm_safe_pwm(5,50)
        self.mock.pkm_safe_io(0,0xAA); self.mock.pkm_safe_poext(0,0x55)
        self.mock.pkm_failsafe_bits(6)
        self.refresh_expected()
        result=self.transport.prepare(self.expected)
        self.assertEqual(result["pwm_duty"],[0,0,700,0,0,0])
        self.assertEqual(result["pwm_enabled"],[0,0,1,0,0,1])
        self.assertEqual(result["failsafe_pwm"],[0,0,60,0,0,0])
        self.assertEqual(result["failsafe_io"][0],0xAA)
        self.assertEqual(result["failsafe_poextbus"][0],0x55)
        self.assertEqual(result["failsafe_peripherals"],14)
        self.assertEqual(self.mock.pkm_oc(),0xA0)

    def test_prepare_rejects_shared_period_conflict_before_any_write(self):
        self.relay_prepare_case(); self.mock.pkm_pwm(2,1,1000,5000)
        self.refresh_expected()
        with self.assertRaisesRegex(PoKeysError,"period conflicts"):
            self.transport.prepare(self.expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_prepare_rejects_new_category_with_unreviewed_other_channels(self):
        self.relay_prepare_case(); self.mock.pkm_pwm(2,1,700,1250)
        self.refresh_expected()
        with self.assertRaisesRegex(PoKeysError,"PWM channels need reviewed"):
            self.transport.prepare(self.expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_prepare_rejects_new_digital_category_with_unreviewed_outputs(self):
        self.relay_prepare_case()
        self.expected=replace(self.expected,enable_pe_output=-1,enable_pin=5)
        with self.assertRaisesRegex(PoKeysError,"digital outputs need reviewed"):
            self.transport.prepare(self.expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_prepare_gpio_preserves_unrelated_safe_bits(self):
        self.relay_prepare_case()
        self.mock.pkm_failsafe_bits(1); self.mock.pkm_safe_io(0,0xFF)
        self.refresh_expected()
        self.expected=replace(self.expected,enable_pe_output=-1,enable_pin=5,direction_pin=6)
        result=self.transport.prepare(self.expected)
        self.assertEqual(result["failsafe_io"][0],0xEF)  # pin5 off; pin6 CW high; other six bits preserved
        self.assertEqual(result["failsafe_peripherals"],13)
        self.assertEqual(result["pe_oc_outputs"],0xA4)
        self.assertEqual(self.events()[0],7)

    def test_prepare_never_disables_an_existing_watchdog(self):
        self.relay_prepare_case(); self.mock.pkm_failsafe(2); self.mock.pkm_failsafe_bits(12)
        self.refresh_expected()
        self.transport.prepare(self.expected)
        self.assertNotIn(5,self.events())
        self.assertEqual(self.events().count(6),1)

    def test_prepare_partial_failure_leaves_off_and_latches_fault(self):
        self.relay_prepare_case(); self.mock.pkm_fail_event(6)
        with self.assertRaisesRegex(PoKeysError,"Failsafe settings"):
            self.transport.prepare(self.expected)
        result=self.transport.configuration()
        self.assertEqual(result["failsafe_ticks"],3)  # Applied write with missing ACK: no unsafe rollback.
        self.assertEqual(result["pwm_duty"][5],0)
        self.assertEqual(self.mock.pkm_oc(),0xA0)
        self.assertNotIn(9,self.events())
        self.assertEqual(self.transport.status()["faulted"],1)
        with self.assertRaises(PoKeysError): self.transport.prepare(self.expected)

    def test_prepare_pwm_failure_stops_before_enabling_watchdog(self):
        self.relay_prepare_case(); self.mock.pkm_fail_event(4)
        with self.assertRaisesRegex(PoKeysError,"PWM configuration"):
            self.transport.prepare(self.expected)
        self.assertNotIn(5,self.events()); self.assertNotIn(6,self.events())
        self.assertEqual(self.mock.pkm_oc(),0xA0)
        self.assertEqual(self.transport.configuration()["pwm_duty"][5],0)
        self.assertEqual(self.transport.status()["faulted"],1)

    def test_dedicated_mapping_rejects_ambiguous_gpio_before_any_write(self):
        self.relay_prepare_case()
        with self.assertRaisesRegex(PoKeysError,"exclusive run mapping"):
            self.transport.prepare(replace(self.expected,enable_pin=5))
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_dedicated_arm_stays_blocked_without_physical_fail_off_evidence(self):
        self.relay_prepare_case(); result=self.transport.prepare(self.expected)
        self.expected=replace(self.expected,fingerprint=result["fingerprint"],
            physical_estop_verified=True,direction_and_scale_verified=True,spindle_verified=True)
        with self.assertRaisesRegex(PoKeysError,"watchdog fail-off"):
            self.transport.verify(self.expected)
        self.assertEqual(self.mock.pkm_max_enable_mask(),0)

    def test_dedicated_spindle_preserves_other_bits_and_stop_clears_run(self):
        self.relay_prepare_case(); result=self.transport.prepare(self.expected)
        self.expected=replace(self.expected,fingerprint=result["fingerprint"],
            physical_estop_verified=True,direction_and_scale_verified=True,
            spindle_verified=True,pe_output_failsafe_verified=True)
        self.arm(); self.transport.spindle(9000,1)
        self.assertEqual((self.mock.pkm_relay(),self.mock.pkm_oc()),(0x5A,0xA4))
        self.transport.disarm()
        self.assertEqual((self.mock.pkm_relay(),self.mock.pkm_oc()),(0x5A,0xA0))
        self.assertEqual(self.transport.configuration()["pwm_duty"][5],0)
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)

    def test_prepare_reset_no_input_watchdog_emergency_only_after_off(self):
        self.relay_prepare_case(); self.mock.pkm_failsafe(3); self.mock.pkm_failsafe_bits(12)
        self.mock.pkm_state(101); self.mock.pkm_position(1234); self.refresh_expected()
        self.transport.prepare(self.expected)
        self.assertEqual(self.events()[:3],[1,2,3])
        status=self.transport.status()
        self.assertEqual((status["engine_state"],status["positions"][0]),(0,1234))
        self.assertEqual(self.mock.pkm_max_enable_mask(),0)

    def test_prepare_reset_blocks_assigned_estop_or_active_error(self):
        self.relay_prepare_case(); self.mock.pkm_failsafe(3); self.mock.pkm_failsafe_bits(12)
        self.mock.pkm_state(101); self.mock.pkm_emergency_pin(52); self.refresh_expected()
        with self.assertRaisesRegex(PoKeysError,"inactive verified E-stop"):
            self.transport.prepare(self.expected)
        self.mock.pkm_emergency_pin(0); self.mock.pkm_error_input(1); self.refresh_expected()
        self.expected=replace(self.expected,driver_error_mask=1)
        with self.assertRaisesRegex(PoKeysError,"no active faults"):
            self.transport.prepare(self.expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_prepare_reset_reads_default_estop_without_changing_its_mapping(self):
        self.relay_prepare_case(); self.mock.pkm_failsafe(3); self.mock.pkm_failsafe_bits(12)
        self.mock.pkm_state(101); self.mock.pkm_emergency_pin(1)
        self.mock.pkm_emergency_polarity(1); self.mock.pkm_gpio(52,2,1)
        self.refresh_expected()
        result=self.transport.prepare(self.expected)
        self.assertEqual((result['emergency_pin'],result['emergency_polarity']),(1,1))
        self.assertEqual(self.transport.status()['engine_state'],0)
        self.assertEqual(self.mock.pkm_max_enable_mask(),0)
        self.assertNotIn(9,self.events())

    def test_default_estop_active_or_ambiguous_blocks_reset_before_writes(self):
        for polarity,level,mode in [(1,0,2),(0,1,2),(1,1,130),(1,1,4)]:
            with self.subTest(polarity=polarity,level=level,mode=mode):
                self.relay_prepare_case(); self.mock.pkm_failsafe(3); self.mock.pkm_failsafe_bits(12)
                self.mock.pkm_state(101); self.mock.pkm_emergency_pin(1)
                self.mock.pkm_emergency_polarity(polarity); self.mock.pkm_gpio(52,mode,level)
                self.refresh_expected()
                with self.assertRaisesRegex(PoKeysError,'inactive verified E-stop'):
                    self.transport.prepare(self.expected)
                self.assertEqual(self.mock.pkm_writes(),0)

    def test_prepare_rejects_stop_power_before_any_write(self):
        self.relay_prepare_case(); self.mock.pkm_stop_power(0x10); self.refresh_expected()
        with self.assertRaisesRegex(PoKeysError,"power or charge pump"):
            self.transport.prepare(self.expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_prepare_reset_counter_change_is_fault(self):
        self.relay_prepare_case(); self.mock.pkm_counter_on_stop(1)
        with self.assertRaisesRegex(PoKeysError,"unchanged counters"):
            self.transport.prepare(self.expected)
        self.assertEqual(self.transport.status()["faulted"],1)
        self.assertNotIn(9,self.events())

    def prepared_enable_case(self):
        """Already reviewed eight-slot fixture with the real default-input map."""
        self.relay_prepare_case()
        self.mock.pkm_emergency_pin(1)
        self.mock.pkm_emergency_polarity(1)
        self.mock.pkm_gpio(52,2,1)
        self.mock.pkm_position(8517)
        self.mock.pkm_extra_position(456)
        self.refresh_expected()
        prepared=self.transport.prepare(self.expected)
        self.expected=replace(self.expected,fingerprint=prepared['fingerprint'])
        motion_only=replace(self.expected,physical_estop_verified=True,direction_and_scale_verified=True,
            pwm_channel=-1,pwm_pin_number=0,enable_pe_output=-1,enable_pin=0,direction_pin=0,
            spindle_verified=False,pe_output_failsafe_verified=False)
        return prepared,motion_only

    def test_disabled_status_traffic_services_watchdog_but_never_resets_expiry(self):
        _,motion_only=self.prepared_enable_case()
        self.mock.pkm_buffered_mode(128)  # Enable the fixture's hardware clock.
        writes=self.mock.pkm_writes()
        for _ in range(9):
            time.sleep(.04)
            self.assertEqual(self.transport.status()['engine_state'],0)
        time.sleep(.33)  # A communication gap exceeds the configured 300 ms.
        for _ in range(2):
            status=self.transport.status()
            self.assertEqual((status['engine_state'],status['armed'],status['faulted']),(101,0,0))
        with self.assertRaisesRegex(PoKeysError,'explicit outputs-OFF Prepare/reset') as caught:
            self.transport.verify(motion_only)
        self.assertIn('engine_state=101',str(caught.exception))
        self.assertIn('driver_faults=0x00',str(caught.exception))
        self.assertNotIn('watchdog',str(caught.exception))  # Firmware has no cause code.
        self.assertEqual(self.mock.pkm_writes(),writes)
        self.assertEqual(self.transport.status()['engine_state'],101)

    def test_explicit_enable_preparation_is_idempotent_then_motion_only_arm(self):
        prepared,motion_only=self.prepared_enable_case()
        counts=self.transport.status()['positions']
        original_axis_config=prepared['axis_config']
        self.mock.pkm_state(101)
        first=self.mock.pkm_event_count()
        repeated=self.transport.prepare(self.expected)
        self.assertEqual(repeated,prepared)
        self.assertEqual(repeated['fingerprint'],motion_only.fingerprint)
        status=self.transport.status()
        self.assertEqual(status['positions'],counts)
        self.assertEqual((status['armed'],status['verified'],status['engine_state']),(0,0,0))
        self.assertEqual(self.events()[first:first+3],[1,2,3])  # OFF before reset.
        self.assertNotIn(9,self.events()[first:])
        self.assertEqual(self.mock.pkm_axis_writes(),0)
        self.assertFalse(motion_only.spindle_verified)
        writes=self.mock.pkm_writes()
        self.transport.verify(motion_only)
        self.assertEqual(self.mock.pkm_writes(),writes)
        self.transport.arm()
        status=self.transport.status()
        self.assertEqual((status['engine_state'],status['axis_enabled_mask']),(3,7))
        self.assertEqual(status['positions'],counts)
        self.assertEqual((self.mock.pkm_pwm_value(5),self.mock.pkm_oc()&4),(0,0))
        self.assertEqual(self.mock.pkm_submits(),0)
        with self.assertRaises(PoKeysError): self.transport.spindle(9000,1)
        self.transport.disarm()
        self.assertEqual(self.transport.configuration()['axis_config'],original_axis_config)

    def test_enable_preparation_active_estop_blocks_before_any_output_write(self):
        _,motion_only=self.prepared_enable_case()
        self.mock.pkm_state(101)
        self.mock.pkm_gpio(52,2,0)  # Active under the reviewed inverted default map.
        writes=self.mock.pkm_writes()
        with self.assertRaisesRegex(PoKeysError,'inactive verified E-stop'):
            self.transport.prepare(self.expected)
        with self.assertRaisesRegex(PoKeysError,'engine_state=101'):
            self.transport.verify(motion_only)
        with self.assertRaises(PoKeysError): self.transport.arm()
        self.assertEqual(self.mock.pkm_writes(),writes)
        self.assertEqual(self.mock.pkm_submits(),0)
        self.assertEqual(self.mock.pkm_max_enable_mask(),0)

    def test_verification_diagnostic_reports_actual_fault_bits_without_writes(self):
        self.eight_slots()
        self.mock.pkm_axis_state(7,20)
        self.mock.pkm_soft_limit(2)
        self.mock.pkm_error_input(1)
        self.mock.pkm_misc_input(128)
        expected=replace(self.expected,driver_error_mask=1,misc_error_mask=128)
        with self.assertRaises(PoKeysError) as caught: self.transport.verify(expected)
        for field in ('engine_state=0','axis_faults=0x80','soft_limits=0x02',
                      'driver_faults=0x01','misc_faults=0x80','driver_raw=0x01','misc_raw=0x80'):
            self.assertIn(field,str(caught.exception))
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_raw_inputs_visible_and_zero_reviewed_mapping_does_not_invent_faults(self):
        self.mock.pkm_misc_input(255)
        state=self.transport.status()
        self.assertEqual((state["errors"],state["driver_errors_raw"],state["misc_inputs_raw"]),(255,255,255))
        self.assertEqual(state["fault_inputs_reviewed"],0)
        self.arm()
        state=self.transport.status()
        self.assertEqual((state["driver_faults"],state["misc_faults"],state["fault_inputs_reviewed"]),(0,0,1))
        self.assertEqual(state["engine_state"],3)

    def test_unreviewed_raw_input_mapping_blocks_prepare_and_verify(self):
        expected=replace(self.expected,fault_inputs_reviewed=False)
        for operation in (self.transport.prepare,self.transport.verify):
            with self.subTest(operation=operation), self.assertRaisesRegex(PoKeysError,"explicitly reviewed"):
                operation(expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_native_rejects_masks_outside_reviewed_controlled_inputs(self):
        for values in ({"driver_error_mask":8}, {"driver_error_active_low_mask":1},
                       {"misc_error_mask":1}, {"misc_error_active_low_mask":128}):
            for operation in (self.transport.prepare,self.transport.verify):
                with self.subTest(values=values), self.assertRaisesRegex(PoKeysError,"explicitly reviewed"):
                    operation(replace(self.expected,**values))
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_configured_active_high_driver_input_blocks_prepare_and_verify(self):
        expected=replace(self.expected,driver_error_mask=1)
        self.mock.pkm_error_input(1)
        for operation in (self.transport.prepare,self.transport.verify):
            with self.subTest(operation=operation), self.assertRaises(PoKeysError): operation(expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_configured_active_low_driver_input_blocks_prepare_and_verify(self):
        expected=replace(self.expected,driver_error_mask=7,driver_error_active_low_mask=7)
        self.transport.verify(expected)  # All raw high is inactive only under this reviewed polarity.
        self.mock.pkm_error_input(254)
        for operation in (self.transport.prepare,self.transport.verify):
            with self.subTest(operation=operation), self.assertRaises(PoKeysError): operation(expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_configured_active_high_driver_fault_stops_armed_controller(self):
        self.mock.pkm_error_input(0)
        self.expected=replace(self.expected,driver_error_mask=1)
        self.arm(); self.mock.pkm_error_input(1)
        with self.assertRaisesRegex(PoKeysError,"reported a fault"):
            self.transport.status()
        state=self.transport.status()
        self.assertEqual((state["armed"],state["faulted"],state["driver_faults"]),(0,1,1))

    def test_configured_active_low_driver_fault_stops_armed_controller(self):
        self.expected=replace(self.expected,driver_error_mask=1,driver_error_active_low_mask=1)
        self.arm(); self.mock.pkm_error_input(254)
        with self.assertRaisesRegex(PoKeysError,"reported a fault"):
            self.transport.status()
        state=self.transport.status()
        self.assertEqual((state["armed"],state["faulted"],state["driver_faults"]),(0,1,1))

    def test_configured_spindle_error_polarity_blocks_prepare(self):
        for raw,low_mask in ((128,0),(0,128)):
            self.mock.pkm_misc_input(raw)
            expected=replace(self.expected,misc_error_mask=128,misc_error_active_low_mask=low_mask)
            with self.subTest(raw=raw), self.assertRaises(PoKeysError): self.transport.prepare(expected)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_configured_spindle_error_stops_armed_controller(self):
        self.expected=replace(self.expected,misc_error_mask=128)
        self.arm(); self.mock.pkm_misc_input(128)
        with self.assertRaises(PoKeysError): self.transport.status()
        state=self.transport.status()
        self.assertEqual((state["armed"],state["faulted"],state["misc_faults"]),(0,1,128))

    def test_zero_raw_input_masks_never_mask_engine_axis_or_soft_limit_faults(self):
        self.eight_slots()
        self.mock.pkm_axis_state(7,20)  # Even an unused axis's firmware fault remains a fault.
        with self.assertRaises(PoKeysError): self.transport.prepare(self.expected)
        self.mock.pkm_axis_state(7,0); self.mock.pkm_soft_limit(1)
        with self.assertRaises(PoKeysError): self.transport.verify(self.expected)
        self.mock.pkm_soft_limit(0); self.mock.pkm_state(100)
        with self.assertRaises(PoKeysError): self.transport.prepare(self.expected)
        self.assertEqual(self.mock.pkm_writes(),0)
        self.mock.pkm_state(0); self.arm(); self.mock.pkm_state(100)
        with self.assertRaises(PoKeysError): self.transport.status()
        self.assertEqual(self.transport.status()["faulted"],1)

    def first_jog_case(self):
        self.relay_prepare_case()
        snapshot=self.transport.prepare(self.expected)
        self.expected=replace(self.expected,fingerprint=snapshot["fingerprint"],physical_estop_verified=True)
        self.mock.pkm_reset()

    def jog_frames(self, pulses=16, axis=0, sign=1, spacing=10):
        rows=[[0]*8 for _ in range(max(1,pulses*spacing))]
        for i in range(pulses): rows[i*spacing][axis]=sign
        return rows

    def finish_first_jog(self):
        while not self.transport.first_jog_step(): time.sleep(.001)
        return self.transport.status()

    def test_first_jog_runs_bounded_xyz_without_forging_verification(self):
        self.first_jog_case(); self.mock.pkm_extra_position(456)
        self.assertFalse(self.expected.direction_and_scale_verified)
        self.assertFalse(self.expected.spindle_verified)
        self.assertFalse(self.expected.pe_output_failsafe_verified)
        self.transport.first_jog_start(self.expected,self.jog_frames(axis=1,sign=-1),1,True)
        self.assertEqual(self.transport.status()["verified"],0)
        result=self.finish_first_jog()
        self.assertEqual(result["positions"],[0,-16,0,0,0,0,0,456])
        self.assertEqual((result["armed"],result["engine_state"],result["first_jog_used"]),(0,0,1))
        self.assertEqual(result["first_jog_active"],0)
        self.assertEqual(self.mock.pkm_oc(),0xA0)
        self.assertEqual(self.transport.configuration()["pwm_duty"],[0]*6)
        self.assertEqual(self.mock.pkm_max_enable_mask(),7)
        self.assertEqual([self.mock.pkm_hardware_config(i) for i in range(8)],[1,3,3,1,1,1,1,1])
        with self.assertRaises(PoKeysError): self.transport.arm()
        with self.assertRaises(PoKeysError): self.transport.verify(self.expected)
        with self.assertRaisesRegex(PoKeysError,"one attempt"):
            self.transport.first_jog_start(self.expected,self.jog_frames(),0,True)

    def test_first_jog_rejects_complete_invalid_plan_before_any_output(self):
        self.first_jog_case()
        cases=[self.jog_frames(17),self.jog_frames(2,spacing=9),[[2,0,0,0,0,0,0,0]],
               [[0]*8 for _ in range(2001)],[[0]*8]]
        different_axis=self.jog_frames(); different_axis[-1][2]=1; cases.append(different_axis)
        unused_axis=self.jog_frames(); unused_axis[-1][7]=1; cases.append(unused_axis)
        reversal=self.jog_frames(2); reversal[10][0]=-1; cases.append(reversal)
        for frames in cases:
            with self.subTest(frames=len(frames)), self.assertRaises(PoKeysError):
                self.transport.first_jog_start(self.expected,frames,0,True)
        self.assertEqual(self.mock.pkm_writes(),0)
        self.assertEqual(self.mock.pkm_submits(),0)

    def test_first_jog_requires_independent_estop_and_saved_setup_review(self):
        self.first_jog_case()
        for expected,review in ((replace(self.expected,physical_estop_verified=False),True),
                                (self.expected,False),
                                (replace(self.expected,fault_inputs_reviewed=False),True)):
            with self.subTest(review=review), self.assertRaises(PoKeysError):
                self.transport.first_jog_start(expected,self.jog_frames(),0,review)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_keeps_normal_arm_commissioning_gate(self):
        self.first_jog_case()
        with self.assertRaisesRegex(PoKeysError,"not been commissioned"):
            self.transport.verify(self.expected)
        with self.assertRaises(PoKeysError): self.transport.arm()
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_spindle_command_is_rejected_and_stops(self):
        self.first_jog_case()
        self.transport.first_jog_start(self.expected,self.jog_frames(),0,True)
        with self.assertRaisesRegex(PoKeysError,"Spindle commands are prohibited"):
            self.transport.spindle(9000,1)
        self.assertEqual(self.transport.status()["armed"],0)
        self.assertEqual(self.mock.pkm_oc(),0xA0)
        self.assertEqual(self.mock.pkm_submits(),0)

    def test_first_jog_cannot_inject_generic_frames(self):
        self.first_jog_case()
        self.transport.first_jog_start(self.expected,self.jog_frames(),0,True)
        with self.assertRaisesRegex(PoKeysError,"Generic motion submission"):
            self.transport.submit([(125,0,0,0,0,0,0,0)],8)
        self.assertEqual(self.mock.pkm_submits(),0)
        self.assertEqual(self.transport.status()["armed"],0)

    def test_first_jog_cannot_bypass_final_stop_with_generic_drain(self):
        self.first_jog_case()
        self.transport.first_jog_start(self.expected,self.jog_frames(),0,True)
        with self.assertRaisesRegex(PoKeysError,"Generic drain"):
            self.transport.finish_motion_step()
        self.assertEqual(self.transport.status()["armed"],0)

    def test_first_jog_respects_enabled_controller_soft_limits(self):
        self.first_jog_case(); self.mock.pkm_axisconfig(1|32); self.mock.pkm_soft_range(0,-100,5)
        self.refresh_expected()
        with self.assertRaisesRegex(PoKeysError,"controller soft limits"):
            self.transport.first_jog_start(self.expected,self.jog_frames(),0,True)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_short_final_slot_is_not_an_underrun(self):
        self.first_jog_case(); self.mock.pkm_submit_delay(20)
        self.transport.first_jog_start(self.expected,[[1,0,0,0,0,0,0,0]],0,True,pulse_limit=1)
        result=self.finish_first_jog()
        self.assertEqual(result["positions"][0],1)
        self.assertEqual(result["faulted"],0)

    def test_first_jog_missing_ack_faults_without_replay(self):
        self.first_jog_case()
        self.transport.first_jog_start(self.expected,self.jog_frames(),0,True)
        self.mock.pkm_fail_submit(1)
        with self.assertRaisesRegex(PoKeysError,"no frames may be replayed"):
            self.transport.first_jog_step()
        self.assertEqual(self.mock.pkm_submits(),1)
        self.assertEqual(self.transport.status()["armed"],0)
        self.assertEqual(self.mock.pkm_oc(),0xA0)

    def test_first_jog_fault_before_start_prohibits_output(self):
        self.first_jog_case(); self.mock.pkm_axis_state(0,20)
        with self.assertRaises(PoKeysError):
            self.transport.first_jog_start(self.expected,self.jog_frames(),0,True)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_python_returns_stopped_and_drops_approvals(self):
        self.first_jog_case()
        backend=PoKeysBackend(self.transport); backend.connected=True
        result=backend.first_jog(self.expected,self.jog_frames(),axis=0,saved_setup_reviewed=True)
        self.assertEqual((result["engine_state"],result["positions"][0]),(0,16))
        self.assertFalse(backend.armed); self.assertIsNone(backend.commissioning)
        self.assertFalse(self.expected.direction_and_scale_verified)

    def test_first_jog_python_stop_can_interrupt_final_drain(self):
        self.first_jog_case()
        backend=PoKeysBackend(self.transport); backend.connected=True
        stop=threading.Event(); errors=[]
        original=self.transport.first_jog_step
        def stop_after_submission():
            result=original()
            if self.mock.pkm_submits(): stop.set()
            return result
        self.transport.first_jog_step=stop_after_submission
        with self.assertRaises(PoKeysError):
            backend.first_jog(self.expected,[[1,0,0,0,0,0,0,0]],axis=0,
                              saved_setup_reviewed=True,stop_event=stop,pulse_limit=1)
        self.assertFalse(backend.armed); self.assertIsNone(backend.commissioning)
        self.assertEqual(self.transport.status()["engine_state"],0)
        self.assertEqual(self.mock.pkm_oc(),0xA0)

    def test_first_jog_explicit_3200_pulse_budget_completes_with_spindle_off(self):
        self.first_jog_case(); self.mock.pkm_extra_position(456)
        frames=self.jog_frames(3200,spacing=13)  # 41.6 seconds of planned slots.
        backend=PoKeysBackend(self.transport); backend.connected=True
        result=backend.first_jog(self.expected,frames,axis=0,saved_setup_reviewed=True,
                                 pulse_limit=3200,frame_limit=60000)
        self.assertEqual(result["positions"],[3200,0,0,0,0,0,0,456])
        self.assertEqual((result["armed"],result["engine_state"],result["first_jog_used"]),(0,0,1))
        self.assertEqual(self.mock.pkm_oc(),0xA0)
        self.assertEqual(self.transport.configuration()["pwm_duty"],[0]*6)
        self.assertFalse(backend.armed); self.assertIsNone(backend.commissioning)
        self.assertFalse(self.expected.direction_and_scale_verified)
        self.assertFalse(self.expected.spindle_verified)
        self.assertFalse(self.expected.pe_output_failsafe_verified)
        with self.assertRaises(PoKeysError): self.transport.arm()

    def test_first_jog_declared_budget_must_match_exact_pulse_count(self):
        self.first_jog_case()
        for frames,budget in ((self.jog_frames(17),16),(self.jog_frames(15),16),
                              (self.jog_frames(3201),3200),(self.jog_frames(3199),3200)):
            with self.subTest(pulses=budget), self.assertRaises(PoKeysError):
                self.transport.first_jog_start(self.expected,frames,0,True,
                                                pulse_limit=budget,frame_limit=60000)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_invalid_or_implicit_larger_limits_are_rejected(self):
        self.first_jog_case(); frames=self.jog_frames()
        for pulses,duration in ((0,2000),(-1,2000),(3201,60000),(16,0),(16,-1),
                                (16,60001),(True,2000),(16,False),(16.0,2000),(16,2000.0)):
            with self.subTest(pulses=pulses,duration=duration), self.assertRaises(PoKeysError):
                self.transport.first_jog_start(self.expected,frames,0,True,
                                                pulse_limit=pulses,frame_limit=duration)
        with self.assertRaises(PoKeysError):
            self.transport.first_jog_start(self.expected,self.jog_frames(3200),0,True)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_native_rejects_limit_bypass_before_writes(self):
        self.first_jog_case()
        value=self.transport._expectation(self.expected)
        frames=self.jog_frames()
        counts=(C.c_int32*(len(frames)*8))(*(v for row in frames for v in row))
        for pulses,duration in ((0,2000),(3201,60000),(16,0),(16,60001),(16,159)):
            with self.subTest(pulses=pulses,duration=duration):
                code=self.transport._dll.pkc_first_jog_start(self.transport._ctx,C.byref(value),
                    C.sizeof(value),counts,len(frames),8,0,1,pulses,duration,10)
                self.assertLess(code,0)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_long_plan_deadline_and_stop_remain_bounded(self):
        self.first_jog_case()
        self.transport.first_jog_start(self.expected,self.jog_frames(3200,spacing=13),0,True,
                                        pulse_limit=3200,frame_limit=60000)
        time.sleep(.55)  # Actual plan duration, not a fixed short-jog deadline.
        self.assertEqual(self.transport.status()["first_jog_active"],1)
        self.transport.disarm()
        result=self.transport.status()
        self.assertEqual((result["engine_state"],result["armed"],result["first_jog_used"]),(0,0,1))
        self.assertEqual(result["positions"],[0]*8)
        with self.assertRaises(PoKeysError): self.transport.first_jog_step()

    def test_first_jog_python_stop_interrupts_long_selected_plan(self):
        self.first_jog_case()
        backend=PoKeysBackend(self.transport); backend.connected=True
        stop=threading.Event()
        original=self.transport.first_jog_step
        def stop_after_first_packet():
            result=original()
            stop.set()
            return result
        self.transport.first_jog_step=stop_after_first_packet
        with self.assertRaises(PoKeysError):
            backend.first_jog(self.expected,self.jog_frames(3200,spacing=13),axis=0,
                saved_setup_reviewed=True,stop_event=stop,pulse_limit=3200,frame_limit=60000)
        result=self.transport.status()
        self.assertEqual((result["armed"],result["engine_state"],result["first_jog_used"]),(0,0,1))
        self.assertLess(result["positions"][0],3200)
        self.assertEqual(self.mock.pkm_submits(),1)
        self.assertEqual(self.mock.pkm_oc(),0xA0)
        self.assertIsNone(backend.commissioning)

    def test_first_jog_default_spacing_still_rejects_fast_plan(self):
        self.first_jog_case()
        with self.assertRaisesRegex(PoKeysError,"declared pulse spacing"):
            self.transport.first_jog_start(self.expected,self.jog_frames(spacing=1),0,True)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_explicit_one_ms_spacing_completes_without_polarity_change(self):
        self.first_jog_case()
        original=self.transport.configuration()["axis_config"]
        backend=PoKeysBackend(self.transport); backend.connected=True
        result=backend.first_jog(self.expected,self.jog_frames(3200,axis=1,spacing=1),
            axis=1,saved_setup_reviewed=True,pulse_limit=3200,frame_limit=60000,min_pulse_spacing=1)
        self.assertEqual(result["positions"],[0,3200,0,0,0,0,0,0])
        self.assertEqual((result["armed"],result["engine_state"]),(0,0))
        self.assertEqual(self.transport.configuration()["axis_config"],original)
        self.assertEqual(self.mock.pkm_oc(),0xA0)
        self.assertEqual(self.transport.configuration()["pwm_duty"],[0]*6)
        self.assertFalse(self.expected.direction_and_scale_verified)

    def test_first_jog_invalid_spacing_rejected_in_python_and_native(self):
        self.first_jog_case(); frames=self.jog_frames()
        for spacing in (0,2,9,11,-1,True,1.0):
            with self.subTest(spacing=spacing), self.assertRaises(PoKeysError):
                self.transport.first_jog_start(self.expected,frames,0,True,min_pulse_spacing=spacing)
        value=self.transport._expectation(self.expected)
        counts=(C.c_int32*(len(frames)*8))(*(v for row in frames for v in row))
        for spacing in (0,2,9,11):
            code=self.transport._dll.pkc_first_jog_start(self.transport._ctx,C.byref(value),
                C.sizeof(value),counts,len(frames),8,0,1,16,2000,spacing)
            self.assertLess(code,0)
        self.assertEqual(self.mock.pkm_writes(),0)

    def test_first_jog_fast_mode_never_accepts_two_pulses_in_one_slot(self):
        self.first_jog_case()
        with self.assertRaisesRegex(PoKeysError,"one pulse per slot"):
            self.transport.first_jog_start(self.expected,[[2,0,0,0,0,0,0,0]],0,True,
                                            pulse_limit=2,min_pulse_spacing=1)
        self.assertEqual(self.mock.pkm_writes(),0)


if __name__ == "__main__":
    unittest.main()
