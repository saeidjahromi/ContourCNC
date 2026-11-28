"""Regression cases from the offline 0.3 adapter/session review."""
from dataclasses import replace
from pathlib import Path
import ctypes as C
import threading
import unittest

from contourcnc.pokeys import (Commissioning, CtypesTransport, MotionStopped,
                              PoKeysBackend, PoKeysError, ProbeMapping)
from test_pokeys import MockTransport


class BlockingTransport(MockTransport):
    def __init__(self, block):
        super().__init__()
        self.block = block
        self.entered = threading.Event()
        self.release = threading.Event()

    def verify(self, expected):
        super().verify(expected)
        if self.block == "verify":
            self.entered.set()
            if not self.release.wait(2):
                raise RuntimeError("Test verification timed out")

    def arm(self):
        super().arm()
        if self.block == "arm":
            self.entered.set()
            if not self.release.wait(2):
                raise RuntimeError("Test arming timed out")


class PendingTransport(MockTransport):
    """Keep each asynchronous operation pending until the test issues Stop."""
    def finish_motion_step(self):
        self.calls.append(("finish_step",))
        return False

    def hold_start(self, positions):
        self.calls.append(("hold_start",tuple(positions)))

    def hold_step(self):
        self.calls.append(("hold_step",))
        return False

    def probe_start(self, mapping, frames, axes, max_pulses):
        self.calls.append(("probe_start",))

    def probe_step(self):
        self.calls.append(("probe_step",))
        return None

    def first_jog_start(self, *args):
        self.calls.append(("first_jog_start",))
        self.armed, self.state = True, 3

    def first_jog_step(self):
        self.calls.append(("first_jog_step",))
        return False


class PausingWait:
    """Pause a worker at its public cancellation-event wait, outside I/O."""
    def __init__(self):
        self.entered, self.release = threading.Event(), threading.Event()

    def is_set(self):
        return False

    def wait(self, timeout):
        self.entered.set()
        if not self.release.wait(2):
            raise RuntimeError("Test worker did not leave its wait")
        return False


class SessionStopTests(unittest.TestCase):
    def setUp(self):
        self.expected = Commissioning(12345,42,physical_estop_verified=True,
            direction_and_scale_verified=True,fault_inputs_reviewed=True)

    def backend(self, transport=None):
        backend = PoKeysBackend(transport or MockTransport())
        backend.connect_usb(12345)
        return backend

    def arm(self, backend):
        backend.verify_configuration(self.expected)
        backend.arm()

    def test_stop_revokes_verified_but_unarmed_approval(self):
        backend = self.backend()
        backend.verify_configuration(self.expected)
        backend.stop()
        with self.assertRaises(PoKeysError):
            backend.arm()
        self.assertIsNone(backend.commissioning)

    def test_stop_requires_fresh_verification_before_rearm(self):
        backend = self.backend()
        self.arm(backend)
        backend.stop()
        with self.assertRaises(PoKeysError):
            backend.arm()
        self.arm(backend)
        self.assertTrue(backend.armed)

    def test_stop_requested_during_arm_cancels_completion(self):
        self._stop_during("arm")

    def test_stop_requested_during_verification_cancels_completion(self):
        self._stop_during("verify")

    def _stop_during(self, operation):
        transport = BlockingTransport(operation)
        backend = self.backend(transport)
        if operation == "arm":
            backend.verify_configuration(self.expected)
        errors = []
        finished = []
        def work():
            try:
                if operation == "verify": backend.verify_configuration(self.expected)
                else: backend.arm()
                finished.append(True)
            except Exception as exc:
                errors.append(exc)
        worker = threading.Thread(target=work)
        worker.start()
        self.assertTrue(transport.entered.wait(1))
        stop_requested = threading.Event()
        def stop():
            stop_requested.set()
            backend.stop()
        stopper = threading.Thread(target=stop)
        stopper.start()
        self.assertTrue(stop_requested.wait(1))
        # The Stop call is blocked by the current operation's backend lock.
        # Its cancellation request must still be visible to that operation.
        transport.release.set()
        worker.join(2); stopper.join(2)
        self.assertFalse(worker.is_alive() or stopper.is_alive())
        self.assertFalse(finished, "A late arm/verification completion escaped the Stop request")
        self.assertTrue(errors and isinstance(errors[0],MotionStopped))
        self.assertFalse(backend.armed)
        self.assertIsNone(backend.commissioning)

    def test_old_stream_cannot_resume_after_stop_and_rearm(self):
        self._stale_stream(False)

    def test_old_callback_failure_cannot_disarm_a_new_session(self):
        self._stale_stream(True)

    def test_session_commands_and_cleanup_reject_an_obsolete_generation_without_io(self):
        backend = self.backend()
        self.arm(backend)
        previous = backend.session_generation
        backend.stop()
        self.arm(backend)
        current = backend.session_generation
        self.assertNotEqual(current,previous)
        calls = len(backend.transport.calls)
        commands = (
            lambda: backend.submit_frames([(1,0,0)],session_generation=previous),
            lambda: backend.finish_motion(session_generation=previous),
            lambda: backend.hold_at_rest([0,0,0],session_generation=previous),
            lambda: backend.resume_from_hold(session_generation=previous),
            lambda: backend.spindle(0,session_generation=previous),
            lambda: backend.status(session_generation=previous),
            lambda: backend.probe_input(ProbeMapping(19),session_generation=previous),
            lambda: backend.probe_z(ProbeMapping(19,True,True),[(0,0,-1)],max_pulses=1,
                                    session_generation=previous),
            lambda: backend.verify_configuration(self.expected,session_generation=previous),
            lambda: backend.arm(session_generation=previous),
        )
        for command in commands:
            with self.subTest(command=command), self.assertRaises(MotionStopped):
                command()
        self.assertFalse(backend.disarm_if_current(previous))
        self.assertEqual(len(backend.transport.calls),calls)
        self.assertTrue(backend.armed)
        self.assertEqual(backend.submit_frames([(1,0,0)],session_generation=current),1)
        backend.finish_motion(session_generation=current)
        self.assertTrue(backend.disarm_if_current(current))
        self.assertFalse(backend.armed)
        self.assertIsNone(backend.commissioning)

    def test_arm_returns_the_exact_new_generation_to_its_owner(self):
        backend=self.backend()
        previous=backend.session_generation
        backend.verify_configuration(self.expected,session_generation=previous)
        result=backend.arm(session_generation=previous)
        self.assertEqual(result['session_generation'],previous+1)
        self.assertEqual(result['session_generation'],backend.session_generation)

    def test_stale_drains_probes_and_first_jogs_cannot_touch_replacement_session(self):
        for operation in ("finish", "hold", "probe", "first_jog"):
            with self.subTest(operation=operation):
                transport = PendingTransport()
                backend = self.backend(transport)
                if operation != "first_jog":
                    self.arm(backend)
                wait = PausingWait()
                errors = []
                finished = []
                def work():
                    try:
                        if operation == "finish":
                            backend.finish_motion(wait)
                        elif operation == "hold":
                            backend.hold_at_rest([0,0,0],wait)
                        elif operation == "probe":
                            backend.probe_z(ProbeMapping(19,True,True),[(0,0,-1)],
                                            max_pulses=1,stop_event=wait)
                        else:
                            expected = replace(self.expected,pwm_channel=2,pwm_pin_number=20,
                                               enable_pin=5,spindle_max_rpm=24000)
                            frames = [(1 if i%10==9 else 0,0,0) for i in range(160)]
                            backend.first_jog(expected,frames,axis=0,saved_setup_reviewed=True,
                                              stop_event=wait)
                        finished.append(True)
                    except Exception as exc:
                        errors.append(exc)
                worker = threading.Thread(target=work)
                worker.start()
                try:
                    self.assertTrue(wait.entered.wait(1))
                    backend.stop()
                    backend.disconnect()
                    backend.connect_usb(12345)
                    self.arm(backend)
                    calls = len(transport.calls)
                finally:
                    wait.release.set()
                    worker.join(2)
                self.assertFalse(worker.is_alive())
                self.assertFalse(finished)
                self.assertTrue(errors and isinstance(errors[0],MotionStopped))
                self.assertEqual(len(transport.calls),calls)
                self.assertTrue(backend.armed)
                self.assertIsNotNone(backend.commissioning)

    def _stale_stream(self, callback_error):
        backend = self.backend()
        self.arm(backend)
        entered,release = threading.Event(),threading.Event()
        errors = []
        def progress(cursor,total):
            if cursor == 3:
                entered.set()
                if not release.wait(2): raise RuntimeError("Test callback timed out")
                if callback_error: raise RuntimeError("Old callback failed")
        def work():
            try: backend.stream_frames([(1,0,0)]*6,on_progress=progress)
            except Exception as exc: errors.append(exc)
        worker = threading.Thread(target=work)
        worker.start()
        self.assertTrue(entered.wait(1))
        backend.stop()
        self.arm(backend)
        release.set(); worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertTrue(errors)
        self.assertEqual(sum(c[0]=="submit" for c in backend.transport.calls),1)
        self.assertTrue(backend.armed,"An obsolete worker stopped the newer explicitly armed session")


ROOT = Path(__file__).resolve().parents[1]
MOCK = ROOT / "native/bin/ContourPoKeysMock.dll"


@unittest.skipUnless(MOCK.exists(), "Build the mock DLL first")
class NativeReviewTests(unittest.TestCase):
    def setUp(self):
        self.transport = CtypesTransport(MOCK)
        self.mock = C.CDLL(str(ROOT / "native/bin/PoKeysMock.dll"))
        self.mock.pkm_reset()
        self.transport.connect_ethernet("192.168.1.2",12345)
        self.mock.pkm_axes(8)
        self.expected = Commissioning(12345,self.transport.configuration()["fingerprint"],axes=8,
            physical_estop_verified=True,direction_and_scale_verified=True,fault_inputs_reviewed=True)

    def tearDown(self):
        self.transport.close()

    def arm(self):
        self.transport.verify(self.expected)
        self.transport.arm()

    def test_native_stop_revokes_approval(self):
        self.arm()
        self.transport.disarm()
        with self.assertRaises(PoKeysError):
            self.transport.arm()

    def test_native_read_only_stop_writes_nothing_and_revokes_verification(self):
        self.transport.verify(self.expected)
        writes = self.mock.pkm_writes()
        self.transport.disarm()
        self.assertEqual(self.mock.pkm_writes(),writes)
        with self.assertRaises(PoKeysError):
            self.transport.arm()

    def test_changed_slot_timing_faults_before_another_motion_packet(self):
        self.arm(); self.mock.pkm_slot(20)
        with self.assertRaises(PoKeysError):
            self.transport.submit([(1,0,0,0,0,0,0,0)],8)
        self.assertEqual(self.mock.pkm_submits(),0)

    def test_changed_slot_count_is_rejected_by_status_monitor(self):
        self.arm(); self.mock.pkm_axes(4)
        with self.assertRaises(PoKeysError):
            self.transport.status()
        self.assertFalse(self.transport.diagnostics()["armed"])
