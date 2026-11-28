"""Host scheduling regressions using only the explicitly loaded PoKeys mock."""
import threading
import time

import pytest

from contourcnc.execution import JogControl, RunControl, run_live
from contourcnc.keyboard_jog import jog_target
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.pokeys import PoKeysError, PKC_UNDERRUN
from test_execution import hardware_fixture


@pytest.mark.parametrize('continuous', [False, True])
@pytest.mark.parametrize('zero_after_prefix', [False, True])
def test_short_partial_ack_does_not_use_coarse_event_timer(monkeypatch, tmp_path, continuous, zero_after_prefix):
    """A valid eight-slot prefix must not incur a Windows ~16 ms Event wait."""
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig()
    job = (jog_target(cfg, [0,0,0], 0, 1, 300) if continuous else
           plan('G1X.5F300\nM30\n', cfg, [0,0,0], [0,0,0]))
    backend, mock = hardware_fixture()
    control = JogControl() if continuous else RunControl()
    submit = backend.transport.submit
    wait = control.stop.wait
    packets, accepted_rows, coarse_waits, updates = [], [], [], []

    def partial(frames, axes):
        if not packets: mock.pkm_accept(8)
        elif zero_after_prefix and len(packets) == 1: mock.pkm_accept(0)
        try: accepted = submit(frames, axes)
        finally: mock.pkm_accept(-1)
        packets.append((len(frames), accepted))
        accepted_rows.extend(tuple(row[:3]) for row in frames[:accepted])
        return accepted

    def coarse_event_wait(timeout=None):
        if timeout == .001:
            coarse_waits.append(timeout)
            time.sleep(.016)
            return control.stop.is_set()
        return wait(timeout)

    def update(value):
        updates.append(value)
        if continuous:
            control.keep_alive()
            if value.diagnostics.get('accepted_slots', 0) >= 160: control.release()

    monkeypatch.setattr(backend.transport, 'submit', partial)
    monkeypatch.setattr(control.stop, 'wait', coarse_event_wait)
    try:
        mock.pkm_buffered_mode(128)
        run_live(job, cfg, [0,0,0], control, update, backend=backend)
        assert packets[0] == (28, 8) and not coarse_waits
        if zero_after_prefix: assert packets[1] == (28, 0)
        assert control.phase == 'Complete' and backend.armed and not backend.held
        assert mock.pkm_queued() == 0
        positions = backend.status()['positions']
        assert positions[:3] == [sum(row[axis] for row in accepted_rows) for axis in range(3)]
        assert updates[-1].position == tuple(positions[i]/cfg.steps_per_mm[i] for i in range(3))
        if not continuous: assert positions == [100]+[0]*7
    finally:
        backend.close()
        job.path.unlink(missing_ok=True)


def test_streaming_wait_checks_stop_and_caps_each_sleep(monkeypatch):
    from contourcnc import execution
    event = threading.Event()
    sleeps = []
    def sleep(seconds):
        sleeps.append(seconds)
        event.set()
    monkeypatch.setattr(execution.time, 'sleep', sleep)
    assert execution._motion_wait(event, .1)
    assert sleeps == [.005]
    assert execution._motion_wait(event, .001)
    assert sleeps == [.005]  # A pending Stop never sleeps or starts work.


def test_actual_wait_stall_still_aborts_without_replay_and_freezes_diagnostics(monkeypatch, tmp_path):
    from contourcnc import execution
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig()
    job = plan('G1X.5F300\nM30\n', cfg, [0,0,0], [0,0,0])
    backend, mock = hardware_fixture()
    control = RunControl()
    submit = backend.transport.submit
    packets, updates = [], []

    def partial(frames, axes):
        if not packets: mock.pkm_accept(8)
        elif len(packets) == 1: mock.pkm_accept(0)
        try: accepted = submit(frames, axes)
        finally: mock.pkm_accept(-1)
        packets.append(accepted)
        return accepted

    def stalled_wait(event, seconds):
        time.sleep(.016)
        return event.is_set()

    monkeypatch.setattr(backend.transport, 'submit', partial)
    monkeypatch.setattr(execution, '_motion_wait', stalled_wait)
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(PoKeysError, match='Motion buffer may have run dry') as raised:
            run_live(job, cfg, [0,0,0], control, updates.append, backend=backend)
        assert raised.value.code == PKC_UNDERRUN
        assert packets == [8, 0] and mock.pkm_submits() == 2
        assert not backend.armed and backend.diagnostics()['stop_confirmed']
        assert not backend.diagnostics()['motion_ack_uncertain']
        assert mock.pkm_queued() == 0 and not control.resume()
        diagnostic = control.motion_diagnostics
        assert diagnostic['stage'] == 'submit'
        assert diagnostic['accepted_slots'] == 8 and diagnostic['submit_calls'] == 3
        assert diagnostic['pre_submit_horizon_us'] == 0
        assert diagnostic['last_wait_requested_us'] == 1000
        assert diagnostic['max_wait_us'] >= 15000
        assert diagnostic['max_wait_overshoot_us'] >= 14000
        assert diagnostic['native']['accepted_slots'] == 8
        assert updates[-1].diagnostics['host_timing'] == diagnostic
    finally:
        backend.close()
        job.path.unlink(missing_ok=True)


def test_slow_progress_sink_is_identified_before_cleanup(monkeypatch, tmp_path):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig()
    job = plan('G4P.3\nM30\n', cfg, [0,0,0], [0,0,0])
    backend, mock = hardware_fixture()
    control = RunControl()
    stalls = []
    def update(value):
        horizon = value.diagnostics.get('motion_horizon_us', 0)
        if horizon and not stalls:
            stalls.append(mock.pkm_submits())
            time.sleep(horizon/1_000_000+.010)
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError, match='buffer'):
            run_live(job, cfg, [0,0,0], control, update, backend=backend)
        assert stalls and mock.pkm_submits() == stalls[0]
        assert control.motion_diagnostics['max_progress_us'] >= 10000
        assert control.motion_diagnostics['stage'] in ('submit', 'planner_reserve')
        assert not backend.armed and backend.diagnostics()['stop_confirmed']
    finally:
        backend.close()
        job.path.unlink(missing_ok=True)
