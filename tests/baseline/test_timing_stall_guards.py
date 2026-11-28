"""Intentional host stalls retain strict motion deadlines; native C mock only."""
import threading
import time

import pytest

from contourcnc.execution import RunControl, run_live
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.probing import ProbeSettings, touch_off
from test_probing import native_probe_fixture
from test_execution import hardware_fixture


def test_delayed_probe_poll_aborts_without_replay_or_zero_commit(monkeypatch, tmp_path):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    backend, mock, _ = native_probe_fixture()
    original = backend.transport.probe_step
    stalled = []
    values = []
    def step():
        result = original()
        diag = backend.diagnostics()
        if result is None and diag['accepted_slots'] and not stalled:
            stalled.append((mock.pkm_submits(), diag['motion_horizon_us']))
            time.sleep(diag['motion_horizon_us']/1_000_000+.010)
        return result
    monkeypatch.setattr(backend.transport, 'probe_step', step)
    def update(value):
        values.append(value)
        if value.message.startswith('Touch the plate'): mock.pkm_probe_level(0)
        elif value.message.startswith('Release the plate'): mock.pkm_probe_level(1)
    try:
        with pytest.raises(RuntimeError, match='Probe motion buffer may have run dry'):
            touch_off(MachineConfig(steps_per_mm=[160]*3), [0,0,-20], [0,0,0], [0,0,20],
                      ProbeSettings(pin_number=19, plate_thickness=10), threading.Event(), update, backend=backend)
        assert stalled and mock.pkm_submits() == stalled[0][0] == 1
        diag = backend.diagnostics()
        assert not backend.armed and diag['stop_confirmed'] and not diag['motion_ack_uncertain']
        assert diag['reference_invalidated'] and not diag['continuation_valid']
        assert values[-1].phase == 'Aborted' and all(value.phase != 'Complete' for value in values)
        assert mock.pkm_queued() == 0 and mock.pkm_pwm_value(5) == 0 and mock.pkm_oc() & 4 == 0
    finally:
        backend.close()


def test_late_ack_return_below_pull_reserve_aborts_without_replay(monkeypatch, tmp_path):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig()
    job = plan('M5\nG4P.2\nM30\n', cfg, [0,0,0], [0,0,0])
    backend, mock = hardware_fixture()
    original = backend.transport.submit
    stalled = []
    updates = []
    control = RunControl()
    def submit(frames, axes):
        accepted = original(frames, axes)
        diag = backend.diagnostics()
        if diag['accepted_slots'] == 64 and not stalled:
            stalled.append(mock.pkm_submits())
            # The native ACK is valid. Delay its return to the caller until
            # less than the required20ms planning reserve remains.
            time.sleep(max(0, diag['motion_horizon_us']/1_000_000-.015))
        return accepted
    monkeypatch.setattr(backend.transport, 'submit', submit)
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError, match='Insufficient motion buffer time'):
            run_live(job, cfg, [0,0,0], control, updates.append, backend=backend)
        assert stalled and mock.pkm_submits() == stalled[0]
        diag = backend.diagnostics()
        assert diag['accepted_slots'] == 64 and diag['stop_confirmed']
        assert not backend.armed and not diag['motion_ack_uncertain']
        assert diag['reference_invalidated'] and not diag['continuation_valid']
        assert control.phase == 'Fault' and updates[-1].position == (0,0,0)
        assert mock.pkm_queued() == 0 and mock.pkm_pwm_value(5) == 0 and mock.pkm_oc() & 4 == 0
    finally:
        backend.close()
