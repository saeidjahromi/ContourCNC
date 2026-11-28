"""The travel-envelope switch does not bypass other execution preflight."""
import pytest

from contourcnc.execution import RunControl, run_live
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from test_execution import hardware_fixture


def test_disabled_travel_envelope_allows_reviewed_motion_beyond_configured_range(monkeypatch, tmp_path):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig(maximum=[.2, 800., 0.], soft_limits_enabled=False)
    job = plan('G1X.5F300\nM30\n', cfg, [0,0,0], [0,0,0])
    backend, mock = hardware_fixture()
    control = RunControl()
    try:
        assert job.limits_checked and job.limit_violations  # Retained preview information.
        mock.pkm_buffered_mode(128)
        run_live(job, cfg, [0,0,0], control, lambda value: None, backend=backend)
        assert control.phase == 'Complete'
        assert backend.status()['positions'] == [100]+[0]*7 and mock.pkm_queued() == 0
    finally:
        backend.close()
        job.path.unlink(missing_ok=True)


def test_enabled_travel_envelope_still_validates_live_frames(monkeypatch, tmp_path):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig(maximum=[.01, 800., 0.])
    job = plan('G1X.5F300\nM30\n', cfg, [0,0,0], [0,0,0], allow_limit_preview=True)
    # Deliberately corrupt only the preview verdict. Live validation must
    # independently reject the original engine's first crossing batch.
    job.limits_checked = True
    job.limit_violations = []
    backend, mock = hardware_fixture()
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError, match='X live soft limit exceeded'):
            run_live(job, cfg, [0,0,0], RunControl(), lambda value: None, backend=backend)
        assert mock.pkm_submits() == 0 and not backend.armed
        assert backend.diagnostics()['stop_confirmed']
    finally:
        backend.close()
        job.path.unlink(missing_ok=True)


def test_disabled_travel_envelope_still_rejects_changed_calibration(monkeypatch, tmp_path):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig(soft_limits_enabled=False)
    job = plan('G1X.5F300\nM30\n', cfg, [0,0,0], [0,0,0])
    backend, mock = hardware_fixture()
    try:
        cfg.steps_per_mm[0] *= 2
        with pytest.raises(ValueError, match='Machine settings changed'):
            run_live(job, cfg, [0,0,0], RunControl(), lambda value: None, backend=backend)
        assert mock.pkm_submits() == 0 and not backend.armed
    finally:
        backend.close()
        job.path.unlink(missing_ok=True)
