"""Travel-envelope policy is independent of parser, motor and restart guards."""
import copy
from dataclasses import replace

import pytest

from contourcnc.model import MachineConfig
from contourcnc.jogging import jogging_config
from contourcnc.keyboard_jog import jog_target
from contourcnc.planner import plan, PlanError, config_signature
from contourcnc.restart import restart_point, require_restart_position


@pytest.fixture(autouse=True)
def isolated(tmp_path, monkeypatch):
    monkeypatch.setattr('contourcnc.model.data_directory', lambda: tmp_path)
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)


def test_soft_limit_flag_is_explicit_persistent_and_part_of_plan_signature():
    cfg = MachineConfig()
    signature = config_signature(cfg)
    cfg.soft_limits_enabled = False
    assert config_signature(cfg) != signature
    cfg.save()
    assert MachineConfig.load().soft_limits_enabled is False
    for invalid in (0, 1, None, 'false'):
        cfg.soft_limits_enabled = invalid
        with pytest.raises(ValueError, match='Soft limits'): cfg.validate()


def test_disabled_limits_allow_envelope_crossing_but_keep_disabled_motor_guard():
    cfg = MachineConfig(maximum=[.2, 800., 0.], soft_limits_enabled=False)
    job = plan('G1X.5F300', cfg, [0,0,0], [0,0,0])
    assert job.limits_checked and job.limit_violations and job.end == (.5,0.,0.)
    cfg.enabled_axes[0] = False
    with pytest.raises(PlanError, match='disabled motor'):
        plan('G1X.5F300', cfg, [0,0,0], [0,0,0])


def test_jog_outside_disabled_envelope_remains_finite_and_rate_limited():
    cfg = MachineConfig(soft_limits_enabled=False)
    original = copy.deepcopy(cfg)
    initial = [600., 900., 20.]
    adjusted = jogging_config(cfg, initial, [True]*3)
    job = jog_target(adjusted, initial, 0, 1, 10000.)
    assert cfg == original and job.start == tuple(initial)
    assert job.end[0] == 1166. and job.end[1:] == (900., 20.)
    assert 'F1000.000000' in job.source
    adjusted.enabled_axes[0] = False
    with pytest.raises(PlanError, match='disabled'): jog_target(adjusted, initial, 0, 1, 300.)
    with pytest.raises(PlanError, match='soft limits'): jog_target(replace(cfg,soft_limits_enabled=True), initial, 0, 1, 300.)


def test_soft_limits_off_restart_keeps_current_position_and_signature_guards():
    cfg = MachineConfig(maximum=[.2,800.,0.], soft_limits_enabled=False)
    full = plan('G1X1F300\nX2', cfg, [0,0,0], [0,0,0])
    point, _ = restart_point(full, 2, cfg, [0,0,0])
    assert point.position == (1.,0.,0.)
    require_restart_position(point, [1.,0.,0.], cfg)
    with pytest.raises(PlanError, match='Position at the reviewed'):
        require_restart_position(point, [0.,0.,0.], cfg)
    with pytest.raises(PlanError, match='settings changed'):
        restart_point(full, 2, replace(cfg,soft_limits_enabled=True), [0,0,0])


def test_soft_limits_off_restart_still_rejects_fractional_step_modal_state():
    cfg = MachineConfig(soft_limits_enabled=False)
    full = plan('G1X.001F300\nX1', cfg, [0,0,0], [0,0,0])
    with pytest.raises(PlanError, match='fractional-step'):
        restart_point(full, 2, cfg, [0,0,0])
