from pathlib import Path
import pytest
import ctypes, json, threading
from contourcnc.model import MachineConfig
from contourcnc.commissioning import first_jog_plan, run_first_jog_check
from contourcnc.pokeys import CtypesTransport, PoKeysBackend

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('axis,direction',[(a,d) for a in range(3) for d in (-1,1)])
def test_first_jog_uses_bounded_original_planner(tmp_path,monkeypatch,axis,direction):
    from contourcnc import planner
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    cfg=MachineConfig(); cfg.apply_preset(ROOT/'presets/pokeys-10001.json')
    positions=[43748,78943,-10615,0,0,0,0,0]
    frames,job=first_jog_plan(cfg,positions,axis,direction,8)
    assert 1<=len(frames)<=2000
    assert sum(abs(row[axis]) for row in frames)==16
    assert sum(row[axis] for row in frames)==16*direction
    assert all(len(row)==8 and all(v==0 for i,v in enumerate(row) if i!=axis) for row in frames)
    assert job.end[axis]-job.start[axis]==pytest.approx(.1*direction)
    pulse_slots=[i for i,row in enumerate(frames) if row[axis]]
    assert all(b-a>=10 for a,b in zip(pulse_slots,pulse_slots[1:]))
    assert not job.spindle_used


def test_unreferenced_jog_uses_relative_envelope_and_preserves_real_limits(tmp_path,monkeypatch):
    from contourcnc import planner
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    cfg=MachineConfig(); cfg.apply_preset(ROOT/'presets/pokeys-10001.json')
    original_min=cfg.minimum.copy(); original_max=cfg.maximum.copy()
    frames,job=first_jog_plan(cfg,[0]*8,0,-1,8)
    assert sum(row[0] for row in frames)==-16
    assert not any(row[1] or row[2] for row in frames)
    assert cfg.minimum==original_min and cfg.maximum==original_max
    job.path.unlink(missing_ok=True)


def test_first_jog_rejects_larger_pulse_budget_before_planning():
    cfg=MachineConfig(steps_per_mm=[200]*3)
    with pytest.raises(ValueError,match='at most 3200'):
        first_jog_plan(cfg,[0]*8,0,1,8,20.)


def test_explicit_20mm_plan_is_bounded_and_slow(tmp_path,monkeypatch):
    from contourcnc import planner
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    cfg=MachineConfig(); cfg.apply_preset(ROOT/'presets/pokeys-10001.json')
    frames,job=first_jog_plan(cfg,[43764,78943,-10615,0,0,0,0,0],0,1,8,20.)
    assert sum(row[0] for row in frames)==3200
    assert job.end[0]-job.start[0]==pytest.approx(20.)
    assert 40<=job.duration<41 and not job.spindle_used
    assert all(all(v==0 for v in row[1:]) for row in frames)


@pytest.mark.parametrize('axis',[1,2])
def test_explicit_fast_y_and_z_plans_keep_axis_and_pulse_limits(tmp_path,monkeypatch,axis):
    from contourcnc import planner
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    cfg=MachineConfig(); cfg.apply_preset(ROOT/'presets/pokeys-10001.json')
    frames,job=first_jog_plan(cfg,[46964,78943,-10615,0,0,0,0,0],axis,1,8,20.,300.)
    assert sum(row[axis] for row in frames)==3200
    assert 4<=job.duration<4.3 and not job.spindle_used
    assert all(row[axis] in (0,1) and all(v==0 for i,v in enumerate(row) if i!=axis) for row in frames)


def test_first_jog_full_pipeline_leaves_normal_commissioning_incomplete(tmp_path,monkeypatch):
    from contourcnc import planner
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    cfg=MachineConfig(); cfg.apply_preset(ROOT/'presets/pokeys-10001.json'); cfg.device_serial=12345
    transport=CtypesTransport(ROOT/'native/bin/ContourPoKeysMock.dll')
    mock=ctypes.CDLL(str(ROOT/'native/bin/PoKeysMock.dll')); mock.pkm_reset()
    backend=PoKeysBackend(transport)
    try:
        backend.connect_ethernet('192.168.1.2',12345)  # Explicit C mock: no socket or controller.
        mock.pkm_axes(8); mock.pkm_prepare_fixture()
        result=run_first_jog_check(backend,cfg,0,1,threading.Event(),tmp_path/'jog.json',
            physical_estop_confirmed=True,saved_setup_reviewed=True,clearance_confirmed=True,fault_inputs_reviewed=True)
        assert result['positions']==[16,0,0,0,0,0,0,0] and result['engine_state']==0
        assert not backend.armed and not backend.connected and backend.commissioning is None
        evidence=json.loads((tmp_path/'jog.json').read_text())
        assert evidence['passed'] and not evidence['physical_direction_and_distance_verified']
        assert cfg.hardware=={} and mock.pkm_submits()>0
    finally: backend.close()


def test_first_jog_requires_operator_review_before_device_calls(tmp_path):
    class NoDeviceCalls:
        def __getattr__(self,name): raise AssertionError('Unapproved device call: '+name)
    with pytest.raises(ValueError,match='Review'):
        run_first_jog_check(NoDeviceCalls(),MachineConfig(),0,1,threading.Event(),tmp_path/'jog.json')
    assert not (tmp_path/'jog.json').exists()
