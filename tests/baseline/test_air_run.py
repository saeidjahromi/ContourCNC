"""Spindle inhibition at execution only; original engine plus native C mock."""
from dataclasses import replace
import pytest

from contourcnc import execution
from contourcnc.execution import RunControl,run_live
from contourcnc.live_planner import LivePlanner
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.restart import restart_plan
from test_execution import hardware_fixture


SOURCE='G21G90\nM3S24000\nG1X4F600\nM4S21000\nG1Y1\nM5\nG4P.05\nM30\n'


@pytest.fixture(autouse=True)
def isolated_cache(tmp_path,monkeypatch):
    monkeypatch.setattr('contourcnc.planner.data_directory',lambda:tmp_path)


@pytest.mark.parametrize('cancel_at_hold',[False,True])
def test_inhibited_native_motion_preserves_original_rows_through_hold_and_feed(monkeypatch,cancel_at_hold):
    cfg=MachineConfig(); job=plan(SOURCE,cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(200)
    generated=[]; accepted=[]; spindle_commands=[]; updates=[]; paused=[]
    original_submit=backend.submit_frames; original_spindle=backend.transport.spindle
    class ObservedPlanner(LivePlanner):
        def pull(self,**kwargs):
            result=super().pull(**kwargs); generated.extend(result.frames); return result
    monkeypatch.setattr(execution,'LivePlanner',ObservedPlanner)
    def submit(rows,**kwargs):
        assert mock.pkm_oc()&4==0 and mock.pkm_pwm_value(5)==0
        count=original_submit(rows,**kwargs); accepted.extend(tuple(row) for row in rows[:count]); return count
    def spindle(rpm,direction):
        spindle_commands.append((rpm,direction))
        assert rpm==0 and direction==0, 'Air run attempted a spindle ON command'
        return original_spindle(rpm,direction)
    def update(value):
        updates.append(value)
        assert value.rpm==0 and mock.pkm_oc()&4==0 and mock.pkm_pwm_value(5)==0
        if value.phase=='Running' and value.position[0]>.1 and not paused: control.pause()
        if value.phase=='Paused':
            paused.append(value.position)
            assert backend.diagnostics()['held']
            if cancel_at_hold: control.stop.set()
            else: control.override(50); assert control.resume()
    try:
        backend.spindle(9000)  # Prove air-run startup actively stops an earlier manual command.
        assert mock.pkm_oc()&4 and mock.pkm_pwm_value(5)>0
        monkeypatch.setattr(backend.transport,'spindle',spindle)
        monkeypatch.setattr(backend,'submit_frames',submit)
        mock.pkm_buffered_mode(128)
        if cancel_at_hold:
            with pytest.raises(RuntimeError,match='Stopped by operator'):
                run_live(job,cfg,[0,0,0],control,update,backend=backend,spindle_inhibited=True)
            assert not backend.armed and backend.diagnostics()['stop_confirmed'] and not control.resume()
        else:
            run_live(job,cfg,[0,0,0],control,update,backend=backend,spindle_inhibited=True)
            assert control.phase=='Complete' and control.feed==50
            assert backend.status()['positions']==[800,200,0,0,0,0,0,0]
            assert any(row[4]&2 and row[5]>18000 for row in generated)
        assert paused and spindle_commands==[(0.,0)]
        assert accepted==[tuple(row[:3])+(0,)*5 for row in generated]
        assert job.source==SOURCE and all(value.rpm==0 for value in updates)
        assert mock.pkm_oc()&4==0 and mock.pkm_pwm_value(5)==0
    finally: backend.close()


def test_inhibited_selected_line_restart_cannot_restore_spindle_on(monkeypatch):
    cfg=MachineConfig()
    source='M4S24000\nG1X1F600\nM3S21000\nG1X2\nM5\nM30\n'
    full=plan(source,cfg,[0,0,0],[0,0,0]); resumed,point=restart_plan(full,2,cfg,[0,0,0])
    assert resumed.spindle_ccw and resumed.spindle_peak_rpm>18000 and point.position==(0,0,0)
    backend,mock=hardware_fixture(); commands=[]; updates=[]
    original=backend.transport.spindle
    def spindle(rpm,direction):
        commands.append((rpm,direction)); assert rpm==0; return original(rpm,direction)
    monkeypatch.setattr(backend.transport,'spindle',spindle)
    try:
        mock.pkm_buffered_mode(128)
        run_live(resumed,cfg,[0,0,0],RunControl(),updates.append,backend=backend,spindle_inhibited=True)
        assert updates[-1].phase=='Complete' and updates[-1].position==full.end
        assert updates[-1].line>=4 and all(value.rpm==0 for value in updates)
        assert commands==[(0.,0)] and mock.pkm_oc()&4==0 and mock.pkm_pwm_value(5)==0
    finally: backend.close()


def test_normal_mode_still_rejects_unreviewed_speed_and_reverse():
    cfg=MachineConfig(); job=plan(SOURCE,cfg,[0,0,0],[0,0,0]); backend,mock=hardware_fixture()
    try:
        with pytest.raises(ValueError,match='Program spindle settings exceed'):
            run_live(job,cfg,[0,0,0],RunControl(),lambda value:None,backend=backend)
        assert mock.pkm_submits()==0 and not backend.armed
    finally: backend.close()


def test_air_run_does_not_bypass_initial_off_permission():
    cfg=MachineConfig(); job=plan(SOURCE,cfg,[0,0,0],[0,0,0]); backend,mock=hardware_fixture()
    backend.commissioning=replace(backend.commissioning,spindle_verified=False)
    try:
        with pytest.raises(RuntimeError,match='Spindle is not mapped and commissioned'):
            run_live(job,cfg,[0,0,0],RunControl(),lambda value:None,backend=backend,spindle_inhibited=True)
        assert mock.pkm_submits()==0 and not backend.armed
    finally: backend.close()


def test_air_run_retains_live_axis_limit_checks(monkeypatch):
    cfg=MachineConfig(); job=plan(SOURCE,cfg,[0,0,0],[0,0,0]); backend,mock=hardware_fixture()
    class BadPath(LivePlanner):
        def pull(self,**kwargs):
            batch=super().pull(**kwargs); rows=list(batch.frames)
            rows[0]=(200000,*rows[0][1:])
            return replace(batch,frames=tuple(rows))
    monkeypatch.setattr(execution,'LivePlanner',BadPath)
    try:
        with pytest.raises(RuntimeError,match='X live soft limit exceeded'):
            run_live(job,cfg,[0,0,0],RunControl(),lambda value:None,backend=backend,spindle_inhibited=True)
        assert mock.pkm_submits()==0 and not backend.armed and mock.pkm_pwm_value(5)==0
    finally: backend.close()


def test_air_run_retains_unknown_ack_abort_without_replay():
    cfg=MachineConfig(); job=plan(SOURCE,cfg,[0,0,0],[0,0,0]); backend,mock=hardware_fixture()
    try:
        mock.pkm_fail_after_accept(1)
        with pytest.raises(RuntimeError,match='acknowledgement missing'):
            run_live(job,cfg,[0,0,0],RunControl(),lambda value:None,backend=backend,spindle_inhibited=True)
        assert mock.pkm_submits()==1 and backend.diagnostics()['motion_ack_uncertain']
        assert not backend.armed and mock.pkm_pwm_value(5)==0 and mock.pkm_oc()&4==0
    finally: backend.close()


@pytest.mark.parametrize('flag',[None,0,1,'true'])
def test_inhibition_requires_a_real_boolean(flag):
    cfg=MachineConfig(); job=plan('G1X.1F300',cfg,[0,0,0],[0,0,0])
    with pytest.raises(ValueError,match='explicit boolean'):
        run_live(job,cfg,[0,0,0],RunControl(),lambda value:None,spindle_inhibited=flag)

