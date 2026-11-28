from dataclasses import replace
from pathlib import Path
import ctypes, threading, time
import pytest
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.execution import RunControl,run_live
from contourcnc.pokeys import CtypesTransport,PoKeysBackend,Commissioning

ROOT=Path(__file__).resolve().parents[1]


def test_simulated_pause_live_feed_and_resume():
    cfg=MachineConfig()
    job=plan('G1X5F600\nG1Y2\n',cfg,[0,0,0],[0,0,0])
    control=RunControl(); phases=[]; paused=[]
    def update(value):
        phases.append(value.phase)
        if value.phase=='Running' and value.position[0]>.2 and not paused: control.pause()
        if value.phase=='Paused':
            paused.append(value.position); control.override(50); control.resume()
    run_live(job,cfg,[0,0,0],control,update,speed=10)
    assert control.phase=='Complete' and 'Paused' in phases and paused
    assert control.feed==50


def hardware_fixture():
    transport=CtypesTransport(ROOT/'native/bin/ContourPoKeysMock.dll')
    mock=ctypes.CDLL(str(ROOT/'native/bin/PoKeysMock.dll')); mock.pkm_reset()
    backend=PoKeysBackend(transport); backend.connect_ethernet('192.168.1.2',12345)
    mock.pkm_axes(8); mock.pkm_prepare_fixture()
    expected=Commissioning(12345,backend.configuration()['fingerprint'],axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True,pwm_channel=5,pwm_pin_number=17,
        enable_pe_output=2,spindle_verified=True,pe_output_failsafe_verified=True,spindle_max_rpm=18000,
        spindle_start_delay=0,spindle_stop_delay=0)
    snapshot=backend.prepare_configuration(expected); expected=replace(expected,fingerprint=snapshot['fingerprint'])
    backend.verify_configuration(expected); backend.arm()
    return backend,mock


def test_native_buffered_pause_resume_and_spindle_barriers():
    cfg=MachineConfig()
    job=plan('M3S9000\nG1X8F600\nG1Y2\nM5\n',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture()
    control=RunControl(); phases=[]; paused=[]
    try:
        mock.pkm_buffered_mode(128)
        def update(value):
            phases.append(value.phase)
            if value.phase=='Running' and value.position[0]>.2 and not paused: control.pause()
            if value.phase=='Paused':
                paused.append(backend.status()['positions'].copy())
                assert backend.diagnostics()['held']
                assert mock.pkm_oc()&4  # Feed hold preserves the running spindle.
                control.override(50); control.resume()
        run_live(job,cfg,[0,0,0],control,update,backend=backend)
        assert paused and control.phase=='Complete' and 'Paused' in phases
        assert backend.status()['positions']==[1600,400,0,0,0,0,0,0]
        assert mock.pkm_oc()&4==0
        assert backend.diagnostics()['continuation_valid']
    finally: backend.close()


def test_stop_during_pause_never_resumes():
    cfg=MachineConfig();job=plan('G1X10F300',cfg,[0,0,0],[0,0,0]); control=RunControl()
    values=[]
    def update(value):
        values.append(value)
        if value.phase=='Running' and value.position[0]>.1: control.pause()
        if value.phase=='Paused': control.stop.set()
    with pytest.raises(RuntimeError,match='Stopped'):
        run_live(job,cfg,[0,0,0],control,update,speed=10)
    assert control.phase=='Stopped' and values[-1].position[0]<10


def test_uncertain_motion_ack_aborts_without_replay_and_records_recovery(tmp_path):
    from contourcnc.recovery import RecoveryJournal,read_recovery
    cfg=MachineConfig(); job=plan('G1X10F300',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); injected=[]
    journal=RecoveryJournal(tmp_path,job,cfg,False,[0,0,0])
    try:
        mock.pkm_buffered_mode(128)
        def update(value):
            journal.record(value)
            if value.phase=='Running' and value.position[0]>.1 and not injected:
                injected.append(1); mock.pkm_fail_after_accept(1)
        with pytest.raises(RuntimeError): run_live(job,cfg,[0,0,0],control,update,backend=backend)
        journal.close('Injected lost motion acknowledgement')
        assert injected and not backend.armed and not control.resume()
        diagnostics=backend.diagnostics()
        assert diagnostics['motion_ack_uncertain'] and not diagnostics['continuation_valid'] and diagnostics['reference_invalidated']
        record=read_recovery(tmp_path)
        assert record['interrupted'] and record['state']['phase']=='Fault'
        assert record['state']['automatic_resume'] is False and record['job']['source']==job.source
    finally: journal.close(); backend.close()


def test_controller_stops_before_planner_cleanup_on_callback_failure(monkeypatch):
    from contourcnc import execution
    from contourcnc.live_planner import LivePlanner
    cfg=MachineConfig(); job=plan('G1X10F300',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); observations=[]
    class CheckedPlanner(LivePlanner):
        def close(self):
            observations.append(backend.armed)
            super().close()
    monkeypatch.setattr(execution,'LivePlanner',CheckedPlanner)
    def update(value):
        if value.position[0]>.1: raise RuntimeError('Injected progress sink failure')
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError,match='Injected'): run_live(job,cfg,[0,0,0],RunControl(),update,backend=backend)
        assert observations and not any(observations) and not backend.armed
    finally: backend.close()


def test_changed_source_preflight_disarms_before_raising():
    cfg=MachineConfig(); job=plan('G1X1F300',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl()
    job.source='G1X100F300'
    try:
        with pytest.raises(ValueError,match='Source changed'): run_live(job,cfg,[0,0,0],control,lambda value:None,backend=backend)
        assert not backend.armed and control.phase=='Fault'
    finally: backend.close()


def test_old_live_worker_cannot_command_or_stop_a_new_arm_session():
    cfg=MachineConfig(); job=plan('G1X10F300',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); expected=backend.commissioning; restarted=[]
    control=RunControl()
    def update(value):
        if value.phase=='Running' and value.position[0]>.1 and not restarted:
            backend.disarm()
            backend.verify_configuration(replace(expected,fingerprint=backend.configuration()['fingerprint']))
            backend.arm()
            restarted.append((backend.session_generation,backend.status()['positions'].copy()))
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError,match='session'):
            run_live(job,cfg,[0,0,0],control,update,backend=backend)
        assert restarted and backend.armed
        assert backend.session_generation==restarted[0][0] and backend.status()['positions']==restarted[0][1]
    finally: backend.close()


def test_start_mismatch_fault_reports_machine_coordinates_with_reference():
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3)
    job=plan('G1X2F300',cfg,[1,0,0],[0,0,0]); backend,mock=hardware_fixture(); updates=[]
    try:
        with pytest.raises(RuntimeError,match='moved since planning'):
            run_live(job,cfg,[10,0,0],RunControl(),updates.append,backend=backend)
        assert updates[-1].position==(-10,0,0) and not backend.armed
    finally: backend.close()
