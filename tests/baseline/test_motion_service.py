"""Spawned process service; explicit PoKeys mock DLLs only, never hardware."""
from dataclasses import replace
from functools import partial
from pathlib import Path
import ctypes
import json
import os
import subprocess
import sys
import threading
import time

import pytest

from contourcnc.execution import RunControl,JogControl
from contourcnc.model import MachineConfig
from contourcnc.motion_service import MotionServiceBackend,MotionServiceError
from contourcnc.planner import plan
from contourcnc.pokeys import Commissioning
from motion_service_fixture import mock_backend


@pytest.fixture
def service():
    backend=MotionServiceBackend(_backend_factory=mock_backend)
    try:yield backend
    finally:
        try:backend.close()
        except MotionServiceError:
            if not backend.service_failed:raise


def commission(backend):
    backend.connect_ethernet('192.168.1.2',12345)  # Explicit mock transport only.
    expected=Commissioning(12345,backend.configuration()['fingerprint'],axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True,pwm_channel=5,pwm_pin_number=17,
        enable_pe_output=2,spindle_verified=True,pe_output_failsafe_verified=True,spindle_max_rpm=18000,
        spindle_start_delay=0,spindle_stop_delay=0)
    value=backend.prepare_configuration(expected);expected=replace(expected,fingerprint=value['fingerprint'])
    backend.verify_configuration(expected);backend.arm()
    return expected


def await_condition(predicate,timeout=5):
    end=time.perf_counter()+timeout
    while time.perf_counter()<end:
        if predicate():return
        time.sleep(.01)
    assert predicate()


def test_construct_close_has_clean_child_exit_and_no_automatic_connection():
    backend=MotionServiceBackend(_backend_factory=mock_backend)
    assert backend.service_alive and not backend.connected and not backend.armed
    assert backend.commissioning is None and backend.service_pid
    backend.close()
    assert not backend.service_alive and backend._process.exitcode==0


def test_configuration_and_stop_keep_owned_session(service):
    expected=commission(service);generation=service.session_generation
    assert service.commissioning==expected and service.armed and service.connected
    assert not service.disarm_if_current(generation-1) and service.armed
    assert service.disarm_if_current(generation)
    assert service.session_generation>generation and not service.armed
    assert service.diagnostics()['stop_confirmed']
    with pytest.raises(MotionServiceError,match='Per-packet'):
        service.submit_frames([(0,)*8])


def test_rpc_timeout_is_sticky_and_stops_late_success(service):
    commission(service)
    with pytest.raises(MotionServiceError,match='did not acknowledge'):
        service._call('configuration',test_delay=.15,timeout=.02)
    time.sleep(.25)  # Allow the successful old reply and priority STOP to arrive.
    assert service.faulted and not service.armed and not service.connected
    with pytest.raises(MotionServiceError):service.arm()


def test_close_wakes_pending_rpc_waiter(service):
    errors=[]
    def request():
        try:service._call('configuration',test_delay=2,timeout=5)
        except Exception as exc:errors.append(str(exc))
    thread=threading.Thread(target=request);thread.start();time.sleep(.05)
    service.close();thread.join(2)
    assert not thread.is_alive() and errors
    assert service._process.exitcode==0


def test_parent_lease_stops_and_exits_with_diagnostic(tmp_path):
    backend=MotionServiceBackend(parent_lease=1.,diagnostic_directory=tmp_path,_backend_factory=mock_backend)
    try:
        commission(backend)
        backend._heartbeat_stop.set()
        await_condition(lambda:not backend.service_alive,5)
        records=list(tmp_path.glob('service-loss-*.json'));assert len(records)==1
        record=json.loads(records[0].read_text())
        assert 'heartbeat expired' in record['error']
        assert not record['state']['armed'] and record['state']['diagnostics']['stop_confirmed']
        assert backend._process.exitcode==2
    finally:
        try:backend.close()
        except MotionServiceError:pass  # This test intentionally expires the owner lease.


def test_unconfirmed_close_is_reported(tmp_path):
    backend=MotionServiceBackend(_backend_factory=partial(mock_backend,refuse_stop=True))
    commission(backend)
    with pytest.raises(Exception,match='STOP|stop|confirm'):backend.close()
    assert not backend.service_alive


@pytest.fixture
def job(tmp_path,monkeypatch):
    monkeypatch.setattr('contourcnc.planner.data_directory',lambda:tmp_path)
    cfg=MachineConfig();value=plan('G1X5F300\nM30\n',cfg,[0,0,0],[0,0,0])
    yield value,cfg
    value.path.unlink(missing_ok=True)


def test_early_stop_on_priority_pipe_cannot_start_job(service,job):
    commission(service);value,cfg=job;control=RunControl();control.stop.set()
    # Hold normal dispatch long enough that the priority Stop arrives first.
    ident,pending=service._request('status',kwargs={'test_delay':.12})
    with pytest.raises(Exception,match='Stopped|cancelled|Enable the reviewed'):
        service.run_job(value,cfg,[0,0,0],control,lambda update:None)
    assert service.diagnostics()['accepted_slots']==0 and not service.armed
    assert pending['event'].wait(2);service._finish(ident,pending)


def test_gui_gil_hold_does_not_starve_child_motion_or_journal(service,job,tmp_path):
    commission(service);value,cfg=job;control=RunControl();ready=threading.Event();updates=[];errors=[]
    def update(item):
        updates.append(item)
        if item.diagnostics.get('accepted_slots',0)>200:ready.set()
    def run():
        try:service.run_job(value,cfg,[0,0,0],control,update,recovery_directory=tmp_path/'recovery')
        except Exception as exc:errors.append(str(exc))
    thread=threading.Thread(target=run);thread.start();assert ready.wait(3)
    kernel=ctypes.PyDLL('kernel32');kernel.Sleep.argtypes=[ctypes.c_uint32]
    kernel.Sleep(550)  # GIL held in parent, beyond the complete native FIFO.
    thread.join(5)
    assert not thread.is_alive() and not errors and control.phase=='Complete'
    assert service.status()['positions']==[1000]+[0]*7 and service.armed
    assert control.motion_diagnostics['max_wait_us']<100000
    assert updates[-1].phase=='Complete'
    from contourcnc.recovery import read_recovery
    record=read_recovery(tmp_path/'recovery')
    assert record['state']['phase']=='Complete' and record['metadata_verified']


def test_slow_parent_progress_callback_cannot_backpressure_pump(service,job):
    commission(service);value,cfg=job;control=RunControl();blocked=[]
    def update(item):
        if item.diagnostics.get('accepted_slots',0)>200 and not blocked:
            blocked.append(True);time.sleep(.55)
    service.run_job(value,cfg,[0,0,0],control,update)
    assert blocked and control.phase=='Complete' and service.status()['positions'][0]==1000


def test_pause_resume_and_stop_are_child_control_operations(service,job):
    commission(service);value,cfg=job;control=RunControl();phases=[]
    def update(item):
        phases.append(item.phase)
        if item.phase=='Running' and item.position[0]>.1 and 'Paused' not in phases:control.pause()
        elif item.phase=='Paused':control.override(50);control.resume()
        elif item.phase=='Running' and 'Paused' in phases:control.stop.set()
    with pytest.raises(Exception,match='Stopped|cancelled|no longer'):
        service.run_job(value,cfg,[0,0,0],control,update)
    assert 'Paused' in phases and not service.armed
    assert service.diagnostics()['stop_confirmed'] and service.status()['positions'][0]<1000


def test_jog_lease_survives_ipc_but_expires_when_gui_cannot_renew(service,job):
    commission(service);value,cfg=job;control=JogControl();ready=threading.Event();errors=[]
    def update(item):
        control.keep_alive()
        if item.diagnostics.get('accepted_slots',0)>150:ready.set()
    def run():
        try:service.run_job(value,cfg,[0,0,0],control,update)
        except Exception as exc:errors.append(str(exc))
    thread=threading.Thread(target=run);thread.start();assert ready.wait(3)
    kernel=ctypes.PyDLL('kernel32');kernel.Sleep.argtypes=[ctypes.c_uint32];kernel.Sleep(550)
    thread.join(5)
    assert not thread.is_alive() and not errors and control.phase=='Complete'
    assert 0<service.status()['positions'][0]<1000 and service.armed and not service.held


def test_ack_loss_is_not_retried_or_cleared_by_service(job):
    backend=MotionServiceBackend(_backend_factory=partial(mock_backend,fail_after_accept=True))
    try:
        commission(backend);value,cfg=job;control=RunControl()
        with pytest.raises(Exception,match='acknowledgement missing'):
            backend.run_job(value,cfg,[0,0,0],control,lambda item:None)
        diagnostics=backend.diagnostics()
        assert diagnostics['motion_ack_uncertain'] and diagnostics['submitted_batches']==1
        assert backend.faulted and not backend.armed
        assert control.motion_diagnostics['stage']=='submit'
        # A controller fault does not kill the owner process. Explicit Connect
        # retires that native session once and returns disabled, without replay.
        from contourcnc.pokeys import DiscoveredDevice
        pid=backend.service_pid;generation=backend.session_generation
        backend.reconnect_discovered(DiscoveredDevice(12345,'192.168.1.2',4,4,0,0))
        assert backend.service_pid==pid and backend.connected and not backend.armed and not backend.faulted
        assert backend.session_generation>generation and backend.commissioning is None
    finally:backend.close()


def test_status_rejects_old_generation_without_mutating_current_session(service):
    commission(service);generation=service.session_generation
    service.disarm();current=service.session_generation
    with pytest.raises(Exception,match='obsolete'):
        service.status(session_generation=generation)
    assert service.session_generation==current and not service.armed
    assert service.status(session_generation=current)['serial']==12345


def test_final_progress_failure_stops_the_completed_owned_session(service,job):
    commission(service);value,cfg=job;control=RunControl()
    def update(item):
        if item.phase=='Complete':raise RuntimeError('Injected parent progress failure')
    with pytest.raises(RuntimeError,match='parent progress failure'):
        service.run_job(value,cfg,[0,0,0],control,update)
    await_condition(lambda:not service.armed)
    assert service.diagnostics()['stop_confirmed']


def test_actual_parent_exit_stops_orphan_child_and_records_confirmation(tmp_path):
    process=subprocess.run([sys.executable,str(Path(__file__).with_name('motion_service_orphan.py')),str(tmp_path)],
        capture_output=True,text=True,timeout=8,creationflags=0x08000000)
    assert process.returncode==0,process.stderr
    pid=json.loads(process.stdout)['child_pid']
    await_condition(lambda:bool(list(tmp_path.glob('service-loss-*.json'))),5)
    record=json.loads(next(tmp_path.glob('service-loss-*.json')).read_text())
    assert 'exited' in record['error'] or 'channel closed' in record['error']
    assert not record['state']['armed'] and record['state']['diagnostics']['stop_confirmed']
    kernel=ctypes.WinDLL('kernel32',use_last_error=True)
    kernel.OpenProcess.argtypes=[ctypes.c_uint32,ctypes.c_bool,ctypes.c_uint32];kernel.OpenProcess.restype=ctypes.c_void_p
    kernel.WaitForSingleObject.argtypes=[ctypes.c_void_p,ctypes.c_uint32]
    kernel.CloseHandle.argtypes=[ctypes.c_void_p]
    handle=kernel.OpenProcess(0x100000,False,pid)
    if handle:
        try:assert kernel.WaitForSingleObject(handle,3000)==0
        finally:kernel.CloseHandle(handle)


def test_recorded_toolpath_cold_redraw_does_not_starve_service(service,job):
    artifact=Path(__file__).resolve().parents[1]/'build/offline-gil-review-070/recorded-preview-points.json'
    if not artifact.exists():pytest.skip('Recorded field-job geometry is an offline investigation artifact')
    os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
    from PySide6 import QtWidgets as W
    from contourcnc.app import Toolpath
    app=W.QApplication.instance() or W.QApplication([])
    geometry=json.loads(artifact.read_text());widget=Toolpath();widget.resize(900,600)
    widget.points=geometry['points'];widget.offset=geometry['offset'];widget.machine=list(geometry['initial'])
    commission(service);value,cfg=job;control=RunControl();ready=threading.Event();errors=[]
    def update(item):
        if item.diagnostics.get('accepted_slots',0)>200:ready.set()
    def run():
        try:service.run_job(value,cfg,[0,0,0],control,update)
        except Exception as exc:errors.append(str(exc))
    thread=threading.Thread(target=run);thread.start();assert ready.wait(3)
    widget.path_layer()  # Exact recorded30,318-point geometry; cold Qt rasterization.
    thread.join(5);widget.close()
    assert not thread.is_alive() and not errors and control.phase=='Complete'
    assert service.status()['positions'][0]==1000 and service.armed
