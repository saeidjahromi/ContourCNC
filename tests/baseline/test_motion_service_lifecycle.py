"""Lifecycle regressions: spawned service with explicit mock DLL only."""
import ctypes
from functools import partial
import multiprocessing as mp
import threading,time

import pytest

from contourcnc.execution import RunControl
from contourcnc.model import MachineConfig
from contourcnc.motion_service import MotionServiceBackend
from contourcnc.planner import plan
from lifecycle_service_fixture import lifecycle_backend
from test_motion_service import commission,await_condition


@pytest.fixture
def service():
    backend=MotionServiceBackend(_backend_factory=lifecycle_backend)
    try:yield backend
    finally:backend.close()


def test_disabled_idle_service_survives_parent_gil_hold_without_gui_polls():
    reads=mp.get_context('spawn').RawValue('I',0)
    backend=MotionServiceBackend(_backend_factory=partial(lifecycle_backend,reads=reads))
    try:
        backend.connect_ethernet('192.168.1.2',12345)  # Explicit mock transport.
        generation=backend.session_generation;before=reads.value
        kernel=ctypes.PyDLL('kernel32');kernel.Sleep.argtypes=[ctypes.c_uint32]
        kernel.Sleep(550)
        assert reads.value>=before+5
        assert backend.connected and not backend.armed and not backend.faulted
        assert backend.session_generation==generation and backend.take_fault() is None
    finally:backend.close()


def test_idle_fault_survives_progress_coalescing_and_clears_only_on_explicit_reconnect(service):
    service.connect_ethernet('192.168.1.2',12345)
    service.configuration(schedule_idle_failure=True)
    await_condition(lambda:service.faulted)
    time.sleep(.15)  # No GUI polling consumes the event during this interval.
    event=service.take_fault()
    assert event['origin']=='idle status' and event['generation']==service.session_generation
    assert event['message']=='Injected idle status timeout: original diagnostic'
    assert service.last_error==event['message'] and service.take_fault() is None
    with pytest.raises(Exception):service.arm()
    assert service.last_error==event['message']
    from contourcnc.pokeys import DiscoveredDevice
    service.reconnect_discovered(DiscoveredDevice(12345,'192.168.1.2',4,4,0,0))
    assert not service.faulted and not service.armed and service.last_error==''
    assert service.take_fault() is None


def test_stop_receipt_is_bound_to_original_generation_and_expires_on_rearm(service):
    commission(service);generation=service.session_generation
    assert service.disarm_if_current(generation)
    assert not service.disarm_if_current(generation)  # The other Stop caller loses.
    receipt=service.stop_receipt(generation)
    assert receipt['source_generation']==generation and receipt['session_generation']==service.session_generation
    assert receipt['diagnostics']['stop_confirmed'] and not receipt['diagnostics']['motion_ack_uncertain']
    assert service.stop_receipt(generation-1) is None
    service.disconnect();commission(service)
    assert service.stop_receipt(generation) is None and service.armed


def test_worker_stop_produces_receipt_for_gui_without_replaying_motion(service,tmp_path,monkeypatch):
    monkeypatch.setattr('contourcnc.planner.data_directory',lambda:tmp_path)
    cfg=MachineConfig();job=plan('G1X5F300\nM30\n',cfg,[0,0,0],[0,0,0])
    commission(service);generation=service.session_generation;control=RunControl()
    def update(item):
        if item.diagnostics.get('accepted_slots',0)>200:control.stop.set()
    with pytest.raises(Exception,match='Stopped|cancelled|obsolete'):
        service.run_job(job,cfg,[0,0,0],control,update,session_generation=generation)
    receipt=service.stop_receipt(generation)
    assert receipt and receipt['session_generation']==service.session_generation
    assert receipt['diagnostics']['last_positions']==service.status()['positions']
    assert 0<receipt['diagnostics']['last_positions'][0]<1000
    assert not service.armed and not service.faulted
    job.path.unlink(missing_ok=True)
