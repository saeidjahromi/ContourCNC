"""Stop/reference/preview regressions with injected status only; no hardware."""
import copy,threading

import pytest

from test_reference_lifecycle_ui import referenced,StatusBackend
from test_ui import qt,window,wait


class RacingStopBackend(StatusBackend):
    def __init__(self,status,*,valid_receipt=True,block=False):
        super().__init__(status)
        self.armed=True;self.session_generation=7;self.valid_receipt=valid_receipt
        self.entered=threading.Event();self.release=threading.Event()
        if not block:self.release.set()

    def disarm_if_current(self,generation):
        assert generation==7
        # Simulate the service RunControl Stop winning immediately beforehand.
        self.session_generation=8;self.armed=False
        self.value['positions'][0]+=3200
        return False

    def stop_receipt(self,generation):
        self.entered.set();assert self.release.wait(2)
        if not self.valid_receipt:return None
        return dict(source_generation=generation,session_generation=8,diagnostics=self.diagnostics())

    def status(self,**kwargs):
        if kwargs:assert kwargs['session_generation']==self.session_generation
        return {**copy.deepcopy(self.value),'session_generation':self.session_generation}

    def diagnostics(self):
        return dict(available=True,stop_confirmed=1,motion_ack_uncertain=0,fault_code=0,
            faulted=False,backend_faulted=False,last_positions=self.value['positions'].copy())


@pytest.mark.parametrize('failure_first',[False,True])
def test_competing_stops_save_latest_endpoint_and_restore_on_reopen(referenced,qt,failure_first):
    window,status,_=referenced
    previous=window.reference_store.load();offsets=window.config.get_work_offsets()
    backend=RacingStopBackend(copy.deepcopy(status),block=failure_first);window.hardware=backend
    window.reference_store.mark_uncertain('Motion in progress');window.running=True;window.enabled=True
    window.stop()
    try:
        if failure_first:
            assert backend.entered.wait(1)
            window.failure('Stopped by operator. Review the reference before another job.')
        backend.release.set();wait(qt,lambda:not window.stopping)
        if not failure_first:window.failure('Stopped by operator. Review the reference before another job.')
        saved=window.reference_store.load()
        assert saved.clean and saved.reference==previous.reference and saved.machine==(120.,200.,-50.)
        assert saved.raw_counts==tuple(backend.value['positions'])
        assert window.reference_continuity and window._stop_position_verified and not window.position_warning
        assert window.config.get_work_offsets()==offsets and window.coords.reference==list(previous.reference)
        restored=window.reference_store.assess(window.config,backend.status())
        assert restored.action=='restore' and restored.restore_coordinates(window.config).machine==[120.,200.,-50.]
        assert not window.enabled and window.isVisible()
    finally:backend.release.set()


def test_unattributed_stop_cannot_make_dirty_position_clean(referenced,qt):
    window,status,_=referenced
    previous=window.reference_store.load()
    window.hardware=RacingStopBackend(copy.deepcopy(status),valid_receipt=False)
    window.reference_store.mark_uncertain('Motion in progress');window.running=True;window.enabled=True
    window.stop();wait(qt,lambda:not window.stopping)
    window.failure('Stopped by operator. Review the reference before another job.')
    assert not window.reference_store.load().clean and window.position_warning
    assert window.reference_store.load().reference==previous.reference
    assert window.coords.referenced and not window.reference_continuity


def test_regenerate_is_read_only_and_keeps_restorable_home(referenced,qt):
    window,status,backend=referenced
    previous=window.reference_store.load();offsets=window.config.get_work_offsets()
    window.editor.setPlainText('G90G1X80Y170Z-40F300\nM30\n')
    for _ in range(2):
        window.generate();wait(qt,lambda:not window.busy)
        assert window.current_plan and backend.connected and not backend.armed and not backend.faulted
        assert window.reference_continuity and window.coords.referenced
        assert window.reference_store.load()==previous and window.config.get_work_offsets()==offsets
    assert backend.calls==[]


def test_idle_service_fault_surfaces_original_error_without_dropping_home(referenced):
    window,status,backend=referenced;original=window.reference_store.load()
    backend.faulted=True;backend.armed=False
    backend.take_fault=lambda:dict(generation=7,message='Original idle status timeout; sdk=-10')
    window.poll()
    assert 'Original idle status timeout; sdk=-10' in window.error_message
    assert window.idle_poll_failed and window.position_warning and window.coords.referenced
    assert window.reference_store.load().reference==original.reference
    assert not window.reference_store.load().clean and not window.enabled


def test_accepted_close_is_explicitly_recorded_in_session_log(window,qt,tmp_path):
    window.close();qt.processEvents()
    log=(tmp_path/'session.log').read_text(encoding='utf-8')
    assert 'Application close requested.' in log and 'Application close completed.' in log
