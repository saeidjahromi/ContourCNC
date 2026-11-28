"""Idle errors survive GUI retirement; no controller or Qt is involved."""
import threading,time

from contourcnc.idle_status import IdleStatus
from contourcnc.enable_control import enable_reviewed
from contourcnc.pokeys import Commissioning,PoKeysError
import pytest


def test_retiring_inflight_status_does_not_discard_its_original_error():
    entered=threading.Event();release=threading.Event()
    class Backend:
        def status(self,**kwargs):
            entered.set();assert release.wait(1)
            raise RuntimeError('The actual transfer failed')
    backend=Backend();service=IdleStatus(.01)
    try:
        service.configure(backend,7);assert entered.wait(1)
        service.configure();release.set()
        deadline=time.monotonic()+1;result=None
        while result is None and time.monotonic()<deadline:
            result=service.take_result();time.sleep(.002)
        assert result==(backend,7,None,'The actual transfer failed')
    finally:release.set();assert service.close()


def test_success_from_new_target_cannot_overwrite_unread_fault():
    class Backend:
        def __init__(self,fail=False):self.fail=fail;self.reads=0
        def status(self,**kwargs):
            self.reads+=1
            if self.fail:raise RuntimeError('old failure remains attributable')
            return {'positions':[1]*8}
    old=Backend(True);new=Backend();service=IdleStatus(.01)
    try:
        service.configure(old,1)
        deadline=time.monotonic()+1
        while not old.reads and time.monotonic()<deadline:time.sleep(.002)
        time.sleep(.02);service.configure(new,2)
        deadline=time.monotonic()+1
        while new.reads<2 and time.monotonic()<deadline:time.sleep(.002)
        assert service.take_result()==(old,1,None,'old failure remains attributable')
    finally:assert service.close()


def test_enable_rejection_keeps_retained_transport_reason():
    class Backend:
        session_generation=4;connected=True;faulted=True
        last_error='PoKeys status failed; sdk=-10; select_ready_late'
    expected=Commissioning(12345,42,axes=6,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True,pwm_channel=5,pwm_pin_number=17,
        enable_pe_output=2,spindle_verified=True,pe_output_failsafe_verified=True,spindle_max_rpm=18000)
    with pytest.raises(PoKeysError,match='Reconnect.*sdk=-10; select_ready_late'):
        enable_reviewed(Backend(),expected,{},[0,0,0],threading.Event(),session_generation=4)
