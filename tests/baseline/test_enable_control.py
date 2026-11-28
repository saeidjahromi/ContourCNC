"""Operator Enable sequencing with a fake transport; no real controller I/O."""
import copy
import json
from pathlib import Path
from dataclasses import asdict
import threading
import pytest
from contourcnc.enable_control import enable_reviewed,configuration_fingerprint
from contourcnc.pokeys import Commissioning,PoKeysBackend,PoKeysError,MotionStopped
from contourcnc import app as ui
from test_pokeys import MockTransport
from test_ui import qt,window,wait

SETUP=dict(pwm_channel=5,pwm_pin_number=17,enable_pin=0,enable_pe_output=2,
           enable_active_high=True,direction_pin=0,cw_level=1,spindle_max_rpm=18000)
APPROVED_SNAPSHOT=json.loads((Path(__file__).resolve().parents[1]/
    'docs/enable-mismatch-0.4.0.json').read_text(encoding='utf-8'))['reviewed']


class EnableTransport(MockTransport):
    def __init__(self):
        super().__init__(); self.positions=[8517,5268,-1500,0,0,0,0,23]
        self.state=101; self.hooks={}; self.preparation=None; self.review=None; self.axes=8
        self.snapshot=copy.deepcopy(APPROVED_SNAPSHOT)
        self.fingerprint=self.snapshot['fingerprint']
    def hook(self,name):
        if name in self.hooks: self.hooks.pop(name)()
    def status(self):
        self.hook('status')
        return {**super().status(),'axes':self.axes,'axis_enabled_mask':7 if self.armed else 0,
                'pending_motion':False,'streaming':False}
    def configuration(self):
        self.calls.append(('configuration',)); self.hook('configuration')
        return {**copy.deepcopy(self.snapshot),'axes':self.axes,'fingerprint':self.fingerprint}
    def prepare(self,expected):
        self.calls.append(('prepare',)); self.preparation=expected
        if expected.fingerprint!=self.fingerprint: raise PoKeysError('Configuration changed before preparation')
        self.state=0; self.spindle_value=(0,0); self.hook('prepare')
        return {**copy.deepcopy(self.snapshot),'axes':self.axes,'fingerprint':self.fingerprint}
    def verify(self,expected):
        if self.state!=0: raise PoKeysError('Prepare required')
        super().verify(expected); self.review=expected; self.hook('verify')
    def arm(self):
        super().arm(); self.hook('arm')


@pytest.fixture
def prepared():
    transport=EnableTransport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    expected=Commissioning(12345,transport.fingerprint,axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True,spindle_max_rpm=18000)
    stop=threading.Event(); transport.calls.clear()
    yield backend,transport,expected,stop
    backend.close()


def perform(fixture):
    backend,transport,expected,stop=fixture
    return enable_reviewed(backend,expected,SETUP,[8517,5268,-1500],stop,
                           session_generation=backend.session_generation)


def test_expired_disabled_controller_prepares_off_then_enables_reviewed_motion(prepared):
    backend,transport,expected,stop=prepared
    result=perform(prepared)
    assert backend.armed and result['session_generation']==backend.session_generation
    assert result['positions']==[8517,5268,-1500,0,0,0,0,23]
    assert transport.preparation.pwm_channel==5 and transport.preparation.enable_pe_output==2
    assert transport.review==expected and transport.review.pwm_channel==-1
    assert not backend.commissioning.spindle_verified and transport.spindle_value==(0,0)
    events=[c[0] for c in transport.calls]
    assert events.index('prepare')<events.index('verify')<events.index('arm')
    assert 'submit' not in events and 'spindle' not in events


def test_cancel_before_enable_sends_no_requests(prepared):
    backend,transport,expected,stop=prepared; stop.set()
    with pytest.raises(MotionStopped): perform(prepared)
    assert transport.calls==[] and not backend.armed


@pytest.mark.parametrize('phase',['status','configuration','prepare','verify','arm'])
def test_stop_at_each_enable_boundary_prevents_or_undoes_arm(prepared,phase):
    backend,transport,expected,stop=prepared; transport.hooks[phase]=stop.set
    with pytest.raises(MotionStopped): perform(prepared)
    assert not backend.armed and not transport.armed
    assert sum(c[0]=='arm' for c in transport.calls)==(phase=='arm')


def test_reference_changed_before_enable_is_read_only_rejection(prepared):
    backend,transport,expected,stop=prepared; transport.positions[0]+=1
    with pytest.raises(PoKeysError,match='Position changed'): perform(prepared)
    assert all(c[0]=='status' for c in transport.calls) and not backend.armed


def test_changed_fingerprint_requires_review_and_never_arms(prepared):
    backend,transport,expected,stop=prepared
    transport.hooks['prepare']=lambda:setattr(transport,'fingerprint',43)
    with pytest.raises(PoKeysError,match='changed controller settings'): perform(prepared)
    assert not backend.armed and not any(c[0] in ('verify','arm') for c in transport.calls)


@pytest.mark.parametrize('phase',['prepare','arm'])
def test_any_counter_change_cancels_enable_including_uncontrolled_axes(prepared,phase):
    backend,transport,expected,stop=prepared
    transport.hooks[phase]=lambda:transport.positions.__setitem__(7,24)
    with pytest.raises(PoKeysError,match='Position counters changed'): perform(prepared)
    assert not backend.armed and not transport.armed


def test_stale_enable_and_preparation_cannot_touch_a_new_session(prepared):
    backend,transport,expected,stop=prepared; generation=backend.session_generation
    backend.disarm(); transport.calls.clear()
    with pytest.raises(MotionStopped):
        enable_reviewed(backend,expected,SETUP,[8517,5268,-1500],stop,session_generation=generation)
    with pytest.raises(MotionStopped):
        backend.prepare_configuration(expected,session_generation=generation)
    assert transport.calls==[]


def test_session_change_during_off_preparation_never_arms(prepared):
    backend,transport,expected,stop=prepared
    transport.hooks['prepare']=backend._invalidate_operations
    with pytest.raises(MotionStopped): perform(prepared)
    assert not backend.armed and not any(c[0] in ('verify','arm','disarm') for c in transport.calls)


def test_unreviewed_spindle_off_mapping_blocks_before_hardware_requests(prepared):
    backend,transport,expected,stop=prepared
    with pytest.raises(PoKeysError,match='spindle OFF mapping'):
        enable_reviewed(backend,expected,{},[8517,5268,-1500],stop,session_generation=backend.session_generation)
    assert transport.calls==[]


def test_enable_missing_setup_explains_the_block_without_reference_gate(window):
    window.simulation=False; window.coords.referenced=False
    window.enable()
    assert 'Motor settings' in window.banner.text() and not window.enabled


@pytest.mark.parametrize('homed',[False,True])
def test_operator_enable_uses_guarded_transaction(window,qt,prepared,monkeypatch,homed):
    backend,transport,expected,stop=prepared
    window.hardware=backend; window.simulation=False; window.coords.referenced=homed
    window.config.hardware=asdict(expected); window.config.spindle_setup=SETUP.copy()
    window.config.steps_per_mm=[160.]*3
    window.coords.machine=[53.23125,32.925,-8.375]; window.coords.reference=[0,0,-1]
    monkeypatch.setattr(ui.W.QMessageBox,'question',lambda *args:ui.W.QMessageBox.Yes)
    window.enable(); wait(qt,lambda:not window.busy)
    assert window.enabled and backend.armed and window.coords.referenced is homed
    assert window.keyboard_toggle.isEnabled()
    assert window.coords.machine==[53.23125,32.925,-8.375]
    assert not window.spindle_start.isEnabled()


def test_enable_click_needs_no_extra_confirmation_dialog(window,qt,prepared,monkeypatch):
    backend,transport,expected,stop=prepared
    window.hardware=backend; window.simulation=False; window.coords.referenced=True
    window.config.hardware=asdict(expected); window.config.spindle_setup=SETUP.copy()
    window.config.steps_per_mm=[160.]*3
    window.coords.machine=[53.23125,32.925,-8.375];window.coords.reference=[0,0,-1]
    def unexpected(*args):raise AssertionError('Enable must not open an extra confirmation dialog')
    monkeypatch.setattr(ui.W.QMessageBox,'question',unexpected)
    window.enable();wait(qt,lambda:not window.busy)
    assert window.enabled and backend.armed


def test_three_configured_axes_still_checks_all_eight_reported_counters(prepared):
    from dataclasses import replace
    backend,transport,expected,stop=prepared; transport.axes=3
    transport.snapshot['axes']=3
    transport.fingerprint=configuration_fingerprint(transport.snapshot)
    result=enable_reviewed(backend,replace(expected,axes=3,fingerprint=transport.fingerprint),SETUP,[8517,5268,-1500],stop,
                           session_generation=backend.session_generation)
    assert len(result['positions'])==8 and result['positions'][7]==23 and backend.armed


def test_failed_stop_after_arm_reports_uncertain_shutdown(prepared,monkeypatch):
    backend,transport,expected,stop=prepared; transport.hooks['arm']=stop.set
    def failed_stop(): raise PoKeysError('STOP acknowledgement missing')
    monkeypatch.setattr(transport,'disarm',failed_stop)
    with pytest.raises(PoKeysError,match='STOP/OFF could not be confirmed.*physical E-stop'):
        perform(prepared)
    assert sum(c[0]=='arm' for c in transport.calls)==1
    monkeypatch.undo()


@pytest.mark.parametrize('replacement',['other_backend','new_arm','new_reference'])
def test_stale_enable_failure_cannot_disable_or_clear_new_session(window,prepared,monkeypatch,replacement):
    backend,transport,expected,stop=prepared
    window.hardware=backend; window.simulation=False; window.coords.referenced=True
    window.config.hardware=asdict(expected); window.config.spindle_setup=SETUP.copy()
    captured={}
    def capture_task(fn,result,**kwargs): captured['failed']=kwargs['error_handler']
    monkeypatch.setattr(window,'task',capture_task)
    monkeypatch.setattr(ui.W.QMessageBox,'question',lambda *args:ui.W.QMessageBox.Yes)
    window.enable()
    if replacement=='other_backend':
        other=PoKeysBackend(EnableTransport()); other.connect_usb(12345); window.hardware=other
    elif replacement=='new_arm':
        backend._invalidate_operations(); backend.armed=True; transport.armed=True; transport.state=3
    else:
        backend._invalidate_operations(); window.enable_attempt=None
    window.enabled=replacement!='new_reference'; window.coords.referenced=True
    before=len(transport.calls); captured['failed']('Delayed old verification failure')
    assert window.coords.referenced and window.enabled==(replacement!='new_reference')
    assert len(transport.calls)==before
    backend.armed=False; transport.armed=False
