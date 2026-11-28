"""Acknowledged spindle OFF age without hardware or real-time sleeps."""
from dataclasses import replace
import pytest
from contourcnc import pokeys
from contourcnc.pokeys import Commissioning,MotionStopped,PoKeysBackend,PoKeysError
from test_pokeys import MockTransport


class Transport(MockTransport):
    def __init__(self):
        super().__init__(); self.owns=False; self.mapping=False; self.hooks={}
    def hook(self,name):
        if name in self.hooks: self.hooks.pop(name)()
    def prepare(self,expected):
        result=super().prepare(expected)
        self.owns=True; self.mapping=expected.pwm_channel>=0
        if self.mapping: self.spindle_value=(0,0)
        self.hook('prepare'); return result
    def verify(self,expected):
        super().verify(expected); self.mapping=expected.pwm_channel>=0; self.hook('verify')
    def arm(self):
        super().arm(); self.owns=True
        if self.mapping: self.spindle_value=(0,0)
        self.hook('arm')
    def spindle(self,rpm,direction):
        super().spindle(rpm,direction); self.hook('spindle')
    def disarm(self):
        self.hook('disarm'); super().disarm()
        if self.owns and self.mapping: self.spindle_value=(0,0)
    def disconnect(self):
        super().disconnect(); self.owns=False; self.mapping=False


@pytest.fixture
def fixture(monkeypatch):
    class Clock:
        now=100.
        def advance(self,seconds): self.now+=seconds
    clock=Clock(); monkeypatch.setattr(pokeys.time,'monotonic',lambda:clock.now)
    transport=Transport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    expected=Commissioning(12345,42,physical_estop_verified=True,direction_and_scale_verified=True,
        fault_inputs_reviewed=True,pwm_channel=2,pwm_pin_number=20,enable_pin=5,direction_pin=6,
        spindle_verified=True,spindle_max_rpm=24000,spindle_stop_delay=15.)
    yield backend,transport,expected,clock
    backend.close()


def arm(fixture,expected=None):
    backend,transport,default,clock=fixture
    expected=expected or replace(default,fingerprint=transport.fingerprint)
    backend.verify_configuration(expected); return backend.arm()['session_generation']


def fail(): raise PoKeysError('Injected uncertain acknowledgement')


def test_unowned_readonly_verify_and_disarm_do_not_establish_off(fixture):
    backend,transport,expected,clock=fixture
    backend.verify_configuration(expected); backend.disarm(); clock.advance(30)
    assert backend._spindle_off_since is None and not transport.owns
    arm(fixture)
    assert backend.spindle_stop_remaining()==15.


def test_prepare_verify_arm_and_redundant_off_preserve_earliest_ack(fixture):
    backend,transport,expected,clock=fixture
    prepared=backend.prepare_configuration(replace(expected,spindle_verified=False))
    clock.advance(4); backend.verify_configuration(replace(expected,fingerprint=prepared['fingerprint']))
    clock.advance(3); backend.arm()
    assert backend.spindle_stop_remaining()==8.
    clock.advance(3); backend.spindle(0,0)
    assert backend.spindle_stop_remaining()==5.
    clock.advance(20); backend.spindle(0,0)
    before=list(transport.calls)
    assert backend.spindle_stop_remaining()==0. and transport.calls==before


def test_every_jog_start_off_does_not_restart_elapsed_wait(fixture):
    backend,transport,expected,clock=fixture; arm(fixture)
    clock.advance(16)
    for _ in range(4):
        backend.spindle(0,0)
        assert backend.spindle_stop_remaining()==0.
        clock.advance(1)


def test_acknowledged_on_then_off_starts_a_new_full_coast_delay(fixture):
    backend,transport,expected,clock=fixture; arm(fixture); clock.advance(30)
    backend.spindle(9000,1)
    assert backend._spindle_command==(9000.,1) and backend.spindle_stop_remaining()==15.
    clock.advance(20)
    assert backend.spindle_stop_remaining()==15.
    backend.spindle(0,0)
    assert backend.spindle_stop_remaining()==15.
    clock.advance(6); backend.spindle(0,0)
    assert backend.spindle_stop_remaining()==9.


def test_successful_owned_disarm_then_rearm_preserves_off_age(fixture):
    backend,transport,expected,clock=fixture; arm(fixture); backend.spindle(9000,1)
    clock.advance(2); backend.disarm(); clock.advance(5); arm(fixture)
    assert backend.spindle_stop_remaining()==10.
    backend.disarm(); clock.advance(3); arm(fixture)
    assert backend.spindle_stop_remaining()==7.


def test_failed_stop_cannot_claim_off_even_if_a_later_cleanup_acknowledges(fixture):
    backend,transport,expected,clock=fixture; arm(fixture); clock.advance(30)
    transport.hooks['disarm']=fail
    with pytest.raises(PoKeysError): backend.disarm()
    assert backend.faulted and backend._spindle_off_since is None
    backend.disarm()
    assert backend._spindle_off_since is None


@pytest.mark.parametrize('rpm',[0,9000])
def test_uncertain_spindle_ack_clears_off_knowledge_without_replay(fixture,rpm):
    backend,transport,expected,clock=fixture; arm(fixture); clock.advance(30)
    transport.calls.clear(); transport.hooks['spindle']=fail
    with pytest.raises(PoKeysError): backend.spindle(rpm,1 if rpm else 0)
    assert backend.faulted and backend._spindle_off_since is None
    assert sum(call[0]=='spindle' for call in transport.calls)==1


def test_disconnect_reconnect_drops_previous_off_age(fixture):
    backend,transport,expected,clock=fixture; arm(fixture); clock.advance(30)
    backend.disconnect(); clock.advance(30); backend.connect_usb(12345)
    assert backend._spindle_off_since is None and not backend._owns_outputs
    arm(fixture)
    assert backend.spindle_stop_remaining()==15.


def test_status_fault_clears_off_age(fixture):
    backend,transport,expected,clock=fixture; arm(fixture); clock.advance(30)
    transport.state=101
    with pytest.raises(PoKeysError): backend.status()
    assert backend.faulted and backend._spindle_off_since is None


@pytest.mark.parametrize('phase',['prepare','verify'])
def test_uncertain_mapping_operation_clears_off_age(fixture,phase):
    backend,transport,expected,clock=fixture; arm(fixture); backend.disarm(); clock.advance(30)
    transport.hooks[phase]=fail
    with pytest.raises(PoKeysError):
        if phase=='prepare': backend.prepare_configuration(expected)
        else: backend.verify_configuration(expected)
    assert backend._spindle_off_since is None


def test_changed_mapping_cannot_inherit_old_off_age(fixture):
    backend,transport,expected,clock=fixture; arm(fixture); backend.disarm(); clock.advance(30)
    changed=replace(expected,enable_pin=7)
    backend.verify_configuration(changed)
    assert backend._spindle_off_since is None
    backend.arm(); assert backend.spindle_stop_remaining()==15.


def test_unmapped_spindle_cannot_query_coast_delay_or_gain_permission(fixture):
    backend,transport,expected,clock=fixture
    motion=replace(expected,pwm_channel=-1,pwm_pin_number=0,enable_pin=0,direction_pin=0,spindle_verified=False)
    arm(fixture,motion); before=list(transport.calls)
    with pytest.raises(PoKeysError,match='not mapped'): backend.spindle_stop_remaining()
    assert transport.calls==before


def test_stale_query_cannot_read_or_change_new_session_off_age(fixture):
    backend,transport,expected,clock=fixture; old=arm(fixture)
    backend.disarm(); clock.advance(6); current=arm(fixture)
    before=list(transport.calls)
    with pytest.raises(MotionStopped): backend.spindle_stop_remaining(session_generation=old)
    assert backend.spindle_stop_remaining(session_generation=current)==9. and transport.calls==before


def test_cancelled_on_ack_cannot_leave_the_old_off_age_available(fixture):
    backend,transport,expected,clock=fixture; arm(fixture); clock.advance(30)
    transport.hooks['spindle']=backend._invalidate_operations
    with pytest.raises(MotionStopped): backend.spindle(9000,1)
    assert not backend.armed and backend._spindle_off_since is None
    clock.advance(5); arm(fixture)
    assert backend.spindle_stop_remaining()==15.
