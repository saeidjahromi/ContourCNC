"""OFF-preparation projection: saved evidence and the compiled SDK mock only."""
import ctypes as C
import json
from dataclasses import replace
from pathlib import Path
import threading
import pytest

from contourcnc.enable_control import (ConfigurationReviewRequired,configuration_fingerprint,
                                      projected_preparation,enable_reviewed)
from contourcnc.pokeys import Commissioning,PoKeysBackend,PoKeysError,CtypesTransport
from test_enable_control import SETUP,EnableTransport

ROOT=Path(__file__).resolve().parents[1]
MOCK=ROOT/'native/bin/ContourPoKeysMock.dll'


def expectation(snapshot,*,spindle=False):
    expected=Commissioning(12345,snapshot['fingerprint'],axes=snapshot['axes'],
        physical_estop_verified=True,direction_and_scale_verified=True,fault_inputs_reviewed=True)
    return replace(expected,**SETUP) if spindle else expected


def rehash(snapshot):
    snapshot['fingerprint']=configuration_fingerprint(snapshot)
    return snapshot


def perform(backend,expected,counts):
    return enable_reviewed(backend,expected,SETUP,counts,threading.Event(),
                           session_generation=backend.session_generation)


def test_known_native_snapshot_hashes_and_real_axis_drift_remain_blocked():
    evidence=json.loads((ROOT/'docs/enable-mismatch-0.4.0.json').read_text(encoding='utf-8'))
    assert configuration_fingerprint(evidence['reviewed'])==449135959
    assert configuration_fingerprint(evidence['current'])==3551770057
    projected=projected_preparation(evidence['current'],expectation(evidence['reviewed'],spindle=True))
    assert projected['fingerprint']!=449135959
    assert projected['axis_config']==[1,3,3,1,1,1,1,1]
    assert {key for key in projected if projected[key]!=evidence['reviewed'][key]}=={'axis_config','fingerprint'}


@pytest.mark.parametrize('key,index,value',[
    ('axis_config',0,131),('axis_config',3,1),('enable_pin',0,5),('enable_inverted',0,1),
    ('switch_config',1,1),('signal_options',0,1),('home_pin',2,19),('limit_negative_pin',0,4),
    ('soft_min',2,-27000),('soft_max',0,90000),('max_speed',1,12.),
    ('max_acceleration',2,.125),('max_deceleration',2,.125),('pin_function',16,2),
    ('pwm_pin_number',5,19),('pwm_enabled',2,1),('pwm_duty',2,700),
    ('failsafe_pwm',2,30),('failsafe_io',0,16),('failsafe_poextbus',0,1),
    ('failsafe_peripherals',None,14),('pe_oc_outputs',None,1),('pe_relay_outputs',None,1),
    ('emergency_pin',None,0),('emergency_polarity',None,0),('generator',None,0),
    ('charge_pump',None,1),('enable_state_mask',None,16),('probe_filter',None,1),
])
def test_unowned_field_change_is_read_only_rejection(key,index,value):
    transport=EnableTransport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    expected=expectation(transport.snapshot)
    if index is None: transport.snapshot[key]=value
    else: transport.snapshot[key][index]=value
    rehash(transport.snapshot); transport.fingerprint=transport.snapshot['fingerprint']
    transport.calls.clear()
    try:
        with pytest.raises(ConfigurationReviewRequired,match='^Controller configuration needs review before Enable:') as error:
            perform(backend,expected,transport.positions[:3])
        assert str(expected.fingerprint) in str(error.value) and str(transport.fingerprint) in str(error.value)
        assert 'Open Motor settings and Save' in str(error.value)
        assert all(call[0] in ('status','configuration') for call in transport.calls)
        assert not backend.armed and not backend.faulted
    finally: backend.close()


@pytest.mark.parametrize('corruption',['hash','missing','extra','unsigned','length','nan','truncated_float','bool'])
def test_snapshot_integrity_fails_before_any_preparation(corruption):
    transport=EnableTransport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    expected=expectation(transport.snapshot)
    if corruption=='hash': transport.fingerprint^=1
    elif corruption=='missing': del transport.snapshot['pin_function']
    elif corruption=='extra': transport.snapshot['unknown_field']=0
    elif corruption=='unsigned': transport.snapshot['axis_config'][0]=-1
    elif corruption=='length': transport.snapshot['soft_min'].pop()
    elif corruption=='nan': transport.snapshot['max_speed'][0]=float('nan')
    elif corruption=='truncated_float': transport.snapshot['max_speed'][0]=.1
    else: transport.snapshot['charge_pump']=False
    transport.calls.clear()
    try:
        with pytest.raises(PoKeysError): perform(backend,expected,transport.positions[:3])
        assert all(call[0] in ('status','configuration') for call in transport.calls)
        assert not backend.armed
    finally: backend.close()


@pytest.fixture
def native():
    if not MOCK.exists(): pytest.skip('Build native/pokeys_build.py --mock first')
    # This DLL links only PoKeysMock.dll; connect_usb allocates a C test struct.
    transport=CtypesTransport(MOCK); sdk=C.CDLL(str(ROOT/'native/bin/PoKeysMock.dll'))
    sdk.pkm_reset(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    sdk.pkm_axes(8); sdk.pkm_prepare_fixture(); sdk.pkm_extra_position(456)
    try: yield backend,sdk
    finally: backend.close()


@pytest.mark.parametrize('gpio,active_high',[(False,True),(False,False),(True,True),(True,False)])
def test_projection_matches_independent_native_prepare_exactly(native,gpio,active_high):
    backend,sdk=native
    if gpio:
        sdk.pkm_failsafe_bits(1); sdk.pkm_safe_io(0,255)
    else:
        sdk.pkm_failsafe_bits(6); sdk.pkm_pwm(2,1,700,1250)
        sdk.pkm_safe_pwm(2,60); sdk.pkm_safe_poext(3,91)
    before=backend.configuration(); expected=expectation(before,spindle=True)
    expected=replace(expected,enable_active_high=active_high)
    if gpio: expected=replace(expected,enable_pe_output=-1,enable_pin=5,direction_pin=6,cw_level=0)
    predicted=projected_preparation(before,expected)
    result=backend.prepare_configuration(expected)
    assert result==predicted and before['axis_config']==result['axis_config']
    assert not backend.armed and sdk.pkm_max_enable_mask()==0 and sdk.pkm_submits()==0
    assert configuration_fingerprint(result)==result['fingerprint']


def native_approved(native):
    backend,sdk=native
    fresh=backend.configuration()
    approved=backend.prepare_configuration(expectation(fresh,spindle=True))
    expected=expectation(approved)
    # A reboot-like change to only the fields owned by OFF preparation.
    sdk.pkm_pwm(5,0,0,2500); sdk.pkm_failsafe(0); sdk.pkm_failsafe_bits(0); sdk.pkm_state(0)
    return backend,sdk,approved,expected


def test_native_reboot_restores_only_approved_off_configuration_then_arms(native):
    backend,sdk,approved,expected=native_approved(native)
    current=backend.configuration(); counts=backend.status()['positions']
    assert current['fingerprint']!=expected.fingerprint
    assert projected_preparation(current,expectation(current,spindle=True))==approved
    result=perform(backend,expected,counts[:3])
    assert result['positions']==counts and counts[7]==456 and result['axis_enabled_mask']==7
    assert backend.armed and backend.commissioning==expected and not expected.spindle_verified
    assert sdk.pkm_pwm_value(5)==0 and sdk.pkm_oc()&4==0 and sdk.pkm_submits()==0
    assert sdk.pkm_max_enable_mask()==7
    backend.disarm()
    assert backend.configuration()==approved


def test_native_actual_axis_change_blocks_before_prepare(native):
    backend,sdk,approved,expected=native_approved(native)
    sdk.pkm_axisconfig(3)
    before=sdk.pkm_writes()
    with pytest.raises(ConfigurationReviewRequired): perform(backend,expected,[0,0,0])
    assert sdk.pkm_writes()==before and sdk.pkm_max_enable_mask()==0 and not backend.armed


def test_native_emergency_without_watchdog_cannot_be_reset_by_projection(native):
    backend,sdk,approved,expected=native_approved(native)
    sdk.pkm_state(101)
    current=backend.configuration()
    assert current['failsafe_ticks']==0
    assert projected_preparation(current,expectation(current,spindle=True))==approved
    before=sdk.pkm_writes()
    with pytest.raises(PoKeysError,match='protected emergency'):
        perform(backend,expected,[0,0,0])
    assert sdk.pkm_writes()==before and sdk.pkm_max_enable_mask()==0 and not backend.armed


def test_native_change_after_projection_is_rejected_by_exact_precondition(native,monkeypatch):
    backend,sdk,approved,expected=native_approved(native)
    original=backend.prepare_configuration
    def changed(preparation,**kwargs):
        sdk.pkm_axisconfig(3)
        return original(preparation,**kwargs)
    monkeypatch.setattr(backend,'prepare_configuration',changed)
    before=sdk.pkm_writes()
    with pytest.raises(PoKeysError,match='Configuration changed'): perform(backend,expected,[0,0,0])
    assert sdk.pkm_writes()==before and sdk.pkm_max_enable_mask()==0 and not backend.armed
