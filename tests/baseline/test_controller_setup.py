"""Pure Machine-settings adoption; no device APIs or connections."""
import copy
import ctypes as C
import json
from pathlib import Path
from dataclasses import replace
import pytest

from contourcnc.controller_setup import adopt_controller_setup,controller_motor_limits
from contourcnc.enable_control import configuration_fingerprint,projected_preparation
from contourcnc.pokeys import ABI,Commissioning,PoKeysError

ROOT=Path(__file__).resolve().parents[1]
SPINDLE=dict(pwm_channel=5,pwm_pin_number=17,enable_pe_output=2,enable_pin=0,
    enable_active_high=True,direction_pin=0,cw_level=1,spindle_max_rpm=18000.)


@pytest.fixture
def setup():
    cfg=json.loads((ROOT/'docs/enable-mismatch-0.4.0.json').read_text(encoding='utf-8'))['reviewed']
    cfg['axes']=6; cfg['axis_config']=[129,131,131,0,0,0,0,0]
    cfg['switch_config']=[4,68,68,0,0,0,0,0]
    cfg['enable_inverted']=[0,1,1,0,0,0,0,0]
    cfg['max_speed'][:3]=[C.c_float(10.667).value]*3
    cfg['max_acceleration'][:3]=[C.c_float(.032).value]*3
    cfg['max_deceleration'][:3]=[C.c_float(.032).value]*3
    cfg['pwm_period']=2500; cfg['pwm_duty'][5]=0; cfg['pe_oc_outputs']=0
    cfg['fingerprint']=configuration_fingerprint(cfg)
    status=dict(abi=ABI,serial=10001,axes=6,connected=1,armed=0,faulted=0,engine_state=0,
        axis_enabled_mask=0,positions=[9840,4716,-2560,0,0,0,0,456],activated=1,
        slot_timing_raw=10,buffer_depth_raw=128,max_frequency_raw=125)
    previous=Commissioning(10001,745117146,axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True,spindle_verified=True,
        pe_output_failsafe_verified=True,spindle_start_delay=15.,spindle_stop_delay=15.,**SPINDLE)
    return cfg,status,previous


def adopt(setup,enabled=(True,True,True),**kwargs):
    cfg,status,previous=setup
    return adopt_controller_setup(cfg,status,previous,enabled_axes=enabled,
        steps_per_mm=[160.,160.,160.],**kwargs)


@pytest.mark.parametrize('mask',range(1,8))
def test_save_adopts_six_slots_and_motor_subset_without_changing_evidence(setup,mask):
    before=copy.deepcopy(setup)
    cfg,status,previous=setup
    result=adopt(setup,tuple(bool(mask&(1<<axis)) for axis in range(3)),spindle_setup=SPINDLE)
    assert result.axes==6 and result.controlled_axes_mask==mask
    assert result.fingerprint==projected_preparation(cfg,replace(result,fingerprint=cfg['fingerprint']))['fingerprint']
    assert result.fingerprint!=cfg['fingerprint']  # Expected OFF preparation changes 10 to20 kHz.
    for field in ('physical_estop_verified','direction_and_scale_verified','spindle_verified',
                  'pe_output_failsafe_verified','fault_inputs_reviewed','spindle_start_delay','spindle_stop_delay'):
        assert getattr(result,field)==getattr(previous,field)
    result.validate()
    assert setup==before


def test_reported_motor_limits_are_unit_converted_and_use_lower_deceleration(setup):
    cfg,_,_=setup
    limits=controller_motor_limits(cfg,[160]*3)
    assert limits.max_feed==pytest.approx([4000.125]*3,abs=.001)
    assert limits.acceleration==pytest.approx([200]*3,abs=.001)
    cfg['max_deceleration'][2]=C.c_float(.016).value
    cfg['fingerprint']=configuration_fingerprint(cfg)
    assert controller_motor_limits(cfg,[160]*3).acceleration[2]==pytest.approx(100,abs=.001)


def test_adoption_never_promotes_unverified_physical_flags(setup):
    cfg,status,previous=setup
    previous=replace(previous,physical_estop_verified=False,direction_and_scale_verified=False,
        spindle_verified=False,pe_output_failsafe_verified=False)
    result=adopt((cfg,status,previous))
    assert not any((result.physical_estop_verified,result.direction_and_scale_verified,
                    result.spindle_verified,result.pe_output_failsafe_verified))
    with pytest.raises(PoKeysError): result.validate()


def test_motion_only_review_uses_off_mapping_without_granting_spindle_permission(setup):
    cfg,status,previous=setup
    previous=Commissioning(previous.serial,previous.fingerprint,axes=8,
        physical_estop_verified=True,direction_and_scale_verified=True,fault_inputs_reviewed=True)
    result=adopt((cfg,status,previous),spindle_setup=SPINDLE)
    assert result.pwm_channel==-1 and not result.spindle_verified and not result.pe_output_failsafe_verified
    assert result.fingerprint==adopt(setup).fingerprint


@pytest.mark.parametrize('value',[(),(False,False,False),(True,True),(1,True,True),(True,True,True,False)])
def test_motor_selection_is_nonempty_and_explicit(setup,value):
    with pytest.raises(PoKeysError,match='at least one'): adopt(setup,value)


@pytest.mark.parametrize('change',['hash','serial','slots','abi','moving','enabled','counter_count','counter_type','timing','generator'])
def test_fresh_snapshot_and_stationary_status_are_required(setup,change):
    cfg,status,previous=setup
    if change=='hash': cfg['fingerprint']^=1
    elif change=='serial': status['serial']+=1
    elif change=='slots': status['axes']=8
    elif change=='abi': status['abi']=ABI-1
    elif change=='moving': status['streaming']=1
    elif change=='enabled': status['axis_enabled_mask']=1
    elif change=='counter_count': status['positions'].pop()
    elif change=='counter_type': status['positions'][7]=False
    elif change=='timing': status['slot_timing_raw']=20
    else:
        cfg['generator']=1; cfg['fingerprint']=configuration_fingerprint(cfg)
    with pytest.raises(PoKeysError): adopt(setup)


def test_changed_spindle_mapping_cannot_reuse_existing_test_results(setup):
    with pytest.raises(PoKeysError,match='Changed spindle mapping'):
        adopt(setup,spindle_setup={**SPINDLE,'enable_pe_output':3})
    cfg,_,_=setup; cfg['pwm_pin_number'][5]=18
    cfg['fingerprint']=configuration_fingerprint(cfg)
    with pytest.raises(PoKeysError,match='PWM pin'): adopt(setup)


@pytest.mark.parametrize('channel',['run','speed'])
def test_spindle_must_be_off_when_adopting_settings(setup,channel):
    cfg,_,_=setup
    if channel=='run': cfg['pe_oc_outputs']=4
    else: cfg['pwm_duty'][5]=250
    cfg['fingerprint']=configuration_fingerprint(cfg)
    with pytest.raises(PoKeysError,match='Stop the spindle'): adopt(setup)


def test_selected_motor_must_have_buffered_mode_and_positive_limits(setup):
    cfg,_,_=setup; cfg['axis_config'][2]=0
    cfg['fingerprint']=configuration_fingerprint(cfg)
    with pytest.raises(PoKeysError,match='Z motor'): adopt(setup)
    assert adopt(setup,(True,True,False)).controlled_axes_mask==3

