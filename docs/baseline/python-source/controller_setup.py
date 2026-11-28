"""Adopt the current controller setup when the operator saves Machine settings.

Pure functions: no discovery, connection, output command or file write. Saving
adopts an exact reviewed snapshot; it does not manufacture physical test results.
Enable still applies the existing guarded OFF/verify/arm transaction later.
"""
from dataclasses import dataclass,replace
import math

from .enable_control import configuration_fingerprint,projected_preparation
from .pokeys import ABI,Commissioning,PoKeysError


@dataclass(frozen=True)
class MotorLimits:
    max_feed: tuple[float,float,float]
    acceleration: tuple[float,float,float]


_SPINDLE_FIELDS=('pwm_channel','pwm_pin_number','enable_pin','enable_pe_output',
    'enable_active_high','direction_pin','cw_level','spindle_max_rpm','pwm_frequency_hz')


def _snapshot(snapshot):
    fingerprint=configuration_fingerprint(snapshot)
    if fingerprint!=snapshot['fingerprint']:
        raise PoKeysError('Controller snapshot fingerprint does not match its contents')
    if not 3<=snapshot['axes']<=8:
        raise PoKeysError('Controller must have 3 to 8 configured axis slots')
    return fingerprint


def controller_motor_limits(snapshot,steps_per_mm):
    """Convert SDK pulses/ms and pulses/ms² using the reviewed host calibration.

    grblHAL uses one acceleration limit for speeding up and slowing down, so
    use the smaller of the reported acceleration/deceleration values. These
    are configured values, not measurements of a motor's physical capability.
    """
    _snapshot(snapshot)
    if (not isinstance(steps_per_mm,(list,tuple)) or len(steps_per_mm)!=3 or
            any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or v<=0
                for v in steps_per_mm)):
        raise PoKeysError('Motor calibration requires three positive finite steps/mm values')
    feed=[]; acceleration=[]
    for axis in range(3):
        speed=snapshot['max_speed'][axis]
        accel=min(snapshot['max_acceleration'][axis],snapshot['max_deceleration'][axis])
        if speed<0 or accel<0:
            raise PoKeysError('Controller motor speed and acceleration limits cannot be negative')
        # PoKeysLib.h explicitly defines these in pulses/ms and pulses/ms/ms.
        feed.append(speed*60000/steps_per_mm[axis])
        acceleration.append(accel*1000000/steps_per_mm[axis])
    return MotorLimits(tuple(feed),tuple(acceleration))


def adopt_controller_setup(snapshot,status,previous:Commissioning,*,enabled_axes,steps_per_mm,spindle_setup=None):
    """Return the new approval for an explicitly saved current configuration.

    `previous` supplies existing physical E-stop, calibration, fault-input and
    spindle evidence. Every verification flag is preserved, never inferred
    from status or switched on. The caller must display/review the current
    settings before Save, and must not reuse calibration evidence after an
    unreviewed change to steps/mm. Motor enable choices affect runtime gating,
    not the global controller slot count or stored controller axis parameters.
    """
    _snapshot(snapshot)
    if not isinstance(previous,Commissioning):
        raise PoKeysError('Existing reviewed controller setup is required before adopting Machine settings')
    previous.validate(for_prepare=True)
    if (not isinstance(enabled_axes,(list,tuple)) or len(enabled_axes)!=3 or
            any(type(value) is not bool for value in enabled_axes) or not any(enabled_axes)):
        raise PoKeysError('Enable at least one XYZ motor using three on/off choices')
    mask=sum(1<<axis for axis,value in enumerate(enabled_axes) if value)
    if (not isinstance(status,dict) or type(status.get('abi')) is not int or status['abi']!=ABI or
            status.get('serial')!=previous.serial or status.get('axes')!=snapshot['axes']):
        raise PoKeysError('Fresh status and configuration must match the reviewed controller and ABI')
    if (not status.get('connected') or status.get('faulted') or status.get('armed') or
            status.get('engine_state') not in (0,101) or status.get('axis_enabled_mask',1) or
            any(status.get(key,False) for key in ('pending_motion','streaming','held','hold_pending',
                'probe_active','first_jog_active'))):
        raise PoKeysError('Save controller settings only while the controller is stopped and disabled')
    positions=status.get('positions')
    if (not isinstance(positions,(list,tuple)) or len(positions)!=8 or
            any(type(value) is not int or not -0x80000000<=value<=0x7fffffff for value in positions)):
        raise PoKeysError('Fresh status must include all eight valid position counters')
    if (status.get('activated')!=1 or status.get('slot_timing_raw')!=10 or
            not 1<=status.get('buffer_depth_raw',0)<=128 or
            status.get('max_frequency_raw',0)<previous.max_pulses_per_slot or
            snapshot['generator']&0x40 or snapshot['generator']&15==1):
        raise PoKeysError('Current controller timing or pulse generator is incompatible with buffered motion')
    limits=controller_motor_limits(snapshot,steps_per_mm)
    for axis in range(3):
        if not enabled_axes[axis]: continue
        flags=snapshot['axis_config'][axis]
        if not flags&1 or flags&(4|64):
            raise PoKeysError(f'{"XYZ"[axis]} motor must already be configured for buffered motion')
        if limits.max_feed[axis]<=0 or limits.acceleration[axis]<=0:
            raise PoKeysError(f'{"XYZ"[axis]} motor has no positive configured speed/acceleration limit')
    expected=replace(previous,axes=snapshot['axes'],controlled_axes_mask=mask,
                     fingerprint=snapshot['fingerprint'])
    if spindle_setup is not None:
        if not isinstance(spindle_setup,dict) or set(spindle_setup)-set(_SPINDLE_FIELDS):
            raise PoKeysError('Unsupported spindle mapping fields in Machine settings')
    if previous.pwm_channel>=0:
        if spindle_setup and any(getattr(previous,key)!=value for key,value in spindle_setup.items()):
            raise PoKeysError('Changed spindle mapping requires a separate review; existing spindle evidence was not reused')
        preparation=expected
    else:
        if not spindle_setup or spindle_setup.get('pwm_channel',-1)<0:
            raise PoKeysError('Keep the reviewed spindle OFF mapping before adopting Machine settings')
        preparation=replace(expected,**spindle_setup,spindle_verified=False,pe_output_failsafe_verified=False)
    preparation.validate(for_prepare=True)
    channel=preparation.pwm_channel
    if snapshot['pwm_pin_number'][channel]!=preparation.pwm_pin_number:
        raise PoKeysError('Current PWM pin differs from the reviewed spindle mapping')
    for pin in (preparation.enable_pin,preparation.direction_pin):
        if pin and (pin>snapshot['pin_count'] or snapshot['pin_function'][pin-1]!=4):
            raise PoKeysError('Reviewed spindle control pin is not configured as a digital output')
    if snapshot['pwm_duty'][channel]:
        raise PoKeysError('Stop the spindle before saving controller settings')
    if preparation.enable_pe_output>=0:
        active=bool(snapshot['pe_oc_outputs']&(1<<preparation.enable_pe_output))==preparation.enable_active_high
        if active: raise PoKeysError('Stop the spindle run output before saving controller settings')
    projected=projected_preparation(snapshot,preparation)
    return replace(expected,fingerprint=projected['fingerprint'])
