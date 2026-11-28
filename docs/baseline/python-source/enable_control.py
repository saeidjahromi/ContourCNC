"""One explicitly confirmed Enable, with OFF preparation immediately before arm.

Never connects, retries, sends motion, or approves a changed configuration.
"""
import copy
import ctypes as C
import math
from dataclasses import replace
from .pokeys import ABI,Commissioning,MotionStopped,PoKeysError,_Config


class ConfigurationReviewRequired(PoKeysError):
    """A read-only comparison rejected a change outside approved preparation."""


def configuration_fingerprint(snapshot):
    """Hash exactly the zero-initialized ABI payload used by hash_config in C.

    Reject incomplete/malformed snapshots before ctypes can truncate integers,
    round floats or silently fill missing fields. This never contacts a device.
    """
    if not isinstance(snapshot,dict) or set(snapshot)!={name for name,_ in _Config._fields_}:
        raise PoKeysError('Controller configuration snapshot is incomplete or has an unsupported layout')
    value=_Config()
    for name,kind in _Config._fields_:
        item=snapshot[name]
        array=issubclass(kind,C.Array)
        scalar=kind._type_ if array else kind
        if array:
            if not isinstance(item,(list,tuple)) or len(item)!=kind._length_:
                raise PoKeysError(f'Invalid controller configuration array: {name}')
            items=item
        else: items=(item,)
        for element in items:
            if scalar is C.c_float:
                if (isinstance(element,bool) or not isinstance(element,(int,float)) or
                        not math.isfinite(element) or not math.isfinite(C.c_float(element).value) or
                        C.c_float(element).value!=element):
                    raise PoKeysError(f'Invalid float32 controller configuration: {name}')
            else:
                low,high=(-0x80000000,0x7fffffff) if scalar is C.c_int32 else (0,0xffffffff)
                if type(element) is not int or not low<=element<=high:
                    raise PoKeysError(f'Invalid integer controller configuration: {name}')
        setattr(value,name,kind(*items) if array else item)
    if value.abi!=ABI: raise PoKeysError('Controller configuration ABI is unsupported')
    fingerprint=2166136261
    for byte in bytes(value)[:_Config.fingerprint.offset]:
        fingerprint=((fingerprint^byte)*16777619)&0xffffffff
    return fingerprint


def projected_preparation(snapshot,expected):
    """Predict only pkc_prepare's OFF/protection changes, preserving all else.

    Native Prepare still validates and rereads the current exact fingerprint;
    this prediction does not replace its state, input, mapping or fault checks.
    """
    expected.validate(for_prepare=True)
    actual=configuration_fingerprint(snapshot)
    if snapshot['fingerprint']!=actual:
        raise PoKeysError('Controller configuration snapshot fingerprint does not match its contents')
    wanted=copy.deepcopy(snapshot)
    wanted['failsafe_ticks']=3; wanted['failsafe_peripherals']|=8
    channel=expected.pwm_channel
    if channel>=0:
        clock=wanted['pwm_clock_hz']
        if not clock or clock%expected.pwm_frequency_hz:
            raise PoKeysError('Controller PWM clock does not support the reviewed frequency')
        wanted['failsafe_peripherals']|=4
        wanted['failsafe_pwm'][channel]=0
        wanted['pwm_duty'][channel]=0; wanted['pwm_enabled'][channel]=1
        wanted['pwm_period']=clock//expected.pwm_frequency_hz
        if expected.enable_pe_output>=0:
            mask=1<<expected.enable_pe_output
            wanted['pe_oc_outputs']=(wanted['pe_oc_outputs']&~mask)|(0 if expected.enable_active_high else mask)
        for pin,level in ((expected.enable_pin,not expected.enable_active_high),
                          (expected.direction_pin,expected.cw_level)):
            if pin:
                wanted['failsafe_peripherals']|=1
                index,bit=divmod(pin-1,8); mask=1<<bit
                wanted['failsafe_io'][index]=(wanted['failsafe_io'][index]&~mask)|(mask if level else 0)
    wanted['fingerprint']=configuration_fingerprint(wanted)
    return wanted


def enable_reviewed(backend,expected:Commissioning,spindle_setup,known_counts,stop_event,*,session_generation):
    expected.validate()
    if expected.pwm_channel>=0:
        preparation=expected
    else:
        # A motion-only review does not give permission to turn the spindle
        # on. Its stored mapping is still needed for explicit OFF preparation.
        keys=('pwm_channel','pwm_pin_number','enable_pin','enable_pe_output',
              'enable_active_high','direction_pin','cw_level','spindle_max_rpm')
        if spindle_setup.get('pwm_channel',-1)<0:
            raise PoKeysError('Review the spindle OFF mapping before enabling the physical controller')
        preparation=replace(expected,**{k:spindle_setup[k] for k in keys if k in spindle_setup},
                            spindle_verified=False,pe_output_failsafe_verified=False)
    preparation.validate(for_prepare=True)
    prepared=False; armed_generation=None

    def check(generation=session_generation):
        if stop_event.is_set() or backend.session_generation!=generation:
            raise MotionStopped('Enable cancelled by Stop or a controller session change')
        if not backend.connected or backend.faulted:
            detail=getattr(backend,'last_error','')
            raise PoKeysError('Reconnect and review the controller before enabling'+(': '+detail if detail else ''))

    def idle(status):
        if (status.get('serial')!=expected.serial or status.get('faulted') or
                status.get('engine_state') not in (0,101) or status.get('axis_enabled_mask',1) or
                any(status.get(key,False) for key in ('pending_motion','streaming','held','hold_pending','probe_active','first_jog_active'))):
            raise PoKeysError('Enable requires a stationary disabled controller with an empty motion buffer')
        axes=status.get('axes')
        if type(axes) is not int or not 3<=axes<=8:
            raise PoKeysError(f'Controller reported an invalid configured-axis count: {axes!r}; expected 3 to 8 slots')
        counts=status.get('positions')
        if not isinstance(counts,(list,tuple)) or len(counts)!=8:
            received=f'{len(counts)} entries' if isinstance(counts,(list,tuple)) else type(counts).__name__
            raise PoKeysError(f'Controller returned invalid position counters: expected eight signed 32-bit integers; received {received}')
        invalid=[i+1 for i,v in enumerate(counts) if type(v) is not int or not -0x80000000<=v<=0x7fffffff]
        if invalid:
            raise PoKeysError(f'Controller returned invalid position counters in slots {invalid}; expected signed 32-bit integers')
        if axes!=expected.axes:
            if prepared:
                raise PoKeysError(
                    f'Controller axis slot count changed during preparation: current {axes}, reviewed {expected.axes}; '
                    'review the controller before enabling')
            raise ConfigurationReviewRequired(
                f'Controller configuration needs review before Enable: controller reports {axes} configured axis slots; '
                f'saved review expects {expected.axes}. Open Motor settings and Save '
                'to adopt the current configuration. No settings or position counters were changed.')
        return tuple(counts)

    try:
        check()
        if backend.armed: raise PoKeysError('Controller is already enabled')
        before=idle(backend.status(session_generation=session_generation)); check()
        if before[:3]!=tuple(known_counts):
            raise PoKeysError('Position changed before Enable; review the machine reference')
        current=backend.configuration(); check()
        projected=projected_preparation(current,preparation); check()
        if projected['fingerprint']!=expected.fingerprint:
            raise ConfigurationReviewRequired(
                f'Controller configuration needs review before Enable: current {current["fingerprint"]}, '
                f'approved {expected.fingerprint}, after outputs-OFF preparation {projected["fingerprint"]}. '
                'Open Motor settings and Save to adopt the current configuration.')
        # Only the precondition changes: native rechecks this exact fresh view.
        # The approved postcondition and commissioning flags remain unchanged.
        preparation=replace(preparation,fingerprint=current['fingerprint'])
        snapshot=backend.prepare_configuration(preparation,session_generation=session_generation)
        prepared=True; check()
        if (snapshot.get('fingerprint')!=expected.fingerprint or
                configuration_fingerprint(snapshot)!=expected.fingerprint):
            raise PoKeysError('Preparation changed controller settings. Review controller & spindle before enabling')
        after=idle(backend.status(session_generation=session_generation)); check()
        if before!=after:
            raise PoKeysError('Position counters changed during preparation; review the machine reference')
        backend.verify_configuration(expected,session_generation=session_generation); check()
        status=backend.arm(session_generation=session_generation)
        armed_generation=status['session_generation']; check(armed_generation)
        if tuple(status.get('positions',()))!=before:
            raise PoKeysError('Position counters changed while enabling; review the machine reference')
        return status
    except BaseException as cause:
        # An obsolete worker must never stop a newer session. Read-only
        # preflight rejection does not issue an unnecessary controller Stop.
        cleanup_generation=armed_generation if armed_generation is not None else session_generation if prepared else None
        if cleanup_generation is not None:
            try: backend.disarm_if_current(cleanup_generation)
            except Exception as cleanup:
                raise PoKeysError(f'{cause}. STOP/OFF could not be confirmed: {cleanup}. Use the physical E-stop.') from cause
        raise
