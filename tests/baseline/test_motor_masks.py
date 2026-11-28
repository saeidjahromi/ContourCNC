"""Motor selection is enforced at the native boundary; compiled mock only."""
import ctypes as C
from pathlib import Path
from dataclasses import replace
import pytest

from contourcnc.pokeys import Commissioning,CtypesTransport,PoKeysBackend,PoKeysError,ProbeMapping

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def native():
    path=ROOT/'native/bin/ContourPoKeysMock.dll'
    if not path.exists(): pytest.skip('Build the native mock first')
    transport=CtypesTransport(path); sdk=C.CDLL(str(ROOT/'native/bin/PoKeysMock.dll'))
    sdk.pkm_reset(); transport.connect_ethernet('192.168.1.2',12345)  # C struct only, no sockets.
    sdk.pkm_axes(6); sdk.pkm_extra_position(456)
    cfg=transport.configuration()
    expected=Commissioning(12345,cfg['fingerprint'],axes=6,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True)
    try: yield transport,sdk,cfg,expected
    finally: transport.close()


@pytest.mark.parametrize('mask',range(1,8))
def test_native_subset_enables_only_selected_motors_and_restores_after_stop(native,mask):
    transport,sdk,cfg,expected=native
    transport.verify(replace(expected,controlled_axes_mask=mask)); transport.arm()
    assert transport.status()['axis_enabled_mask']==mask
    assert sdk.pkm_max_enable_mask()==mask
    for axis in range(6):
        flags=sdk.pkm_hardware_config(axis)
        assert flags&128
        assert bool(flags&1)==bool(mask&(1<<axis))
    row=tuple((axis+1) if mask&(1<<axis) else 0 for axis in range(6))
    assert transport.submit([row],6)==1
    transport.finish_motion()
    assert transport.status()['positions']==list(row)+[0,456]
    transport.disarm()
    assert transport.configuration()==cfg
    assert sdk.pkm_unsafe_restore()==0


@pytest.mark.parametrize('axis',range(3))
def test_native_rejects_disabled_axis_before_any_motion_submission(native,axis):
    transport,sdk,cfg,expected=native
    mask=7^(1<<axis)
    transport.verify(replace(expected,controlled_axes_mask=mask)); transport.arm()
    row=[0]*6; row[axis]=1
    with pytest.raises(PoKeysError,match='uncontrolled'): transport.submit([row],6)
    assert sdk.pkm_submits()==0 and sdk.pkm_max_enable_mask()==mask
    assert transport.status()['armed']==0


def test_subset_does_not_hide_fault_on_disabled_axis(native):
    transport,sdk,cfg,expected=native
    sdk.pkm_axis_state(2,20)
    with pytest.raises(PoKeysError,match='free of faults'):
        transport.verify(replace(expected,controlled_axes_mask=3))
    assert sdk.pkm_writes()==0


def test_native_disabled_z_probe_rejected_before_probe_io(native):
    transport,sdk,cfg,expected=native
    expected=replace(expected,controlled_axes_mask=3)
    transport.verify(expected); transport.arm()
    before=sdk.pkm_writes()
    with pytest.raises(PoKeysError,match='Z motor is disabled'):
        transport.probe_start(ProbeMapping(19,True,True),[(0,0,-1,0,0,0)],6,1)
    assert sdk.pkm_writes()==before and sdk.pkm_submits()==0


def test_native_disabled_first_jog_motor_rejected_before_output_io(native):
    transport,sdk,cfg,expected=native
    with pytest.raises(PoKeysError,match='first-jog motor is disabled'):
        transport.first_jog_start(replace(expected,controlled_axes_mask=3),[(0,0,-1,0,0,0)],2,True,
            pulse_limit=1,frame_limit=1,min_pulse_spacing=1)
    assert sdk.pkm_writes()==0 and sdk.pkm_submits()==0


def test_subset_failed_stop_cannot_restore_disabled_axis_flags(native):
    transport,sdk,cfg,expected=native
    transport.verify(replace(expected,controlled_axes_mask=1)); transport.arm()
    sdk.pkm_refuse_stop(1)
    with pytest.raises(PoKeysError): transport.disarm()
    assert not sdk.pkm_hardware_config(1)&1 and not sdk.pkm_hardware_config(2)&1
    assert sdk.pkm_unsafe_restore()==0 and sdk.pkm_max_enable_mask()==1
    sdk.pkm_refuse_stop(0)


def test_python_disabled_probe_rejects_before_native_probe_start(native,monkeypatch):
    transport,sdk,cfg,expected=native
    backend=PoKeysBackend(transport); backend.connected=True
    backend.verify_configuration(replace(expected,controlled_axes_mask=3)); backend.arm()
    called=[]
    monkeypatch.setattr(transport,'probe_start',lambda *args:called.append(args))
    with pytest.raises(PoKeysError,match='Z motor is disabled'):
        backend.probe_z(ProbeMapping(19,True,True),[(0,0,-1,0,0,0)],max_pulses=1)
    assert called==[] and sdk.pkm_submits()==0
