import ctypes
import json
import os
import threading
import time
import pytest
from contourcnc.model import MachineConfig, resources
from contourcnc.pokeys import CtypesTransport, PoKeysBackend, MotionStopped
from contourcnc.reference_jog import reference_step, ReferenceJogWindow

@pytest.fixture
def config():
    cfg=MachineConfig(); cfg.apply_preset(resources()/'presets/pokeys-10001.json')
    return cfg

@pytest.mark.parametrize('axis,direction',[(a,d) for a in range(3) for d in (-1,1)])
@pytest.mark.parametrize('slots',[3,6,8])
def test_unreferenced_native_step_can_cross_counter_zero(config,tmp_path,axis,direction,slots):
    mock=ctypes.CDLL(str(resources()/'native/bin/PoKeysMock.dll'))
    mock.pkm_reset(); mock.pkm_serial(10001)
    backend=PoKeysBackend(CtypesTransport(resources()/'native/bin/ContourPoKeysMock.dll'))
    connect=backend.connect_discovered
    def connected(device):
        connect(device); mock.pkm_axes(slots); mock.pkm_emergency_pin(0)
        # Exactly the restrictive flags left after the real cable-loss test.
        for i,v in enumerate([129,131,131,128,128,128,128,128]): mock.pkm_axisconfig_at(i,v)
        return backend.status()
    backend.connect_discovered=connected
    before=(config.minimum.copy(),config.maximum.copy(),config.hardware.copy())
    result=reference_step(config,axis,direction,1.,threading.Event(),tmp_path/'step.json',
                          operator_ready=True,backend=backend)
    expected=[0]*8; expected[axis]=direction*160
    assert result['passed'] and result['native_test']['after']['positions']==expected
    assert result['native_test']['after']['engine_state']==0
    assert result['native_test']['after']['axis_enabled_mask']==0
    assert (config.minimum,config.maximum,config.hardware)==before
    assert not backend.connected and not backend.armed
    assert mock.pkm_pwm_value(5)==mock.pkm_oc()&4==0

def test_reference_step_stop_and_readiness_are_independent_of_normal_enable(config,tmp_path):
    with pytest.raises(ValueError,match='readiness'):
        reference_step(config,0,1,1.,threading.Event(),tmp_path/'unapproved.json')
    stop=threading.Event(); stop.set()
    with pytest.raises(MotionStopped):
        reference_step(config,0,1,1.,stop,tmp_path/'stopped.json',simulation=True)
    result=json.loads((tmp_path/'stopped.json').read_text())
    assert not result['passed'] and not result['reference_established']
    assert config.hardware=={}

def test_reference_positioning_ui_is_inert_and_stop_cancels_step(config,tmp_path,monkeypatch):
    os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
    from PySide6 import QtWidgets as W
    from contourcnc import reference_jog
    app=W.QApplication.instance() or W.QApplication([])
    monkeypatch.setattr(reference_jog,'data_directory',lambda:tmp_path)
    def forbidden(*args): raise AssertionError('Simulation must not contact hardware')
    monkeypatch.setattr(reference_jog,'CtypesTransport',forbidden)
    window=ReferenceJogWindow(config); window.show(); app.processEvents()
    window.mode.setCurrentIndex(1)
    assert not any(b.isEnabled() for b in window.jogs)
    window.ready.setChecked(True)
    assert all(b.isEnabled() for b in window.jogs)
    window.distance.setCurrentIndex(2)
    assert not window.ready.isChecked()
    window.mode.setCurrentIndex(0)
    window.jogs[0].click()
    assert window.active
    assert not any(b.isEnabled() for b in window.jogs)
    window.stop_button.click()
    deadline=time.monotonic()+2
    while window.active and time.monotonic()<deadline:
        app.processEvents(); time.sleep(.01)
    assert not window.active and window.stop_event.is_set()
    result=json.loads(next((tmp_path/'reference-positioning').glob('*.json')).read_text())
    assert not result['passed'] and not result['reference_established']
    window.close()
