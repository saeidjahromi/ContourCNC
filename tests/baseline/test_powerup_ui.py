"""Power-up review feedback; UI and fake backends only."""
from dataclasses import asdict
from PySide6 import QtWidgets as W
import pytest
from contourcnc import app as ui
from contourcnc.enable_control import ConfigurationReviewRequired
from contourcnc.pokeys import Commissioning
from test_ui import qt,window,wait,ReviewBackend


def test_prepare_uses_recorded_off_mapping_without_spindle_on_approval(window):
    window.config.spindle_setup=dict(pwm_channel=5,pwm_pin_number=17,enable_pin=0,
        enable_pe_output=2,direction_pin=0,enable_active_high=True,cw_level=1,spindle_max_rpm=18000)
    window.config.hardware=asdict(Commissioning(12345,42,axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True))
    before=window.config.hardware.copy()
    assert window.hardware_defaults()['pwm_channel']==-1
    values=window.preparation_defaults()
    assert values['pwm_channel']==5 and values['pwm_pin_number']==17 and values['enable_pe_output']==2
    assert not values['spindle_verified'] and not values['pe_output_failsafe_verified']
    assert window.config.hardware==before
    dialog=ui.HardwareDialog({'axes':8,'fingerprint':42,'failsafe_ticks':0,'pwm_pin_number':[22,21,20,19,18,17]},12345,values,window,prepare=True)
    assert dialog.spindle_mode.isChecked() and dialog.pwm.currentData()==5 and dialog.run_output.currentData()==2
    dialog.fault_review.setChecked(True); dialog.save()
    assert dialog.result()==W.QDialog.Accepted and not dialog.expected.spindle_verified


@pytest.mark.parametrize('faulted',[False,True])
def test_review_only_rejection_preserves_reference_only_in_same_healthy_session(window,qt,monkeypatch,faulted):
    backend=ReviewBackend(); window.hardware=backend; window.simulation=False
    window.config.hardware=asdict(Commissioning(12345,42,axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True))
    window.coords.referenced=True; window.coords.machine=[0,0,0]
    monkeypatch.setattr(W.QMessageBox,'question',lambda *a:W.QMessageBox.Yes)
    def rejected(*args,**kwargs):
        backend.faulted=faulted
        raise ConfigurationReviewRequired('Controller configuration needs review before Enable: setup changed. Prepare controller, then Review controller & spindle.')
    monkeypatch.setattr(ui,'enable_reviewed',rejected)
    window.enable(); wait(qt,lambda:not window.busy)
    assert not window.enabled and window.coords.referenced
    assert bool(window.position_warning) is faulted
    assert 'configuration needs review' in window.banner.text()
    if not faulted: assert window.run_state.text()=='Review setup'
