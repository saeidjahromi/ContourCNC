"""Home-in-place and pre-home jog integration; no physical controller I/O."""
from dataclasses import asdict
import copy
import pytest
from PySide6 import QtWidgets as W
from contourcnc import app as ui
from contourcnc.model import MachineConfig,Coordinates
from contourcnc.jogging import home_in_place,jogging_config
from contourcnc.keyboard_jog import jog_target
from test_ui import qt,window,wait
from test_controller_setup import setup

def test_home_changes_only_selected_coordinate_and_requires_all_three():
    cfg=MachineConfig(steps_per_mm=[160]*3)
    coords=Coordinates(machine=[61.5,29.475,-16])
    raw=[9840,4716,-2560,0,0,0,0,0]
    home_in_place(coords,cfg,raw,(0,))
    assert coords.machine==[0,29.475,-16] and coords.reference==[61.5,0,0]
    assert not coords.referenced
    home_in_place(coords,cfg,raw,(1,2))
    assert coords.machine==[0,0,0] and coords.reference==[61.5,29.475,-16]
    assert coords.referenced and raw==[9840,4716,-2560,0,0,0,0,0]

def test_only_unhomed_axes_get_relative_jog_range():
    cfg=MachineConfig();original=copy.deepcopy(cfg)
    adjusted=jogging_config(cfg,[0,0,0],[True,False,False])
    assert adjusted.minimum==[0,-800,-170] and adjusted.maximum==[566,800,170]
    assert cfg==original
    assert jog_target(adjusted,[0,0,0],2,1,300).end[2]==170
    with pytest.raises(ValueError,match='soft limit'):jog_target(adjusted,[0,0,0],0,-1,300)

def test_disabled_motor_cannot_get_a_jog_target():
    cfg=MachineConfig(enabled_axes=[True,False,True])
    with pytest.raises(ValueError,match='disabled'):jog_target(cfg,[0,0,0],1,1,300)

def test_main_jog_is_available_before_home_but_program_is_not(window):
    window.clear_home();window.enable();window.refresh()
    assert window.jog_mode.currentIndex()==1
    assert window.keyboard_toggle.isEnabled() and all(b.isEnabled() for b in window.jog_buttons)
    assert not window.start_btn.isEnabled()
    window.home(0);assert not window.coords.referenced
    window.home(1);window.home(2);assert window.coords.referenced

def test_home_does_not_run_motion_or_change_work_offsets(window):
    window.coords.machine=[20,30,-10];offset=list(window.coords.offset)
    window.clear_home();window.home()
    assert window.coords.machine==[0,0,0] and window.coords.reference==[20,30,-10]
    assert window.coords.offset==offset and not window.running and window.hardware is None

def test_normal_disable_retains_home_and_unverified_stop_warns(window):
    window.coords.referenced=True;window.coords.homed_axes=[True]*3
    window.disabled(preserve_home=True);assert window.coords.referenced
    window.disabled();assert window.coords.referenced and all(window.coords.homed_axes)
    assert window.position_warning

@pytest.mark.parametrize('change_scale',[False,True])
def test_connected_motor_save_adopts_current_slots_and_preserves_spindle_proof(window,qt,monkeypatch,setup,change_scale):
    snapshot,status,previous=setup
    class Backend:
        connected=True;armed=False;faulted=False;session_generation=10;commissioning=None
        def status(self,**kwargs):return status
        def configuration(self):return snapshot
        def close(self):pass
    class Dialog:
        def __init__(self,config,*a,**kwargs):
            self.config=copy.deepcopy(config);self.config.max_feed=[4000]*3
            if change_scale:self.config.steps_per_mm=[80]*3
        def exec(self):return W.QDialog.Accepted
    monkeypatch.setattr(ui,'MotorSettingsDialog',Dialog)
    window.hardware=Backend();window.simulation=False
    window.config.steps_per_mm=[160]*3;window.config.hardware=asdict(previous)
    window.setup();wait(qt,lambda:not window.busy)
    assert window.config.hardware['axes']==6 and window.config.max_feed==[4000]*3
    assert window.config.hardware['spindle_verified']
    assert window.config.hardware['direction_and_scale_verified'] is (not change_scale)
    assert not window.enabled and not window.hardware.armed
