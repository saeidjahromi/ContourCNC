"""Operator coordinates, file controls and explicit air-run UI. No real device."""
import copy
from PySide6 import QtWidgets as W
import pytest
from contourcnc import app as ui,model
from test_ui import qt,window,wait,ReviewBackend

def test_physical_work_zero_available_before_home_without_moving(window):
    window.simulation=False;window.hardware=ReviewBackend();window.clear_home()
    window.coords.machine=[32.5,21,-16];window.refresh()
    assert all(b.isEnabled() for b in window.zero_buttons)
    window.zero(2)
    assert window.coords.work==[32.5,21,0] and window.coords.machine==[32.5,21,-16]
    assert window.config.get_work_offset()==[0,0,-16] and not window.coords.referenced
    assert window.dros[2].text()=='0.000' and window.machine_labels[2].text()=='-16.000'
    assert 'Z -16.000' in window.offset_summary.text()

def test_click_work_value_sets_nonzero_z_and_keeps_machine_position(window,monkeypatch):
    window.coords.machine=[0,0,-25];window.clear_home()
    monkeypatch.setattr(W.QInputDialog,'getDouble',lambda *a:(10.,True))
    window.edit_work(2)
    assert window.coords.work[2]==10 and window.coords.offset[2]==-35
    assert window.coords.machine[2]==-25 and not window.coords.referenced

def test_home_preserves_work_zero_created_before_home_but_not_other_saved_fixtures(window):
    window.simulation_offsets['G55']=[12,15,-40]
    window.clear_home();window.coords.machine=[20,30,-10];window.zero_all()
    assert window.coords.work==[0,0,0]
    window.home()
    assert window.coords.work==[0,0,0] and window.coords.machine==[0,0,0]
    assert window.simulation_offsets['G55']==[12,15,-40]
    assert window.simulation_offsets['G54']==[0,0,0]

def test_work_zero_blocked_during_motion(window):
    window.coords.machine=[1,2,-3];window.running=True;before=copy.deepcopy(window.coords)
    window.zero_all();window.zero(2)
    assert window.coords==before
    window.running=False

def test_close_file_removes_preview_restart_and_highlight_without_coordinate_changes(window,qt):
    window.editor.setPlainText('G1X0.1F300');window.generate();wait(qt,lambda:not window.busy)
    old_path=window.current_plan.path;window.editor.mark_line(1);window.restart_line.setValue(3)
    window.enable();before=copy.deepcopy(window.coords);window.close_file()
    assert not window.editor.toPlainText() and window.editor.run_line==0 and not window.toolpath.points
    assert window.current_plan is None and window.restart_original is None and not old_path.exists()
    assert window.restart_line.value()==1 and window.coords==before and window.enabled

def test_keyboard_button_and_motion_labels_are_unambiguous(window):
    assert isinstance(window.keyboard_toggle,W.QPushButton) and window.keyboard_toggle.isCheckable()
    window.enable();window.keyboard_toggle.click();assert window.keyboard_toggle.text()=='Keyboard jog' and window.keyboard_toggle.isChecked()
    window.keyboard_toggle.click();assert window.keyboard_toggle.text()=='Keyboard jog' and not window.keyboard_toggle.isChecked()
    assert window.enable_btn.text()=='Reset' and window.stop_btn.text()=='Cycle stop'
    assert window.start_btn.text()=='Cycle start'

def test_air_run_blocks_manual_start_and_cannot_change_during_run(window):
    window.enable();window.air_run.setChecked(True);window.spindle(True)
    assert window.rpm==0 and not window.spindle_start.isEnabled()
    window.running=True;window.air_run.setChecked(False)
    assert window.air_run.isChecked()
    window.running=False

def test_air_mode_is_captured_for_run_and_record(window,qt,monkeypatch):
    from contourcnc.recovery import read_recovery
    captured=[]
    original=ui.run_live
    def run(*args,**kwargs):
        captured.append(kwargs['spindle_inhibited']);return original(*args,**kwargs)
    monkeypatch.setattr(ui,'run_live',run)
    window.editor.setPlainText('M3S9000\nG1X0.1F300\nM5');window.generate();wait(qt,lambda:not window.busy)
    window.air_run.setChecked(True);window.enable();window.run_program();wait(qt,lambda:not window.busy)
    assert window.completed_runs==1 and window.rpm==0 and captured==[True]
    record=read_recovery(ui.data_directory()/'recovery');assert record['job']['spindle_inhibited']
    window.enabled=False;window.air_run.setChecked(False);window.load_recovery();wait(qt,lambda:not window.busy)
    assert window.air_run.isChecked() and not window.enabled

def test_unhomed_z_step_can_cross_temporary_zero(window,qt):
    window.clear_home();window.enable();window.jog(2,1);wait(qt,lambda:window.completed_runs==1)
    assert window.coords.machine[2]==.1 and window.enabled and not window.coords.referenced

def test_homed_z_step_rejection_keeps_reference_and_enable(window,qt):
    window.enable();window.jog(2,1);wait(qt,lambda:not window.busy)
    assert window.coords.machine==[0,0,0] and window.enabled and window.coords.referenced
    assert window.run_state.text()=='Jog blocked'

@pytest.mark.parametrize('changed',[False,True])
def test_idle_stop_preserves_home_only_when_readback_unchanged(window,qt,changed):
    class Backend(ReviewBackend):
        armed=True
        def diagnostics(self):return dict(available=True,stop_confirmed=True,last_positions=self.status()['positions'])
        def status(self,**kwargs):
            value=super().status(**kwargs)
            if changed:value['positions'][0]=10
            return value
    window.hardware=Backend();window.simulation=False;window.enabled=True
    window.stop();wait(qt,lambda:not window.jobs)
    assert not window.enabled and not window.hardware.armed
    assert window.coords.referenced
    assert bool(window.position_warning) is changed
