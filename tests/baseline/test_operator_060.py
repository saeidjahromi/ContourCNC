"""Operator fixes use simulation/native planner only, never real devices."""
from dataclasses import asdict,replace
from pathlib import Path
import pytest
from PySide6 import QtCore as C,QtGui as G,QtTest as T,QtWidgets as W
from contourcnc import app as ui
from contourcnc.model import MachineConfig
from contourcnc.planner import plan,PlanError,config_signature
from contourcnc.mdi import plan_command
from contourcnc.recovery import recovery_config_compatible
from test_ui import qt,window,wait


def test_touch_off_mode_accepts_new_tool_without_changing_saved_table():
    cfg=MachineConfig(tool_length_mode='touch_off',tool_lengths={'16':7.})
    job=plan('T15M6\nG43H15\nG1X.1Z-1F300',cfg,[0,0,0],[0,0,0])
    try:
        assert job.end==(.1,0.,-1.) and job.tool_numbers==(15,)
        assert cfg.tool_lengths=={'16':7.}
        assert config_signature(cfg)!=config_signature(replace(cfg,tool_length_mode='table'))
    finally:job.path.unlink(missing_ok=True)
    with pytest.raises(PlanError,match='Tool 15'):plan('T15M6\nG1X.1F300',replace(cfg,tool_length_mode='table'),[0,0,0],[0,0,0])


def test_legacy_zero_length_recovery_is_equivalent_but_nonzero_or_scale_change_is_not():
    old=MachineConfig(tool_lengths={'16':0.});new=replace(old,tool_length_mode='touch_off')
    source='T16M6\nG43H16\nG1X1F300'
    assert recovery_config_compatible(asdict(old),new,source)
    assert not recovery_config_compatible(asdict(replace(old,tool_lengths={'16':10.})),new,source)
    assert not recovery_config_compatible(asdict(old),replace(new,steps_per_mm=[160]*3),source)


def test_preview_blocker_is_rendered_in_canvas_and_new_touch_off_preview_succeeds(window,qt):
    window.editor.setPlainText('T15M6\nG1X.1F300');window.generate();wait(qt,lambda:not window.busy)
    assert 'Tool 15' in window.toolpath.notice and window.run_state.text()=='Preview blocked'
    window.config.tool_length_mode='touch_off';window.generate();wait(qt,lambda:not window.busy)
    assert window.current_plan and window.toolpath.points and window.toolpath.notice==''


def test_console_keeps_coordinates_left_cycles_under_preview_and_jog_right(window,qt):
    window.resize(1100,750);qt.processEvents()
    assert not window.findChildren(W.QScrollArea)
    left=lambda widget:widget.mapTo(window,C.QPoint()).x()
    top=lambda widget:widget.mapTo(window,C.QPoint()).y()
    assert left(window.machine_labels[0])<left(window.toolpath)<left(window.jog_controls)
    assert top(window.toolpath)<top(window.stop_btn)<top(window.tabs)
    assert top(window.jog_controls)<top(window.feed)<top(window.spindle_rpm)
    for index in range(window.tabs.count()):
        window.tabs.setCurrentIndex(index);qt.processEvents()
        assert window.stop_btn.isVisible() and window.machine_labels[0].isVisible() and window.toolpath.isVisible()
    window.editor.setPlainText('\n'.join(f'G1X{i}' for i in range(300)))
    window.tabs.setCurrentWidget(window.code_tab);qt.processEvents()
    before=window.editor.verticalScrollBar().value();window.page_text(window.editor,1)
    assert window.editor.verticalScrollBar().value()>before


def test_speed_entry_enter_returns_jog_focus_without_wheel_or_arrow_value_changes(window,qt):
    window.config.max_feed=[4000]*3;window.jog_feed.setMaximum(4000)
    window.enable();window.keyboard_toggle.setChecked(True)
    qt.processEvents()
    editor=window.jog_feed.editor;editor.setFocus();editor.selectAll();T.QTest.keyClicks(editor,'1250')
    T.QTest.keyClick(editor,C.Qt.Key_Return);qt.processEvents()
    assert window.jog_feed.value()==1250 and W.QApplication.focusWidget() is window
    assert window.keyboard_toggle.text()=='Keyboard jog' and window.keyboard_toggle.isChecked()
    editor.setFocus();value=editor.value();T.QTest.keyClick(editor,C.Qt.Key_Up)
    assert editor.value()==value and not window.running
    wheel=G.QWheelEvent(C.QPointF(10,10),C.QPointF(10,10),C.QPoint(),C.QPoint(0,120),C.Qt.NoButton,C.Qt.NoModifier,C.Qt.NoScrollPhase,False)
    W.QApplication.sendEvent(editor,wheel);assert editor.value()==value
    window.keyboard_toggle.setChecked(False);assert window.keyboard_toggle.text()=='Keyboard jog' and not window.keyboard_toggle.isChecked()


def test_mdi_uses_work_fixture_and_bounds_without_changing_file_or_recovery(window,qt,tmp_path):
    window.enable();window.coords.offset=[1,2,-10]
    window.editor.setPlainText('G1X20F300');original=window.editor.toPlainText()
    recovery=tmp_path/'recovery'/'sentinel';recovery.parent.mkdir();recovery.write_text('previous job')
    window.mdi_input.setText('G0 X0 Y0 Z0');window.review_mdi();wait(qt,lambda:not window.busy)
    assert window.mdi_plan.end==(1.,2.,-10.) and window.mdi_run_btn.isEnabled()
    window.execute_mdi();wait(qt,lambda:not window.busy,timeout=10)
    assert window.coords.machine==[1.,2.,-10.] and window.editor.toPlainText()==original
    assert recovery.read_text()=='previous job' and not (recovery.parent/'current.json').exists()
    window.mdi_input.setText('G0 X600');window.review_mdi();wait(qt,lambda:not window.busy,timeout=20)
    assert window.mdi_plan is None and 'Command blocked' in window.mdi_info.text()
    with pytest.raises(PlanError,match='spindle'):plan_command('M3 S18000',window.config,[0,0,0],[0,0,0],300)


def test_resume_offers_saved_block_without_moving_or_enabling(window,qt):
    from contourcnc.recovery import RecoveryJournal
    job=plan('G1X1F300\nX2\nX3',window.motion_config(),[0,0,0],[0,0,0])
    journal=RecoveryJournal(ui.data_directory()/'recovery',job,window.motion_config(),True,[0,0,0])
    journal.close('Simulated power loss before first submitted line')
    window.refresh_recovery();assert window.tabs.currentWidget() is window.recovery_tab
    window.load_recovery();wait(qt,lambda:not window.busy)
    assert window.restart_original and window.restart_line.value()==1
    assert 'suggested line 1' in window.recovery_info.text()
    assert window.coords.machine==[0,0,0] and not window.enabled and not window.running
    assert window.current_plan is None and window.recovery_review_btn.isEnabled()


def test_resume_restores_reviewed_work_offsets_without_changing_home(window,qt,monkeypatch):
    from contourcnc.recovery import RecoveryJournal
    job=plan('G1X1F300',window.motion_config(),[0,0,0],[0,0,0])
    journal=RecoveryJournal(ui.data_directory()/'recovery',job,window.motion_config(),True,[0,0,0]);journal.close('Interrupted')
    window.simulation_offsets['G54']=[20,30,-10];window.coords.offset=[20,30,-10]
    window.coords.reference=[7,8,9]
    prompts=[]
    def accept(*args):prompts.append(args[2]);return W.QMessageBox.Ok
    monkeypatch.setattr(W.QMessageBox,'question',accept)
    window.load_recovery();wait(qt,lambda:not window.busy)
    assert prompts and 'Restore these work offsets' in prompts[0]
    assert window.coords.offset==[0,0,0] and window.coords.reference==[7,8,9]
    assert window.restart_original and not window.enabled


def test_hardware_recovery_rejects_simulation_before_offering_fixture_restore(window,monkeypatch):
    from contourcnc.recovery import RecoveryJournal
    job=plan('G1X1F300',window.motion_config(),[0,0,0],[0,0,0])
    journal=RecoveryJournal(ui.data_directory()/'recovery',job,window.motion_config(),True,[0,0,0]);journal.close('Interrupted')
    window.simulation=False;window.config.set_work_offset([20,30,-10]);window.coords.offset=[20,30,-10]
    monkeypatch.setattr(W.QMessageBox,'question',lambda *args:pytest.fail('Rejected record must not offer fixture mutation'))
    window.load_recovery()
    assert 'simulation record' in window.status.text()
    assert window.config.get_work_offset()==[20,30,-10] and window.coords.offset==[20,30,-10]


@pytest.mark.parametrize('acknowledged',[False,True])
def test_stop_reference_requires_positive_same_session_stop_evidence(window,qt,monkeypatch,acknowledged):
    from contourcnc.model import Coordinates
    status=dict(connected=True,serial=10001,engine_state=0,axis_enabled_mask=0,positions=[100,200,300,0,0,0,0,0])
    class Backend:
        connected=True;armed=True;faulted=False;session_generation=2;commissioning=None
        def disarm(self):self.armed=False;self.session_generation+=1
        def status(self,**kwargs):return dict(status)
        def diagnostics(self):return dict(available=True,stop_confirmed=acknowledged,last_positions=status['positions'])
        def close(self):self.connected=False
    backend=Backend();window.hardware=backend;window.simulation=False;window.config.device_serial=10001
    window.coords=Coordinates(machine=[.5,1,1.5],offset=[0,0,0],reference=[0,0,0],referenced=True,homed_axes=[True]*3)
    window.reference_store.checkpoint(window.config,window.coords,status)
    window.reference_store.mark_uncertain('Moving');window.reference_continuity=True;window.enabled=True
    window.request_disarm();wait(qt,lambda:not window.stopping)
    assert window.reference_continuity is acknowledged and window.coords.referenced
    assert bool(window.position_warning) is (not acknowledged)
    assert window.reference_store.load().clean is acknowledged


def test_disconnect_releases_connection_when_reference_save_fails(window,qt,monkeypatch):
    class Backend:
        connected=True;armed=False;faulted=False;session_generation=1;commissioning=None
        def status(self,**kwargs):return dict(engine_state=0,positions=[0]*8)
        def disconnect(self):self.connected=False
        def close(self):self.connected=False
    backend=Backend();window.hardware=backend;window.simulation=False
    def fail(*args,**kwargs):raise OSError('Injected disk full')
    monkeypatch.setattr(window,'checkpoint_reference',fail)
    window.connect_device();wait(qt,lambda:not window.busy)
    assert not backend.connected and 'Injected disk full' in window.status.text()
