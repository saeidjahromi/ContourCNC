import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import time
import pytest
from PySide6 import QtWidgets as W
from contourcnc import app as ui
from contourcnc import model, planner

@pytest.fixture(scope='session')
def qt():
    return W.QApplication.instance() or W.QApplication([])

@pytest.fixture
def window(qt,tmp_path,monkeypatch):
    monkeypatch.setattr(model,'data_directory',lambda:tmp_path)
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    monkeypatch.setattr(ui,'data_directory',lambda:tmp_path)
    w=ui.MainWindow(); w.show()
    yield w
    w.stop_event.set()
    wait(qt,lambda:not w.busy)
    w.close(); qt.processEvents()

def wait(qt,predicate,timeout=8):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        qt.processEvents()
        if predicate(): return
        time.sleep(.005)
    assert predicate(),'GUI task did not complete'

def test_startup_never_connects(window):
    assert window.hardware is None and window.simulation
    assert not window.enabled and not window.start_btn.isEnabled()

def test_generate_run_zero_and_regenerate(window,qt):
    window.editor.setPlainText('G21G90\nG1X0.1F300')
    window.generate(); wait(qt,lambda:not window.busy)
    assert window.current_plan and window.current_plan.end[0]==.1
    window.enable(); window.run_program(); wait(qt,lambda:not window.busy)
    assert window.coords.machine[0]==.1 and window.completed_runs==1
    window.zero(0)
    assert window.coords.work[0]==0 and window.coords.machine[0]==.1
    window.generate(); wait(qt,lambda:not window.busy)
    assert window.current_plan.end[0]==.2

def test_stop_aborts_without_restart(window,qt):
    window.editor.setPlainText('G1X20F300'); window.generate(); wait(qt,lambda:not window.busy)
    window.enable(); window.run_program()
    wait(qt,lambda:window.coords.machine[0]>.01)
    window.stop(); wait(qt,lambda:not window.busy)
    assert window.coords.machine[0]<20 and not window.enabled and window.completed_runs==0
    window.enable(); window.run_program()
    assert window.current_plan is None and not window.running

def test_jog_stays_inside_limits(window,qt):
    window.enable(); window.jog(0,-1); wait(qt,lambda:not window.busy)
    assert window.coords.machine[0]==0 and 'soft limit' in window.error_message

def test_stop_during_jog_planning_never_starts_move(window,qt):
    window.enable(); window.jog(0,1); window.stop()
    wait(qt,lambda:not window.busy); qt.processEvents(); time.sleep(.02); qt.processEvents()
    assert window.coords.machine==[0,0,0] and not window.running and window.completed_runs==0

def test_invalid_code_disables_run(window,qt):
    window.editor.setPlainText('G1X1F300'); window.generate(); wait(qt,lambda:not window.busy)
    window.enable(); assert window.start_btn.isEnabled()
    window.editor.setPlainText('M6'); assert not window.start_btn.isEnabled()
    window.generate(); wait(qt,lambda:not window.busy)
    assert window.current_plan is None and not window.start_btn.isEnabled()

def test_machine_preset_requires_save_and_does_not_commission(window):
    window.config.hardware={'fingerprint':123,'physical_estop_verified':True}
    dialog=ui.SettingsDialog(window.config,window)
    dialog.load_preset()
    assert window.config.steps_per_mm==[200,200,200]
    assert dialog.config.steps_per_mm==[160,160,160]
    assert dialog.config.hardware=={}
    assert dialog.config.spindle_setup['enable_pe_output']==2
    assert dialog.config.spindle_setup['spindle_max_rpm']==18000
    assert window.hardware is None
    dialog.reject()

def test_preset_rejects_different_controller_without_changing_config():
    config=model.MachineConfig(device_serial=12345)
    with pytest.raises(ValueError,match='different controller'):
        config.apply_preset(model.resources()/'presets/pokeys-10001.json')
    assert config.steps_per_mm==[200,200,200] and config.device_serial==12345

def test_disarmed_status_heartbeat_continues_during_dialog_task(window,qt):
    class ReadOnlyBackend:
        connected=True
        armed=False
        commissioning=None
        reads=0
        def status(self):
            self.reads+=1
            return {'positions':[0]*8,'faulted':False}
        def close(self): pass
    backend=ReadOnlyBackend()
    window.hardware=backend; window.simulation=False; window.busy=True
    window.poll()
    wait(qt,lambda:not window.polling)
    window.busy=False
    assert backend.reads>=1 and not window.enabled

def controller_dialog(window,prepare=False):
    config=model.MachineConfig()
    config.apply_preset(model.resources()/'presets/pokeys-10001.json')
    snapshot={'axes':8,'fingerprint':123,'failsafe_ticks':0,'pwm_pin_number':[22,21,20,19,18,17]}
    return ui.HardwareDialog(snapshot,10001,{**config.spindle_setup,**config.fault_input_setup},window,prepare=prepare)

def test_prepare_dialog_does_not_assert_physical_verification(window):
    dialog=controller_dialog(window,prepare=True)
    dialog.fault_review.setChecked(True)
    dialog.save()
    assert dialog.result()==W.QDialog.Accepted
    expected=dialog.expected
    assert expected.axes==8 and expected.controlled_axes_mask==7
    assert expected.enable_pe_output==2 and expected.enable_pin==0
    assert expected.pwm_channel==5 and expected.pwm_pin_number==17
    assert expected.spindle_max_rpm==18000
    assert not expected.spindle_verified and not expected.pe_output_failsafe_verified
    assert not expected.physical_estop_verified and window.hardware is None
    assert expected.fault_inputs_reviewed and expected.driver_error_mask==expected.misc_error_mask==0


def test_preparation_requires_explicit_fault_input_review(window,monkeypatch):
    messages=[]
    monkeypatch.setattr(W.QMessageBox,'warning',lambda *a:messages.append(a[2]))
    dialog=controller_dialog(window,prepare=True)
    assert 'not monitored' in dialog.fault_summary.text()
    dialog.save()
    assert dialog.result()!=W.QDialog.Accepted and 'fault input' in messages[-1]


def test_fault_input_editor_preserves_per_input_polarity(window):
    values=dict(driver_error_mask=5,driver_error_active_low_mask=1,misc_error_mask=128,misc_error_active_low_mask=128)
    dialog=ui.FaultInputsDialog(values,window)
    assert [row[0].currentIndex() for row in dialog.inputs]==[1,0,2,1]
    assert dialog.values()==values
    dialog.inputs[0][0].setCurrentIndex(0)
    assert dialog.values()['driver_error_active_low_mask']==0
    assert dialog.values()['driver_error_mask']==4

def test_review_does_not_infer_relay_watchdog_test(window,monkeypatch):
    messages=[]
    monkeypatch.setattr(W.QMessageBox,'warning',lambda *a:messages.append(a[2]))
    dialog=controller_dialog(window)
    dialog.fault_review.setChecked(True)
    dialog.estop.setChecked(True); dialog.scale.setChecked(True); dialog.spindle.setChecked(True)
    dialog.save()
    assert dialog.result()!=W.QDialog.Accepted and 'watchdog' in messages[-1]
    dialog.relay_failsafe.setChecked(True); dialog.save()
    assert dialog.result()==W.QDialog.Accepted

def test_motion_only_review_removes_preset_spindle_mapping(window):
    dialog=controller_dialog(window)
    dialog.fault_review.setChecked(True)
    dialog.spindle_mode.setChecked(False); dialog.estop.setChecked(True); dialog.scale.setChecked(True)
    dialog.save()
    assert dialog.result()==W.QDialog.Accepted
    assert dialog.expected.pwm_channel==-1 and dialog.expected.enable_pe_output==-1
    assert not dialog.expected.spindle_verified and dialog.expected.enable_pin==0


def test_first_jog_confirmation_does_not_commission(window):
    cfg=model.MachineConfig(); cfg.apply_preset(model.resources()/'presets/pokeys-10001.json')
    dialog=ui.FirstJogDialog(cfg,window)
    assert not dialog.go.isEnabled() and '0.1000 mm' in dialog.distance.text()
    for widget in (dialog.estop,dialog.setup,dialog.clear): widget.setChecked(True)
    assert not dialog.go.isEnabled()
    dialog.faults.setChecked(True)
    assert dialog.go.isEnabled() and cfg.hardware=={} and window.hardware is None


def test_gui_pause_live_override_and_resume(window,qt):
    window.editor.setPlainText('G1X3F300'); window.generate(); wait(qt,lambda:not window.busy)
    window.enable(); window.run_program(); wait(qt,lambda:window.coords.machine[0]>.1)
    window.pause_btn.click(); wait(qt,lambda:window.run_control and window.run_control.phase=='Paused')
    stopped=window.coords.machine.copy()
    for _ in range(10): qt.processEvents(); time.sleep(.01)
    assert window.coords.machine==stopped and window.pause_btn.text()=='Cycle resume'
    assert not window.load_btn.isEnabled() and not window.probe_btn.isEnabled()
    window.feed.setValue(150); window.pause_btn.click(); wait(qt,lambda:not window.busy)
    assert window.coords.machine[0]==3 and window.completed_runs==1


def test_gui_restart_uses_source_line_and_reviewed_start(window,qt,monkeypatch):
    window.editor.setPlainText('G1X1F300\nG1Y1\nG1X2'); window.generate(); wait(qt,lambda:not window.busy)
    window.restart_line.setValue(2)
    monkeypatch.setattr(W.QMessageBox,'question',lambda *a:W.QMessageBox.Ok)
    window.prepare_restart(); wait(qt,lambda:not window.busy)
    assert window.current_plan.start==(1,0,0) and window.current_plan.start_line==2
    window.coords.machine=[1,0,0]; window.enable(); window.run_program(); wait(qt,lambda:not window.busy)
    assert window.coords.machine==[2,1,0] and window.editor.run_line==3


def test_probe_height_unset_and_simulation_zero_does_not_change_hardware_offset(window):
    from contourcnc.ui_widgets import ProbeDialog
    dialog=ProbeDialog({},False,window.config,window)
    assert dialog.thickness.value()==0 and dialog.pin.value()==0 and not dialog.go.isEnabled()
    window.coords.machine=[10,20,-30]; saved=window.config.work_offset.copy(); window.zero(2)
    assert window.coords.work[2]==0 and window.config.work_offset==saved


def test_probe_cancel_at_gui_commit_preserves_old_offset(window,qt,monkeypatch):
    from contourcnc.probing import TouchOffResult,ProbeSettings
    class Dialog:
        def __init__(self,*args): pass
        def exec(self): return W.QDialog.Accepted
        def settings(self): return ProbeSettings(plate_thickness=10)
    monkeypatch.setattr(ui,'ProbeDialog',Dialog)
    def probe(*args,**kwargs):
        window.stop_event.set()
        return TouchOffResult((0,0,-32),(0,0,-32),(0,0,-22),-42,0,True)
    monkeypatch.setattr(ui,'touch_off',probe)
    window.coords.machine=[0,0,-20]; window.enable(); before=window.coords.offset.copy()
    window.probe_z(); wait(qt,lambda:not window.busy)
    assert window.coords.offset==before and 'cancelled before saving' in window.error_message


def test_preflight_failure_disarms_hardware_instead_of_only_ui_flag(window,qt):
    class Backend:
        connected=True; armed=True; commissioning=None; stops=0
        def disarm(self): self.armed=False; self.stops+=1
        def status(self): return {'positions':[0]*8,'faulted':False}
        def close(self): pass
    backend=Backend(); window.hardware=backend; window.simulation=False; window.enabled=True
    window.failure('Injected preflight error before runner start')
    wait(qt,lambda:not window.jobs)
    assert backend.stops==1 and not backend.armed and not window.enabled and window.coords.referenced
    assert window.position_warning and not window.reference_continuity


class ReviewBackend:
    connected=True; armed=False; commissioning=None; session_generation=1; faulted=False
    def status(self,**kwargs): return {'positions':[0]*8,'faulted':False,'engine_state':0,'axis_enabled_mask':0}
    def close(self): pass
    def disarm(self): self.armed=False


def test_failed_work_zero_save_keeps_both_offsets(window,monkeypatch):
    window.hardware=ReviewBackend(); window.simulation=False
    window.coords.machine=[10,20,-30]
    before=window.coords.offset.copy(); config=window.config
    def fail(self): raise OSError('Disk full')
    monkeypatch.setattr(model.MachineConfig,'save',fail)
    window.zero(2)
    assert window.coords.offset==before and window.config is config and window.config.work_offset==before
    assert 'previous values retained' in window.error_message


@pytest.mark.parametrize('stage',['verify','arm'])
def test_stop_during_enable_never_late_enables(window,qt,monkeypatch,stage):
    import threading
    from dataclasses import asdict
    from contourcnc.pokeys import PoKeysBackend,Commissioning
    from test_enable_control import EnableTransport,SETUP
    entered=threading.Event(); release=threading.Event()
    class Transport(EnableTransport):
        arm_calls=0
        def verify(self,expected):
            if stage=='verify': entered.set(); release.wait(2)
            super().verify(expected)
        def arm(self):
            self.arm_calls+=1
            if stage=='arm': entered.set(); release.wait(2)
            super().arm()
    transport=Transport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    window.hardware=backend; window.simulation=False
    window.config.hardware=asdict(Commissioning(12345,transport.fingerprint,axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True))
    window.config.spindle_setup=SETUP.copy(); window.config.steps_per_mm=[160.]*3
    window.coords.machine=[53.23125,32.925,-8.375]; window.coords.reference=[0,0,-1]
    monkeypatch.setattr(W.QMessageBox,'question',lambda *args:W.QMessageBox.Yes)
    window.enable(); wait(qt,entered.is_set)
    window.stop(); release.set(); wait(qt,lambda:not window.jobs)
    assert not backend.armed and not window.enabled
    if stage=='verify': assert transport.arm_calls==0


def test_failed_disarm_does_not_create_retry_loop(window,qt):
    class Backend(ReviewBackend):
        armed=True; stops=0
        def disarm(self): self.stops+=1; raise RuntimeError('Link lost')
    backend=Backend(); window.hardware=backend; window.simulation=False; window.enabled=True
    window.stop(); wait(qt,lambda:not window.jobs)
    assert backend.stops==1 and not window.enabled and window.coords.referenced
    assert window.position_warning and not window.reference_continuity
    assert 'Stop could not be confirmed' in window.error_message
    backend.armed=False


def test_ui_callback_failure_stops_task_and_suppresses_completion(window,qt):
    completed=[]; window.running=True
    def broken(value): raise ValueError('Broken progress sink')
    window.task(lambda emit:emit(1),lambda result:completed.append(result),broken)
    wait(qt,lambda:not window.busy)
    assert window.stop_event.is_set() and not window.running and not completed
    assert window.error_message=='Broken progress sink'


def test_session_log_failure_does_not_prevent_stop(window,monkeypatch):
    from pathlib import Path
    original=Path.open
    def fail_log(path,*args,**kwargs):
        if path.name=='session.log': raise OSError('Disk full')
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'open',fail_log)
    window.enable(); window.stop()
    assert window.stop_event.is_set() and not window.enabled and window.log_error


def test_probe_save_failure_preserves_previous_zero(window,qt,monkeypatch):
    from contourcnc.probing import TouchOffResult,ProbeSettings
    class Dialog:
        def __init__(self,*args): pass
        def exec(self): return W.QDialog.Accepted
        def settings(self): return ProbeSettings(pin_number=19,plate_thickness=10)
    backend=ReviewBackend(); backend.armed=True
    window.hardware=backend; window.simulation=False; window.enabled=True
    window.coords.machine=[0,0,-20]
    before=window.coords.offset.copy(); old_save=model.MachineConfig.save
    def save(config):
        if config.work_offset!=before: raise OSError('Disk full during offset commit')
        old_save(config)
    def probe(*args,**kwargs):
        backend.armed=False
        return TouchOffResult((0,0,-32),(0,0,-32),(0,0,-22),-42,0,False)
    monkeypatch.setattr(ui,'ProbeDialog',Dialog); monkeypatch.setattr(ui,'touch_off',probe)
    monkeypatch.setattr(model.MachineConfig,'save',save)
    window.probe_z(); wait(qt,lambda:not window.busy)
    assert window.coords.offset==window.config.work_offset==before
    assert not window.enabled and window.coords.referenced and window.position_warning
    assert 'Disk full during offset commit' in window.error_message


def test_recovery_rejects_changed_calibration(window):
    from contourcnc.recovery import RecoveryJournal
    job=planner.plan('G1X1F300',window.config,[0,0,0],[0,0,0])
    journal=RecoveryJournal(ui.data_directory()/'recovery',job,window.config,True,[0,0,0]); journal.close()
    window.config.steps_per_mm[0]=160
    window.load_recovery()
    assert not window.busy and window.restart_original is None and window.editor.toPlainText()==''
    assert 'differ from the recorded job' in window.status.text()


def test_large_toolpath_reuses_projection_until_fit_or_view_changes(window,monkeypatch):
    path=window.toolpath; path.points=[(i/100,0,0) for i in range(30000)]
    original=path.projection; calls=[]
    def projection(value): calls.append(1); return original(value)
    monkeypatch.setattr(path,'projection',projection)
    first=path.path_geometry(); initial=len(calls)
    path.machine=[10,0,0]
    assert path.path_geometry()[0] is first[0] and len(calls)==initial
    path.reset_view(); path.path_geometry()
    assert len(calls)>initial
    before=len(calls); path.iso=not path.iso; path.path_geometry()
    assert len(calls)>before


@pytest.mark.parametrize('fail',[False,True])
def test_late_run_result_cannot_stop_new_controller_session(window,qt,monkeypatch,fail):
    class Backend(ReviewBackend):
        armed=True; session_generation=1; stops=0
        def disarm_if_current(self,generation):
            if generation!=self.session_generation: return False
            self.stops+=1; self.armed=False; return True
        def disarm(self): self.stops+=1; self.armed=False
    backend=Backend(); window.hardware=backend; window.simulation=False; window.enabled=True
    def run(*args,**kwargs):
        assert kwargs['session_generation']==1
        backend.session_generation=2
        if fail: raise RuntimeError('Obsolete worker failed')
    monkeypatch.setattr(ui,'run_live',run)
    job=planner.plan('G1X1F300',window.config,[0,0,0],[0,0,0])
    window.run_plan(job,jog=True); wait(qt,lambda:not window.busy)
    assert backend.armed and backend.stops==0 and window.completed_runs==0
    assert window.run_state.text()=='Session changed'
    backend.armed=False


def test_cancelled_old_poll_keeps_idle_heartbeat_timer(window,qt):
    import threading
    entered=threading.Event(); release=threading.Event()
    class Backend(ReviewBackend):
        first=True; faulted=False
        def status(self,**kwargs):
            if self.first:
                self.first=False; entered.set(); release.wait(2)
                raise RuntimeError('Operation cancelled by Stop')
            return super().status()
    backend=Backend(); window.hardware=backend; window.simulation=False
    window.poll(); wait(qt,entered.is_set)
    backend.session_generation+=1; release.set()
    wait(qt,lambda:not window.polling)
    assert window.timer.isActive() and window.error_message==''


def test_idle_status_keeps_running_without_gui_events(window,qt):
    class Backend(ReviewBackend):
        reads=0
        def status(self,**kwargs):
            self.reads+=1; return super().status(**kwargs)
    backend=Backend(); window.hardware=backend; window.simulation=False; window.poll()
    time.sleep(.46)  # A dragged/native window must not own the idle heartbeat.
    assert backend.reads>=4
    qt.processEvents()


@pytest.mark.parametrize('change',['none','fault','session','enabled'])
def test_reference_requires_fresh_disabled_session(window,qt,monkeypatch,change):
    class Backend(ReviewBackend):
        def status(self,**kwargs):
            return {**super().status(**kwargs),'abi':10,'serial':12345,'connected':1,
                'armed':int(self.armed),'axes':3,'pending_motion':0,'streaming':0,
                'positions':[200,400,-600,0,0,0,0,0]}
    backend=Backend(); window.hardware=backend; window.simulation=False; window.coords.referenced=False
    window.config.device_serial=12345
    window.coords.machine=[9,9,-9]
    class Value:
        def value(self): return 0.
    class Dialog:
        def __init__(self,*args): self.values=[Value(),Value(),Value()]
        def exec(self):
            if change=='fault': backend.faulted=True
            if change=='session': backend.session_generation+=1
            if change=='enabled': backend.armed=True
            return W.QDialog.Accepted
    monkeypatch.setattr(ui,'ReferenceDialog',Dialog)
    window.set_reference(); wait(qt,lambda:not window.busy)
    if change=='none':
        assert window.coords.referenced and window.coords.reference==[1,2,-3]
        assert window.coords.machine==[0,0,0]
    else: assert not window.coords.referenced and window.coords.reference==[0,0,0]
    backend.armed=False


@pytest.mark.parametrize('fail',[False,True])
@pytest.mark.parametrize('replace_backend',[False,True])
def test_probe_result_from_old_session_cannot_commit_offset(window,qt,monkeypatch,fail,replace_backend):
    from contourcnc.probing import TouchOffResult,ProbeSettings
    class Dialog:
        def __init__(self,*args): pass
        def exec(self): return W.QDialog.Accepted
        def settings(self): return ProbeSettings(pin_number=19,plate_thickness=10)
    backend=ReviewBackend(); backend.armed=True
    window.hardware=backend; window.simulation=False; window.enabled=True; window.coords.machine=[0,0,-20]
    before=window.coords.offset.copy()
    def probe(*args,**kwargs):
        if replace_backend:
            backend.armed=False
            window.hardware=ReviewBackend(); window.hardware.armed=True
        else: backend.session_generation+=1
        if fail: raise RuntimeError('Previous probe failed')
        return TouchOffResult((0,0,-32),(0,0,-32),(0,0,-22),-42,0,False,1)
    monkeypatch.setattr(ui,'ProbeDialog',Dialog); monkeypatch.setattr(ui,'touch_off',probe)
    window.probe_z(); wait(qt,lambda:not window.busy)
    assert window.coords.offset==window.config.work_offset==before and window.hardware.armed
    assert 'session' in window.status.text() and 'not saved' in window.status.text()
    window.hardware.armed=False


def test_queued_completion_after_stop_does_not_restore_complete_state(window,qt,monkeypatch):
    def run(job,cfg,reference,control,update,**kwargs): control.stop.set()
    monkeypatch.setattr(ui,'run_live',run)
    window.enable()
    job=planner.plan('G1X1F300',window.config,[0,0,0],[0,0,0])
    window.run_plan(job,jog=True); wait(qt,lambda:not window.busy)
    assert window.run_state.text()=='Stopped' and not window.enabled and window.completed_runs==0
