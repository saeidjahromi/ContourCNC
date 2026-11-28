import time
import pytest
from PySide6 import QtCore as C,QtGui as G,QtWidgets as W
from contourcnc.keyboard_jog import jog_target
from contourcnc.execution import JogControl,run_live
from contourcnc.model import MachineConfig
from test_execution import hardware_fixture
from test_ui import qt,window,wait


def key(window,key,pressed=True,repeat=False,modifiers=C.Qt.NoModifier):
    event=G.QKeyEvent(C.QEvent.KeyPress if pressed else C.QEvent.KeyRelease,key,modifiers,'',repeat)
    W.QApplication.sendEvent(window,event)


def ready(window,qt):
    window.enable(); window.activateWindow(); window.raise_(); window.setFocus()
    window.keyboard_toggle.setChecked(True); qt.processEvents()
    assert window.keyboard.context_ready()


def test_target_inward_rounds_fractional_limits_and_ignores_work_offset():
    cfg=MachineConfig(steps_per_mm=[160]*3,maximum=[1.003,800,0],work_offset=[30,40,-50])
    job=jog_target(cfg,[0,0,0],0,1,1200)
    assert job.end==(1.,0.,0.) and job.offset==(0.,0.,0.) and 'F1000.000000' in job.source
    assert not job.path.exists() and job.prepared_code
    cfg.minimum[0]=-.003
    with pytest.raises(ValueError,match='soft limit reached'): jog_target(cfg,[0,0,0],0,-1,300)
    with pytest.raises(ValueError,match='outside'): jog_target(cfg,[-1,0,0],0,1,300)


def test_released_before_start_has_no_motion_and_cannot_resume():
    cfg=MachineConfig(); job=jog_target(cfg,[0,0,0],0,1,300); control=JogControl(); updates=[]
    control.release(); control.keep_alive()
    run_live(job,cfg,[0,0,0],control,updates.append)
    assert updates[-1].position==(0,0,0) and control.phase=='Complete' and not control.resume()


def test_gui_lease_expiration_is_permanent():
    control=JogControl(); time.sleep(.27); control.keep_alive()
    assert control.released and control.command()==(1,100)


@pytest.mark.parametrize('physical',[False,True])
def test_release_during_first_planner_pull_never_starts_motion(monkeypatch,physical):
    from contourcnc import execution
    original=execution.LivePlanner
    cfg=MachineConfig(); control=JogControl(); updates=[]; backend=None
    class DelayedFirstReply(original):
        def pull(self,**kwargs):
            batch=super().pull(**kwargs)
            control.release()
            return batch
    monkeypatch.setattr(execution,'LivePlanner',DelayedFirstReply)
    try:
        if physical: backend,_=hardware_fixture()
        run_live(jog_target(cfg,[0,0,0],0,1,300),cfg,[0,0,0],control,updates.append,backend=backend)
        assert updates[-1].position==(0,0,0) and control.phase=='Complete'
        if backend:
            assert backend.status()['positions']==[0]*8 and backend.armed
            assert backend.diagnostics()['accepted_slots']==0
    finally:
        if backend: backend.close()


def test_release_after_zero_acceptance_never_submits_first_pulses():
    cfg=MachineConfig(); backend,mock=hardware_fixture(); control=JogControl(); updates=[]
    submit=backend.submit_frames; attempted=[]
    def limited(frames,**kwargs):
        attempted.append(True)
        accepted=submit(frames,**kwargs)
        control.release(); mock.pkm_accept(128)
        return accepted
    backend.submit_frames=limited
    try:
        mock.pkm_buffered_mode(128); mock.pkm_accept(0)
        run_live(jog_target(cfg,[0,0,0],0,1,300),cfg,[0,0,0],control,updates.append,backend=backend)
        assert len(attempted)==1 and updates[-1].position==(0,0,0) and backend.armed
        assert backend.diagnostics()['accepted_slots']==0
    finally: backend.close()


def test_slow_planner_shutdown_keeps_idle_watchdog_alive(monkeypatch):
    import threading
    from contourcnc import execution
    original=execution.LivePlanner
    class SlowTermination(original):
        def close(self):
            if not self._closed:
                terminate=self.process.terminate
                self.process.terminate=lambda:threading.Timer(.4,terminate).start()
            super().close()
    monkeypatch.setattr(execution,'LivePlanner',SlowTermination)
    cfg=MachineConfig(); backend,mock=hardware_fixture(); control=JogControl(); updates=[]
    def update(value):
        control.keep_alive(); updates.append(value)
        if value.position[0]>.2: control.release()
    try:
        mock.pkm_buffered_mode(128)
        run_live(jog_target(cfg,[0,0,0],0,1,300),cfg,[0,0,0],control,update,backend=backend)
        assert backend.status()['engine_state']==3 and backend.armed and not backend.held
        assert updates[-1].phase=='Complete'
    finally: backend.close()


def test_native_release_drains_and_allows_another_jog_without_rearming():
    cfg=MachineConfig(); backend,mock=hardware_fixture(); starts=[]; finishes=[]
    try:
        mock.pkm_buffered_mode(128)
        for sign in (1,-1):
            initial=tuple(v/cfg.steps_per_mm[i] for i,v in enumerate(backend.status()['positions'][:3]))
            starts.append(initial); control=JogControl(); updates=[]
            def update(value):
                updates.append(value); control.keep_alive()
                if abs(value.position[0]-initial[0])>.2: control.release()
            run_live(jog_target(cfg,initial,0,sign,300),cfg,[0,0,0],control,update,backend=backend)
            finishes.append(updates[-1].position)
            assert control.phase=='Complete' and backend.armed and not backend.held
            assert backend.diagnostics()['continuation_valid']
            assert backend.status()['positions'][1:]==[0]*7 and mock.pkm_oc()&4==0
            assert finishes[-1][0]<3
        assert finishes[0][0]>0 and finishes[1][0]<starts[1][0]
    finally: backend.close()


def test_native_release_fault_never_preserves_arm():
    cfg=MachineConfig(); backend,mock=hardware_fixture(); control=JogControl(); injected=[]
    def update(value):
        control.keep_alive()
        if value.position[0]>.2 and not injected:
            injected.append(True); control.release(); mock.pkm_fail_after_accept(1)
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError):
            run_live(jog_target(cfg,[0,0,0],0,1,300),cfg,[0,0,0],control,update,backend=backend)
        assert injected and not backend.armed and control.phase=='Fault'
    finally: backend.close()


def test_keyboard_requires_enable_reference_and_explicit_toggle(window,qt):
    key(window,C.Qt.Key_Right); assert not window.running
    window.enable(); key(window,C.Qt.Key_Right); assert not window.running
    ready(window,qt); window.coords.referenced=False
    key(window,C.Qt.Key_Left); assert not window.running


def test_keyboard_release_and_second_press_keep_reference(window,qt):
    ready(window,qt); key(window,C.Qt.Key_Right)
    wait(qt,lambda:window.coords.machine[0]>.2)
    key(window,C.Qt.Key_Right,False); wait(qt,lambda:not window.busy)
    first=window.coords.machine[0]
    assert 0<first<3 and window.enabled and window.coords.referenced and window.keyboard.control is None
    key(window,C.Qt.Key_Right); wait(qt,lambda:window.coords.machine[0]>first+.1)
    key(window,C.Qt.Key_Right,False); wait(qt,lambda:not window.busy)
    assert window.coords.machine[0]>first and window.enabled and window.run_state.text()=='Jog stopped'


@pytest.mark.parametrize('loss',['window','editor','toggle','lease'])
def test_keyboard_focus_toggle_or_stalled_gui_stops(window,qt,loss):
    ready(window,qt); key(window,C.Qt.Key_Right); wait(qt,lambda:window.coords.machine[0]>.1)
    control=window.keyboard.control
    if loss=='window': W.QApplication.sendEvent(window,C.QEvent(C.QEvent.WindowDeactivate))
    elif loss=='editor': window.editor.setFocus(); qt.processEvents()
    elif loss=='toggle': window.keyboard_toggle.setChecked(False)
    else: time.sleep(.4)  # Deliberately do not dispatch Qt events/lease renewals.
    wait(qt,lambda:not window.busy)
    assert control.released and window.enabled and 0<window.coords.machine[0]<5


def test_repeat_and_chords_track_current_held_axes(window,qt):
    ready(window,qt); key(window,C.Qt.Key_Right); wait(qt,lambda:window.coords.machine[0]>.1)
    key(window,C.Qt.Key_Right,False,True); key(window,C.Qt.Key_Right,True,True)
    key(window,C.Qt.Key_Up)
    wait(qt,lambda:window.coords.machine[1]>.2)
    assert window.coords.machine[0]>.1
    key(window,C.Qt.Key_Right,False)
    wait(qt,lambda:window.keyboard.direction==(0,1,0) and window.coords.machine[1]>.5)
    x=window.coords.machine[0];y=window.coords.machine[1]
    key(window,C.Qt.Key_Up,True,True)
    wait(qt,lambda:window.coords.machine[1]>y+.2)
    assert abs(window.coords.machine[0]-x)<.01
    key(window,C.Qt.Key_Up,False);wait(qt,lambda:not window.busy)


def test_keyboard_does_not_jog_while_typing_or_inside_dialog(window,qt):
    ready(window,qt); window.editor.setFocus(); qt.processEvents()
    key(window.editor,C.Qt.Key_Right); assert not window.running
    window.setFocus(); dialog=W.QDialog(window); dialog.setWindowModality(C.Qt.ApplicationModal); dialog.show(); qt.processEvents()
    key(dialog,C.Qt.Key_Right); assert not window.running
    dialog.close()


def test_keyboard_reaches_limit_once_and_repeat_does_not_restart(window,qt):
    window.config.maximum[0]=.1; ready(window,qt)
    key(window,C.Qt.Key_Right); wait(qt,lambda:not window.busy)
    assert window.coords.machine[0]==.1 and window.enabled and window.completed_runs==1
    key(window,C.Qt.Key_Right,True,True); qt.processEvents()
    assert not window.running and window.completed_runs==1
    key(window,C.Qt.Key_Right,False); key(window,C.Qt.Key_Right)
    assert not window.running and window.coords.referenced and 'soft limit' in window.status.text()
    key(window,C.Qt.Key_Right,False)


def test_escape_is_abort_not_a_resumable_keyboard_release(window,qt):
    ready(window,qt); key(window,C.Qt.Key_Right); wait(qt,lambda:window.coords.machine[0]>.1)
    key(window,C.Qt.Key_Escape); wait(qt,lambda:not window.busy)
    assert not window.enabled and not window.keyboard_toggle.isChecked() and window.completed_runs==0
