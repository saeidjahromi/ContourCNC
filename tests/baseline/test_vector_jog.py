import math
from types import SimpleNamespace
import pytest
from PySide6 import QtCore as C
from contourcnc.keyboard_jog import vector_jog_target
from contourcnc.execution import JogControl
from contourcnc.model import MachineConfig
from test_ui import qt,window,wait
from test_keyboard_jog import key,ready


def test_vector_stops_at_first_limit_and_respects_component_speed():
    cfg=MachineConfig(steps_per_mm=[160]*3,minimum=[0,0,-170],maximum=[20,800,0],max_feed=[100,200,300])
    job=vector_jog_target(cfg,[0,0,0],(1,1,-1),4000)
    assert job.end==(20,20,-20) and job.offset==(0,0,0)
    assert f'F{100*math.sqrt(3):.6f}' in job.source
    assert job.limits_checked and not job.path.exists()
    cfg.enabled_axes[1]=False
    with pytest.raises(ValueError,match='disabled'):vector_jog_target(cfg,[0,0,0],(1,1,0),300)


@pytest.mark.parametrize('direction',[(0,0,0),(2,0,0),(1,),(True,1,0)])
def test_vector_rejects_invalid_directions(direction):
    with pytest.raises(ValueError):vector_jog_target(MachineConfig(),[0,0,0],direction,300)


def test_release_second_key_during_deceleration_cancels_its_pending_axis(window,qt):
    ready(window,qt);jog=window.keyboard
    # Deterministic handoff: no planner or hardware call is started here.
    control=JogControl(window.stop_event);jog.control=control;jog.direction=(1,0,0);jog.key=C.Qt.Key_Right
    jog.down={C.Qt.Key_Right,C.Qt.Key_Up};jog.changed()
    assert jog.pending==(1,1,0)
    jog.down.remove(C.Qt.Key_Up);jog.changed()
    assert jog.pending==(1,0,0)
    control.set_phase('Complete');jog.finished(control)
    jog.down.clear();jog.changed();assert jog.pending is None
    jog.heartbeat();assert jog.control is None and not window.running


def test_focus_loss_discards_pending_vector(window,qt):
    ready(window,qt);jog=window.keyboard
    control=JogControl(window.stop_event);jog.control=control;jog.direction=(1,0,0);jog.key=C.Qt.Key_Right
    jog.down={C.Qt.Key_Right,C.Qt.Key_Up};jog.changed();assert jog.pending
    jog.release();control.set_phase('Complete');jog.finished(control);jog.heartbeat()
    assert not jog.down and jog.pending is None and jog.control is None


def test_stalled_gui_cannot_revive_pending_vector_after_lease(window,qt):
    ready(window,qt);jog=window.keyboard
    control=JogControl(window.stop_event);jog.control=control;jog.direction=(1,0,0);jog.key=C.Qt.Key_Right
    jog.down={C.Qt.Key_Right,C.Qt.Key_Up};jog.changed();assert jog.pending
    jog.last_heartbeat-=.3;control.set_phase('Complete');jog.finished(control)
    jog.heartbeat()
    assert not jog.down and jog.pending is None and jog.control is None and not window.running


@pytest.mark.parametrize('event',['editor','escape'])
def test_pending_only_handoff_is_cancelled_by_focus_or_escape(window,qt,event):
    ready(window,qt);jog=window.keyboard
    jog.down={C.Qt.Key_Right,C.Qt.Key_Up};jog.pending=(1,1,0)
    if event=='editor':jog.focus_changed(window,window.editor)
    else:key(window,C.Qt.Key_Escape)
    assert jog.pending is None and not jog.down
    jog.heartbeat();assert not window.running


def test_native_mock_xyz_release_drains_without_spindle_or_rearm():
    from contourcnc.execution import run_live
    from test_execution import hardware_fixture
    cfg=MachineConfig();backend,mock=hardware_fixture();control=JogControl();seen=[]
    def update(value):
        control.keep_alive();seen.append(value)
        if value.position[0]>.2:control.release()
    try:
        mock.pkm_buffered_mode(128)
        run_live(vector_jog_target(cfg,[0,0,0],(1,1,-1),300),cfg,[0,0,0],control,update,backend=backend)
        x,y,z=seen[-1].position
        assert .2<x<3 and abs(x-y)<.01 and abs(x+z)<.01
        assert backend.armed and not backend.held and mock.pkm_oc()&4==0
        assert backend.diagnostics()['continuation_valid'] and control.phase=='Complete'
    finally:backend.close()


def test_xyz_chord_is_coordinated_and_release_all_finishes(window,qt):
    ready(window,qt)
    for k in (C.Qt.Key_Right,C.Qt.Key_Up,C.Qt.Key_PageDown):key(window,k)
    wait(qt,lambda:window.coords.machine[0]>.2 and window.coords.machine[1]>.2 and window.coords.machine[2]<-.2)
    assert window.keyboard.direction==(1,1,-1)
    for k in (C.Qt.Key_Right,C.Qt.Key_Up,C.Qt.Key_PageDown):key(window,k,False)
    wait(qt,lambda:not window.busy)
    assert window.enabled and not window.running and window.keyboard.pending is None


def test_explicit_reenable_allows_new_keyboard_gesture_after_stop(window,qt):
    ready(window,qt);key(window,C.Qt.Key_Right)
    wait(qt,lambda:window.coords.machine[0]>.15)
    window.stop();wait(qt,lambda:not window.busy)
    assert not window.enabled and not window.keyboard.down
    stopped=window.coords.machine[0]
    ready(window,qt);key(window,C.Qt.Key_Right);key(window,C.Qt.Key_Up)
    wait(qt,lambda:window.coords.machine[0]>stopped+.1 and window.coords.machine[1]>.1)
    key(window,C.Qt.Key_Right,False);key(window,C.Qt.Key_Up,False)
    wait(qt,lambda:not window.busy)


def test_opposite_keys_cancel_axis_then_surviving_key_resumes(window,qt):
    ready(window,qt);key(window,C.Qt.Key_Right)
    wait(qt,lambda:window.coords.machine[0]>.15)
    key(window,C.Qt.Key_Left);wait(qt,lambda:not window.busy)
    stopped=window.coords.machine[0]
    key(window,C.Qt.Key_Left,False);wait(qt,lambda:window.coords.machine[0]>stopped+.1)
    key(window,C.Qt.Key_Right,False);wait(qt,lambda:not window.busy)
