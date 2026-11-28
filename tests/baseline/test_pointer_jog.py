"""Real Qt mouse gestures exercising the original engine in simulation only."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')

import time
import pytest
from PySide6 import QtCore as C, QtTest as T, QtWidgets as W
from test_ui import qt, window, wait


def ready(window,qt):
    assert window.simulation and window.hardware is None
    window.coords.machine=[10.,10.,-10.]
    window.enable(); window.jog_mode.setCurrentIndex(1)
    window.activateWindow(); window.raise_(); window.setFocus()
    qt.processEvents()
    assert window.pointer.context_ready() and not window.keyboard_toggle.isChecked()


def jog_button(window,axis=0,sign=1):
    return next(button for button in window.jog_buttons
                if button.property('jog_axis')==axis and button.property('jog_sign')==sign)


def press(window,qt,axis=0,sign=1):
    button=jog_button(window,axis,sign)
    start=tuple(window.coords.machine)
    T.QTest.mousePress(button,C.Qt.LeftButton,pos=button.rect().center())
    assert window.pointer.control is not None
    control=window.pointer.control
    wait(qt,lambda:sign*(window.coords.machine[axis]-start[axis])>.1)
    assert window.running and button.isEnabled() and button.isDown()
    return button,control,start


def stable(window,qt):
    wait(qt,lambda:not window.busy)
    position=tuple(window.coords.machine); runs=window.completed_runs
    T.QTest.qWait(120)
    assert tuple(window.coords.machine)==position and window.completed_runs==runs and not window.running
    return position


@pytest.mark.parametrize('axis,sign',[(0,-1),(0,1),(1,-1),(1,1),(2,-1),(2,1)])
def test_pointer_release_each_direction_has_no_extra_step(window,qt,axis,sign):
    ready(window,qt); button,control,start=press(window,qt,axis,sign)
    T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
    position=stable(window,qt)
    assert control.released and control.phase=='Complete' and not control.resume()
    assert 0<sign*(position[axis]-start[axis])<3
    assert all(position[i]==start[i] for i in range(3) if i!=axis)
    assert window.completed_runs==1 and window.enabled and window.coords.referenced
    assert window.pointer.control is None and window.run_state.text()=='Jog stopped'


@pytest.mark.parametrize('loss',['disabled','window','application','focus','away','lease','mode','modal'])
def test_pointer_loss_releases_current_gesture(window,qt,loss):
    ready(window,qt); button,control,start=press(window,qt)
    dialog=None
    try:
        if loss=='disabled': button.setEnabled(False)
        elif loss=='window': W.QApplication.sendEvent(window,C.QEvent(C.QEvent.WindowDeactivate))
        elif loss=='application': W.QApplication.sendEvent(window,C.QEvent(C.QEvent.ApplicationDeactivate))
        elif loss=='focus': window.editor.setFocus(); qt.processEvents()
        elif loss=='away': T.QTest.mouseMove(button,C.QPoint(-20,-20))
        elif loss=='lease': time.sleep(.4)  # No Qt event/heartbeat dispatch.
        elif loss=='mode': window.jog_mode.setCurrentIndex(0)
        else:
            dialog=W.QDialog(window); dialog.setWindowModality(C.Qt.ApplicationModal); dialog.show()
        position=stable(window,qt)
        assert control.released and control.phase=='Complete'
        assert 0<position[0]-start[0]<5 and position[1:]==start[1:]
        assert window.enabled and window.coords.referenced and window.completed_runs==1
    finally:
        T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=C.QPoint(-20,-20))
        if dialog: dialog.close()


def test_pointer_stop_aborts_and_release_does_not_add_step(window,qt):
    ready(window,qt); button,control,start=press(window,qt)
    window.stop(); stable(window,qt)
    assert control.stop.is_set() and control.released and not window.enabled
    assert window.completed_runs==0 and window.pointer.control is None
    position=tuple(window.coords.machine)
    T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
    assert stable(window,qt)==position and window.completed_runs==0


def test_programmatic_click_and_space_never_start_continuous_jog(window,qt):
    ready(window,qt); button=jog_button(window); start=tuple(window.coords.machine)
    button.click(); T.QTest.qWait(50)
    button.setFocus(); T.QTest.keyClick(button,C.Qt.Key_Space); T.QTest.qWait(50)
    assert not window.busy and not window.running and window.pointer.control is None
    assert tuple(window.coords.machine)==start and window.completed_runs==0


def test_pointer_reentry_after_release_requires_a_new_mouse_press(window,qt):
    ready(window,qt); button,control,_=press(window,qt)
    T.QTest.mouseMove(button,C.QPoint(-20,-20))
    position=stable(window,qt)
    assert control.released and W.QApplication.mouseButtons() & C.Qt.LeftButton
    T.QTest.mouseMove(button,button.rect().center()); T.QTest.qWait(80)
    try:
        assert not window.running and window.pointer.control is None
        assert tuple(window.coords.machine)==position and window.completed_runs==1
    finally:
        T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())


def test_second_actual_pointer_press_starts_one_new_gesture(window,qt):
    ready(window,qt)
    for sign in (1,-1):
        button,control,start=press(window,qt,0,sign)
        T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
        position=stable(window,qt)
        assert sign*(position[0]-start[0])>0 and control.released
    assert window.completed_runs==2 and window.enabled


def test_programmatic_click_with_mouse_held_elsewhere_cannot_start_jog(window,qt):
    ready(window,qt); button=jog_button(window); start=tuple(window.coords.machine)
    T.QTest.mousePress(window.editor,C.Qt.LeftButton,pos=C.QPoint(10,10))
    assert W.QApplication.mouseButtons() & C.Qt.LeftButton
    try:
        button.click(); T.QTest.qWait(80)
        assert not window.running and window.pointer.control is None
        assert tuple(window.coords.machine)==start and window.completed_runs==0
    finally:
        T.QTest.mouseRelease(window.editor,C.Qt.LeftButton,pos=C.QPoint(10,10))


def test_soft_limit_completion_requires_release_then_new_press(window,qt):
    ready(window,qt); window.config.maximum[0]=10.1; button=jog_button(window)
    T.QTest.mousePress(button,C.Qt.LeftButton,pos=button.rect().center())
    stable(window,qt)
    assert window.coords.machine[0]==10.1 and window.completed_runs==1
    assert window.pointer.control is None and window.enabled
    T.QTest.mouseMove(button,C.QPoint(-20,-20)); T.QTest.mouseMove(button,button.rect().center())
    assert stable(window,qt)[0]==10.1 and window.completed_runs==1
    T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
    T.QTest.mousePress(button,C.Qt.LeftButton,pos=button.rect().center())
    assert not window.running and window.pointer.control is None and 'soft limit' in window.status.text()
    T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
    negative,control,start=press(window,qt,0,-1)
    T.QTest.mouseRelease(negative,C.Qt.LeftButton,pos=negative.rect().center())
    assert stable(window,qt)[0]<start[0] and control.released and window.completed_runs==2


def test_stop_requires_enable_and_new_press_before_next_jog(window,qt):
    ready(window,qt); button,old_control,_=press(window,qt)
    window.stop(); stopped=stable(window,qt)
    T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
    T.QTest.mouseClick(button,C.Qt.LeftButton,pos=button.rect().center()); T.QTest.qWait(40)
    assert not window.running and tuple(window.coords.machine)==stopped and not window.enabled
    window.enable(); qt.processEvents()
    button,new_control,start=press(window,qt)
    T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
    assert stable(window,qt)[0]>start[0] and new_control is not old_control
    assert window.enabled and window.completed_runs==1


def test_press_during_previous_drain_is_not_queued_until_button_reenables(window,qt):
    ready(window,qt); positive,control,_=press(window,qt)
    T.QTest.mouseRelease(positive,C.Qt.LeftButton,pos=positive.rect().center())
    window.refresh(); negative=jog_button(window,0,-1)
    assert window.busy and not negative.isEnabled()
    T.QTest.mousePress(negative,C.Qt.LeftButton,pos=negative.rect().center())
    position=stable(window,qt)
    assert control.released and negative.isEnabled()
    T.QTest.mouseMove(negative,C.QPoint(-20,-20))
    T.QTest.mouseMove(negative,negative.rect().center()); T.QTest.qWait(80)
    try:
        assert not window.running and window.pointer.control is None
        assert tuple(window.coords.machine)==position and window.completed_runs==1
    finally:
        T.QTest.mouseRelease(negative,C.Qt.LeftButton,pos=negative.rect().center())


def test_immediate_pointer_release_never_adds_selected_step(window,qt):
    ready(window,qt); button=jog_button(window); start=tuple(window.coords.machine)
    T.QTest.mousePress(button,C.Qt.LeftButton,pos=button.rect().center())
    T.QTest.mouseRelease(button,C.Qt.LeftButton,pos=button.rect().center())
    assert stable(window,qt)==start and window.completed_runs==1
