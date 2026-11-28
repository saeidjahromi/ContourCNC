"""Refresh does not interrupt operator gestures; simulated state only."""
from PySide6 import QtCore as C,QtTest as T

from contourcnc.execution import RunControl,JogControl
from test_ui import qt,window


def idle_after(window):
    window.running=False;window.busy=False;window.enabled=False;window.run_control=None


def test_pressed_reset_survives_refresh_during_active_cycle(window,qt,monkeypatch):
    calls=[];monkeypatch.setattr(window,'stop',lambda:calls.append('stop'))
    window.enabled=True;window.running=True;window.busy=True
    window.run_control=RunControl(stop_event=window.stop_event)
    try:
        window.refresh();assert window.enable_btn.isEnabled()
        T.QTest.mousePress(window.enable_btn,C.Qt.LeftButton)
        assert window.enable_btn.isDown()
        for _ in range(5):window.refresh()
        assert window.enable_btn.isDown()
        T.QTest.mouseRelease(window.enable_btn,C.Qt.LeftButton)
        assert calls==['stop']
    finally:idle_after(window)


def test_feed_group_stays_disabled_without_enabled_change_events_during_jog(window,qt):
    window.enabled=True;window.running=True;window.busy=True
    window.run_control=JogControl(stop_event=window.stop_event)
    class Watch(C.QObject):
        def __init__(self):super().__init__();self.states=[]
        def eventFilter(self,widget,event):
            if event.type()==C.QEvent.EnabledChange:self.states.append(widget.isEnabled())
            return False
    watch=Watch()
    try:
        window.refresh();assert not window.feed.isEnabled()
        window.feed.installEventFilter(watch)
        for _ in range(5):window.refresh()
        assert not window.feed.isEnabled() and watch.states==[]
    finally:
        window.feed.removeEventFilter(watch);idle_after(window)
