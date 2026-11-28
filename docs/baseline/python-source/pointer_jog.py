"""Held mouse-button jogging using the same bounded, leased JogControl."""
from PySide6 import QtCore as C,QtWidgets as W
from .execution import JogControl


class PointerJogger(C.QObject):
    def __init__(self,window,continuous,can_start,start):
        super().__init__(window)
        self.window=window; self.continuous=continuous; self.can_start=can_start; self.start=start
        self.control=None; self.button=None; self.buttons=set(); self.gesture=None; self.consumed=False
        self.app=W.QApplication.instance(); self.app.installEventFilter(self)
        self.app.focusChanged.connect(self.focus_changed)
        self.timer=C.QTimer(self); self.timer.setInterval(40); self.timer.timeout.connect(self.heartbeat); self.timer.start()

    def bind(self,button,axis,sign):
        self.buttons.add(button)
        button.setAutoRepeat(False)
        button.pressed.connect(lambda:self.press(button,axis,sign))
        button.released.connect(self.release)

    def context_ready(self):
        return (self.window.isActiveWindow() and self.continuous()
                and self.app.activeModalWidget() is None and self.app.activePopupWidget() is None)

    def press(self,button,axis,sign):
        # Keyboard Space/UI automation invoking a focused button is not a
        # continuous mouse gesture. Step clicks have their separate handler.
        # QPushButton emits pressed again on pointer re-entry while the same
        # physical button is held. One mouse-down may start at most one jog.
        if self.gesture is not button or self.consumed: return
        self.consumed=True
        if (self.control is not None or not self.context_ready() or not self.can_start()
                or not self.app.mouseButtons() & C.Qt.LeftButton): return
        control=JogControl(self.window.stop_event); self.control=control; self.button=button
        if not self.start(axis,sign,control): self.finished(control)

    def release(self):
        if self.control is not None: self.control.release()
        self.button=None

    def focus_changed(self,old,new):
        if self.control is not None and new is not self.button: self.release()

    def heartbeat(self):
        if self.control is None: return
        if (self.button is None or not self.button.isDown() or not self.button.isEnabled()
                or not self.context_ready() or not self.app.mouseButtons() & C.Qt.LeftButton):
            self.release()
        else: self.control.keep_alive()

    def eventFilter(self,watched,event):
        if event.type()==C.QEvent.MouseButtonPress and event.button()==C.Qt.LeftButton:
            self.gesture=watched if watched in self.buttons else None; self.consumed=False
        elif event.type()==C.QEvent.MouseButtonRelease and event.button()==C.Qt.LeftButton:
            self.gesture=None; self.release()
        if (event.type()==C.QEvent.ApplicationDeactivate or
                event.type() in (C.QEvent.WindowDeactivate,C.QEvent.WindowBlocked,C.QEvent.Close) and watched is self.window):
            self.gesture=None
            self.release()
        return False

    def finished(self,control):
        if self.control is control:
            button=self.button; self.release(); self.control=None
            if button: button.setDown(False)

    def reset(self):
        self.release()

    def close(self):
        self.reset(); self.timer.stop(); self.app.removeEventFilter(self)
        self.app.focusChanged.disconnect(self.focus_changed)
