"""Wheel-free operator controls; changing a setting never sends a jog."""
from PySide6 import QtCore as C,QtWidgets as W


class OperatorInputFilter(C.QObject):
    def __init__(self,window):
        super().__init__(window);self.window=window;self.app=W.QApplication.instance();self.app.installEventFilter(self)

    def eventFilter(self,watched,event):
        if event.type()!=C.QEvent.Wheel:return False
        if not isinstance(watched,W.QWidget):return False
        try:
            owner=watched.window()
            if owner is not self.window and not self.window.isAncestorOf(watched):return False
        except RuntimeError:return False
        event.accept();return True

    def close(self):self.app.removeEventFilter(self)
