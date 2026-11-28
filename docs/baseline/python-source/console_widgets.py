"""LCD instrument readouts and a visible operator message console."""
import html
from PySide6 import QtCore as C,QtGui as G,QtWidgets as W


class LcdReadout(W.QPushButton):
    def __init__(self,role='work',parent=None,*,axis=''):
        super().__init__(parent);self.setObjectName('lcdReadout');self.setProperty('role',role)
        self.axis=axis;self.role=role
        self.setProperty('readOnly',role=='machine');self.setFocusPolicy(C.Qt.ClickFocus if role=='work' else C.Qt.NoFocus)
        self.setSizePolicy(W.QSizePolicy.Expanding,W.QSizePolicy.Fixed);self.setMinimumHeight(34)
        self.number=W.QLCDNumber(9,self);self.number.setSmallDecimalPoint(True);self.number.setSegmentStyle(W.QLCDNumber.Flat)
        self.number.setFrameStyle(W.QFrame.NoFrame);self.number.setAttribute(C.Qt.WA_TransparentForMouseEvents)
        color='#BBED9D' if role=='work' else '#F6CF81'
        self.number.setStyleSheet(f'QLCDNumber {{ color: {color}; background: transparent; border: none; }}')
        layout=W.QHBoxLayout(self);layout.setContentsMargins(8,4,8,4);layout.addWidget(self.number)
        self.setText('0.000')

    def setText(self,text):
        if self.text()==text:return
        super().setText(text);self.number.setDigitCount(max(9,len(text.replace('.',''))));self.number.display(text)
        self.setAccessibleName(f'{self.role.title()} {self.axis}: {text} millimetres')

    def paintEvent(self,event):
        option=W.QStyleOptionButton();self.initStyleOption(option);option.text=''
        painter=W.QStylePainter(self);painter.drawControl(W.QStyle.CE_PushButton,option)


class MessageConsole(W.QTextEdit):
    def __init__(self,parent=None):
        super().__init__(parent);self.setReadOnly(True);self.setObjectName('messageConsole')
        self.document().setMaximumBlockCount(300);self.setMinimumHeight(50)
    def appendPlainText(self,text):self.append_notice(text,'info')
    def append_notice(self,text,severity='info'):
        color={'error':'#FFB5AC','warning':'#F4D28A','info':'#C8D7DB','success':'#B6DE9F'}[severity]
        self.append(f'<span style="color:{color}">{html.escape(text)}</span>')


def set_state(widget,value):
    if widget.property('state')!=value:
        widget.setProperty('state',value);widget.style().unpolish(widget);widget.style().polish(widget);widget.update()
