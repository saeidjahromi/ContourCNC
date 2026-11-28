"""Presentation-only operator controls. These widgets never command motion."""
from __future__ import annotations

from PySide6 import QtCore as C, QtWidgets as W


class SegmentedChoice(W.QWidget):
    """A small exclusive choice with the QComboBox API used by the operator UI."""

    currentIndexChanged = C.Signal(int)
    currentTextChanged = C.Signal(str)

    def __init__(self, choices, parent=None, *, order=None, selected=0):
        super().__init__(parent)
        self.setObjectName('segmentedChoice')
        self.setAttribute(C.Qt.WA_StyledBackground, True)
        self._choices = tuple(choices)
        self._index = selected
        self.buttons = {}
        self.group = W.QButtonGroup(self)
        self.group.setExclusive(True)
        layout = W.QHBoxLayout(self)
        layout.setContentsMargins(3, 3, 3, 3)
        layout.setSpacing(3)
        for index in (range(len(self._choices)) if order is None else order):
            button = W.QPushButton(self._choices[index], self)
            button.setCheckable(True)
            button.setObjectName('segment')
            button.setFocusPolicy(C.Qt.ClickFocus)
            button.setMinimumHeight(32)
            button.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
            self.group.addButton(button, index)
            self.buttons[index] = button
            layout.addWidget(button)
        self.buttons[selected].setChecked(True)
        self.group.idClicked.connect(self.setCurrentIndex)

    def currentIndex(self):
        return self._index

    def currentText(self):
        return self._choices[self._index]

    def setCurrentIndex(self, index):
        index = int(index)
        if index not in self.buttons or index == self._index:
            return
        self._index = index
        self.buttons[index].setChecked(True)
        self.currentIndexChanged.emit(index)
        self.currentTextChanged.emit(self.currentText())

    def setCurrentText(self, text):
        if text in self._choices:
            self.setCurrentIndex(self._choices.index(text))


class FeedControl(W.QWidget):
    """A slider and arrow-free number editor sharing one bounded integer value.

    The editor remains a real QSpinBox, so the existing keyboard-jog input
    filter recognizes it as editing. Clicking the slider also focuses that
    editor; arrow keys cannot accidentally become jog commands while adjusting
    speed. Values typed into the editor commit on Enter or focus loss.
    """

    valueChanged = C.Signal(int)
    editingFinished = C.Signal()

    def __init__(self, parent=None, *, minimum=1, maximum=4000, value=300):
        super().__init__(parent)
        self.setObjectName('feedControl')
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        row = W.QHBoxLayout()
        row.setSpacing(7)
        self.title_label = W.QLabel('Jog speed')
        self.title_label.setObjectName('controlLabel')
        row.addWidget(self.title_label, 1)
        self.editor = W.QSpinBox(self)
        self.editor.setObjectName('feedValue')
        # theme.py hides the arrow subcontrols. Keep the native symbol mode:
        # Qt 6.12 collapses a styled NoButtons editor to a 1-pixel edit field.
        self.editor.setKeyboardTracking(False)
        self.editor.setRange(minimum, maximum)
        self.editor.setValue(value)
        self.editor.setAlignment(C.Qt.AlignRight)
        self.editor.setFixedWidth(76)
        self.editor.setMinimumHeight(32)
        self.editor.setAccessibleName('Jog speed in millimetres per minute')
        self.editor.setToolTip('Type the jog speed, then press Enter to return to jogging. Direction keys do not change this value.')
        self.editor.installEventFilter(self)
        row.addWidget(self.editor)
        self.unit_label = W.QLabel('mm/min')
        self.unit_label.setObjectName('controlUnit')
        row.addWidget(self.unit_label)
        layout.addLayout(row)
        self.slider = W.QSlider(C.Qt.Horizontal, self)
        self.slider.setObjectName('feedSlider')
        self.slider.setRange(minimum, maximum)
        self.slider.setValue(self.editor.value())
        self.slider.setSingleStep(10)
        self.slider.setPageStep(100)
        self.slider.setFocusPolicy(C.Qt.NoFocus)
        self.slider.setMinimumHeight(24)
        self.slider.setAccessibleName('Jog speed')
        self.slider.installEventFilter(self)
        layout.addWidget(self.slider)
        limits = W.QHBoxLayout()
        self.minimum_label = W.QLabel()
        self.maximum_label = W.QLabel()
        for label in (self.minimum_label, self.maximum_label):
            label.setObjectName('controlScale')
            limits.addWidget(label)
        self.maximum_label.setAlignment(C.Qt.AlignRight)
        layout.addLayout(limits)
        self.setFocusProxy(self.editor)
        self.slider.valueChanged.connect(self.editor.setValue)
        self.editor.valueChanged.connect(self._value_changed)
        self.editor.editingFinished.connect(self.editingFinished)
        self._update_limits()

    def eventFilter(self, watched, event):
        if watched is self.editor and event.type()==C.QEvent.Wheel:
            event.accept();return True
        if watched is self.editor and event.type()==C.QEvent.KeyPress and event.key() in (C.Qt.Key_Up,C.Qt.Key_Down,C.Qt.Key_PageUp,C.Qt.Key_PageDown):
            # A speed editor accepts typed numbers. Jog-direction keys must
            # neither change this value nor start motion until editing ends.
            event.accept();return True
        if watched is self.slider:
            if event.type() == C.QEvent.MouseButtonPress:
                self.editor.setFocus(C.Qt.MouseFocusReason)
            elif event.type() == C.QEvent.Wheel:
                # The wheel never changes a speed control.
                event.ignore()
                return True
        return super().eventFilter(watched, event)

    def _value_changed(self, value):
        self.slider.setValue(value)
        self.valueChanged.emit(value)

    def _update_limits(self):
        self.minimum_label.setText(str(self.minimum()))
        self.maximum_label.setText(f'{self.maximum():,}')

    def value(self):
        return self.editor.value()

    def minimum(self):
        return self.editor.minimum()

    def maximum(self):
        return self.editor.maximum()

    def setValue(self, value):
        self.editor.setValue(int(value))

    def setRange(self, minimum, maximum):
        minimum, maximum = int(minimum), int(maximum)
        # Synchronize ranges before either widget can emit a clamped value.
        old_value = self.value()
        with C.QSignalBlocker(self.editor), C.QSignalBlocker(self.slider):
            self.editor.setRange(minimum, maximum)
            self.slider.setRange(self.editor.minimum(), self.editor.maximum())
            self.slider.setValue(self.editor.value())
        self._update_limits()
        if self.value() != old_value:
            self.valueChanged.emit(self.value())

    def setMaximum(self, maximum):
        self.setRange(self.minimum(), maximum)

    def setMinimum(self, minimum):
        self.setRange(minimum, self.maximum())

    def setSingleStep(self, step):
        self.editor.setSingleStep(step)
        self.slider.setSingleStep(step)


class FeedOverrideControl(FeedControl):
    """Program feed percentage with direct adjustment and reset actions.

    Like FeedControl, it only exposes a bounded value. The owning application
    decides whether and how to apply that value to a running program.
    """

    def __init__(self, parent=None):
        super().__init__(parent, minimum=10, maximum=200, value=100)
        self.setObjectName('feedOverrideControl')
        self.title_label.setText('Feed override')
        self.unit_label.hide()
        self.editor.setSuffix(' %')
        self.editor.setAccessibleName('Program feed override percentage')
        self.editor.setToolTip('Enter 10 to 200 percent of the programmed feed rate.')
        self.editor.installEventFilter(self)
        self.slider.setAccessibleName('Program feed override percentage')
        self.slider.setSingleStep(1)
        self.slider.setPageStep(10)
        actions = W.QHBoxLayout()
        actions.setSpacing(5)
        self.decrease_button = W.QPushButton('−10%', self)
        self.reset_button = W.QPushButton('Reset 100%', self)
        self.increase_button = W.QPushButton('+10%', self)
        for button, accessible, tip in (
            (self.decrease_button, 'Decrease feed override by ten percentage points',
             'Decrease by 10 percentage points, down to 10%.'),
            (self.reset_button, 'Reset feed override to 100 percent',
             'Restore the programmed feed rate.'),
            (self.increase_button, 'Increase feed override by ten percentage points',
             'Increase by 10 percentage points, up to 200%.'),
        ):
            button.setObjectName('compact')
            button.setMinimumHeight(30)
            button.setFocusPolicy(C.Qt.NoFocus)
            button.setAccessibleName(accessible)
            button.setToolTip(tip)
            actions.addWidget(button, 2 if button is self.reset_button else 1)
        self.layout().addLayout(actions)
        self.decrease_button.clicked.connect(lambda: self._adjust(-10))
        self.increase_button.clicked.connect(lambda: self._adjust(10))
        self.reset_button.clicked.connect(self._reset)

    def _update_limits(self):
        self.minimum_label.setText(f'{self.minimum()}%')
        self.maximum_label.setText(f'{self.maximum()}%')

    def _adjust(self, delta):
        self.editor.setFocus(C.Qt.MouseFocusReason)
        self.editor.interpretText()
        self.setValue(self.value() + delta)

    def _reset(self):
        self.editor.setFocus(C.Qt.MouseFocusReason)
        self.setValue(100)

    def eventFilter(self, watched, event):
        if watched is self.editor and event.type() == C.QEvent.Wheel:
            event.ignore()
            return True
        return super().eventFilter(watched, event)


class JogControls(W.QWidget):
    """Drop-in jog settings: mode (0 step/1 continuous), increment and feed."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('jogControls')
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(12)
        self.mode = SegmentedChoice(('Step', 'Continuous'), self, order=(1, 0), selected=1)
        self.mode.setAccessibleName('Jog mode')
        self.mode.buttons[1].setToolTip('Hold an axis button to move; release to stop.')
        self.mode.buttons[0].setToolTip('Move the selected distance once per click.')
        layout.addWidget(self.mode)
        self.step_row = W.QWidget(self)
        step_layout = W.QHBoxLayout(self.step_row)
        step_layout.setContentsMargins(0, 0, 0, 0)
        step_layout.setSpacing(8)
        step_label = W.QLabel('Step · mm')
        step_label.setObjectName('controlLabel')
        step_layout.addWidget(step_label)
        self.increment = SegmentedChoice(('0.1', '1', '10'), self.step_row)
        self.increment.setAccessibleName('Jog step distance in millimetres')
        step_layout.addWidget(self.increment, 1)
        layout.addWidget(self.step_row)
        self.feed = FeedControl(self)
        layout.addWidget(self.feed)
        self.step_row.setVisible(False)
        self.mode.currentIndexChanged.connect(lambda index: self.step_row.setVisible(index == 0))
