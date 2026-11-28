"""Feed override UI contracts; no application or hardware backend is created."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from pathlib import Path
import pytest
from PySide6 import QtCore as C, QtGui as G, QtTest as T, QtWidgets as W
from contourcnc.keyboard_jog import KeyboardJogger
from contourcnc.operator_controls import FeedOverrideControl
from contourcnc.theme import apply_theme


@pytest.fixture(scope='module')
def qt():
    app = W.QApplication.instance() or W.QApplication([])
    if not G.QFontDatabase.families():
        for filename in ('segoeui.ttf', 'seguisb.ttf', 'segoeuib.ttf'):
            path = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts' / filename
            if path.is_file():
                G.QFontDatabase.addApplicationFont(str(path))
    apply_theme(app)
    return app


@pytest.fixture
def control(qt):
    control = FeedOverrideControl()
    control.resize(220, 150)
    control.show()
    control.activateWindow()
    qt.processEvents()
    yield control
    control.close()
    control.deleteLater()
    qt.processEvents()


def test_default_and_direct_buttons_clamp_without_duplicate_signals(control):
    assert (control.minimum(), control.maximum(), control.value()) == (10, 200, 100)
    assert control.editor.suffix() == ' %'
    changes = []
    control.valueChanged.connect(changes.append)
    T.QTest.mouseClick(control.decrease_button, C.Qt.LeftButton)
    T.QTest.mouseClick(control.increase_button, C.Qt.LeftButton)
    assert changes == [90, 100]
    control.setValue(195)
    changes.clear()
    T.QTest.mouseClick(control.increase_button, C.Qt.LeftButton)
    T.QTest.mouseClick(control.increase_button, C.Qt.LeftButton)
    assert changes == [200] and control.slider.value() == 200
    control.setValue(15)
    changes.clear()
    T.QTest.mouseClick(control.decrease_button, C.Qt.LeftButton)
    T.QTest.mouseClick(control.decrease_button, C.Qt.LeftButton)
    assert changes == [10] and control.slider.value() == 10
    T.QTest.mouseClick(control.reset_button, C.Qt.LeftButton)
    T.QTest.mouseClick(control.reset_button, C.Qt.LeftButton)
    assert changes == [10, 100]


def test_slider_editor_and_setter_share_one_value(control):
    changes = []
    control.valueChanged.connect(changes.append)
    control.slider.setValue(160)
    assert control.value() == 160 and changes == [160]
    control.editor.setFocus()
    control.editor.selectAll()
    T.QTest.keyClicks(control.editor, '125')
    assert control.value() == 160
    T.QTest.keyClick(control.editor, C.Qt.Key_Return)
    assert control.value() == control.slider.value() == 125
    assert changes == [160, 125]
    control.setValue(999)
    control.setValue(-50)
    assert changes == [160, 125, 200, 10]
    assert control.editor.lineEdit().width() > 40


def test_disabled_state_covers_every_user_control(control, qt):
    control.setEnabled(False)
    buttons = (control.decrease_button, control.increase_button, control.reset_button)
    for widget in (control.editor, control.slider, *buttons):
        assert not widget.isEnabled()
    changes = []
    control.valueChanged.connect(changes.append)
    for button in buttons:
        T.QTest.mouseClick(button, C.Qt.LeftButton)
    assert not changes and control.value() == 100
    control.setEnabled(True)
    assert all(widget.isEnabled() for widget in (control.editor, control.slider, *buttons))


def test_keyboard_focus_and_wheel_do_not_become_jog_or_hidden_override(control, qt):
    assert KeyboardJogger.editing(None, control.editor)
    assert KeyboardJogger.editing(None, control.editor.lineEdit())
    T.QTest.mouseClick(control.slider, C.Qt.LeftButton,
                      pos=C.QPoint(30, control.slider.height() // 2))
    qt.processEvents()
    assert control.editor.hasFocus()
    for button in (control.decrease_button, control.increase_button, control.reset_button):
        T.QTest.mouseClick(button, C.Qt.LeftButton)
        assert control.editor.hasFocus()
    for widget in (control.slider, control.editor):
        before = control.value()
        wheel = G.QWheelEvent(C.QPointF(10, 10), C.QPointF(10, 10), C.QPoint(),
                             C.QPoint(0, 120), C.Qt.NoButton, C.Qt.NoModifier,
                             C.Qt.NoScrollPhase, False)
        W.QApplication.sendEvent(widget, wheel)
        assert control.value() == before


def test_control_fits_220_pixel_column(control, qt):
    control.resize(220, 150)
    qt.processEvents()
    assert control.width() == 220
    for widget in (control.editor, control.slider, control.decrease_button,
                   control.reset_button, control.increase_button):
        assert widget.geometry().right() < control.width()
    for button in (control.decrease_button, control.reset_button, control.increase_button):
        assert button.width() >= button.fontMetrics().horizontalAdvance(button.text()) + 10
