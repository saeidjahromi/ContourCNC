"""Jog settings behavior, without an application or a hardware backend."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from pathlib import Path
import pytest
from PySide6 import QtCore as C, QtGui as G, QtTest as T, QtWidgets as W
from contourcnc.operator_controls import JogControls
from contourcnc.keyboard_jog import KeyboardJogger
from contourcnc.theme import apply_theme


@pytest.fixture(scope='module')
def qt():
    app = W.QApplication.instance() or W.QApplication([])
    # Qt's Windows offscreen plugin has no system font database of its own.
    if not G.QFontDatabase.families():
        for filename in ('segoeui.ttf', 'seguisb.ttf', 'segoeuib.ttf'):
            path = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts' / filename
            if path.is_file():
                G.QFontDatabase.addApplicationFont(str(path))
    apply_theme(app)
    return app


@pytest.fixture
def controls(qt):
    controls = JogControls()
    controls.resize(270, 190)
    controls.show()
    qt.processEvents()
    yield controls
    controls.close()
    controls.deleteLater()
    qt.processEvents()


def test_continuous_default_and_step_selection(controls, qt):
    assert controls.mode.currentIndex() == 1
    assert controls.mode.currentText() == 'Continuous'
    assert not controls.step_row.isVisible()
    changes = []
    controls.mode.currentIndexChanged.connect(changes.append)
    T.QTest.mouseClick(controls.mode.buttons[0], C.Qt.LeftButton)
    qt.processEvents()
    assert changes == [0]
    assert controls.step_row.isVisible()
    controls.increment.setCurrentText('10')
    assert controls.increment.currentText() == '10'
    controls.mode.setCurrentIndex(1)
    controls.mode.setCurrentIndex(1)
    assert changes == [0, 1]
    assert not controls.step_row.isVisible()


def test_feed_editor_and_slider_agree_and_follow_configured_range(controls, qt):
    feed = controls.feed
    assert feed.value() == 300 and feed.maximum() == 4000
    changes = []
    feed.valueChanged.connect(changes.append)
    feed.slider.setValue(4000)
    assert feed.value() == 4000 and changes == [4000]
    feed.editor.setFocus()
    feed.editor.selectAll()
    T.QTest.keyClicks(feed.editor, '2350')
    assert feed.value() == 4000
    T.QTest.keyClick(feed.editor, C.Qt.Key_Return)
    assert feed.value() == feed.slider.value() == 2350
    feed.setMaximum(1200)
    assert feed.value() == feed.slider.value() == 1200
    assert feed.slider.maximum() == 1200 and changes == [4000, 2350, 1200]
    feed.setRange(100, 4000)
    feed.setValue(2)
    assert feed.value() == feed.slider.value() == 100
    feed.setEnabled(False)
    assert not feed.editor.isEnabled() and not feed.slider.isEnabled()


def test_feed_typing_and_slider_focus_are_excluded_from_keyboard_jog(controls, qt):
    controls.activateWindow()
    qt.processEvents()
    feed = controls.feed
    assert KeyboardJogger.editing(None, feed.editor)
    assert KeyboardJogger.editing(None, feed.editor.lineEdit())
    T.QTest.mouseClick(feed.slider, C.Qt.LeftButton, pos=C.QPoint(30, feed.slider.height() // 2))
    qt.processEvents()
    assert feed.editor.hasFocus()
    # A styled NoButtons spin box collapses to a 1 px editor in Qt 6.12.
    assert feed.editor.lineEdit().width() > 40


def test_step_controls_fit_narrow_operator_column(controls, qt):
    controls.mode.setCurrentIndex(0)
    controls.resize(238, 210)
    qt.processEvents()
    for widget in (controls.mode, controls.step_row, controls.feed):
        assert widget.geometry().right() < controls.width()
        assert widget.width() > 0
    for choice in (controls.mode, controls.increment):
        for button in choice.buttons.values():
            assert button.width() >= button.fontMetrics().horizontalAdvance(button.text()) + 10
