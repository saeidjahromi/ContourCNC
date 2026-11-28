"""Operator controls remain visible, legible and addressable in compact use."""
import os
from pathlib import Path

import pytest
from PySide6 import QtCore as C, QtGui as G, QtWidgets as W
from contourcnc.theme import apply_theme
from test_ui import qt, window


@pytest.fixture
def styled(window, qt):
    if not G.QFontDatabase.families():
        for name in ('segoeui.ttf', 'seguisb.ttf', 'segoeuib.ttf', 'consola.ttf'):
            path = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts' / name
            if path.is_file():
                G.QFontDatabase.addApplicationFont(str(path))
    apply_theme(qt)
    window.timer.stop()
    window.reset_timer.stop()
    return window


@pytest.mark.parametrize('step,position_warning', [(False, False), (True, False), (True, True)])
def test_compact_console_contains_controls_without_operator_scrolling(styled, qt, step, position_warning):
    w = styled
    if step:
        w.jog_mode.setCurrentIndex(0)
    if position_warning:
        # Disconnected presentation only; no backend is ever constructed.
        w.mode.setCurrentIndex(1)
        w.position_warning = 'Controller power changed. Review the saved Home position.'
    w.refresh()
    w.resize(1280, 720)
    for _ in range(4):
        qt.processEvents()
    assert w.height() == 720 and w.minimumSizeHint().height() <= 720
    assert not w.findChildren(W.QScrollArea)
    for widget in (
        w.enable_btn, w.start_btn, w.pause_btn, w.stop_btn, w.jog_feed.editor,
        w.jog_feed.slider, *w.jog_buttons, w.spindle_start, w.spindle_stop,
        *w.dros, *w.machine_labels, w.soft_limits, w.setup_btn, w.buffer_info,
    ):
        rect = C.QRect(widget.mapTo(w, C.QPoint()), widget.size())
        assert widget.isVisible() and w.rect().contains(rect), (widget.objectName(), widget.text() if hasattr(widget, 'text') else '', rect)
    for widget in (w.jog_feed.editor, w.jog_feed.slider):
        rect = C.QRect(widget.mapTo(w.jog_controls, C.QPoint()), widget.size())
        assert w.jog_controls.rect().contains(rect)
    assert w.hardware is None


def test_lcd_accessibility_identifies_axis_coordinate_space_and_value(styled):
    styled.coords.machine = [40, 50, -20]
    styled.coords.offset = [10, 15, -5]
    styled.refresh()
    assert styled.dros[0].accessibleName() == 'Work X: 30.000 millimetres'
    assert styled.machine_labels[0].accessibleName() == 'Machine X: 40.000 millimetres'
    assert styled.dros[2].accessibleName() == 'Work Z: -15.000 millimetres'


def test_banner_retains_full_status_and_respects_styled_content_inset(styled, qt):
    text = 'Disconnected. ' + 'Review saved machine position. ' * 40
    styled.banner.setText(text)
    qt.processEvents()
    assert styled.banner.text() == text and styled.banner.toolTip() == text
    assert styled.banner.contentsRect().left() >= 10
    # Rendering a long message must keep the same height/layout, not push
    # motion controls out of the console or expand the window horizontally.
    before = styled.size()
    styled.banner.grab()
    assert styled.size() == before


def test_controller_combo_keeps_a_visible_native_dropdown_indicator(styled, qt):
    combo = styled.mode
    combo.clearFocus()
    qt.processEvents()
    option = W.QStyleOptionComboBox()
    combo.initStyleOption(option)
    rect = combo.style().subControlRect(W.QStyle.CC_ComboBox, option, W.QStyle.SC_ComboBoxArrow, combo)
    pixels = combo.grab().toImage()
    ratio = pixels.devicePixelRatio()
    center = rect.center()
    # Inspect only the arrow's interior, excluding the button border/text.
    dark = sum(pixels.pixelColor(round(x * ratio), round(y * ratio)).lightness() < 150
               for x in range(center.x() - 4, center.x() + 5)
               for y in range(center.y() - 3, center.y() + 4))
    assert dark >= 6, 'The controller selector looks like a text field without its dropdown arrow'
