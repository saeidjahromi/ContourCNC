"""Operator control regressions; Qt and local simulation only."""
from PySide6 import QtCore as C,QtTest as T,QtWidgets as W
from contourcnc.ui_widgets import FixtureDialog
from test_ui import qt,window,wait


def test_escape_aborts_file_with_keyboard_jog_disabled(window,qt):
    window.activateWindow(); window.raise_(); window.setFocus(); qt.processEvents()
    window.editor.setPlainText('G21 G90\nG1 X10 F300')
    window.generate(); wait(qt,lambda:not window.busy)
    window.enable(); window.run_program(); wait(qt,lambda:window.coords.machine[0]>.1)
    assert not window.keyboard_toggle.isChecked()
    T.QTest.keyClick(window,C.Qt.Key_Escape); wait(qt,lambda:not window.busy)
    assert not window.enabled and window.coords.machine[0]<10 and window.completed_runs==0


def test_escape_aborts_pointer_jog(window,qt):
    window.enable(); window.jog_mode.setCurrentIndex(1)
    window.activateWindow(); window.raise_(); window.setFocus(); qt.processEvents()
    button=next(b for b in window.jog_buttons if b.text()=='X+')
    T.QTest.mousePress(button,C.Qt.LeftButton); wait(qt,lambda:window.coords.machine[0]>.1)
    T.QTest.keyClick(window,C.Qt.Key_Escape); T.QTest.mouseRelease(button,C.Qt.LeftButton)
    wait(qt,lambda:not window.busy)
    assert not window.enabled and window.pointer.control is None and window.completed_runs==0


def test_fixture_editor_no_op_preserves_full_precision(window):
    config=window.motion_config(); config.set_work_offset([.12345678912345,-123.45678912345,1e-9],'G58')
    dialog=FixtureDialog(config,True,window); dialog.save()
    assert dialog.result()==W.QDialog.Accepted and dialog.offsets==config.get_work_offsets()


def test_compact_window_preview_summary_editor_do_not_overlap(window,qt):
    window.resize(1000,650)
    window.plan_info.setText('72 min 43 s · 4,362,787 motion slots · X −24.88…99.22  Y 32.93…527.09  Z −66.86…15.79 mm\nPREVIEW ONLY · Set the work zero and regenerate before Run.')
    qt.processEvents()
    top=lambda w:w.mapTo(window,C.QPoint(0,0)).y()
    assert top(window.toolpath)+window.toolpath.height()<=top(window.plan_info)
    assert top(window.plan_info)+window.plan_info.height()<=top(window.tabs)
    window.tabs.setCurrentWidget(window.code_tab);qt.processEvents()
    assert window.editor.isVisible() and window.plan_info.isVisible() and window.stop_btn.isVisible()
    assert top(window.stop_btn)+window.stop_btn.height()<window.height()
