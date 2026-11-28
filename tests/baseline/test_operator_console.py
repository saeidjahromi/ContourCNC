import json
from pathlib import Path
from unittest.mock import Mock
import pytest
from PySide6 import QtGui as G,QtWidgets as W
from contourcnc.file_history import FileHistory
from contourcnc.console_widgets import LcdReadout
from test_ui import qt,window,wait


def test_recent_files_persist_folder_order_dedup_and_bound(tmp_path):
    store=FileHistory(tmp_path/'state.json')
    for n in range(15):store.opened(tmp_path/f'part-{n}.nc')
    store.opened(tmp_path/'part-5.nc')
    reopened=FileHistory(store.path)
    assert reopened.folder==str(tmp_path)
    assert len(reopened.recent)==12
    assert Path(reopened.recent[0]).name=='part-5.nc'
    assert len(set(reopened.recent))==12


@pytest.mark.parametrize('value',[[],None,{'recent':'not a list','folder':7},'bad JSON'])
def test_malformed_file_preferences_do_not_break_startup(tmp_path,value):
    path=tmp_path/'state.json';path.write_text(json.dumps(value))
    store=FileHistory(path)
    assert store.recent==[] and store.folder==''


def test_reset_is_enable_disable_and_blink_stops_when_disabled(window,monkeypatch):
    window.timer.stop();enable=Mock();stop=Mock()
    monkeypatch.setattr(window,'enable',enable);monkeypatch.setattr(window,'stop',stop)
    window.enable_btn.click();enable.assert_called_once();stop.assert_not_called()
    window.enabled=True;window.refresh();window.flash_reset()
    assert window.enable_btn.property('state') in ('enabled','enabled-bright')
    window.enable_btn.click();stop.assert_called_once()
    window.enabled=False;window.flash_reset()
    assert window.enable_btn.text()=='Reset' and window.enable_btn.property('state')=='disabled'


def test_toggle_labels_do_not_change_and_air_run_still_inhibits_spindle(window,monkeypatch):
    window.enable();window.keyboard_toggle.click()
    assert window.keyboard_toggle.isChecked() and window.keyboard_toggle.text()=='Keyboard jog'
    window.air_run.click()
    assert window.air_run.isChecked() and window.air_run.text()=='Air run'
    assert not window.spindle_start.isEnabled()
    task=Mock();monkeypatch.setattr(window,'task',task)
    window.spindle(True);task.assert_not_called();assert window.rpm==0


def test_selected_source_line_does_not_follow_execution_cursor(window):
    window.editor.setPlainText('G21\nG90\nG1 X1 F300\nM30')
    block=window.editor.document().findBlockByNumber(2)
    window.editor.setTextCursor(G.QTextCursor(block));assert window.restart_line.value()==3
    window.running=True;window.editor.mark_line(4)
    assert window.restart_line.value()==3
    window.running=False


@pytest.mark.parametrize('space,axes,expected',[
    ('work',(0,1),[10.,20.,-.2]),('work',(2,),[10.1,20.1,-.1]),
    ('machine',(0,1),[0.,0.,-.2]),('machine',(2,),[10.1,20.1,0.]),
])
def test_zero_move_routes_only_requested_axes_and_keeps_file(window,qt,monkeypatch,space,axes,expected):
    window.timer.stop();window.coords.machine=[10.1,20.1,-.2];window.coords.offset=[10.,20.,-.1]
    original='G21 G90\nG1 X30 F300';window.editor.setPlainText(original);window.filename='original.nc'
    window.enable();captured=[]
    monkeypatch.setattr(W.QMessageBox,'question',lambda *args:W.QMessageBox.Ok)
    monkeypatch.setattr(window,'run_plan',lambda job,**kwargs:captured.append((job,kwargs)))
    window.go_zero(space,axes);wait(qt,lambda:bool(captured))
    job,options=captured[0]
    assert job.end==pytest.approx(expected)
    assert not options['record_job'] and all(not s.get('spindle',0) for s in job.parser_states)
    assert window.editor.toPlainText()==original and window.filename=='original.nc'
    job.path.unlink(missing_ok=True)


def test_cancel_zero_review_never_dispatches(window,qt,monkeypatch):
    window.enable();window.coords.machine=[1.,1.,-1.]
    calls=[];dispatch=Mock()
    monkeypatch.setattr(window,'run_plan',dispatch)
    monkeypatch.setattr(W.QMessageBox,'question',lambda *args:(calls.append(True) or W.QMessageBox.Cancel))
    window.go_zero('machine',(0,1));wait(qt,lambda:bool(calls))
    assert not window.busy;dispatch.assert_not_called()


def test_stop_during_zero_review_cancels_even_if_reenabled(window,qt,monkeypatch):
    window.enable();window.coords.machine=[1.,1.,-1.]
    calls=[];dispatch=Mock();monkeypatch.setattr(window,'run_plan',dispatch)
    def interrupt(*args):
        window.stop();window.enable();calls.append(True)
        return W.QMessageBox.Ok
    monkeypatch.setattr(W.QMessageBox,'question',interrupt)
    window.go_zero('machine',(0,1));wait(qt,lambda:bool(calls))
    dispatch.assert_not_called()


def test_lcd_work_edit_and_machine_display_are_distinct(window,qt,monkeypatch):
    window.coords.machine=[40.,50.,-20.];window.coords.offset=[10.,15.,-5.];window.refresh()
    assert window.dros[0].text()=='30.000' and window.machine_labels[0].text()=='40.000'
    assert isinstance(window.dros[0],LcdReadout)
    assert window.dros[0].property('role')=='work' and window.machine_labels[0].property('role')=='machine'
    edit=Mock();monkeypatch.setattr(window,'edit_work',edit);window.dros[0].click();edit.assert_called_once_with(0)
    window.dros[0].setText('-1234567.125')
    assert window.dros[0].number.value()==pytest.approx(-1234567.125)


def test_recent_menu_loads_file_and_uses_folder_without_changing_coordinates(window,qt,tmp_path,monkeypatch):
    path=tmp_path/'part.nc';path.write_text('G21G90\nG1X1F300')
    before=window.coords.machine.copy();window.load_path(path);wait(qt,lambda:not window.busy)
    assert window.coords.machine==before and window.file_history.recent==[str(path)]
    window.close_file();window.recent_menu.actions()[0].trigger();wait(qt,lambda:not window.busy)
    assert window.filename=='part.nc'
    arguments=[]
    monkeypatch.setattr(W.QFileDialog,'getOpenFileName',lambda *args,**kwargs:(arguments.append(args) or ('','')))
    window.load_file();assert arguments[0][2]==str(tmp_path)
