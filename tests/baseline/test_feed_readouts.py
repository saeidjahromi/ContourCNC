"""Requested feed and spindle display are setpoints, not invented feedback."""
from PySide6 import QtWidgets as W
from contourcnc.execution import RunControl,RunUpdate
from contourcnc import app as ui
from test_ui import qt,window,wait
import pytest

def state(feed=2500,motion=10,rpm=18000,spindle=1):
    return dict(feed=feed,motion=motion,rpm=rpm,spindle=spindle)

def test_override_controls_update_requested_mm_min_and_running_control(window):
    window.set_program_readouts(state());window.run_control=RunControl();window.running=True;window.refresh()
    assert window.feed_target.text()=='2,500 mm/min'
    window.feed.setValue(50);assert window.feed_target.text()=='1,250 mm/min' and window.run_control.feed==50
    window.feed.increase_button.click();assert window.feed.value()==60 and window.feed_target.text()=='1,500 mm/min'
    window.feed.setValue(150);assert window.feed_target.text()=='3,750 mm/min'
    window.feed.reset_button.click();assert window.feed.value()==100 and window.run_control.feed==100
    assert 'actual speed' in window.feed_note.text()
    window.running=False;window.run_control=None

def test_rapid_display_never_claims_modal_f_times_override_is_rapid_speed(window):
    window.feed.setValue(50);window.set_program_readouts(state(motion=0))
    assert window.feed_target.text()=='Rapid · G0' and 'does not change G0' in window.feed_note.text()
    assert '2,500' in window.program_feed.text()
    window.set_program_readouts(state(feed=833,motion=10))
    assert window.feed_target.text()=='416.5 mm/min'

def test_program_spindle_is_separate_from_manual_target_and_air_output(window):
    window.spindle_rpm.setValue(8000);window.set_program_readouts(state());window.air_run.setChecked(True)
    assert '18,000' in window.program_spindle.text() and 'CW' in window.program_spindle.text()
    assert window.spindle_rpm.value()==8000 and window.spindle_status.text()=='AIR RUN · spindle held OFF'
    window.set_program_readouts(state(spindle=0));assert 'OFF' in window.program_spindle.text()


def test_jog_does_not_replace_program_feed_or_apply_program_override_to_it(window,qt):
    window.enable();window.feed.setValue(50);window.set_program_readouts(state())
    window.jog_feed.setValue(300);window.jog(0,1)
    wait(qt,lambda:window.completed_runs==1 and not window.busy)
    assert window.coords.machine[0]==.1
    assert window.feed_target.text()=='1,250 mm/min'
    assert '2,500' in window.program_feed.text() and '18,000' in window.program_spindle.text()

def test_file_preview_first_feed_and_inch_units_are_displayed_in_mm(window,qt):
    window.config.tool_lengths={'16':0}
    window.editor.setPlainText('G20G90\nM3S9000\nG1X0.01F10\nM5')
    window.generate();wait(qt,lambda:not window.busy)
    assert window.feed_target.text()=='254 mm/min' and 'First feed' in window.program_feed.text()
    assert '9,000' in window.program_spindle.text()
    window.close_file();assert window.feed_target.text()=='— mm/min' and window.program_spindle.text()=='Program S — rpm'

def test_refresh_never_copies_whole_editor_for_large_file_controls(window,monkeypatch):
    window.editor.setPlainText('G1X1F300\n'*80000)
    monkeypatch.setattr(window.editor,'toPlainText',lambda:pytest.fail('Status refresh must not copy the full program'))
    window.refresh();assert window.close_file_btn.isEnabled()

def test_spindle_settings_is_offline_and_reports_saved_mapping(window,monkeypatch):
    window.config.spindle_setup=dict(spindle_max_rpm=18000,pwm_pin_number=17,enable_pe_output=2,pwm_frequency_hz=20000)
    seen=[]
    def capture(dialog):
        seen.extend(label.text() for label in dialog.findChildren(W.QLabel));return W.QDialog.Rejected
    monkeypatch.setattr(W.QDialog,'exec',capture)
    window.show_spindle_settings()
    assert '18000 rpm' in seen and 'Relay 1' in seen and window.hardware is None
