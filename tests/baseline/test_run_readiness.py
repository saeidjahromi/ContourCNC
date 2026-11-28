"""Each blocked Run action has a visible reason; idle Disable is reversible."""
from test_ui import qt,window,wait

def test_unhomed_valid_file_explains_exact_missing_step(window,qt):
    window.editor.setPlainText('G1X0.1F300');window.generate();wait(qt,lambda:not window.busy)
    window.clear_home();window.enable();window.refresh()
    assert not window.start_btn.isEnabled() and 'Set machine Home X/Y/Z' in window.program_hint.text()
    window.home(0);window.home(1)
    assert 'Set machine Home Z' in window.program_hint.text()
    window.home(2)
    assert 'Generate the toolpath' in window.program_hint.text()
    window.generate();wait(qt,lambda:not window.busy)
    assert window.start_btn.isEnabled() and 'Ready for cycle start' in window.program_hint.text()

def test_idle_disable_keeps_valid_preview_without_claiming_missing_home_is_retained(window,qt):
    window.editor.setPlainText('G1X0.1F300');window.generate();wait(qt,lambda:not window.busy)
    job=window.current_plan;window.enable();window.disabled(preserve_home=True)
    assert window.current_plan is job and job.path.exists() and not window.start_btn.isEnabled()
    assert window.run_blockers()==['Click Reset to enable motion.']
    window.enable();assert window.start_btn.isEnabled()
    window.clear_home();window.disabled(preserve_home=True)
    assert 'Home is still required' in window.status.text() and 'Home retained' not in window.status.text()

def test_position_drift_and_empty_file_disable_run_with_visible_reason(window,qt):
    window.editor.setPlainText('G1X0.1F300');window.generate();wait(qt,lambda:not window.busy)
    window.enable();window.coords.machine[0]=10;window.refresh()
    assert not window.start_btn.isEnabled() and 'Position changed' in window.program_hint.text()
    window.close_file();assert 'Load G-code' in window.program_hint.text()
