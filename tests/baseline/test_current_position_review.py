"""Retained Home is reviewed with injected statuses only; no real transport."""
import copy

import pytest
from PySide6 import QtWidgets as W

from contourcnc import app as ui
from test_ui import qt, window, wait
from test_reference_lifecycle_ui import referenced


def uncertain(window):
    window.reference_store.mark_uncertain('Interrupted motion; physical position needs review')
    window.reference_continuity = False
    window.position_warning = 'Interrupted motion; physical position needs review'


def test_current_readings_acceptance_preserves_home_and_all_fixture_offsets(referenced, qt, monkeypatch):
    window, status, backend = referenced
    original = copy.deepcopy(window.coords)
    offsets = window.config.get_work_offsets()
    uncertain(window)
    status['positions'][0] += 1600
    prompts, continued = [], []
    def confirm(*args):
        prompts.append(args[2])
        return W.QMessageBox.Yes
    monkeypatch.setattr(W.QMessageBox, 'question', confirm)
    window.review_current_position(lambda: continued.append(True))
    wait(qt, lambda: bool(continued))
    assert len(prompts) == 1 and 'X110.000' in prompts[0]
    assert backend.calls == ['status', 'status'] and continued == [True]
    assert window.coords.reference == original.reference and window.coords.homed_axes == original.homed_axes
    assert window.coords.machine == [110., 200., -50.]  # Never restored the old100 mm checkpoint.
    assert window.config.get_work_offsets() == offsets
    assert window.reference_continuity and not window.position_warning
    record = window.reference_store.load()
    assert record.clean and record.reference == tuple(original.reference)
    assert record.machine == (110., 200., -50.) and not window.enabled and not backend.armed


@pytest.mark.parametrize('field,value', [
    ('first_jog_active', True), ('probe_active', True), ('pending_motion', True),
    ('streaming', True), ('held', True), ('engine_state', 7), ('faulted', True),
    ('motion_ack_uncertain', True), ('fault_code', -1006), ('serial', 54321), ('connected', False),
])
def test_unhealthy_or_incompatible_status_cannot_clear_position_warning(referenced, qt, monkeypatch, field, value):
    window, status, backend = referenced
    uncertain(window)
    before = window.reference_store.load()
    status[field] = value
    monkeypatch.setattr(W.QMessageBox, 'question', lambda *args: pytest.fail('Invalid status must not offer acceptance'))
    window.review_current_position()
    wait(qt, lambda: not window.busy and bool(window.error_message))
    assert window.coords.referenced and window.position_warning and not window.reference_continuity
    assert window.reference_store.load().reference == before.reference
    assert not window.reference_store.load().clean and backend.calls == ['status']


@pytest.mark.parametrize('change', ['counts', 'session', 'fault', 'stop', 'calibration'])
def test_review_rechecks_counts_session_fault_stop_and_calibration(referenced, qt, monkeypatch, change):
    window, status, backend = referenced
    uncertain(window)
    previous = copy.deepcopy(window.coords)
    continued, answered = [], []
    def confirm(*args):
        if change == 'counts': status['positions'][0] += 1
        elif change == 'session': backend.session_generation += 1
        elif change == 'fault': backend.faulted = True
        elif change == 'stop': window.stop()
        else: window.config.steps_per_mm[0] *= 2
        answered.append(True)
        return W.QMessageBox.Yes
    monkeypatch.setattr(W.QMessageBox, 'question', confirm)
    window.review_current_position(lambda: continued.append(True))
    wait(qt, lambda: bool(answered) and not window.busy)
    qt.processEvents()
    assert not continued and not window.reference_continuity and window.position_warning
    assert window.coords == previous and not window.reference_store.load().clean
    assert len(backend.calls) == (2 if change == 'counts' else 1)


def test_failed_acceptance_write_does_not_publish_coordinates_or_continuity(referenced, qt, monkeypatch):
    window, status, backend = referenced
    uncertain(window)
    previous = copy.deepcopy(window.coords)
    status['positions'][0] += 1600
    monkeypatch.setattr(W.QMessageBox, 'question', lambda *args: W.QMessageBox.Yes)
    def fail(*args, **kwargs): raise OSError('Accepted-position disk failure')
    monkeypatch.setattr(window.reference_store, 'checkpoint', fail)
    continued = []
    window.review_current_position(lambda: continued.append(True))
    wait(qt, lambda: bool(window.error_message) and not window.busy)
    assert 'disk failure' in window.error_message and not continued
    assert window.coords == previous and not window.reference_continuity and window.position_warning
    assert not window.reference_store.load().clean


def test_stop_cancels_queued_continuation_after_acceptance(referenced, qt, monkeypatch):
    window, status, backend = referenced
    uncertain(window)
    monkeypatch.setattr(W.QMessageBox, 'question', lambda *args: W.QMessageBox.Yes)
    message = window.message
    stopped, continued = [], []
    def stop_after_acceptance(text, **kwargs):
        message(text, **kwargs)
        if text.startswith('Current readings accepted'):
            stopped.append(True)
            window.stop()
    monkeypatch.setattr(window, 'message', stop_after_acceptance)
    window._zero_move_token = object()
    window.review_current_position(lambda: continued.append(True))
    wait(qt, lambda: bool(stopped) and not window.busy)
    qt.processEvents()
    assert not continued and window._position_review_token is None and window._zero_move_token is None
    assert window.stop_event.is_set() and not window.enabled


def test_session_change_during_checkpoint_keeps_record_uncertain(referenced, qt, monkeypatch):
    window, status, backend = referenced
    uncertain(window)
    before = copy.deepcopy(window.coords)
    status['positions'][0] += 1600
    checkpoint = window.reference_store.checkpoint
    def changed(*args, **kwargs):
        record = checkpoint(*args, **kwargs)
        backend.session_generation += 1
        return record
    monkeypatch.setattr(window.reference_store, 'checkpoint', changed)
    monkeypatch.setattr(W.QMessageBox, 'question', lambda *args: W.QMessageBox.Yes)
    window.review_current_position()
    wait(qt, lambda: backend.session_generation != 7 and not window.busy)
    assert window.coords == before and window.position_warning and not window.reference_continuity
    assert not window.reference_store.load().clean


def test_known_position_clears_warning_only_after_persistence(referenced, qt, monkeypatch):
    from test_reference_lifecycle_ui import known_position_dialog
    window, status, backend = referenced
    uncertain(window)
    known_position_dialog(monkeypatch, [50., 60., -20.])
    window.set_reference()
    wait(qt, lambda: not window.busy)
    assert not window.position_warning and window.reference_continuity
    assert window.coords.machine == [50., 60., -20.] and window.reference_store.load().clean


def test_incompatible_assessment_does_not_retain_usable_reference(referenced):
    window, status, backend = referenced
    window.config.steps_per_mm[0] *= 2
    window.assess_saved_reference(status)
    assert window.reference_decision.action == 'unavailable'
    assert not window.reference_continuity and not window.coords.referenced
    assert window.reference_store.load().reference == (2., 3., 4.)


def test_warning_prevents_background_checkpoint_from_becoming_clean(referenced):
    window, status, backend = referenced
    uncertain(window)
    window.reference_continuity = True  # Defence against an obsolete UI flag.
    status['positions'][0] += 1600
    window.checkpoint_reference(status)
    assert not window.reference_store.load().clean
    assert window.reference_store.load().machine == (100., 200., -50.)


def test_checkpoint_dedup_cannot_hide_wrong_controller_identity(referenced):
    window, status, backend = referenced
    window.checkpoint_reference(status)
    with pytest.raises(RuntimeError, match='serial'):
        window.checkpoint_reference({**status, 'serial': 54321})


def test_stop_checkpoint_failure_retains_home_but_revokes_clean_continuity(referenced, qt, monkeypatch):
    window, status, backend = referenced
    backend.armed = True
    window.enabled = True
    window._stop_position_verified = True  # Previous Stop must not count.
    def disarm():
        backend.armed = False
        backend.session_generation += 1
    monkeypatch.setattr(backend, 'disarm', disarm, raising=False)
    monkeypatch.setattr(backend, 'diagnostics', lambda: dict(available=True,stop_confirmed=True,last_positions=status['positions']), raising=False)
    def fail(*args, **kwargs): raise OSError('Stopped-position disk failure')
    monkeypatch.setattr(window.reference_store, 'checkpoint_existing', fail)
    window.request_disarm(preserve_home=True)
    wait(qt, lambda: not window.stopping)
    assert window.coords.referenced and window.position_warning
    assert not window.reference_continuity and not window._stop_position_verified
    assert not window.reference_store.load().clean and not window.enabled


def test_direct_run_cannot_bypass_position_review(referenced, monkeypatch):
    from types import SimpleNamespace
    window, status, backend = referenced
    uncertain(window)
    window.enabled = True
    monkeypatch.setattr(window, 'task', lambda *args, **kwargs: pytest.fail('Unreviewed run must not start a worker'))
    window.run_plan(SimpleNamespace())
    assert not window.running and 'Review the current machine position' in window.status.text()


def test_close_cancels_pending_position_and_zero_reviews(window):
    window._position_review_token = object()
    window._zero_move_token = object()
    window.close()
    assert window._position_review_token is None and window._zero_move_token is None


def test_obsolete_queued_stop_never_disarms_replacement_session(referenced, monkeypatch):
    from types import SimpleNamespace
    window, status, backend = referenced
    tasks = []
    monkeypatch.setattr(window, 'pool', SimpleNamespace(start=tasks.append))
    monkeypatch.setattr(backend, 'disarm', lambda: pytest.fail('Old Stop must not touch a new session'), raising=False)
    before = window.reference_store.load()
    window.request_disarm()
    backend.session_generation += 1
    tasks[0].run()
    assert not window.stopping and window.coords.referenced and window.reference_continuity
    assert window.reference_store.load() == before and backend.calls == []
