"""Reference lifecycle in the operator UI, with injected/no controller workers."""
from dataclasses import asdict
import copy
from types import SimpleNamespace

import pytest
from PySide6 import QtWidgets as W

from contourcnc import app as ui, test_panel
from contourcnc.model import Coordinates, MachineConfig, resources
from contourcnc.pokeys import Commissioning
from test_ui import qt, window, wait


class StatusBackend:
    connected = True
    armed = False
    faulted = False
    commissioning = None
    session_generation = 7

    def __init__(self, status):
        self.value = status
        self.calls = []

    def status(self, **kwargs):
        self.calls.append('status')
        return copy.deepcopy(self.value)

    def close(self):
        self.connected = False


@pytest.fixture
def referenced(window, monkeypatch):
    # All reads below explicitly hit StatusBackend, never PoKeys transport.
    monkeypatch.setattr(window, 'sync_idle_status', lambda: None)
    window.timer.stop()
    window.simulation = False
    window.config = MachineConfig(device_serial=12345, steps_per_mm=[160.] * 3,
        hardware=asdict(Commissioning(12345, 42, axes=6,
            physical_estop_verified=True, direction_and_scale_verified=True, fault_inputs_reviewed=True)))
    window.config.set_work_offset([25., 30., -10.])
    window.coords = Coordinates(machine=[100., 200., -50.], offset=window.config.get_work_offset(),
        reference=[2., 3., 4.], referenced=True, homed_axes=[True] * 3)
    status = dict(serial=12345, connected=1, armed=0, faulted=0, engine_state=0,
        axis_enabled_mask=0, pending_motion=0, streaming=0, positions=[16320, 32480, -7360, 0, 0, 0, 0, 0])
    backend = StatusBackend(status)
    window.hardware = backend
    window.reference_continuity = True
    window.reference_store.checkpoint(window.config, window.coords, status)
    yield window, status, backend
    window.hardware = None
    window.simulation = True


def test_home_is_persisted_before_publishing_new_home(referenced, qt, monkeypatch):
    window, status, backend = referenced
    previous = copy.deepcopy(window.coords)
    offset = window.config.get_work_offsets()
    checkpoint = window.reference_store.checkpoint
    seen = []
    def save(config, coords, fresh, **kwargs):
        assert not window.reference_store.load().clean
        assert window.coords == previous
        seen.append(coords.reference)
        return checkpoint(config, coords, fresh, **kwargs)
    monkeypatch.setattr(window.reference_store, 'checkpoint', save)
    window.home(0)
    wait(qt, lambda: not window.busy)
    assert seen and window.coords.machine == [0., 200., -50.]
    assert window.reference_store.load().reference == (102., 3., 4.)
    assert window.reference_store.load().clean and window.reference_continuity
    assert window.config.get_work_offsets() == offset
    assert backend.calls == ['status']


@pytest.mark.parametrize('reset_counters',[False,True])
def test_manual_home_survives_new_window_without_defining_home_again(referenced,qt,monkeypatch,reset_counters):
    window,status,backend=referenced
    window.config.save();offsets=window.config.get_work_offsets()
    window.home();wait(qt,lambda:not window.busy)
    assert 'Saved for future sessions' in window.status.text()
    saved=window.reference_store.load()
    fresh=ui.MainWindow()
    try:
        fresh.timer.stop();monkeypatch.setattr(fresh,'sync_idle_status',lambda:None)
        fresh.simulation=False
        restored_status=copy.deepcopy(status)
        if reset_counters:restored_status['positions']=[0]*8
        fresh.hardware=StatusBackend(restored_status)
        fresh.clear_home();fresh.assess_saved_reference(restored_status);fresh.refresh()
        if reset_counters:
            assert fresh.reference_decision.action=='confirm' and fresh.coords.referenced and fresh.position_warning
            monkeypatch.setattr(W.QMessageBox,'question',lambda *args:W.QMessageBox.Yes)
            fresh.restore_saved_reference();wait(qt,lambda:not fresh.busy)
        else:
            assert fresh.reference_decision.action=='restore'
            assert fresh.coords.reference==list(saved.reference)
        assert fresh.coords.referenced and fresh.coords.machine==[0,0,0]
        assert fresh.config.get_work_offsets()==offsets
        assert not fresh.enabled and not fresh.running
    finally:
        fresh.hardware=None;fresh.close()


def test_failed_home_save_keeps_prior_mapping_dirty_and_does_not_publish_home(referenced, qt, monkeypatch):
    window, status, backend = referenced
    previous = window.reference_store.load()
    def fail(*args, **kwargs):
        raise OSError('checkpoint disk failure')
    monkeypatch.setattr(window.reference_store, 'checkpoint', fail)
    window.home()
    wait(qt, lambda: not window.busy)
    record = window.reference_store.load()
    assert record.reference == previous.reference and record.machine == previous.machine
    assert not record.clean and not window.reference_continuity and window.coords.referenced and window.position_warning
    assert 'checkpoint disk failure' in window.error_message


def test_failed_home_checkpoint_rolls_back_pending_work_zero_adjustments(referenced, qt, monkeypatch):
    window, status, backend = referenced
    window.config.set_work_offset([100., 30., -10.])
    window.config.save()
    window.coords.offset=window.config.get_work_offset()
    window.pending_work_zeros['G54'].add(0)
    previous=copy.deepcopy(window.config)
    def fail(*args, **kwargs):
        assert window.config.get_work_offset()[0]==0.  # Shift was staged.
        raise OSError('home checkpoint unavailable')
    monkeypatch.setattr(window.reference_store, 'checkpoint', fail)
    window.home(0)
    wait(qt, lambda: not window.busy)
    assert window.config==previous
    assert MachineConfig.load().get_work_offsets()==previous.get_work_offsets()
    assert window.coords.offset==previous.get_work_offset()
    assert not window.reference_store.load().clean and window.coords.referenced and window.position_warning
    assert 'home checkpoint unavailable' in window.error_message


def known_position_dialog(monkeypatch, known):
    class Dialog:
        def __init__(self, *args):
            self.values = [SimpleNamespace(value=lambda value=value: value) for value in known]
        def exec(self):
            return W.QDialog.Accepted
    monkeypatch.setattr(ui, 'ReferenceDialog', Dialog)


def test_known_position_persists_without_overwriting_fixture_offsets(referenced, qt, monkeypatch):
    window, status, backend = referenced
    offsets = window.config.get_work_offsets()
    known_position_dialog(monkeypatch, [50., 60., -20.])
    window.set_reference()
    wait(qt, lambda: not window.busy)
    record = window.reference_store.load()
    assert record.machine == (50., 60., -20.) and record.reference == (52., 143., -26.)
    assert record.clean and window.reference_continuity
    assert window.coords.machine == [50., 60., -20.]
    assert window.config.get_work_offsets() == offsets and backend.calls == ['status']


def test_known_position_save_failure_does_not_publish_new_reference(referenced, qt, monkeypatch):
    window, status, backend = referenced
    previous = window.reference_store.load()
    known_position_dialog(monkeypatch, [50., 60., -20.])
    def fail(*args, **kwargs):
        raise OSError('known-position write failure')
    monkeypatch.setattr(window.reference_store, 'checkpoint', fail)
    window.set_reference()
    wait(qt, lambda: not window.busy)
    record = window.reference_store.load()
    assert record.reference == previous.reference and not record.clean
    assert window.coords.referenced and window.position_warning and not window.reference_continuity


@pytest.mark.parametrize('change', ['scale', 'mapping', 'serial', 'enabled', 'slots'])
def test_settings_mapping_changes_invalidate_reference_before_persisting(referenced, monkeypatch, change):
    window, status, backend = referenced
    candidate = copy.deepcopy(window.config)
    if change == 'scale': candidate.steps_per_mm[0] = 80.
    elif change == 'mapping': candidate.hardware['fingerprint'] = 43
    elif change == 'serial': candidate.device_serial = 54321
    elif change == 'enabled': candidate.enabled_axes[0] = False
    else: candidate.hardware['axes'] = 8
    real_save = MachineConfig.save
    saved = []
    def save(config):
        saved.append(not window.reference_store.load().clean)
        assert not window.reference_continuity and not window.coords.referenced
        return real_save(config)
    monkeypatch.setattr(MachineConfig, 'save', save)
    assert window.save_config(candidate)
    assert saved == [True] and window._reference_checkpoint_key is None
    assert not window.reference_store.load().clean


def test_normal_fixture_feed_and_tool_changes_preserve_reference(referenced):
    window, status, backend = referenced
    candidate = copy.deepcopy(window.config)
    candidate.max_feed[0] = 800.
    candidate.tool_lengths = {'16': 0.}
    candidate.set_work_offset([10., 20., -30.])
    assert window.save_config(candidate)
    assert window.reference_continuity and window.coords.referenced
    assert window.reference_store.load().clean


def test_uncertainty_write_failure_blocks_mapping_change(referenced, monkeypatch):
    window, status, backend = referenced
    previous = copy.deepcopy(window.config)
    def fail(*args, **kwargs):
        raise OSError('uncertainty storage unavailable')
    monkeypatch.setattr(window.reference_store, 'mark_uncertain', fail)
    assert not window.save_config(steps_per_mm=[80.] * 3)
    assert window.config == previous and not window.reference_continuity


def test_calibration_in_checkpoint_key_prevents_silently_reusing_old_geometry(referenced):
    window, status, backend = referenced
    window.checkpoint_reference(status)
    before = window.reference_store.load()
    window.config.steps_per_mm[0] = 80.  # Unexpected mutation outside Save.
    with pytest.raises(RuntimeError, match='changing calibration'):
        window.checkpoint_reference(status)
    after = window.reference_store.load()
    assert after.calibration == before.calibration and after.reference == before.reference
    assert not after.clean and not window.reference_continuity


def test_unsettled_shutdown_cannot_be_recorded_clean(referenced):
    window, status, backend = referenced
    status['pending_motion'] = 1
    with pytest.raises(RuntimeError, match='unsettled'):
        window.checkpoint_reference(status, clean_shutdown=True)


def first_jog_fixture(window, status, monkeypatch):
    config = MachineConfig()
    config.apply_preset(resources() / 'presets/pokeys-10001.json')
    window.config = config
    status['serial'] = 10001
    window.reference_store.checkpoint(config, window.coords, status)
    window.reference_continuity = True
    class Dialog:
        def __init__(self, *args):
            self.axis = SimpleNamespace(currentIndex=lambda: 0)
            self.direction = SimpleNamespace(currentData=lambda: 1)
            self.distance_choice = SimpleNamespace(currentData=lambda: .1)
            self.test_feed = SimpleNamespace(currentData=lambda: 10.)
        def exec(self):
            return W.QDialog.Accepted
    monkeypatch.setattr(ui, 'FirstJogDialog', Dialog)


def test_commissioning_jog_marks_uncertain_before_its_worker(referenced, qt, monkeypatch):
    window, status, backend = referenced
    first_jog_fixture(window, status, monkeypatch)
    calls = []
    def run(*args, **kwargs):
        record = window.reference_store.load()
        calls.append(not record.clean)
        assert not window.reference_continuity
        return copy.deepcopy(status)
    monkeypatch.setattr(ui, 'run_first_jog_check', run)
    window.first_jog()
    wait(qt, lambda: not window.busy)
    assert calls == [True] and not window.reference_store.load().clean


def test_commissioning_jog_storage_failure_prevents_worker_start(referenced, monkeypatch):
    window, status, backend = referenced
    first_jog_fixture(window, status, monkeypatch)
    def fail(*args, **kwargs):
        raise OSError('cannot persist uncertainty')
    monkeypatch.setattr(window.reference_store, 'mark_uncertain', fail)
    monkeypatch.setattr(ui, 'run_first_jog_check', lambda *a, **k: pytest.fail('Motion worker started'))
    window.first_jog()
    assert not window.running and not window.busy and not window.reference_continuity
    assert 'Cannot save reference uncertainty' in window.status.text()


class InertThread:
    created = []
    def __init__(self, *args, **kwargs):
        self.created.append(self)
    def start(self):
        pass


def test_opening_air_panel_in_simulation_does_not_dirty_reference(referenced, qt, monkeypatch):
    window, status, backend = referenced
    backend.connected = False
    monkeypatch.setattr(test_panel.threading, 'Thread', InertThread)
    window.open_air_tests()
    panel = window.air_test_window
    try:
        assert window.reference_store.load().clean
        panel.start((1,))
        assert window.reference_store.load().clean
    finally:
        panel.active = False
        panel.close()


def test_physical_air_test_marks_reference_before_constructing_worker(referenced, qt, monkeypatch):
    window, status, backend = referenced
    first_jog_fixture(window, status, monkeypatch)
    backend.connected = False
    observed = []
    class Thread(InertThread):
        def __init__(self, *args, **kwargs):
            observed.append(not window.reference_store.load().clean)
            assert not window.reference_continuity
            super().__init__(*args, **kwargs)
    monkeypatch.setattr(test_panel.threading, 'Thread', Thread)
    window.open_air_tests()
    panel = window.air_test_window
    try:
        panel.mode.setCurrentIndex(1)
        panel.setup.setChecked(True)
        panel.ready.setChecked(True)
        panel.start((1,))
        assert observed == [True] and not window.reference_store.load().clean
    finally:
        panel.active = False
        panel.close()


def test_physical_air_test_storage_failure_prevents_worker(referenced, qt, monkeypatch):
    window, status, backend = referenced
    first_jog_fixture(window, status, monkeypatch)
    backend.connected = False
    def fail(*args, **kwargs):
        raise OSError('cannot persist test uncertainty')
    monkeypatch.setattr(window.reference_store, 'mark_uncertain', fail)
    monkeypatch.setattr(test_panel.threading, 'Thread', lambda *a, **k: pytest.fail('Physical worker created'))
    window.open_air_tests()
    panel = window.air_test_window
    try:
        panel.mode.setCurrentIndex(1)
        panel.setup.setChecked(True)
        panel.ready.setChecked(True)
        panel.start((1,))
        assert not panel.active and panel.worker is None
        assert 'Cannot save reference uncertainty' in panel.status.text()
    finally:
        panel.close()
