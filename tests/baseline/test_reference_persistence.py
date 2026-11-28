"""Saved Home and power-cycle recovery use local fixtures only, never hardware."""
from dataclasses import asdict
import copy
import json

import pytest

from contourcnc.model import Coordinates, MachineConfig
from contourcnc.reference import ReferenceStore


@pytest.fixture
def saved(tmp_path):
    config = MachineConfig(device_serial=12345, steps_per_mm=[160., 160., 160.],
        hardware={'axes': 6, 'fingerprint': 42})
    config.set_work_offset([25., 32., -11.])
    config.set_work_offset([61., 72., -16.], 'G55')
    config.select_fixture('G55')
    coords = Coordinates(machine=[100., 200., -50.], reference=[2., 3., 4.],
        offset=config.get_work_offset(), referenced=True, homed_axes=[True] * 3)
    status = dict(serial=12345, connected=1, engine_state=0, armed=0, faulted=0,
        axis_enabled_mask=0, pending_motion=0, streaming=0,
        positions=[16320, 32480, -7360, 0, 0, 0, 0, 0])
    store = ReferenceStore(tmp_path / 'reference.json')
    store.checkpoint(config, coords, status, clean_shutdown=True)
    return config, coords, status, store


def test_closed_app_restores_original_home_and_selected_work_offset(saved):
    config, coords, status, store = saved
    reopened = ReferenceStore(store.path)
    decision = reopened.assess(config, status)
    assert decision.action == 'restore'
    restored = decision.restore_coordinates(config)
    assert restored == coords
    assert restored.reference == [2., 3., 4.]
    assert restored.work == [39., 128., -34.]
    assert reopened.load().clean_shutdown


def test_recovery_preserves_newer_fixture_changes(saved):
    config, coords, status, store = saved
    config.select_fixture('G54')
    config.set_work_offset([40., 50., -20.])
    original = copy.deepcopy(config)
    restored = store.assess(config, status).restore_coordinates(config)
    assert restored.offset == [40., 50., -20.]
    assert config == original


def test_powerup_zero_counts_offer_confirmation_not_new_physical_home(saved):
    config, coords, status, store = saved
    reset = {**status, 'positions': [0] * 8}
    decision = store.assess(config, reset)
    assert decision.action == 'confirm'
    assert decision.saved_machine == (100., 200., -50.)
    with pytest.raises(ValueError, match='confirmation'):
        decision.restore_coordinates(config)
    with pytest.raises(ValueError, match='Confirm'):
        store.confirm_saved_position(config, reset, confirmed=False)
    assert store.load().reference == (2., 3., 4.)
    before = copy.deepcopy(config)
    restored = store.confirm_saved_position(config, reset, confirmed=True)
    assert restored.machine == [100., 200., -50.]
    assert restored.reference == [-100., -200., 50.]
    assert restored.work == coords.work
    assert restored.referenced and config == before
    assert store.load().raw_counts == (0,) * 8
    assert store.load().machine == (100., 200., -50.)


def test_zero_saved_counts_cannot_prove_continuity_even_when_equal(saved):
    config, coords, status, store = saved
    status['positions'] = [0] * 8
    coords.reference = [-100., -200., 50.]
    store.checkpoint(config, coords, status, clean_shutdown=True)
    assert store.assess(config, status).action == 'confirm'


def test_explicit_power_loss_requires_confirmation_despite_matching_counts(saved):
    config, coords, status, store = saved
    assert store.assess(config, status, controller_reset=True).action == 'confirm'


def test_dirty_record_keeps_checkpoint_time_and_latest_known_position(saved):
    config, coords, status, store = saved
    previous = store.load()
    store.mark_uncertain('Motion in progress')
    dirty = ReferenceStore(store.path).load()
    assert not dirty.clean and not dirty.clean_shutdown
    assert dirty.checkpoint_recorded == previous.checkpoint_recorded
    assert dirty.machine == previous.machine and dirty.reference == previous.reference
    assert dirty.uncertainty == 'Motion in progress'
    assert store.assess(config, status).action == 'confirm'


def test_verified_stopped_endpoint_advances_saved_position_with_original_mapping(saved):
    config, coords, status, store = saved
    store.mark_uncertain('Motion in progress')
    coords.referenced = False
    coords.homed_axes = [False] * 3  # UI Stop may clear these.
    status['positions'][0] += 3200
    status['positions'][1] += 1600
    with pytest.raises(ValueError, match='continuity'):
        store.checkpoint_existing(config, status, continuity_verified=False)
    record = store.checkpoint_existing(config, status, continuity_verified=True)
    assert record.machine == (120., 210., -50.)
    assert record.reference == (2., 3., 4.) and record.homed_axes == (True,) * 3
    assert record.clean and not record.uncertainty
    assert store.assess(config, status).restore_coordinates(config).referenced


def test_current_position_review_does_not_rebase_home_or_clear_dirty_state_without_confirmation(saved):
    config, coords, status, store = saved
    store.mark_uncertain('Controller reset')
    status['positions'] = [0]*8
    reviewed = store.current_coordinates(config, status)
    assert reviewed.machine == [-2., -3., -4.]
    assert reviewed.reference == coords.reference and not store.load().clean
    with pytest.raises(ValueError, match='Confirm'):
        store.accept_current_position(config, status, confirmed=False)
    accepted = store.accept_current_position(config, status, confirmed=True,
        expected_reference=coords.reference, expected_homed_axes=coords.homed_axes)
    assert accepted == reviewed and store.load().clean
    assert accepted.offset == config.get_work_offset() and store.load().reference == (2.,3.,4.)


def test_current_position_acceptance_rejects_a_changed_saved_mapping(saved):
    config, coords, status, store = saved
    with pytest.raises(ValueError, match='Home changed'):
        store.accept_current_position(config, status, confirmed=True, expected_reference=[9.,3.,4.])
    with pytest.raises(ValueError, match='homed axes changed'):
        store.accept_current_position(config, status, confirmed=True, expected_homed_axes=[False]*3)


@pytest.mark.parametrize('change', ['serial', 'steps', 'enabled', 'mapping', 'slots'])
def test_changed_identity_or_calibration_rejects_restore_and_rebase(saved, change):
    config, coords, status, store = saved
    if change == 'serial':
        config.device_serial = status['serial'] = 54321
    elif change == 'steps':
        config.steps_per_mm[0] = 80.
    elif change == 'enabled':
        config.enabled_axes[0] = False
    elif change == 'mapping':
        config.hardware['fingerprint'] = 43
    else:
        config.hardware['axes'] = 8
    assert store.assess(config, status).action == 'unavailable'
    with pytest.raises(ValueError):
        store.confirm_saved_position(config, status, confirmed=True)


@pytest.mark.parametrize('changes', [
    {'connected': 0}, {'serial': 65432}, {'armed': 1}, {'axis_enabled_mask': 1},
    {'engine_state': 3}, {'engine_state': 2}, {'faulted': 1}, {'pending_motion': 1},
    {'streaming': 1}, {'held': 1}, {'probe_active': 1}, {'hold_pending': 1},
    {'positions': [0] * 3}, {'positions': [True] + [0] * 7},
    {'positions': [2**31] + [0] * 7}])
def test_unhealthy_or_not_disabled_connection_cannot_restore(saved, changes):
    config, coords, status, store = saved
    status.update(changes)
    assert store.assess(config, status).action == 'unavailable'
    with pytest.raises(ValueError):
        store.confirm_saved_position(config, status, confirmed=True)


def test_moving_checkpoint_cannot_overwrite_last_stationary_position(saved):
    config, coords, status, store = saved
    before = store.path.read_bytes()
    status['streaming'] = 1
    with pytest.raises(ValueError, match='stationary'):
        store.checkpoint(config, coords, status)
    assert store.path.read_bytes() == before


def test_stale_ui_position_cannot_be_saved_as_fresh_raw_counts(saved):
    config, coords, status, store = saved
    status['positions'][0] += 1
    with pytest.raises(ValueError, match='disagree'):
        store.checkpoint(config, coords, status)


def test_partial_home_restores_only_established_axes(saved):
    config, coords, status, store = saved
    coords.referenced = False
    coords.homed_axes = [True, False, False]
    store.checkpoint(config, coords, status)
    restored = store.assess(config, status).restore_coordinates(config)
    assert not restored.referenced and restored.homed_axes == [True, False, False]


def test_empty_store_does_not_manufacture_a_reference(tmp_path):
    store = ReferenceStore(tmp_path / 'reference.json')
    config = MachineConfig(device_serial=12345)
    assert store.assess(config, {}).action == 'unavailable'
    assert store.mark_uncertain('No connection') is None
    assert not store.path.exists()


def test_corruption_or_invalid_record_is_not_accepted(saved):
    config, coords, status, store = saved
    value = json.loads(store.path.read_text())
    value['record']['reference'][0] = 0
    store.path.write_text(json.dumps(value))
    with pytest.raises(ValueError, match='checksum'):
        store.load()


def test_atomic_replace_failure_retains_previous_checkpoint(saved, monkeypatch):
    from contourcnc import reference
    config, coords, status, store = saved
    original = store.path.read_bytes()
    def fail(*args):
        raise OSError('storage unavailable')
    monkeypatch.setattr(reference.os, 'replace', fail)
    with pytest.raises(OSError, match='storage unavailable'):
        store.mark_uncertain('Motion in progress')
    assert store.path.read_bytes() == original
    assert list(store.path.parent.glob('*.tmp')) == []


def test_invalid_confirmation_values_are_not_truthy_approval(saved):
    config, coords, status, store = saved
    for value in (None, 1, 'yes'):
        with pytest.raises(ValueError, match='Confirm'):
            store.confirm_saved_position(config, status, confirmed=value)


def test_clean_checkpoint_can_be_saved_while_idle_and_enabled(saved):
    config, coords, status, store = saved
    status.update(armed=1, engine_state=3, axis_enabled_mask=7)
    record = store.checkpoint(config, coords, status)
    assert record.clean and not record.clean_shutdown
    assert store.assess(config, status).action == 'unavailable'
    status.update(armed=0, engine_state=0, axis_enabled_mask=0)
    assert store.assess(config, status).action == 'restore'


def test_restore_rechecks_calibration_after_decision(saved):
    config, coords, status, store = saved
    decision = store.assess(config, status)
    config.steps_per_mm[0] = 80.
    with pytest.raises(ValueError, match='calibration'):
        decision.restore_coordinates(config)
