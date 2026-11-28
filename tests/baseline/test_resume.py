"""Restart suggestions are pure preview analysis; no controller is constructed."""
from dataclasses import asdict
import copy
import hashlib

import pytest

from contourcnc import resume, restart
from contourcnc.model import MachineConfig
from contourcnc.planner import MotionPlan, PlanError, config_signature, fixture_table, plan


@pytest.fixture(autouse=True)
def isolated_plan_cache(tmp_path, monkeypatch):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)


def record_for(original, config, *, submitted=4, position=(2., 0., 0.), phase='Stopped', simulation=False):
    reference = (2., 3., 4.)
    counts = [round((position[i] + reference[i]) * config.steps_per_mm[i]) for i in range(3)] + [0] * 5
    return dict(metadata_verified=True, fixture_metadata_verified=True, interrupted=phase != 'Complete',
        job=dict(source=original.source, source_hash=original.source_hash,
            config_signature=original.config_signature, offset=original.offset,
            initial=original.source_start or original.start, reference=reference,
            machine_config=asdict(config), active_fixture=original.active_fixture,
            work_offsets=original.work_offsets, start_line=1, simulation=simulation),
        state=dict(line=submitted, phase=phase, position=position, diagnostics=dict(
            available=True, connected=1, faulted=False, backend_faulted=False,
            motion_ack_uncertain=0, hold_pending=0, stop_confirmed=1,
            continuation_valid=phase in ('Paused', 'Complete'), held=phase == 'Paused',
            last_positions=counts)))


@pytest.fixture
def checked():
    config = MachineConfig(device_serial=12345)
    original = plan('G1X1F300\nX2\nX3\nX4\n', config, [0, 0, 0], [0, 0, 0])
    return config, original, record_for(original, config)


def test_matching_stopped_controller_counts_prefer_earlier_block_start(checked):
    config, original, record = checked
    before = copy.deepcopy(record)
    result = resume.suggest_resume(original, record, config)
    assert result.line == 3 and result.required_position == (2., 0., 0.)
    assert result.submitted_line == 4
    assert result.matched_recorded_position and result.saved_position_trusted
    assert result.line_uncertain and result.position_uncertain
    assert 'not proof' in result.reason and 'No approach' in result.reason
    assert record == before


@pytest.mark.parametrize('phase', ['Stopped', 'Paused', 'Complete'])
def test_stopped_position_evidence_requires_matching_recorded_raw_counts(checked, phase):
    config, original, record = checked
    record = record_for(original, config, phase=phase)
    result = resume.suggest_resume(original, record, config)
    assert result.matched_recorded_position and result.saved_position_trusted
    record['state']['diagnostics']['last_positions'][0] += 100
    result = resume.suggest_resume(original, record, config)
    assert not result.matched_recorded_position and not result.saved_position_trusted


@pytest.mark.parametrize('change', ['fault', 'ack', 'no_stop', 'no_connection', 'no_raw', 'running', 'no_held'])
def test_uncertain_evidence_only_suggests_earlier_candidate(checked, change):
    config, original, record = checked
    diagnostics = record['state']['diagnostics']
    if change == 'fault': diagnostics['faulted'] = True
    elif change == 'ack': diagnostics['motion_ack_uncertain'] = 1
    elif change == 'no_stop': diagnostics['stop_confirmed'] = 0
    elif change == 'no_connection': diagnostics['connected'] = 0
    elif change == 'no_raw': diagnostics['last_positions'] = [0] * 3
    elif change == 'running': record['state']['phase'] = 'Running'
    else:
        record['state']['phase'] = 'Paused'
        diagnostics['continuation_valid'] = True
        diagnostics['held'] = False
    result = resume.suggest_resume(original, record, config)
    assert result.line == 3 and not result.saved_position_trusted
    assert not result.matched_recorded_position and result.line < result.submitted_line
    assert 'may repeat motion' in result.reason


def test_recorded_mid_segment_stop_does_not_claim_restart_at_that_point(checked):
    config, original, record = checked
    record = record_for(original, config, position=(2.5, 0., 0.))
    result = resume.suggest_resume(original, record, config)
    assert result.saved_position_trusted and not result.matched_recorded_position
    assert result.required_position == (2., 0., 0.) and result.recorded_position == (2.5, 0., 0.)


def test_fractional_step_checkpoints_are_skipped_not_rounded():
    config = MachineConfig()
    original = plan('G91G1X0.0015F100\nX0.0015\nX0.0015\nX0.0015\n', config, [0, 0, 0], [0, 0, 0])
    record = record_for(original, config, position=(0., 0., 0.), phase='Fault')
    result = resume.suggest_resume(original, record, config)
    assert result.line == 1 and result.required_position == (0., 0., 0.)


def test_preparing_record_selects_first_executable_source_line():
    config = MachineConfig()
    original = plan('(comment)\n\nG21\nG1X1F100\n', config, [0, 0, 0], [0, 0, 0])
    record = record_for(original, config, submitted=0, position=(0., 0., 0.), phase='Preparing')
    result = resume.suggest_resume(original, record, config)
    assert result.line == 3 and result.submitted_line == 0
    assert 'No source line' in result.reason


def test_previous_restart_lower_bound_is_respected(checked):
    config, original, record = checked
    record['job']['start_line'] = 4
    result = resume.suggest_resume(original, record, config)
    assert result.line == 4
    assert not result.matched_recorded_position


def test_matching_coordinates_do_not_erase_ambiguity_of_repeated_visits():
    config = MachineConfig()
    original = plan('G1X1F300\nX0\nX1\nX0\nX2\n', config, [0, 0, 0], [0, 0, 0])
    record = record_for(original, config, submitted=5, position=(1., 0., 0.))
    result = resume.suggest_resume(original, record, config)
    assert result.line == 4 and result.matched_recorded_position
    assert result.line_uncertain and result.position_uncertain


def test_actual_modal_restoration_is_validated_once_for_selected_candidate():
    config = MachineConfig(minimum=[-100.] * 3, maximum=[100.] * 3)
    original = plan('G0X10\nG3X0Y10I-10J0F300\nF200\nX-10Y0I0J-10\n', config, [0, 0, 0], [0, 0, 0])
    record = record_for(original, config, submitted=4, position=(0., 10., 0.))
    result = resume.suggest_resume(original, record, config)
    point, state = restart.restart_point(original, result.line, config, original.offset)
    assert result.point == point
    assert result.line == 4 and state['motion'] == 30
    assert 'G17' in point.restore and 'F200.' in point.restore


@pytest.mark.parametrize('change', ['checksum', 'source', 'source_hash', 'config', 'offset', 'fixture', 'start', 'serial', 'line'])
def test_unmatched_record_or_configuration_cannot_suggest_restart(checked, change):
    config, original, record = checked
    if change == 'checksum': record['metadata_verified'] = False
    elif change == 'source': record['job']['source'] += '\nG1X5'
    elif change == 'source_hash': record['job']['source_hash'] = '0' * 64
    elif change == 'config': config.steps_per_mm[0] = 160.
    elif change == 'offset': record['job']['offset'] = [10, 0, 0]
    elif change == 'fixture': record['job']['active_fixture'] = 'G55'
    elif change == 'start': record['job']['initial'] = [1, 0, 0]
    elif change == 'serial': record['job']['machine_config']['device_serial'] = 99999
    elif change == 'line': record['state']['line'] = 99999
    with pytest.raises(PlanError):
        resume.suggest_resume(original, record, config)


def test_simulation_evidence_is_labelled_and_still_requires_actual_position_review(checked):
    config, original, record = checked
    record = record_for(original, config, simulation=True)
    record['state']['diagnostics'] = {}
    result = resume.suggest_resume(original, record, config)
    assert result.matched_recorded_position and 'simulation' in result.reason
    assert result.position_uncertain


def test_equivalent_zero_tool_table_to_touch_off_mode_is_accepted_without_record_mutation():
    config = MachineConfig(device_serial=12345, tool_lengths={'16': 0.})
    source = 'T16M6\nG43H16\nG1X1F300\nX2\n'
    original = plan(source, config, [0, 0, 0], [0, 0, 0])
    record = record_for(original, config, position=(1., 0., 0.))
    before = copy.deepcopy(record)
    config.tool_length_mode = 'touch_off'
    regenerated = plan(source, config, [0, 0, 0], [0, 0, 0])
    assert regenerated.config_signature != original.config_signature
    result = resume.suggest_resume(regenerated, record, config)
    assert result.line == 4 and result.required_position == (1., 0., 0.)
    assert record == before


def test_nonzero_tool_length_cannot_migrate_to_zero_touch_off_resume():
    config = MachineConfig(device_serial=12345, tool_lengths={'16': 5.})
    source = 'T16M6\nG43H16\nG1X1F300\nX2\n'
    original = plan(source, config, [0, 0, 0], [0, 0, 0])
    record = record_for(original, config, position=(1., 0., 0.))
    config.tool_length_mode = 'touch_off'
    regenerated = plan(source, config, [0, 0, 0], [0, 0, 0])
    with pytest.raises(PlanError, match='settings differ'):
        resume.suggest_resume(regenerated, record, config)


def test_80k_source_is_not_normalized_for_every_rejected_checkpoint(tmp_path, monkeypatch):
    config = MachineConfig()
    source = 'G1X0.001F100\n' * 80000
    original = MotionPlan(tmp_path / 'unused.ctplan', 0, (0., 0., 0.), (0., 0., 0.), [], [],
        (0., 0., 0.), (2., 0., 0.), hashlib.sha256(source.encode()).hexdigest(), (0., 0., 0.),
        100, False, source, config_signature=config_signature(config),
        work_offsets=fixture_table(config, [0, 0, 0]), source_start=(0., 0., 0.))
    base = dict(position=[0.001, 0., 0.], motion=10, plane=0, inches=0,
        incremental=0, feed_mode=0, feed=100, spindle=0, rpm=0,
        tool_length_mode=0, tool=0, tool_length=[0, 0, 0], fixture='G54')
    original.parser_states = [{**base, 'line': line} for line in range(1, 80001)]
    original.parser_states[39998] = {**base, 'line': 39999, 'position': [2., 0., 0.]}
    record = record_for(original, config, submitted=80000, position=(0., 0., 0.), phase='Fault')
    calls = []
    real_normalize = restart.normalize
    def normalize_once(value):
        calls.append(len(value))
        return real_normalize(value)
    monkeypatch.setattr(restart, 'normalize', normalize_once)
    result = resume.suggest_resume(original, record, config)
    assert result.line == 40000 and result.required_position == (2., 0., 0.)
    assert calls == [len(source)]


def test_duplicate_execution_checkpoint_is_not_an_executable_restart_claim(checked):
    config, original, record = checked
    # A repeated parser line must never become the suggested unique restart.
    duplicated = next(copy.deepcopy(s) for s in original.parser_states if s['line'] == 3)
    original.parser_states.append(duplicated)
    result = resume.suggest_resume(original, record, config)
    assert result.line != 3
