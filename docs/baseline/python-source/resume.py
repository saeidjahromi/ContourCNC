"""Suggest a reviewed block restart from an already validated local run record.

Pure analysis only: no file writes, planning process, controller access, approach
move or replay. A submitted line is never treated as an executed checkpoint.
The caller still has to review/replan the suffix and verify the current physical
position at the returned block start before a separate Run action.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import hashlib
import math

from .model import FIXTURES, MachineConfig
from .planner import MotionPlan, PlanError, config_signature, fixture_table
from .recovery import recovery_config_compatible
from .restart import RestartPoint, _checkpoint_position, restart_point


@dataclass(frozen=True)
class ResumeSuggestion:
    point: RestartPoint
    submitted_line: int
    recorded_position: tuple[float, float, float] | None
    matched_recorded_position: bool
    saved_position_trusted: bool
    line_uncertain: bool
    position_uncertain: bool
    reason: str

    @property
    def line(self):
        return self.point.line

    @property
    def required_position(self):
        return self.point.position


def _position(value):
    if (not isinstance(value, (tuple, list)) or len(value) != 3 or
            any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise PlanError('Recovery record has no valid machine position')
    return tuple(value)


def _same_position(first, second, config):
    return all(abs(first[i] - second[i]) <= .51 / config.steps_per_mm[i] for i in range(3))


def _saved_stopped_position(job, state, config):
    """Trust a recorded stopped counter position, never current physical place."""
    position = _position(state.get('position'))
    if state.get('phase') not in ('Paused', 'Stopped', 'Complete'):
        return position, False
    if job['simulation']:
        return position, True
    diagnostics = state.get('diagnostics')
    if not isinstance(diagnostics, dict):
        return position, False
    if (not diagnostics.get('available') or not diagnostics.get('connected') or
            any(diagnostics.get(name) for name in ('faulted', 'backend_faulted', 'motion_ack_uncertain', 'hold_pending'))):
        return position, False
    if state['phase'] == 'Stopped':
        if not diagnostics.get('stop_confirmed'):
            return position, False
    elif not diagnostics.get('continuation_valid'):
        return position, False
    if state['phase'] == 'Paused' and not diagnostics.get('held'):
        return position, False
    counts = diagnostics.get('last_positions')
    if (not isinstance(counts, (tuple, list)) or len(counts) != 8 or
            any(type(v) is not int or not -0x80000000 <= v <= 0x7fffffff for v in counts)):
        return position, False
    reference = _position(job.get('reference'))
    from_counters = tuple(counts[i] / config.steps_per_mm[i] - reference[i] for i in range(3))
    if not _same_position(position, from_counters, config):
        return position, False
    return from_counters, True


def _start_state(original):
    return dict(position=original.source_start or original.start, motion=0, plane=0,
        inches=0, incremental=0, feed_mode=0, feed=0, spindle=0, rpm=0,
        tool_length_mode=0, tool=0, tool_length=[0, 0, 0], fixture=original.active_fixture)


def _candidate_position(state, config):
    # These are the per-checkpoint requirements of restart_point. Reject them
    # without repeatedly normalizing an entire 80k-line source for each trial.
    try:
        if (state['feed_mode'] != 0 or state['motion'] not in (0, 10, 20, 30, 800) or
                state['plane'] not in (0, 1, 2) or state.get('fixture') not in FIXTURES):
            return None
        length = _position(state.get('tool_length', [0, 0, 0]))
        if any(abs(v) > 1e-9 for v in length[:2]):
            return None
        position = _checkpoint_position(state, config)
        if config.soft_limits_enabled and not all(config.minimum[i] <= position[i] <= config.maximum[i] for i in range(3)):
            return None
        return position
    except (PlanError, KeyError, ValueError, OverflowError, TypeError):
        return None


def suggest_resume(original: MotionPlan, record: dict, config: MachineConfig) -> ResumeSuggestion:
    """Choose one valid candidate at/before the last submitted source line.

    `record` must be the result of read_recovery(), whose job checksum/source/
    configuration checks have already passed. The regenerated complete plan must
    describe that same source, initial position and settings. Zero submitted
    lines (preparing a run) suggest the first executable line of that run.

    A matching recorded stopped position is preferred. Otherwise choose a valid
    earlier block and explicitly retain execution/position uncertainty. Matching
    coordinates do not prove which visit to a repeated point was executed.
    """
    if not isinstance(record, dict) or record.get('metadata_verified') is not True:
        raise PlanError('A checksummed recovery record is required before suggesting a restart')
    job, state = record.get('job'), record.get('state')
    if not isinstance(job, dict) or not isinstance(state, dict):
        raise PlanError('Recovery record has no program and execution state')
    if type(job.get('simulation')) is not bool:
        raise PlanError('Recovery record has an invalid operating mode')
    source_hash = hashlib.sha256(original.source.encode()).hexdigest()
    if (source_hash != original.source_hash or source_hash != job.get('source_hash') or
            original.source != job.get('source')):
        raise PlanError('Regenerated preview differs from the checksummed recovery program')
    signature = config_signature(config)
    if original.config_signature != signature:
        raise PlanError('Machine, tool or fixture settings differ from the recorded program')
    if job.get('config_signature') != signature and not recovery_config_compatible(
            job.get('machine_config', {}), config, original.source):
        raise PlanError('Machine, tool or fixture settings differ from the recorded program')
    if (tuple(job.get('offset', ())) != original.offset or
            tuple(config.get_work_offset()) != original.offset or
            job.get('active_fixture') != original.active_fixture or
            job.get('work_offsets') != fixture_table(config, original.offset) or
            original.work_offsets != fixture_table(config, original.offset)):
        raise PlanError('Fixture offsets differ from the recorded program')
    if _position(job.get('initial')) != tuple(original.source_start or original.start):
        raise PlanError('Regenerated preview starts at a different recorded machine position')
    if not job['simulation'] and job.get('machine_config', {}).get('device_serial') != config.device_serial:
        raise PlanError('Recovery record belongs to a different controller serial')
    rows = original.source.splitlines()
    submitted = state.get('line')
    first_line = job.get('start_line', 1)
    if type(submitted) is not int or not 0 <= submitted <= len(rows):
        raise PlanError('Invalid last submitted source line in the recovery record')
    if type(first_line) is not int or not 1 <= first_line <= len(rows):
        raise PlanError('Invalid recorded restart source line')
    if submitted and submitted < first_line:
        raise PlanError('Last submitted line precedes the recorded run start')
    recorded_position, trusted = _saved_stopped_position(job, state, config)
    states = original.source_parser_states or original.parser_states
    if not states:
        raise PlanError('Regenerated preview has no parser checkpoints for block restart')
    occurrences = Counter(s.get('line') for s in states if isinstance(s, dict) and type(s.get('line')) is int)
    candidates = []
    for index, executed in enumerate(states):
        if not isinstance(executed, dict):
            continue
        line = executed.get('line')
        if (type(line) is not int or not first_line <= line <= len(rows) or occurrences[line] != 1 or
                submitted and line > submitted):
            continue
        previous = states[index - 1] if index else _start_state(original)
        position = _candidate_position(previous, config)
        if position is not None:
            candidates.append((line, position))
    if not candidates:
        raise PlanError('No supported count-grid block start exists at or before the recorded line')
    # States are chronological, but rank by source line explicitly rather than
    # relying on accidental JSONL ordering. Duplicate execution was excluded.
    if not submitted:
        selected = min(candidates, key=lambda candidate: candidate[0])
        matched = trusted and _same_position(selected[1], recorded_position, config)
    else:
        matches = [candidate for candidate in candidates
                   if trusted and _same_position(candidate[1], recorded_position, config)]
        if matches:
            selected = max(matches, key=lambda candidate: candidate[0])
            matched = True
        else:
            earlier = [candidate for candidate in candidates if candidate[0] < submitted]
            selected = max(earlier or candidates, key=lambda candidate: candidate[0])
            matched = False
    # One complete authoritative check performs source normalization and modal
    # restoration. No engine/planner invocation or motion is produced here.
    point, _ = restart_point(original, selected[0], config, original.offset)
    if not submitted:
        detail = 'No source line was recorded as submitted; review the first executable block of this run.'
    elif matched:
        detail = ('This block start matches the recorded stopped ' +
                  ('simulation position.' if job['simulation'] else 'controller counts.'))
    else:
        detail = ('No trustworthy stopped-position match was found. This is an earlier restorable block candidate; '
                  'it may repeat motion and does not prove that all preceding blocks finished.')
    reason = (detail + ' The latest submitted line is not proof of completed execution. '
              'Confirm the current physical position and review the required block start and remaining path. '
              'No approach move or automatic resume is made.')
    return ResumeSuggestion(point, submitted, recorded_position, matched, trusted,
        line_uncertain=True, position_uncertain=True, reason=reason)
