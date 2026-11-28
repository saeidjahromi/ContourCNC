"""Persist an operator-established reference, never invent physical Home.

All functions are local file/pure operations: no controller discovery, reset,
counter writes, enabling or motion. Controller counters are not encoder proof.
The caller supplies fresh status from the current connection and marks this
record uncertain *before* any motion. A stationary checkpoint records the last
verified counter position; it is not an assertion about later unobserved motion.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import threading

from .model import Coordinates, MachineConfig


def _now():
    return datetime.now(timezone.utc).isoformat()


def _checksum(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def _triple(value, name, *, boolean=False):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'Invalid saved reference {name}')
    if boolean:
        valid = all(type(v) is bool for v in value)
    else:
        valid = all(type(v) in (float, int) and math.isfinite(v) for v in value)
    if not valid:
        raise ValueError(f'Invalid saved reference {name}')
    return tuple(value)


def _counts(value):
    if (not isinstance(value, (list, tuple)) or len(value) != 8 or
            any(type(v) is not int or not -0x80000000 <= v <= 0x7fffffff for v in value)):
        raise ValueError('Fresh status must contain eight signed 32-bit position counters')
    return tuple(value)


def _calibration(config):
    # Work offsets, tool lengths, feeds and accelerations do not redefine Home.
    # The reviewed controller fingerprint includes direction/output mapping;
    # conservatively require review when that controller configuration changes.
    steps = _triple(config.steps_per_mm, 'calibration')
    if any(v <= 0 for v in steps):
        raise ValueError('Machine-reference calibration requires positive steps/mm')
    enabled = _triple(config.enabled_axes, 'enabled axes', boolean=True)
    if not any(enabled):
        raise ValueError('Machine-reference calibration needs an enabled axis')
    hardware = config.hardware
    if not isinstance(hardware, dict):
        raise ValueError('Invalid machine-reference controller configuration')
    axes = hardware.get('axes', 3)
    fingerprint = hardware.get('fingerprint')
    if type(axes) is not int or not 3 <= axes <= 8:
        raise ValueError('Invalid machine-reference controller axis slots')
    if fingerprint is not None and (type(fingerprint) is not int or not 0 <= fingerprint <= 0xffffffff):
        raise ValueError('Invalid machine-reference controller fingerprint')
    return dict(steps_per_mm=list(steps), enabled_axes=list(enabled),
                controller_axes=axes, controller_fingerprint=fingerprint)


def _serial(config):
    serial = config.device_serial
    if type(serial) is not int or not 0 < serial <= 0xffffffff:
        raise ValueError('A selected controller serial is required for a saved reference')
    return serial


def reference_identity(config: MachineConfig) -> tuple:
    """Fields that identify the coordinate mapping, including no-device setup.

    Use for settings invalidation and checkpoint de-duplication. Fixture/tool
    offsets and feed settings intentionally do not redefine machine Home.
    """
    serial = config.device_serial
    if type(serial) is not int or not 0 <= serial <= 0xffffffff:
        raise ValueError('Invalid machine-reference controller serial')
    calibration = _calibration(config)
    return (serial, tuple(calibration['steps_per_mm']), tuple(calibration['enabled_axes']),
            calibration['controller_axes'], calibration['controller_fingerprint'])


def _stationary(config, status, *, disabled=False):
    if not isinstance(status, dict) or status.get('serial') != _serial(config):
        raise ValueError('Fresh status belongs to a different controller serial')
    if not status.get('connected'):
        raise ValueError('A current controller connection is required')
    if status.get('engine_state') not in ((0, 101) if disabled else (0, 3, 101)):
        raise ValueError('Controller must be stationary before reference recovery')
    if any(status.get(name) for name in ('faulted', 'backend_faulted', 'fault_code', 'motion_ack_uncertain', 'pending_motion', 'streaming',
            'held', 'hold_pending', 'probe_active', 'first_jog_active')):
        raise ValueError('Controller must be stationary without a pending operation or fault')
    if disabled and (status.get('armed') or status.get('axis_enabled_mask')):
        raise ValueError('Disable the controller before recovering a saved reference')
    return _counts(status.get('positions'))


@dataclass(frozen=True)
class ReferenceRecord:
    version: int
    serial: int
    calibration: dict
    reference: tuple[float, float, float]
    homed_axes: tuple[bool, bool, bool]
    raw_counts: tuple[int, ...]
    machine: tuple[float, float, float]
    valid: bool
    clean: bool
    clean_shutdown: bool
    uncertainty: str
    recorded: str
    checkpoint_recorded: str


def _read_record(value):
    if not isinstance(value, dict):
        raise ValueError('Invalid saved machine-reference record')
    try:
        record = ReferenceRecord(**value)
    except (TypeError, KeyError) as error:
        raise ValueError('Invalid saved machine-reference fields') from error
    if type(record.version) is not int or record.version != 1:
        raise ValueError('Unsupported saved machine-reference version')
    if type(record.serial) is not int or not 0 < record.serial <= 0xffffffff:
        raise ValueError('Invalid saved machine-reference serial')
    calibration = record.calibration
    if not isinstance(calibration, dict) or set(calibration) != {
            'steps_per_mm', 'enabled_axes', 'controller_axes', 'controller_fingerprint'}:
        raise ValueError('Invalid saved machine-reference calibration')
    sample = MachineConfig(steps_per_mm=calibration['steps_per_mm'],
        enabled_axes=calibration['enabled_axes'], hardware=dict(
            axes=calibration['controller_axes'], fingerprint=calibration['controller_fingerprint']))
    if _calibration(sample) != calibration:
        raise ValueError('Invalid saved machine-reference calibration')
    reference = _triple(record.reference, 'home mapping')
    homed = _triple(record.homed_axes, 'homed axes', boolean=True)
    machine = _triple(record.machine, 'machine position')
    counts = _counts(record.raw_counts)
    if any(type(v) is not bool for v in (record.valid, record.clean, record.clean_shutdown)):
        raise ValueError('Invalid saved machine-reference validity')
    if not isinstance(record.uncertainty, str):
        raise ValueError('Invalid saved machine-reference uncertainty')
    if record.valid != any(homed) or record.clean and record.uncertainty or record.clean_shutdown and not record.clean:
        raise ValueError('Inconsistent saved machine-reference validity')
    for timestamp in (record.recorded, record.checkpoint_recorded):
        if not isinstance(timestamp, str):
            raise ValueError('Invalid saved machine-reference timestamp')
        try:
            if datetime.fromisoformat(timestamp).tzinfo is None:
                raise ValueError('Timestamp has no timezone')
        except ValueError as error:
            raise ValueError('Invalid saved machine-reference timestamp') from error
    for axis in range(3):
        expected = counts[axis] / calibration['steps_per_mm'][axis] - reference[axis]
        if not math.isclose(machine[axis], expected, rel_tol=0, abs_tol=1e-8):
            raise ValueError('Saved raw counts, Home mapping and machine position disagree')
    return replace(record, reference=reference, homed_axes=homed, machine=machine, raw_counts=counts)


def _compatible(record, config):
    if record.serial != _serial(config):
        return 'The saved reference belongs to a different controller serial.'
    if record.calibration != _calibration(config):
        return 'Axis calibration or the reviewed controller mapping has changed.'
    if not record.valid:
        return 'No established machine Home is saved.'
    return ''


def _coordinates(record, config):
    return Coordinates(machine=list(record.machine), offset=config.get_work_offset(),
        reference=list(record.reference), referenced=all(record.homed_axes),
        homed_axes=list(record.homed_axes))


@dataclass(frozen=True)
class ReferenceDecision:
    action: str  # restore, confirm, unavailable
    reason: str
    record: ReferenceRecord | None = None

    @property
    def saved_machine(self):
        return self.record.machine if self.record else None

    def restore_coordinates(self, config: MachineConfig) -> Coordinates:
        if self.action != 'restore' or self.record is None:
            raise ValueError('Saved machine position requires operator confirmation')
        reason = _compatible(self.record, config)
        if reason:
            raise ValueError(reason)
        return _coordinates(self.record, config)


class ReferenceStore:
    """Atomic local reference checkpoint with explicit uncertainty transitions."""
    def __init__(self, path: str | Path):
        self.path = Path(path)
        self._lock = threading.RLock()

    def load(self) -> ReferenceRecord | None:
        with self._lock:
            if not self.path.exists():
                return None
            envelope = json.loads(self.path.read_text(encoding='utf-8'))
            if not isinstance(envelope, dict) or set(envelope) != {'record', 'checksum'}:
                raise ValueError('Invalid saved machine-reference file')
            if _checksum(envelope['record']) != envelope['checksum']:
                raise ValueError('Saved machine-reference checksum does not match')
            return _read_record(envelope['record'])

    def _write(self, record):
        record = _read_record(asdict(record))
        value = asdict(record)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent,
                    prefix=self.path.name + '.', suffix='.tmp', delete=False) as stream:
                temporary = Path(stream.name)
                json.dump(dict(record=value, checksum=_checksum(value)), stream, indent=2, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        return record

    def checkpoint(self, config: MachineConfig, coords: Coordinates, status: dict, *,
                   clean_shutdown: bool = False) -> ReferenceRecord:
        """Save an established mapping only at a verified stationary position.

        The caller must not use this after a reset or an uncertain motion until
        continuity or the physical position has been established. Status must
        be fresh; UI-displayed machine coordinates are checked against it.
        """
        if type(clean_shutdown) is not bool:
            raise ValueError('Clean shutdown must be an explicit boolean')
        counts = _stationary(config, status)
        calibration = _calibration(config)
        reference = _triple(coords.reference, 'home mapping')
        machine = _triple(coords.machine, 'machine position')
        homed = _triple(coords.homed_axes, 'homed axes', boolean=True)
        if coords.referenced:
            homed = (True, True, True)
        if not any(homed):
            raise ValueError('Establish at least one machine Home before saving its reference')
        timestamp = _now()
        record = ReferenceRecord(1, _serial(config), calibration, reference, homed, counts,
            machine, True, True, clean_shutdown, '', timestamp, timestamp)
        with self._lock:
            return self._write(record)

    def mark_uncertain(self, reason: str) -> ReferenceRecord | None:
        """Commit before motion/stop or when communication becomes uncertain.

        Keeps the last stationary position and original Home mapping available
        for a later operator-confirmed recovery. Propagate write failures before
        starting motion so an old clean checkpoint cannot silently survive.
        """
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError('Reference uncertainty requires a reason')
        with self._lock:
            record = self.load()
            if record is None:
                return None
            return self._write(replace(record, clean=False, clean_shutdown=False,
                uncertainty=reason.strip(), recorded=_now()))

    def checkpoint_existing(self, config: MachineConfig, status: dict, *,
                            continuity_verified: bool, clean_shutdown: bool = False) -> ReferenceRecord:
        """Advance a stopped endpoint while retaining the original Home mapping.

        Useful after a controlled Stop clears UI flags. Call only after proving
        no reset/session change and a verified stationary endpoint. A successful
        read after lost communication alone does not provide that proof.
        """
        if continuity_verified is not True:
            raise ValueError('Fresh stopped counts need verified reference continuity')
        with self._lock:
            record = self.load()
            if record is None:
                raise ValueError('No saved machine reference is available')
            reason = _compatible(record, config)
            if reason:
                raise ValueError(reason)
            counts = _stationary(config, status)
            coords = _coordinates(record, config)
            coords.machine = [counts[i] / config.steps_per_mm[i] - record.reference[i] for i in range(3)]
            return self.checkpoint(config, coords, status, clean_shutdown=clean_shutdown)

    def current_coordinates(self, config: MachineConfig, status: dict) -> Coordinates:
        """Review current stationary counts in the saved, unchanged Home frame.

        This neither asserts continuity nor writes a clean checkpoint. It is
        also valid while enabled and idle; actual faults/pending motion reject.
        """
        with self._lock:
            record = self.load()
            if record is None:
                raise ValueError('No saved machine reference is available')
            reason = _compatible(record, config)
            if reason:
                raise ValueError(reason)
            counts = _stationary(config, status)
            coords = _coordinates(record, config)
            coords.machine = [counts[i]/config.steps_per_mm[i]-record.reference[i] for i in range(3)]
            return coords

    def accept_current_position(self, config: MachineConfig, status: dict, *,
                                confirmed: bool, expected_reference=None, expected_homed_axes=None) -> Coordinates:
        """Commit explicit acceptance of current readings without rebasing Home.

        The caller verifies two stable fresh reads from the same session around
        the operator's confirmation. No fault is reset and no device command is
        issued. Publish these coordinates only after this atomic write succeeds.
        """
        if confirmed is not True:
            raise ValueError('Confirm the current reported position before accepting it')
        with self._lock:
            coords = self.current_coordinates(config, status)
            if expected_reference is not None and tuple(coords.reference) != tuple(expected_reference):
                raise ValueError('Saved Home changed during position review')
            if expected_homed_axes is not None and tuple(coords.homed_axes) != tuple(expected_homed_axes):
                raise ValueError('Saved homed axes changed during position review')
            self.checkpoint(config, coords, status)
            return coords

    def assess(self, config: MachineConfig, status: dict, *,
               controller_reset: bool = False) -> ReferenceDecision:
        """Decide after a fresh disabled status read; never write or command I/O."""
        if type(controller_reset) is not bool:
            raise ValueError('Controller reset indication must be an explicit boolean')
        record = self.load()
        if record is None:
            return ReferenceDecision('unavailable', 'No saved machine reference is available.')
        reason = _compatible(record, config)
        if reason:
            return ReferenceDecision('unavailable', reason, record)
        try:
            counts = _stationary(config, status, disabled=True)
        except ValueError as error:
            return ReferenceDecision('unavailable', str(error), record)
        if controller_reset:
            reason = 'The controller was reset or communication was lost; review the current reported position with the retained Home.'
        elif not record.clean or record.uncertainty:
            reason = 'The last session became uncertain: ' + (record.uncertainty or 'no clean stationary checkpoint')
        elif counts != record.raw_counts:
            reason = 'Controller counts changed or reset; review the current reported position with the retained Home.'
        elif not any(counts[:3]):
            reason = 'Zero power-up counters cannot prove continuity; review the current reported position with the retained Home.'
        else:
            return ReferenceDecision('restore', 'Controller serial, calibration and saved stationary counts match.', record)
        return ReferenceDecision('confirm', reason, record)

    def confirm_saved_position(self, config: MachineConfig, status: dict, *,
                               confirmed: bool) -> Coordinates:
        """Rebase raw counters only after the operator confirms the saved location.

        This keeps the saved physical machine coordinate and every current work
        offset. It changes no device counters and never turns power-up raw zero
        into physical Home. The caller must display checkpoint time/position and
        obtain a fresh status after the confirmation dialog before calling.
        """
        if confirmed is not True:
            raise ValueError('Confirm that the machine is physically at the saved position')
        with self._lock:
            record = self.load()
            if record is None:
                raise ValueError('No saved machine reference is available')
            reason = _compatible(record, config)
            if reason:
                raise ValueError(reason)
            counts = _stationary(config, status, disabled=True)
            coords = _coordinates(record, config)
            coords.reference = [counts[i] / config.steps_per_mm[i] - record.machine[i] for i in range(3)]
            self.checkpoint(config, coords, status)
            return coords
