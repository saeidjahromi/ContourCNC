"""Offline timing units and six-slot STOP accounting; mock DLL only."""
import ctypes
from dataclasses import replace
import math
from pathlib import Path
import time

import pytest

from contourcnc import execution
from contourcnc.execution import RunControl, run_live
from contourcnc.live_planner import DONE, LivePlanner
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.pokeys import Commissioning, CtypesTransport, PoKeysBackend


ROOT = Path(__file__).resolve().parents[1]


def configuration():
    return MachineConfig(steps_per_mm=[160]*3, max_feed=[4000]*3, acceleration=[200]*3)


def complete_rows(source, cfg, feed):
    rows = []
    with LivePlanner(source, cfg, [0, 0, 0], [0, 0, 0], feed) as engine:
        for _ in range(1000):
            batch = engine.pull(frames=64, feed=feed)
            rows.extend(batch.frames)
            if batch.flags & DONE:
                return rows, batch
    pytest.fail('Bounded straight line did not finish')


@pytest.mark.parametrize('override,expected_mm_min', [(50, 1250), (100, 2500), (200, 4000)])
def test_f2500_uses_millimeters_per_minute_and_clamps_to_axis_rate(override, expected_mm_min):
    cfg = configuration()
    rows, final = complete_rows('G21G90\nG1X250F2500\n', cfg, override)
    assert final.position == (40000, 0, 0)
    assert all(row[1:3] == (0, 0) for row in rows)
    # The 2..3 second window is beyond acceleration and before deceleration.
    # Step timer integer quantization is below 0.1% here.
    plateau_mm_min = sum(row[0] for row in rows[2000:3000]) * 60 / 160
    assert plateau_mm_min == pytest.approx(expected_mm_min, rel=.001)
    moving = [i for i, row in enumerate(rows) if row[0]]
    motion_seconds = (moving[-1]-moving[0]+1) / 1000
    velocity = expected_mm_min / 60
    trapezoid_seconds = 250 / velocity + velocity / 200
    # First/last fractional pulse and the core's finite segment timing account
    # for a few milliseconds, not a factor-of-60 or override scaling error.
    assert motion_seconds == pytest.approx(trapezoid_seconds, abs=.012)
    assert max(row[0] for row in rows) <= math.ceil(expected_mm_min / 60 * 160 / 1000)


def test_feed_override_does_not_scale_g0_rapid():
    cfg = configuration()
    records = [complete_rows('G21G90\nG0X250\n', cfg, value)[0] for value in (50, 100, 200)]
    assert records[0] == records[1] == records[2]
    assert sum(row[0] for row in records[0]) == 40000
    rapid_mm_min = sum(row[0] for row in records[0][2000:3000]) * 60 / 160
    assert rapid_mm_min == pytest.approx(4000, rel=.001)


def test_six_slot_stop_discards_queue_tail_without_replaying_motion(tmp_path, monkeypatch):
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = configuration()
    source = 'M3S18000\nG1X100Y20Z-10F2500\nM5\nM30\n'
    job = plan(source, cfg, [0, 0, 0], [0, 0, 0])
    transport = CtypesTransport(ROOT / 'native/bin/ContourPoKeysMock.dll')
    mock = ctypes.CDLL(str(ROOT / 'native/bin/PoKeysMock.dll'))
    mock.pkm_reset()
    backend = PoKeysBackend(transport)
    generated, accepted, packets, stopped_at, updates = [], [], [], [], []
    control = RunControl()
    class ObservedPlanner(LivePlanner):
        def pull(self, **kwargs):
            batch = super().pull(**kwargs)
            generated.extend(batch.frames)
            return batch
    monkeypatch.setattr(execution, 'LivePlanner', ObservedPlanner)
    try:
        # This handle resolves exclusively to the compiled C mock, never to
        # PoKeysLib or a socket. Nonzero X reference exercises count conversion.
        backend.connect_ethernet('192.168.1.2', 12345)
        mock.pkm_axes(6); mock.pkm_prepare_fixture(); mock.pkm_position(160)
        expected = Commissioning(12345, backend.configuration()['fingerprint'], axes=6,
            physical_estop_verified=True, direction_and_scale_verified=True, fault_inputs_reviewed=True,
            pwm_channel=5, pwm_pin_number=17, enable_pe_output=2, spindle_verified=True,
            pe_output_failsafe_verified=True, spindle_max_rpm=18000,
            spindle_start_delay=0, spindle_stop_delay=0)
        snapshot = backend.prepare_configuration(expected)
        backend.verify_configuration(replace(expected, fingerprint=snapshot['fingerprint']))
        backend.arm()
        assert backend.status()['max_batch'] == 37
        mock.pkm_buffered_mode(128)
        original_submit, original_spindle = transport.submit, transport.spindle
        def submit(frames, axes):
            assert axes == 6 and all(row[3:] == (0, 0, 0) for row in frames)
            count = original_submit(frames, axes)
            accepted.extend(tuple(row[:3]) for row in frames[:count])
            packets.append((len(frames), count))
            time.sleep((.001, .002, .007)[(len(packets)-1) % 3])
            if len(accepted) >= 512 and not stopped_at:
                stopped_at.append(mock.pkm_submits()); control.stop.set()
            return count
        def spindle(rpm, direction):
            assert (rpm, direction) == (0, 0), 'Air run attempted spindle ON'
            return original_spindle(rpm, direction)
        monkeypatch.setattr(transport, 'submit', submit)
        monkeypatch.setattr(transport, 'spindle', spindle)
        with pytest.raises(RuntimeError, match='Stopped by operator'):
            run_live(job, cfg, [1, 0, 0], control, updates.append,
                     backend=backend, spindle_inhibited=True)
        diagnostics = backend.diagnostics()
        assert stopped_at and mock.pkm_submits() == stopped_at[0]
        assert diagnostics['stop_confirmed'] and not diagnostics['motion_ack_uncertain']
        assert not diagnostics['faulted'] and not diagnostics['continuation_valid']
        assert diagnostics['reference_invalidated'] and not backend.armed
        assert diagnostics['accepted_slots'] == len(accepted)
        assert accepted == [tuple(row[:3]) for row in generated[:len(accepted)]]
        positions = [160, 0, 0]
        prefixes = [tuple(positions)]
        for row in accepted:
            positions = [positions[i]+row[i] for i in range(3)]
            prefixes.append(tuple(positions))
        assert diagnostics['target_positions'][:3] == positions
        actual = diagnostics['last_positions'][:3]
        assert tuple(actual) in prefixes[-129:]
        assert actual != positions  # Stop discards real acknowledged queued work.
        assert updates[-1].position == ((actual[0]-160)/160, actual[1]/160, actual[2]/160)
        assert updates[-1].rpm == 0 and control.phase == 'Stopped'
        assert mock.pkm_queued() == 0 and mock.pkm_pwm_value(5) == 0 and mock.pkm_oc() & 4 == 0
    finally:
        backend.close()
