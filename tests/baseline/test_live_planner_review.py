"""Independent stream invariants; runs only the local grblHAL subprocess."""
import time

from contourcnc.live_planner import LivePlanner, HELD, DONE
from contourcnc.model import MachineConfig


def configuration():
    return MachineConfig(steps_per_mm=[160.]*3, minimum=[-100.]*3, maximum=[200.]*3)


def checked_pull(engine, position, frame_count, **kwargs):
    result = engine.pull(**kwargs)
    assert len(result.frames) <= kwargs.get('frames', 28)
    for row in result.frames:
        for axis in range(3):
            position[axis] += row[axis]
    frame_count += len(result.frames)
    assert tuple(position) == result.position
    assert frame_count == result.emitted_frames
    return result, frame_count


def test_hold_with_single_frame_requests_has_twenty_acknowledgeable_zero_slots():
    with LivePlanner('G1X10F300\nG3X0Y10I-10J0\n', configuration(), [0]*3, [0]*3) as engine:
        position = list(engine.initial_counts); total = 0; tail = []
        for _ in range(7):
            batch, total = checked_pull(engine, position, total, frames=28)
        batch, total = checked_pull(engine, position, total, frames=1, action=1)
        tail.extend(batch.frames)
        for _ in range(2000):
            if batch.flags & HELD:
                break
            batch, total = checked_pull(engine, position, total, frames=1)
            tail.extend(batch.frames)
        assert batch.flags & HELD
        assert len(tail) >= 20 and all(row[:3] == (0,0,0) for row in tail[-20:])
        for feed in (10, 200, 50, 100):
            stationary, total = checked_pull(engine, position, total, frames=64, feed=feed)
            assert stationary.flags & HELD and not stationary.frames
        checked_pull(engine, position, total, frames=1, action=2)


def test_shifted_initial_and_work_offset_counters_match_every_reply():
    initial = [1.003125, -2.003125, -.00625]
    with LivePlanner('G90G1X3Y4Z-1F600\nG91X1Y-1\n', configuration(),
                     initial, [10, 20, -3]) as engine:
        position = list(engine.initial_counts); total = 0
        for n in range(10000):
            batch, total = checked_pull(engine, position, total, frames=(1,7,28,64)[n%4])
            if batch.flags & DONE:
                break
        assert batch.flags & DONE
        assert batch.position == (14*160, 23*160, -4*160)


def test_spindle_transition_slots_follow_completed_motion():
    source = 'M3S9000\nG1X2F300\nM5\nG1X4\nM4S7000\nG1X6\nM5\n'
    with LivePlanner(source, configuration(), [0]*3, [0]*3) as engine:
        position = list(engine.initial_counts); total = 0; previous = (0, 0.); transitions = []
        for _ in range(5000):
            batch = engine.pull(frames=7)
            for row in batch.frames:
                state = (row[4], row[5])
                if state != previous:
                    transitions.append((position[0], state))
                    previous = state
                position[0] += row[0]; position[1] += row[1]; position[2] += row[2]
            total += len(batch.frames)
            assert batch.position == tuple(position) and batch.emitted_frames == total
            if batch.flags & DONE:
                break
        assert batch.flags & DONE
        assert transitions == [(0, (1, 9000.)), (320, (0, 0.)),
                               (640, (3, 7000.)), (960, (0, 0.))]


def test_hold_during_dwell_and_close_do_not_release_later_motion():
    engine = LivePlanner('M3S9000\nG4P5\nG1X10F300', configuration(), [0]*3, [0]*3)
    try:
        for _ in range(10):
            batch = engine.pull()
        batch = engine.pull(action=1)
        for _ in range(100):
            if batch.flags & HELD:
                break
            batch = engine.pull()
        assert batch.flags & HELD and batch.position == (0,0,0)
        for _ in range(5):
            batch = engine.pull()
            assert not batch.frames and batch.position == (0,0,0)
    finally:
        before = time.monotonic(); engine.close()
    assert engine.process.poll() is not None
    assert time.monotonic() - before < 1.0
