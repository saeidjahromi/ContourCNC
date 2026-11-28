"""Operator-started, spindle-off acceptance tests using the normal motion engine.

The envelope is relative to the position at the start of this connection. It is
never saved as a machine reference, work offset or normal commissioning record.
"""
from __future__ import annotations

import copy
from dataclasses import asdict, dataclass
from pathlib import Path
import json
import time

from .execution import RunControl, run_live
from .model import MachineConfig, resources
from .planner import plan
from .pokeys import Commissioning


TEST_NAMES = {1: 'XYZ together and return', 2: 'Pause, wait 2 seconds, resume',
              3: 'Feed 100% / 50% / 100%'}


@dataclass(frozen=True)
class AirTestOptions:
    distance: float = 30.
    z_direction: int = 1

    def validate(self):
        if isinstance(self.distance, bool) or self.distance not in (1., 5., 10., 20., 30.):
            raise ValueError('Choose a test distance of 1, 5, 10, 20 or 30 mm')
        if isinstance(self.z_direction, bool) or self.z_direction not in (-1, 1):
            raise ValueError('Choose Z up or down')

    @property
    def excursion(self):
        self.validate()
        return (self.distance, self.distance, self.z_direction*self.distance)


def air_test_plan(config, options, stop_event, *, leg='roundtrip'):
    """Use a private local envelope, with the original planner and live limits."""
    options.validate()
    if leg not in ('roundtrip', 'outbound', 'return'):
        raise ValueError('Invalid test leg')
    cfg = copy.deepcopy(config)
    cfg.validate()
    preset = MachineConfig()
    preset.apply_preset(resources()/'presets/pokeys-10001.json')
    if (cfg.steps_per_mm != preset.steps_per_mm or cfg.spindle_setup != preset.spindle_setup
            or cfg.fault_input_setup != preset.fault_input_setup):
        raise ValueError('The tests require the reviewed 160 steps/mm XYZ / Relay 1 / PWM pin 17 setup')
    cfg.minimum = [min(0., v) for v in options.excursion]
    cfg.maximum = [max(0., v) for v in options.excursion]
    cfg.work_offset = [0., 0., 0.]
    cfg.hardware = {}
    cfg.tool_lengths = {}
    cfg.max_feed = [min(a, b) for a, b in zip(cfg.max_feed, preset.max_feed)]
    cfg.acceleration = [min(a, b) for a, b in zip(cfg.acceleration, preset.acceleration)]
    x, y, z = options.excursion
    source = '(SPINDLE OFF - RELATIVE AIR TEST)\nG21 G91 G17 G94 G54 G49\nM5\n'
    if leg != 'return': source += f'G1 X{x:g} Y{y:g} Z{z:g} F300\n'
    if leg != 'outbound': source += f'G1 X{-x:g} Y{-y:g} Z{-z:g} F300\n'
    source += 'M30\n'
    initial = options.excursion if leg == 'return' else (0., 0., 0.)
    target = options.excursion if leg == 'outbound' else (0., 0., 0.)
    job = plan(source, cfg, initial, [0., 0., 0.], stop_event=stop_event)
    try:
        if job.spindle_used or job.tool_numbers or job.duration > 30 or job.end != target:
            raise ValueError('Air test did not produce the expected short spindle-off return path')
        pulses = [0, 0, 0]
        for index, row in enumerate(job.frames()):
            if index % 256 == 0 and stop_event.is_set():
                raise RuntimeError('Stopped before controller preparation')
            if row[4] or row[5] or any(abs(row[i]) > 1 for i in range(3)):
                raise ValueError('Air test exceeded its spindle or pulse-rate restriction')
            for i in range(3):
                pulses[i] += abs(row[i])
        multiplier = 2 if leg == 'roundtrip' else 1
        if pulses != [round(multiplier*abs(v)*cfg.steps_per_mm[i]) for i, v in enumerate(options.excursion)]:
            raise ValueError('Air test distance differs from the selected excursion')
        return cfg, job
    except BaseException:
        job.path.unlink(missing_ok=True)
        raise


def run_air_tests(backend, config, options, numbers, stop_event, emit, report_path: Path,
                  *, operator_ready=False, setup_reviewed=False, simulation=False,
                  simulation_speed=1., pause_seconds=2.):
    """One explicit click runs the selected tests; any Stop/fault ends the suite.

    Only the worker owns this backend. No reconnect, repeat, return or retry is
    attempted on a failure. The independent physical E-stop remains essential.
    """
    if not operator_ready or not setup_reviewed:
        raise ValueError('Confirm clearance, the physical E-stop and the reviewed machine setup')
    if tuple(numbers) not in ((1,), (2,), (3,), (1, 2, 3)):
        raise ValueError('Choose one numbered test or Run all')
    if simulation != (backend is None):
        raise ValueError('Simulation must not have a controller connection')
    if not 0 <= pause_seconds <= 5:
        raise ValueError('Invalid automatic pause duration')
    options.validate()
    report = dict(started_local=time.strftime('%Y-%m-%d %H:%M:%S'), simulation=simulation,
                  simulation_speed=simulation_speed if simulation else 1.,
                  serial=config.device_serial, excursion_mm=options.excursion,
                  requested_tests=list(numbers), feed_mm_min=300, spindle_on_commands=False,
                  physical_observations_verified=False, machine_reference_changed=False,
                  tests=[], passed=False)
    jobs = []
    generation = None
    started = time.monotonic()

    def check_stop():
        if stop_event.is_set():
            raise RuntimeError('Stopped by operator; no return move or remaining test will run')
        if time.monotonic()-started > 120:
            raise RuntimeError('Test time limit exceeded; sequence aborted')

    def message(text):
        emit({'message': text})

    try:
        check_stop()
        message('Checking the complete relative path before enabling outputs…')
        cfg, outbound = air_test_plan(config, options, stop_event, leg='outbound')
        jobs.append(outbound)
        _, returning = air_test_plan(config, options, stop_event, leg='return')
        jobs.append(returning)
        report['gcode_legs'] = [outbound.source, returning.source]
        reference = [0., 0., 0.]
        initial = None
        if not simulation:
            check_stop()
            message(f'Finding controller {cfg.device_serial} by serial…')
            matches = [d for d in backend.discover(800) if d.serial == cfg.device_serial]
            if len(matches) != 1:
                raise RuntimeError('The selected controller was not uniquely discovered')
            check_stop()
            initial = backend.connect_discovered(matches[0])
            before = backend.configuration()
            report.update(ip=matches[0].ip, before=initial, before_configuration=before)
            if initial['engine_state'] not in (0, 101) or initial['axis_enabled_mask']:
                raise RuntimeError('The controller is already enabled or moving; close other controller apps')
            # Preserve the machine's tested Y/Z hardware inversions. Do not
            # compensate a second time in G-code or silently change the flags.
            # Bit 7 means the axis obeys AxisEnabledMask. The adapter adds
            # this restriction while running, and retains it if a cable loss
            # prevents a confirmed STOP/restore. It is not a direction change.
            # Keep the restrictive flag; never clear it on reconnect.
            if before['axes'] != 8 or [flags & ~128 for flags in before['axis_config'][:3]] != [1, 3, 3]:
                raise RuntimeError('XYZ slots or motor-direction flags differ from the tested setup')
            check_stop()
            message('Preparing Relay 1 OFF, speed output zero and 300 ms watchdog…')
            off = Commissioning(cfg.device_serial, before['fingerprint'], axes=8,
                fault_inputs_reviewed=True, **cfg.fault_input_setup, **cfg.spindle_setup)
            prepared = backend.prepare_configuration(off)
            status = backend.status()
            if (status['positions'] != initial['positions'] or status['engine_state'] != 0
                    or prepared['pe_oc_outputs'] & 4 or prepared['pwm_duty'][5] != 0
                    or prepared['failsafe_ticks'] != 3 or prepared['failsafe_peripherals'] & 12 != 12):
                raise RuntimeError('Outputs-off preparation or unchanged positions could not be confirmed')
            report['prepared_configuration'] = prepared
            check_stop()
            # These checks are the operator's review for this bounded test only.
            # Spindle control stays unavailable and no commissioning is saved.
            expected = Commissioning(cfg.device_serial, prepared['fingerprint'], axes=8,
                physical_estop_verified=True, direction_and_scale_verified=True,
                fault_inputs_reviewed=True, **cfg.fault_input_setup)
            backend.verify_configuration(expected)
            check_stop()
            armed = backend.arm()
            generation = armed['session_generation']
            check_stop()
            if armed['positions'] != initial['positions']:
                raise RuntimeError('Position counters changed during enable; test aborted')
            reference = [initial['positions'][i]/cfg.steps_per_mm[i] for i in range(3)]

        for number in numbers:
            check_stop()
            message(f'Test {number}: {TEST_NAMES[number]}')
            control = RunControl(100, stop_event)
            record = dict(number=number, name=TEST_NAMES[number], passed=False, events=[],
                          observed_min_mm=[0.,0.,0.], observed_max_mm=[0.,0.,0.])
            report['tests'].append(record)
            pause_requested = False
            resumed = False
            held_at = None
            reduced = False
            restored = False
            last_state = None
            leg_name = 'outbound'

            def update(value):
                nonlocal pause_requested, resumed, held_at, reduced, restored, last_state
                check_stop()
                if value.rpm:
                    raise RuntimeError('Unexpected spindle command in an air test')
                state = (leg_name, value.phase, value.feed_percent)
                if state != last_state:
                    record['events'].append(dict(phase=value.phase, feed=value.feed_percent,
                                                 leg=leg_name, position=value.position, elapsed=value.elapsed))
                    last_state = state
                record['observed_min_mm'] = [min(a,b) for a,b in zip(record['observed_min_mm'],value.position)]
                record['observed_max_mm'] = [max(a,b) for a,b in zip(record['observed_max_mm'],value.position)]
                display_phase = 'At target' if leg_name == 'outbound' and value.phase == 'Complete' else value.phase
                emit(dict(test=number, phase=display_phase, leg=leg_name, position=value.position,
                          feed=value.feed_percent, elapsed=value.elapsed))
                if number == 2:
                    if value.phase == 'Running' and value.position[0] >= options.distance*.2 and not pause_requested:
                        pause_requested = control.pause()
                    if value.phase == 'Paused':
                        if held_at is None:
                            held_at = time.monotonic()
                        if not resumed and time.monotonic()-held_at >= pause_seconds:
                            check_stop()
                            resumed = control.resume()
                if number == 3 and value.phase == 'Running':
                    if not reduced and value.position[0] >= options.distance*.2:
                        control.override(50)
                        reduced = True
                    elif reduced and not restored and value.position[0] >= options.distance*.7:
                        control.override(100)
                        restored = True

            for leg_name, job in zip(('outbound', 'return'), jobs):
                check_stop()
                control = RunControl(100, stop_event)
                run_live(job, cfg, reference, control, update, backend=backend,
                         session_generation=generation, speed=simulation_speed)
                check_stop()
                if not simulation:
                    actual = backend.status(session_generation=generation)
                    target = initial['positions'].copy()
                    for i in range(3):
                        target[i] += round(job.end[i]*cfg.steps_per_mm[i])
                    if actual['positions'] != target:
                        raise RuntimeError(f'{leg_name.title()} XYZ counters differ from the required target; no further motion will run')
                    record[f'{leg_name}_positions'] = actual['positions']
                if leg_name == 'outbound':
                    emit(dict(test=number, message=f'Test {number} · all XYZ target counters verified; returning shortly…'))
                    # Make the far endpoint visible, with a serviced watchdog.
                    until = time.monotonic()+.75
                    while time.monotonic() < until:
                        check_stop()
                        if not simulation:
                            stationary = backend.status(session_generation=generation)
                            if stationary['positions'] != target:
                                raise RuntimeError('Counters changed at the outbound checkpoint; return cancelled')
                        stop_event.wait(.025)
            check_stop()
            if number == 2 and (held_at is None or not resumed):
                raise RuntimeError('Pause/resume did not complete; remaining tests cancelled')
            if number == 3 and not (reduced and restored):
                raise RuntimeError('Both feed changes were not observed; remaining tests cancelled')
            if not simulation:
                final = backend.status(session_generation=generation)
                if final['positions'] != initial['positions']:
                    raise RuntimeError('Return or unused-axis counters differ; remaining tests cancelled')
                record['final_positions'] = final['positions']
            record['passed'] = True
            emit(dict(test=number, passed=True, message=f'Test {number} complete · returned to starting counters'))
        check_stop()
        report['passed'] = True
    except BaseException as exc:
        report['error'] = str(exc)
        raise
    finally:
        # Finish stopping before writing reports or doing planner-file cleanup.
        # Disconnect also cleans up a partially prepared or partially armed owner.
        try:
            if backend is not None:
                if generation is not None:
                    backend.disarm_if_current(generation)
                if backend.connected:
                    stopped = backend.status()
                    report['final_status'] = stopped
                    if stopped['engine_state'] != 0 or stopped['armed'] or stopped['axis_enabled_mask']:
                        if generation is not None:
                            raise RuntimeError('Final stopped state could not be confirmed; use the physical E-stop')
                        # A rejected preflight may leave the original latched
                        # emergency in place. Preserve its useful first error;
                        # no test was armed and no motion was submitted.
                        report['not_armed'] = True
        except BaseException as exc:
            report['passed'] = False
            report['stop_error'] = str(exc)
            raise
        finally:
            try:
                if backend is not None:
                    backend.close()
            except BaseException as exc:
                report['passed'] = False
                report['disconnect_error'] = str(exc)
                raise
            finally:
                for job in jobs:
                    job.path.unlink(missing_ok=True)
                if stop_event.is_set():
                    report['passed'] = False
                    report.setdefault('error', 'Stopped by operator')
                report['elapsed_seconds'] = time.monotonic()-started
                report_path.parent.mkdir(parents=True, exist_ok=True)
                report_path.write_text(json.dumps(report, indent=2), encoding='utf-8')
    return report
