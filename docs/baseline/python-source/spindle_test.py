"""Supervised spindle commissioning; never grants ordinary machining approval."""
from __future__ import annotations

from dataclasses import replace
import json
import time

from .model import MachineConfig, resources
from .pokeys import Commissioning, MotionStopped


def run_spindle_test(transport, config, stop_event, emit, report_path, *,
                     operator_ready=False, simulation=False, duration_ms=5000):
    if not simulation and operator_ready is not True:
        raise ValueError('Confirm spindle clearance and the physical E-stop before starting')
    if type(duration_ms) is not int or not 1 <= duration_ms <= 5000:
        raise ValueError('Spindle test duration must be 1..5000 ms')
    preset = MachineConfig()
    preset.apply_preset(resources()/'presets/pokeys-10001.json')
    if (config.device_serial != 10001 or config.spindle_setup != preset.spindle_setup or
            config.fault_input_setup != preset.fault_input_setup):
        raise ValueError('This test requires the reviewed Relay 1 / PWM pin 17 setup for PoKeys 10001')
    report = dict(kind='supervised_spindle', simulation=simulation, serial=10001, passed=False,
        started_local=time.strftime('%Y-%m-%d %H:%M:%S'), duration_ms=duration_ms,
        duty_percent=50, nominal_rpm=9000, speed_physically_verified=False,
        relay_watchdog_physically_verified=False, normal_commissioning_changed=False,
        axis_motion_commands=False, cancelled=False)
    started = time.monotonic()
    prepared = False
    def checkpoint():
        if stop_event.is_set():
            report['cancelled'] = True
            raise MotionStopped('Stopped by operator; spindle OFF requested')
    try:
        checkpoint()
        if not simulation:
            emit('Finding PoKeys 10001…')
            matches = [d for d in transport.discover(800) if d.serial == config.device_serial]
            if len(matches) != 1:
                raise RuntimeError('PoKeys 10001 was not uniquely discovered')
            checkpoint()
            transport.connect_ethernet(matches[0].ip, matches[0].serial)
            before = transport.status()
            snapshot = transport.configuration()
            report.update(before=before, before_configuration=snapshot, ip=matches[0].ip)
            if (before['engine_state'] not in (0, 101) or before['axis_enabled_mask'] or
                    snapshot['pwm_duty'][5] or snapshot['pe_oc_outputs'] & 4):
                raise RuntimeError('Spindle must already be OFF and axes disabled before this test')
            expected = Commissioning(config.device_serial, snapshot['fingerprint'], axes=snapshot['axes'],
                physical_estop_verified=True, fault_inputs_reviewed=True,
                **config.fault_input_setup, **config.spindle_setup)
            checkpoint()
            emit('Preparing spindle OFF; axes remain disabled…')
            prepared = True  # Includes a partial prepare that needs OFF cleanup.
            snapshot = transport.prepare(expected)
            expected = replace(expected, fingerprint=snapshot['fingerprint'])
            report['prepared_configuration'] = snapshot
            checkpoint()
            transport.spindle_test_start(expected, duration_ms, operator_ready=True)
        on_at = time.monotonic()
        report['start_acknowledged'] = True
        emit('Spindle ON · 50% output / nominal 9,000 rpm · automatic OFF after 5 seconds')
        while True:
            checkpoint()
            done = (time.monotonic()-on_at >= duration_ms/1000 if simulation else
                    transport.spindle_test_step())
            if done:
                break
            stop_event.wait(.04)
        emit('Spindle output OFF · wait for the spindle to stop physically')
        checkpoint()
        report['passed'] = True
    except BaseException as exc:
        report['error'] = str(exc)
        raise
    finally:
        try:
            if not simulation:
                if prepared:
                    transport.disarm()
                    final = transport.status()
                    cfg = transport.configuration()
                    report.update(final_status=final, final_configuration=cfg)
                    if (final['engine_state'] != 0 or final['armed'] or final['axis_enabled_mask'] or
                            final['positions'] != report['before']['positions'] or
                            cfg['pwm_duty'][5] or cfg['pe_oc_outputs'] & 4):
                        raise RuntimeError('Spindle OFF / stationary counters were not confirmed; use physical E-stop')
                    report['outputs_off_confirmed'] = True
                transport.disconnect()
        except BaseException as exc:
            report['passed'] = False
            report['cleanup_error'] = str(exc)
            raise
        finally:
            report['elapsed_seconds'] = round(time.monotonic()-started, 3)
            report_path.parent.mkdir(parents=True, exist_ok=True)
            report_path.write_text(json.dumps(report, indent=2), encoding='utf-8')
