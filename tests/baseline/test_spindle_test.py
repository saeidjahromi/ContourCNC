"""Offline checks only: native mocked PoKeys, cancellation and UI gating."""
import ctypes as C
from dataclasses import replace
import json
import os
import threading
import time

import pytest

from contourcnc.model import MachineConfig, resources
from contourcnc.pokeys import CtypesTransport, Commissioning, PoKeysError, MotionStopped
from contourcnc.spindle_test import run_spindle_test


@pytest.fixture
def native():
    transport = CtypesTransport(resources()/'native/bin/ContourPoKeysMock.dll')
    mock = C.CDLL(str(resources()/'native/bin/PoKeysMock.dll'))
    mock.pkm_reset()
    transport.connect_ethernet('192.168.1.2', 12345)
    mock.pkm_emergency_pin(0)
    mock.pkm_axes(8)
    cfg = transport.configuration()
    expected = Commissioning(12345, cfg['fingerprint'], axes=8, physical_estop_verified=True,
        fault_inputs_reviewed=True, pwm_channel=5, pwm_pin_number=17, enable_pe_output=2,
        spindle_max_rpm=18000)
    cfg = transport.prepare(expected)
    expected = replace(expected, fingerprint=cfg['fingerprint'])
    yield transport, mock, expected
    transport.close()


def assert_off(transport, mock):
    status = transport.status()
    assert status['engine_state'] == status['armed'] == status['axis_enabled_mask'] == 0
    assert mock.pkm_pwm_value(5) == mock.pkm_oc() & 4 == 0
    assert mock.pkm_max_enable_mask() == mock.pkm_submits() == 0


def test_native_spindle_auto_off_with_no_motion_permission(native):
    transport, mock, expected = native
    transport.spindle_test_start(expected, 160, True)
    assert mock.pkm_pwm_value(5) == 625
    assert mock.pkm_oc() & 4 == 4
    assert not transport.spindle_test_step()
    with pytest.raises(PoKeysError):
        transport.arm()
    with pytest.raises(PoKeysError):
        transport.submit([(1, 1, 1, 0, 0, 0, 0, 0)], 8)
    deadline = time.monotonic()+1
    while not transport.spindle_test_step():
        assert time.monotonic() < deadline
        time.sleep(.01)
    assert_off(transport, mock)
    with pytest.raises(PoKeysError, match='fresh'):
        transport.spindle_test_start(expected, 100, True)
    with pytest.raises(PoKeysError):
        transport.verify(expected)


def test_native_spindle_stop_without_waiting_for_deadline(native):
    transport, mock, expected = native
    transport.spindle_test_start(expected, 5000, True)
    transport.disarm()
    assert transport.spindle_test_step()
    assert_off(transport, mock)


@pytest.mark.parametrize('field,value', [('enable_pe_output', 3), ('pwm_channel', 2),
    ('pwm_pin_number', 20), ('spindle_max_rpm', 5000), ('spindle_verified', True),
    ('pe_output_failsafe_verified', True), ('physical_estop_verified', False)])
def test_native_rejects_different_or_unreviewed_mapping_before_writes(native, field, value):
    transport, mock, expected = native
    writes = mock.pkm_writes()
    with pytest.raises(PoKeysError):
        transport.spindle_test_start(replace(expected, **{field: value}), 100, True)
    assert mock.pkm_writes() == writes
    assert_off(transport, mock)


@pytest.mark.parametrize('kind', ['counter', 'state', 'transfer', 'pwm_ack', 'relay_ack'])
def test_native_fault_turns_spindle_off_without_motion(native, kind):
    transport, mock, expected = native
    if kind in ('pwm_ack', 'relay_ack'):
        mock.pkm_fail_event(2 if kind == 'pwm_ack' else 1)
        with pytest.raises(PoKeysError):
            transport.spindle_test_start(expected, 5000, True)
    else:
        transport.spindle_test_start(expected, 5000, True)
        if kind == 'counter': mock.pkm_extra_position(1)
        if kind == 'state': mock.pkm_state(1)
        if kind == 'transfer': mock.pkm_fail_status(1)
        with pytest.raises(PoKeysError): transport.spindle_test_step()
        mock.pkm_fail_status(0)
    assert_off(transport, mock)


@pytest.mark.parametrize('duration', [0, 5001, -1, True, 1.1])
def test_duration_bounds(native, duration):
    transport, mock, expected = native
    writes = mock.pkm_writes()
    with pytest.raises(PoKeysError): transport.spindle_test_start(expected, duration, True)
    assert mock.pkm_writes() == writes


@pytest.fixture
def config():
    cfg = MachineConfig()
    cfg.apply_preset(resources()/'presets/pokeys-10001.json')
    return cfg


def test_runner_simulation_and_cancel_do_not_change_commissioning(config, tmp_path):
    report = tmp_path/'test.json'
    stop = threading.Event()
    run_spindle_test(None, config, stop, lambda _: None, report, simulation=True, duration_ms=20)
    assert json.loads(report.read_text())['passed']
    def cancel_on_start(message):
        if 'Spindle ON' in message: stop.set()
    with pytest.raises(MotionStopped):
        run_spindle_test(None, config, stop, cancel_on_start, report, simulation=True)
    result = json.loads(report.read_text())
    assert result['cancelled'] and not result['passed']
    assert config.hardware == {}


@pytest.mark.parametrize('cancel', [False, True])
def test_complete_runner_against_native_mock(config, tmp_path, cancel):
    mock = C.CDLL(str(resources()/'native/bin/PoKeysMock.dll'))
    mock.pkm_reset(); mock.pkm_serial(10001)
    transport = CtypesTransport(resources()/'native/bin/ContourPoKeysMock.dll')
    original_connect = transport.connect_ethernet
    def connect(ip, serial):
        original_connect(ip, serial)
        mock.pkm_axes(8); mock.pkm_emergency_pin(0)
        mock.pkm_outputs(0, 0)
    transport.connect_ethernet = connect
    stop = threading.Event()
    def update(message):
        if cancel and 'Spindle ON' in message: stop.set()
    path = tmp_path/'native-spindle.json'
    try:
        args = (transport, config, stop, update, path)
        if cancel:
            with pytest.raises(MotionStopped):
                run_spindle_test(*args, operator_ready=True, duration_ms=120)
        else:
            run_spindle_test(*args, operator_ready=True, duration_ms=120)
        report = json.loads(path.read_text())
        assert report['passed'] is not cancel
        assert report['outputs_off_confirmed']
        assert report['final_status']['positions'] == report['before']['positions']
        assert mock.pkm_max_enable_mask() == mock.pkm_submits() == 0
        assert mock.pkm_pwm_value(5) == mock.pkm_oc() & 4 == 0
        assert config.hardware == {}
    finally:
        transport.close()


@pytest.mark.parametrize('action', ['click', 'escape', 'close'])
def test_window_opens_inert_and_stop_actions_cancel(config, tmp_path, monkeypatch, action):
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    from PySide6 import QtWidgets as W, QtCore as Q
    from PySide6.QtTest import QTest
    from contourcnc import test_panel
    app = W.QApplication.instance() or W.QApplication([])
    monkeypatch.setattr(test_panel, 'data_directory', lambda: tmp_path)
    def forbidden(*args): raise AssertionError('Simulation/open must not contact hardware')
    monkeypatch.setattr(test_panel, 'CtypesTransport', forbidden)
    window = test_panel.SpindleTestWindow(config)
    window.show(); window.activateWindow(); app.processEvents()
    window.mode.setCurrentIndex(1)
    assert not window.start_button.isEnabled()
    window.ready.setChecked(True)
    assert window.start_button.isEnabled()
    window.mode.setCurrentIndex(0)
    assert not window.ready.isChecked()
    window.start_button.click()
    assert window.active and not window.mode.isEnabled()
    if action == 'click': window.stop_button.click()
    elif action == 'escape': QTest.keyClick(window, Q.Qt.Key_Escape)
    else: window.close()
    deadline = time.monotonic()+2
    while window.active and time.monotonic() < deadline:
        app.processEvents(); time.sleep(.01)
    assert not window.active and window.stop_event.is_set()
    assert not window.ready.isChecked()
    result = json.loads(next((tmp_path/'spindle-tests').glob('*.json')).read_text())
    assert result['cancelled'] and not result['passed']
    window.close()
