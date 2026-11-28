import copy
import json
import threading
from dataclasses import asdict
from pathlib import Path

import pytest

from contourcnc.air_tests import AirTestOptions, air_test_plan, run_air_tests
from contourcnc.model import MachineConfig, resources


@pytest.fixture
def config(tmp_path, monkeypatch):
    from contourcnc import planner
    monkeypatch.setattr(planner, 'data_directory', lambda: tmp_path)
    cfg = MachineConfig()
    cfg.apply_preset(resources()/'presets/pokeys-10001.json')
    return cfg


@pytest.mark.parametrize('distance', [1., 5., 10., 20., 30.])
@pytest.mark.parametrize('direction', [-1, 1])
def test_all_air_envelopes_simultaneous_spindle_off_and_exact_return(config, distance, direction):
    original = copy.deepcopy(asdict(config))
    cfg, job = air_test_plan(config, AirTestOptions(distance, direction), threading.Event())
    try:
        assert job.start == job.end == (0., 0., 0.)
        assert asdict(config) == original
        rows = list(job.frames())
        # The step scheduler interleaves pulses within millisecond slots.
        # Coordinated axes must advance within the same short time window,
        # rather than requiring all electrical pulses on an identical tick.
        assert any(all(sum(abs(row[i]) for row in rows[n:n+20]) for i in range(3))
                   for n in range(0, len(rows)-20, 20))
        assert not job.spindle_used and not job.tool_numbers
        assert job.minimum == pytest.approx((0, 0, min(0, distance*direction)))
        assert job.maximum == pytest.approx((distance, distance, max(0, distance*direction)))
        assert cfg.hardware == {} and config.hardware == {}
    finally:
        job.path.unlink()


def test_full_suite_simulated_pause_resume_feed_and_return(config, tmp_path):
    original = copy.deepcopy(asdict(config))
    updates = []
    result = run_air_tests(None, config, AirTestOptions(), (1, 2, 3), threading.Event(),
        updates.append, tmp_path/'report.json', operator_ready=True, setup_reviewed=True,
        simulation=True, simulation_speed=10, pause_seconds=.05)
    assert result['passed'] and len(result['tests']) == 3
    assert all(t['passed'] for t in result['tests'])
    assert any(e['phase'] == 'Paused' for e in result['tests'][1]['events'])
    assert [e['feed'] for e in result['tests'][2]['events'] if e['phase'] == 'Running' and e['leg']=='outbound'] == [100, 50, 100]
    assert asdict(config) == original
    assert not result['machine_reference_changed'] and not result['spindle_on_commands']


def test_stop_in_motion_aborts_return_and_all_remaining_tests(config, tmp_path):
    stop = threading.Event()
    def update(value):
        if value.get('position', (0,))[0] > 1:
            stop.set()
    with pytest.raises(RuntimeError, match='Stopped'):
        run_air_tests(None, config, AirTestOptions(), (1, 2, 3), stop, update,
            tmp_path/'stop.json', operator_ready=True, setup_reviewed=True,
            simulation=True, simulation_speed=5)
    report = json.loads((tmp_path/'stop.json').read_text())
    assert not report['passed'] and len(report['tests']) == 1
    assert not report['tests'][0]['passed']


def test_stop_in_hold_never_resumes(config, tmp_path):
    stop = threading.Event()
    def update(value):
        if value.get('phase') == 'Paused':
            stop.set()
    with pytest.raises(RuntimeError, match='Stopped'):
        run_air_tests(None, config, AirTestOptions(), (2,), stop, update,
            tmp_path/'stop.json', operator_ready=True, setup_reviewed=True,
            simulation=True, simulation_speed=5, pause_seconds=0)
    report = json.loads((tmp_path/'stop.json').read_text())
    assert not report['passed']
    events = report['tests'][0]['events']
    paused = next(i for i, e in enumerate(events) if e['phase'] == 'Paused')
    assert not any(e['phase'] == 'Running' for e in events[paused+1:])


def test_no_approval_no_backend_access(config, tmp_path):
    class NoCalls:
        def __getattr__(self, name):
            raise AssertionError(name)
    with pytest.raises(ValueError, match='Confirm clearance'):
        run_air_tests(NoCalls(), config, AirTestOptions(), (1,), threading.Event(),
                      lambda _: None, tmp_path/'report.json')


def test_changed_calibration_rejected_before_connection(config):
    config.steps_per_mm[1] = 200
    with pytest.raises(ValueError, match='reviewed'):
        air_test_plan(config, AirTestOptions(), threading.Event())


def test_preexisting_stop_cannot_prepare(config, tmp_path):
    from contourcnc.pokeys import CtypesTransport, PoKeysBackend
    backend = PoKeysBackend(CtypesTransport(resources()/'native/bin/ContourPoKeysMock.dll'))
    stop = threading.Event(); stop.set()
    with pytest.raises(RuntimeError, match='Stopped'):
        run_air_tests(backend, config, AirTestOptions(), (1,), stop, lambda _: None,
            tmp_path/'report.json', operator_ready=True, setup_reviewed=True)
    assert not backend.connected and not backend.armed


def test_panel_opens_without_connection_and_requires_explicit_readiness(config, monkeypatch):
    import os
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    from PySide6 import QtCore as C, QtWidgets as W
    from PySide6.QtTest import QTest
    from contourcnc import test_panel
    qt = W.QApplication.instance() or W.QApplication([])
    def forbidden(*args):
        raise AssertionError('Opening a test panel must not create a hardware connection')
    monkeypatch.setattr(test_panel, 'PoKeysBackend', forbidden)
    panel = test_panel.AirTestWindow(config)
    panel.show(); panel.activateWindow(); qt.processEvents()
    assert panel.mode.currentIndex() == 0 and panel.all_button.isEnabled()
    panel.mode.setCurrentIndex(1)
    assert not panel.all_button.isEnabled()
    panel.setup.setChecked(True); panel.ready.setChecked(True)
    assert panel.all_button.isEnabled()
    panel.z_direction.setCurrentIndex(1)
    assert not panel.all_button.isEnabled() and not panel.ready.isChecked()
    panel.active = True
    panel.refresh()
    QTest.mouseClick(panel.stop_button, C.Qt.LeftButton)
    assert panel.stop_event.is_set()
    panel.stop_event.clear()
    QTest.keyClick(panel, C.Qt.Key_Escape)
    qt.processEvents()
    assert panel.stop_event.is_set()
    panel.stop_event.clear()
    panel.close()
    assert panel.stop_event.is_set() and panel.isVisible()
    panel.active = False; panel.close()


@pytest.mark.parametrize('cancel', [False, True])
def test_native_mock_suite_and_stop_cleanup(config, tmp_path, cancel):
    import ctypes
    from contourcnc.pokeys import CtypesTransport, PoKeysBackend
    mock = ctypes.CDLL(str(resources()/'native/bin/PoKeysMock.dll'))
    mock.pkm_reset()
    config.device_serial = 12345
    backend = PoKeysBackend(CtypesTransport(resources()/'native/bin/ContourPoKeysMock.dll'))
    connect = backend.connect_discovered
    def connected(device):
        connect(device)
        mock.pkm_axes(8)
        mock.pkm_prepare_fixture()
        mock.pkm_buffered_mode(128)
        return backend.status()
    backend.connect_discovered = connected
    stop = threading.Event()
    def update(value):
        if cancel and value.get('phase') == 'Paused':
            stop.set()
    path = tmp_path/'native.json'
    args = (backend, config, AirTestOptions(5), (1, 2, 3), stop, update, path)
    if cancel:
        with pytest.raises(RuntimeError, match='Stopped'):
            run_air_tests(*args, operator_ready=True, setup_reviewed=True, pause_seconds=0)
    else:
        result = run_air_tests(*args, operator_ready=True, setup_reviewed=True, pause_seconds=.05)
        assert result['passed']
        assert all(t['final_positions'] == [0]*8 for t in result['tests'])
        assert all(t['outbound_positions'] == [800,800,800,0,0,0,0,0] for t in result['tests'])
    assert not backend.connected and not backend.armed
    assert mock.pkm_oc() & 4 == 0
    report = json.loads(path.read_text())
    assert report['final_status']['engine_state'] == 0
    assert report['final_status']['axis_enabled_mask'] == 0
    if cancel:
        assert not report['passed'] and len(report['tests']) == 2


def test_zero_movement_cannot_pass_an_outbound_checkpoint(config, tmp_path):
    import ctypes
    from contourcnc.pokeys import CtypesTransport, PoKeysBackend
    mock=ctypes.CDLL(str(resources()/'native/bin/PoKeysMock.dll')); mock.pkm_reset()
    config.device_serial=12345
    backend=PoKeysBackend(CtypesTransport(resources()/'native/bin/ContourPoKeysMock.dll'))
    connect=backend.connect_discovered
    def connected(device):
        connect(device); mock.pkm_axes(8); mock.pkm_prepare_fixture()
        mock.pkm_bad_position(1)
        return backend.status()
    backend.connect_discovered=connected
    path=tmp_path/'no-movement.json'
    with pytest.raises(RuntimeError,match='position|count'):
        run_air_tests(backend,config,AirTestOptions(1),(1,2,3),threading.Event(),lambda _:None,path,
                      operator_ready=True,setup_reviewed=True)
    result=json.loads(path.read_text())
    assert not result['passed'] and len(result['tests'])==1
    assert 'return_positions' not in result['tests'][0]


@pytest.mark.parametrize('xyz', [[129,131,131], [129,129,131], [129,131,129], [133,131,131]])
def test_reconnect_accepts_only_known_axis_masking_not_direction_changes(config, tmp_path, xyz):
    import ctypes
    from contourcnc.pokeys import CtypesTransport, PoKeysBackend
    mock=ctypes.CDLL(str(resources()/'native/bin/PoKeysMock.dll')); mock.pkm_reset()
    config.device_serial=12345
    backend=PoKeysBackend(CtypesTransport(resources()/'native/bin/ContourPoKeysMock.dll'))
    connect=backend.connect_discovered
    def connected(device):
        connect(device); mock.pkm_axes(8); mock.pkm_prepare_fixture()
        for axis,flags in enumerate(xyz+[128]*5): mock.pkm_axisconfig_at(axis,flags)
        mock.pkm_emergency_pin(1); mock.pkm_emergency_polarity(1); mock.pkm_gpio(52,2,1)
        mock.pkm_failsafe(3); mock.pkm_failsafe_bits(12)
        mock.pkm_state(101)
        return backend.status()
    backend.connect_discovered=connected
    path=tmp_path/'reconnect.json'
    args=(backend,config,AirTestOptions(1),(1,),threading.Event(),lambda _:None,path)
    if xyz==[129,131,131]:
        result=run_air_tests(*args,operator_ready=True,setup_reviewed=True)
        assert result['passed'] and result['final_status']['positions']==[0]*8
        assert result['final_status']['engine_state']==result['final_status']['axis_enabled_mask']==0
        assert [mock.pkm_hardware_config(i) for i in range(8)]==xyz+[128]*5
    else:
        with pytest.raises(RuntimeError,match='direction'):
            run_air_tests(*args,operator_ready=True,setup_reviewed=True)
        assert mock.pkm_writes()==0
