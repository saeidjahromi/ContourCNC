"""Connection recovery is exercised solely with injected transports."""
import threading
import ctypes
from pathlib import Path

import pytest

from contourcnc.pokeys import CtypesTransport, Commissioning, DiscoveredDevice, MotionStopped, PoKeysBackend, PoKeysError
from test_pokeys import MockTransport


DEVICE = DiscoveredDevice(12345, '192.168.1.2', 1, 2, True, 32)
EXPECTED = Commissioning(12345, 42, physical_estop_verified=True,
    direction_and_scale_verified=True, fault_inputs_reviewed=True)


class PowerCycleTransport(MockTransport):
    def __init__(self):
        super().__init__()
        self.socket_open = False
        self.status_error = None
        self.disconnect_error = None
        self.open_error = None

    def connect_ethernet(self, ip, serial):
        if self.socket_open:
            raise AssertionError('Old socket was not retired')
        super().connect_ethernet(ip, serial)
        self.socket_open = True
        if self.open_error:
            raise self.open_error

    def connect_usb(self, serial):
        self.connect_ethernet(DEVICE.ip, serial)

    def status(self):
        if self.status_error:
            raise self.status_error
        assert self.socket_open
        return super().status()

    def disconnect(self):
        super().disconnect()
        self.socket_open = False
        if self.disconnect_error:
            raise self.disconnect_error


@pytest.mark.parametrize('usb', [False, True])
def test_failed_initial_status_releases_socket_and_next_connect_works_once(usb):
    transport = PowerCycleTransport()
    backend = PoKeysBackend(transport)
    connect = lambda: backend.connect_usb(12345) if usb else backend.connect_discovered(DEVICE)
    transport.status_error = PoKeysError('connection reset WSA10054')
    with pytest.raises(PoKeysError, match='WSA10054'):
        connect()
    assert not backend.connected and not transport.socket_open and backend.faulted
    assert not backend.armed and backend.commissioning is None
    transport.status_error = None
    status = connect()
    assert status['serial'] == 12345 and backend.connected and not backend.faulted
    assert not backend.armed
    assert [c[0] for c in transport.calls].count('connect') == 2
    assert not any(c[0] in ('arm', 'submit', 'spindle', 'verify', 'prepare') for c in transport.calls)


def test_failed_open_cleans_partially_created_socket_without_hiding_original_error():
    transport = PowerCycleTransport()
    backend = PoKeysBackend(transport)
    transport.open_error = PoKeysError('handshake incomplete')
    transport.disconnect_error = PoKeysError('cleanup failure')
    with pytest.raises(PoKeysError, match='handshake incomplete'):
        backend.connect_discovered(DEVICE)
    assert not backend.connected and not transport.socket_open
    assert backend.last_disconnect_error == 'cleanup failure'
    transport.open_error = transport.disconnect_error = None
    assert backend.connect_discovered(DEVICE)['serial'] == 12345


def test_faulted_power_cycle_reconnect_is_one_deliberate_attempt_and_keeps_disabled():
    transport = PowerCycleTransport()
    backend = PoKeysBackend(transport)
    backend.connect_discovered(DEVICE)
    backend.verify_configuration(EXPECTED)
    backend.arm()
    old_generation = backend.session_generation
    transport.status_error = PoKeysError('send failed WSA10054')
    with pytest.raises(PoKeysError, match='WSA10054'):
        backend.status()
    assert backend.faulted and not backend.armed
    transport.status_error = None
    transport.disconnect_error = PoKeysError('Disconnect stop unconfirmed')
    start = len(transport.calls)
    status = backend.reconnect_discovered(DEVICE)
    assert status['previous_disconnect_error'] == 'Disconnect stop unconfirmed'
    assert backend.connected and not backend.faulted and not backend.armed
    assert backend.commissioning is None and backend.session_generation > old_generation
    assert [c[0] for c in transport.calls[start:]] == ['disconnect', 'connect', 'status']
    before = len(transport.calls)
    with pytest.raises(MotionStopped):
        backend.submit_frames([(1, 0, 0)], session_generation=old_generation)
    assert len(transport.calls) == before


def test_reconnect_cannot_replace_a_healthy_or_armed_connection():
    transport = PowerCycleTransport()
    backend = PoKeysBackend(transport)
    backend.connect_discovered(DEVICE)
    for armed in (False, True):
        if armed:
            backend.verify_configuration(EXPECTED)
            backend.arm()
        before = len(transport.calls)
        with pytest.raises(PoKeysError, match='requires a faulted'):
            backend.reconnect_discovered(DEVICE)
        assert len(transport.calls) == before


def test_new_session_drops_previous_packet_capacity_and_output_ownership():
    transport = PowerCycleTransport()
    backend = PoKeysBackend(transport)
    backend.connect_discovered(DEVICE)
    backend.verify_configuration(EXPECTED)
    backend.arm()
    assert backend._max_batch == 3 and backend._owns_outputs
    backend.disconnect()
    backend.connect_discovered(DEVICE)
    assert backend._max_batch == 0 and not backend._owns_outputs
    assert backend._spindle_command is None and backend._spindle_mapping is None
    assert not backend.held and not backend._probe_active


def test_stop_while_connection_is_opening_revokes_its_completion():
    transport = PowerCycleTransport()
    backend = PoKeysBackend(transport)
    entered = threading.Event()
    release = threading.Event()
    original = transport.connect_ethernet
    def blocked(ip, serial):
        original(ip, serial)
        entered.set()
        assert release.wait(2)
    transport.connect_ethernet = blocked
    errors = []
    def connect():
        try:
            backend.connect_discovered(DEVICE)
        except Exception as error:
            errors.append(error)
    worker = threading.Thread(target=connect)
    worker.start()
    assert entered.wait(1)
    # The same cancellation primitive used by a concurrent Stop, without a
    # timing-dependent second I/O worker. Pending cancellation must win.
    backend._invalidate_operations(stop_pending=True)
    release.set()
    worker.join(2)
    backend._end_stop()
    assert not worker.is_alive()
    assert len(errors) == 1 and isinstance(errors[0], MotionStopped)
    assert not backend.connected and not transport.socket_open
    assert not any(c[0] in ('arm', 'submit', 'spindle') for c in transport.calls)
    backend.connect_discovered(DEVICE)
    assert backend.connected and not backend.armed


def test_wrong_controller_serial_never_commits_connection():
    transport = PowerCycleTransport()
    backend = PoKeysBackend(transport)
    original = transport.status
    transport.status = lambda: {**original(), 'serial': 99999}
    with pytest.raises(PoKeysError, match='serial number'):
        backend.connect_discovered(DEVICE)
    assert not backend.connected and not transport.socket_open


@pytest.mark.parametrize('fail_initial_status', [False, True])
def test_compiled_mock_reconnect_clears_previous_native_session_without_new_output_writes(fail_initial_status):
    root = Path(__file__).resolve().parents[1]
    path = root / 'native/bin/ContourPoKeysMock.dll'
    if not path.exists():
        pytest.skip('Compiled SDK mock is unavailable')
    sdk = ctypes.CDLL(str(root / 'native/bin/PoKeysMock.dll'))
    sdk.pkm_reset()
    backend = PoKeysBackend(CtypesTransport(path))
    try:
        if fail_initial_status:
            sdk.pkm_fail_status(1)
            with pytest.raises(PoKeysError):
                backend.connect_discovered(DEVICE)
            assert not backend.connected
        else:
            backend.connect_discovered(DEVICE)
            config = backend.configuration()
            approved = Commissioning(12345, config['fingerprint'], physical_estop_verified=True,
                direction_and_scale_verified=True, fault_inputs_reviewed=True)
            backend.verify_configuration(approved)
            backend.arm()
            sdk.pkm_fail_status(1)
            with pytest.raises(PoKeysError):
                backend.status()
            assert backend.faulted and not backend.armed
        sdk.pkm_fail_status(0)
        status = backend.reconnect_discovered(DEVICE)
        assert status['connected'] and status['engine_state'] == 0
        assert not backend.armed and not backend.faulted and backend.commissioning is None
        diagnostics = backend.diagnostics()
        assert not diagnostics['held'] and not diagnostics['hold_pending']
        assert not diagnostics['continuation_valid'] and not diagnostics['motion_ack_uncertain']
        assert sdk.pkm_submits() == 0
        writes = sdk.pkm_writes()
        backend.disconnect()
        backend.connect_discovered(DEVICE)
        assert sdk.pkm_writes() == writes  # Fresh, unowned connection is read-only.
    finally:
        sdk.pkm_fail_status(0)
        backend.close()
