"""Disconnect after a confirmed Stop, using only the compiled SDK mock."""
import time
import pytest
from contourcnc.pokeys import PoKeysError
from test_execution import hardware_fixture


def stopped_mock():
    backend,sdk=hardware_fixture()  # Explicit ContourPoKeysMock.dll transport.
    sdk.pkm_buffered_mode(128)
    backend.disarm()
    evidence=backend.diagnostics()
    assert evidence['stop_confirmed'] and evidence['accepted_slots']==0
    assert not evidence['faulted'] and not backend.armed and sdk.pkm_submits()==0
    return backend,sdk


def test_mock_idle_watchdog_expiry_alone_does_not_reproduce_disconnect_failure():
    backend,sdk=stopped_mock()
    try:
        time.sleep(.34)  # Deliberately cease every mock request past its 300 ms watchdog.
        assert backend.status()['engine_state']==101
        backend.disconnect()
        assert not backend.connected and backend.diagnostics()['stop_confirmed']
        assert sdk.pkm_submits()==0 and sdk.pkm_pwm_value(5)==0 and sdk.pkm_oc()&4==0
    finally: backend.close()


def test_later_unconfirmed_disconnect_does_not_reuse_prior_stop_success():
    backend,sdk=stopped_mock()
    try:
        sdk.pkm_refuse_stop(1)
        with pytest.raises(PoKeysError,match='Disconnect stop unconfirmed'):
            backend.disconnect()
        assert not backend.connected and not backend.diagnostics()['stop_confirmed']
        assert sdk.pkm_submits()==0
    finally: backend.close()
