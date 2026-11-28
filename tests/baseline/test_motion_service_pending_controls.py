"""Real spawned service dispatch races, using only explicit native mock DLLs."""
from functools import partial
import multiprocessing as mp
import threading

import pytest

from contourcnc.model import MachineConfig
from contourcnc.motion_service import MotionServiceBackend
from contourcnc.planner import plan
from motion_service_pending_fixture import pending_backend, DeferredControlArgs, ActivationSpec
from test_motion_service import commission, await_condition


@pytest.fixture
def gated_service():
    context = mp.get_context('spawn')
    events = {name: context.Event() for name in (
        'dispatch_entered', 'dispatch_release', 'classification_entered',
        'classification_release', 'activation_entered')}
    backend = MotionServiceBackend(_backend_factory=partial(pending_backend, events))
    try:
        yield backend, events
    finally:
        events['dispatch_release'].set()
        events['classification_release'].set()
        backend.close()


def latest_update(service, ident):
    with service._lock:
        return service._progress.get(ident)


def enqueue_operation(service, spec, ident=None):
    ident = next(service._ids) if ident is None else ident
    pending = dict(event=threading.Event(), packet=None)
    with service._lock:
        service._pending[ident] = pending
    def send():
        with service._send_lock:
            service._rpc.send((ident, '__operation__', (spec,), {}))
    # A whole-plan payload can exceed the pipe capacity while the reader is
    # deliberately gated. Keep the independent priority channel available.
    sender = threading.Thread(target=send, daemon=True)
    sender.start()
    return ident, pending, sender


@pytest.mark.parametrize('commands,expected', [
    ([{'action': 1, 'feed': 100}, {'action': 0, 'feed': 150}], 'Paused'),
    ([{'action': 1}, {'action': 2}, {'action': 0, 'feed': 150}], 'Complete'),
    ([{'stop': True}, {'action': 1}, {'stop': False, 'action': 0, 'feed': 150}], 'Stopped'),
    ([{'release': True}, {'release': False, 'keep_alive': True}], 'Released'),
], ids=['pause_then_feed', 'pause_resume_then_feed', 'sticky_stop', 'sticky_jog_release'])
def test_controls_queued_before_dispatch_are_preserved(gated_service, tmp_path, monkeypatch, commands, expected):
    service, events = gated_service
    monkeypatch.setattr('contourcnc.planner.data_directory', lambda: tmp_path)
    cfg = MachineConfig()
    job = plan('G1X5F300\nM30\n', cfg, [0, 0, 0], [0, 0, 0])
    commission(service)
    gate_id, gate = service._request('status', kwargs={'test_block_dispatch': True})
    assert events['dispatch_entered'].wait(3)
    spec = dict(kind='job', job=job, config=cfg, reference=[0, 0, 0],
                jog=expected == 'Released', feed=100, session_generation=service.session_generation)
    ident, pending, sender = enqueue_operation(service, spec)
    for command in commands:
        service._send_control(ident, command)
    # A reply on the same priority channel proves all preceding commands have
    # been classified before normal dispatch can activate this operation.
    assert service.stop_receipt(-1) is None
    assert not pending['event'].is_set()
    events['dispatch_release'].set()
    sender.join(3)
    assert not sender.is_alive()
    assert gate['event'].wait(3)
    service._finish(gate_id, gate)

    if expected == 'Paused':
        await_condition(lambda: pending['event'].is_set() or
                        getattr(latest_update(service, ident), 'phase', None) == 'Paused')
        update = latest_update(service, ident)
        assert update.phase == 'Paused'
        assert update.position == (0., 0., 0.) and update.feed_percent == 150
        assert service.status()['positions'][0] == 0
        service._send_control(ident, {'stop': True})

    assert pending['event'].wait(5)
    if expected in ('Paused', 'Stopped'):
        with pytest.raises(Exception, match='Stopped|cancelled|Enable the reviewed'):
            service._finish(ident, pending)
    else:
        service._finish(ident, pending)
        assert pending['packet']['phase'] == 'Complete'
    positions = service.diagnostics()['last_positions']
    assert positions[0] == (1000 if expected == 'Complete' else 0)
    if expected in ('Stopped', 'Released'):
        assert service.diagnostics()['accepted_slots'] == 0


def test_pending_classification_cannot_race_operation_activation(gated_service):
    service, events = gated_service
    # No connection/arming is needed. The mock adapter only observes the event.
    ident = next(service._ids)
    with service._control_lock:
        service._control.send((None, '__control__', DeferredControlArgs(ident, {'stop': True}), {}))
    assert events['classification_entered'].wait(3)
    spec = ActivationSpec(kind='first_jog', args=(), kwargs={'test_inspect_stop': True})
    _, pending, sender = enqueue_operation(service, spec, ident)
    # While classification owns the shared lock, activation cannot pop a stale
    # empty queue. On the old code this event fires and the Stop is lost.
    activated_while_classifying = events['activation_entered'].wait(.3)
    events['classification_release'].set()
    sender.join(3)
    assert pending['event'].wait(3)
    result = service._finish(ident, pending)
    assert not activated_while_classifying
    assert result == {'stopped_before_start': True}
