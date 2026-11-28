"""Spawn-importable gates around explicit mock transport; never hardware."""
from motion_service_fixture import MockServiceBackend


_events = None


class PendingBackend(MockServiceBackend):
    def status(self, *, test_block_dispatch=False, **kwargs):
        if test_block_dispatch:
            _events['dispatch_entered'].set()
            if not _events['dispatch_release'].wait(5):
                raise RuntimeError('Test did not release normal dispatch')
        return super().status(**kwargs)

    def first_jog(self, *args, test_inspect_stop=False, stop_event=None, **kwargs):
        if test_inspect_stop:
            # Inspect the service-owned event without any controller command.
            return {'stopped_before_start': stop_event.is_set()}
        return super().first_jog(*args, stop_event=stop_event, **kwargs)


def pending_backend(events):
    global _events
    _events = events
    return PendingBackend()


class DeferredControlArgs:
    """Suspend the control classifier after it has observed no active job."""
    def __init__(self, ident, command):
        self.values = ident, command

    def __iter__(self):
        _events['classification_entered'].set()
        if not _events['classification_release'].wait(5):
            raise RuntimeError('Test did not release control classification')
        return iter(self.values)

    def __getitem__(self, index):
        return self.values[index]


class ActivationSpec(dict):
    def get(self, key, default=None):
        if key == 'jog':
            _events['activation_entered'].set()
        return super().get(key, default)
