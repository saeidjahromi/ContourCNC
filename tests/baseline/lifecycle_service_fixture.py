"""Spawn-importable fault fixtures; the transport is always the explicit mock."""
import time

from contourcnc.pokeys import PoKeysError
from motion_service_fixture import MockServiceBackend


class LifecycleBackend(MockServiceBackend):
    def __init__(self,reads=None):
        self.reads=reads;self.idle_failure_at=None
        super().__init__()

    def status(self,**kwargs):
        if self.reads is not None:self.reads.value+=1
        if self.idle_failure_at is not None and time.monotonic()>=self.idle_failure_at:
            self.idle_failure_at=None;self._trip()
            raise PoKeysError('Injected idle status timeout: original diagnostic',-1002)
        return super().status(**kwargs)

    def configuration(self,*,schedule_idle_failure=False,**kwargs):
        result=super().configuration(**kwargs)
        if schedule_idle_failure:self.idle_failure_at=time.monotonic()+.12
        return result


def lifecycle_backend(**kwargs):return LifecycleBackend(**kwargs)
