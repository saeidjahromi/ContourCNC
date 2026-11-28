"""Spawn-importable explicit native mock factory. No production transport."""
from pathlib import Path
import ctypes
import time

from contourcnc.pokeys import CtypesTransport,PoKeysBackend

ROOT=Path(__file__).resolve().parents[1]


class MockServiceBackend(PoKeysBackend):
    def __init__(self,fail_after_accept=False,refuse_stop=False):
        self.mock=ctypes.CDLL(str(ROOT/'native/bin/PoKeysMock.dll'))
        self.mock.pkm_reset()
        self.fail_after_accept=fail_after_accept;self.refuse_stop=refuse_stop
        super().__init__(CtypesTransport(ROOT/'native/bin/ContourPoKeysMock.dll'))

    def connect_ethernet(self,ip,serial):
        super().connect_ethernet(ip,serial)
        self.mock.pkm_axes(8);self.mock.pkm_prepare_fixture()
        self.mock.pkm_buffered_mode(128)
        self.mock.pkm_fail_after_accept(int(self.fail_after_accept))
        value=self.status();value['session_generation']=self.session_generation
        return value

    def configuration(self,*,test_delay=0):
        if test_delay:time.sleep(test_delay)
        return super().configuration()

    def status(self,*,test_delay=0,**kwargs):
        if test_delay:time.sleep(test_delay)
        return super().status(**kwargs)

    def disarm(self):
        if self.refuse_stop:self.mock.pkm_refuse_stop(1)
        return super().disarm()


def mock_backend(**kwargs):return MockServiceBackend(**kwargs)
