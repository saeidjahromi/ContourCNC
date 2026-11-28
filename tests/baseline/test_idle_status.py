import threading,time
from contourcnc.idle_status import IdleStatus
from contourcnc.pokeys import PoKeysBackend,PoKeysError
from test_pokeys import MockTransport


def wait_until(predicate):
    end=time.monotonic()+2
    while time.monotonic()<end:
        if predicate(): return
        time.sleep(.003)
    assert predicate()


def test_idle_status_inert_until_configured_then_pauses_and_closes():
    class Backend:
        reads=0
        def status(self,**kwargs):
            assert kwargs=={'session_generation':7}
            self.reads+=1; return {'positions':[0]*8}
    backend=Backend(); service=IdleStatus(.02)
    try:
        time.sleep(.03); assert backend.reads==0
        service.configure(backend,7); wait_until(lambda:backend.reads>=3)
        result=service.take_result(); assert result[:2]==(backend,7) and result[3] is None
        service.configure(); time.sleep(.03); count=backend.reads; time.sleep(.04)
        assert backend.reads==count
    finally: assert service.close()


def test_status_failure_latches_without_retry_until_new_session():
    class Backend:
        reads=0
        def status(self,**kwargs): self.reads+=1; raise RuntimeError('Offline')
    backend=Backend(); service=IdleStatus(.01)
    try:
        service.configure(backend,3); wait_until(lambda:backend.reads>0); time.sleep(.04)
        assert backend.reads==1 and service.take_result()[3]=='Offline'
        service.configure(backend,3); time.sleep(.04); assert backend.reads==1
        service.configure(backend,4); wait_until(lambda:backend.reads==2)
    finally: service.close()


def test_suspended_inflight_read_cannot_publish_stale_status():
    entered=threading.Event(); release=threading.Event()
    class Backend:
        def status(self,**kwargs): entered.set(); release.wait(1); return {'positions':[1]*8}
    service=IdleStatus(.01)
    try:
        service.configure(Backend(),1); assert entered.wait(1)
        service.configure(); release.set(); time.sleep(.03)
        assert service.take_result() is None
    finally: release.set(); service.close()


def test_obsolete_session_cancellation_is_not_published_or_retried():
    transport=MockTransport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    old_generation=backend.session_generation; backend.disarm(); transport.calls.clear()
    original=backend.status; attempts=[]
    def status(**kwargs):
        attempts.append(kwargs['session_generation']); return original(**kwargs)
    backend.status=status; service=IdleStatus(.01)
    try:
        service.configure(backend,old_generation); wait_until(lambda:bool(attempts)); time.sleep(.04)
        assert service.take_result() is None
        assert attempts==[old_generation] and transport.calls==[]
        assert not backend.faulted
        service.configure(backend,backend.session_generation)
        wait_until(lambda:len(transport.calls)>=2)
        result=service.take_result()
        assert result[1]==backend.session_generation and result[3] is None
    finally: service.close(); backend.close()


def test_pending_stop_cancellation_allows_same_session_after_stop():
    entered=threading.Event(); release=threading.Event(); attempted=threading.Event()
    class Transport(MockTransport):
        def disarm(self):
            entered.set(); release.wait(1); super().disarm()
    transport=Transport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    transport.calls.clear(); stopping=threading.Thread(target=backend.disarm); stopping.start()
    assert entered.wait(1)
    original=backend.status
    def status(**kwargs): attempted.set(); return original(**kwargs)
    backend.status=status; service=IdleStatus(.01)
    try:
        generation=backend.session_generation
        service.configure(backend,generation); assert attempted.wait(1); time.sleep(.03)
        assert service.take_result() is None and transport.calls==[]
        release.set(); stopping.join(1); assert not stopping.is_alive()
        # Cancellation must not permanently latch this unchanged current token.
        assert service.configure(backend,generation)
        wait_until(lambda:sum(call[0]=='status' for call in transport.calls)>=2)
        result=service.take_result()
        assert result[1]==generation and result[3] is None and not backend.faulted
        assert not backend.armed
    finally: release.set(); stopping.join(1); service.close(); backend.close()


def test_real_backend_transfer_error_stays_latched_without_retry():
    transport=MockTransport(); backend=PoKeysBackend(transport); backend.connect_usb(12345)
    calls=[]
    def fail(): calls.append(1); raise PoKeysError('Injected transfer acknowledgement failure')
    transport.status=fail; service=IdleStatus(.01); generation=backend.session_generation
    try:
        service.configure(backend,generation); wait_until(lambda:bool(calls)); time.sleep(.04)
        result=service.take_result()
        assert result[3]=='Injected transfer acknowledgement failure' and backend.faulted
        assert len(calls)==1
        service.configure(backend,generation); time.sleep(.04)
        assert len(calls)==1
    finally: service.close(); backend.close()
