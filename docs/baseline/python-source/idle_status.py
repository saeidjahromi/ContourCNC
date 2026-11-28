"""Idle status service independent of the GUI event loop; never reconnects."""
import threading
from .pokeys import MotionStopped


class IdleStatus:
    def __init__(self,interval=.1):
        self.interval=interval; self._lock=threading.Lock(); self._wake=threading.Event()
        self._closed=False; self._target=None; self._epoch=0; self._result=None; self._failed=None
        self._thread=threading.Thread(target=self._run,name='PoKeys idle status',daemon=True)
        self._thread.start()

    def configure(self,backend=None,generation=None):
        target=None if backend is None else (backend,generation)
        with self._lock:
            if self._closed or target==self._target or (self._failed is not None and target==self._failed): return False
            self._target=target; self._epoch+=1; self._failed=None
            # Results carry their own session identity. Keep a pending error
            # until the GUI observes it; a new target cannot make it current.
        self._wake.set(); return True

    def take_result(self):
        with self._lock:
            result=self._result; self._result=None; return result

    def _run(self):
        while True:
            self._wake.clear()
            with self._lock:
                if self._closed: return
                target=self._target; epoch=self._epoch
            if target is None:
                self._wake.wait(); continue
            backend,generation=target; status=None; error=None; cancelled=False
            try:
                status=backend.status() if generation is None else backend.status(session_generation=generation)
            except MotionStopped:
                # Stop/session cancellation is local control flow, not a failed
                # controller transfer. Retire this target without publishing a
                # fault or latching it; the owner can configure current idle
                # polling again after Stop/disconnect has completed.
                cancelled=True
            except Exception as exc: error=str(exc)
            with self._lock:
                if not self._closed and error is not None:
                    # Configuration may have retired polling after the backend
                    # faulted while this read was in flight. Keep its original
                    # error with its session identity for the GUI to assess.
                    if self._result is None or self._result[3] is None:
                        self._result=(backend,generation,None,error)
                if epoch==self._epoch and not self._closed:
                    if cancelled:
                        self._target=None
                    else:
                        if self._result is None or self._result[3] is None:
                            self._result=(backend,generation,status,error)
                        if error is not None:
                            self._failed=target; self._target=None
            self._wake.wait(self.interval)

    def close(self):
        with self._lock: self._closed=True; self._epoch+=1; self._target=None
        self._wake.set(); self._thread.join(timeout=1)
        return not self._thread.is_alive()
