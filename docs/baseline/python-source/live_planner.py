"""Demand-paced grblHAL process. No controller access in this module."""
from dataclasses import dataclass
import math, queue, struct, subprocess, tempfile, threading, time
from pathlib import Path
from .model import resources
from .planner import RECORD, program_input

COMMAND=struct.Struct('<4sIII')
REPLY=struct.Struct('<4sIII3iIIIfQ')
HELD,DONE,HOLDING,PROGRAM_PAUSE=1,2,4,8


@dataclass(frozen=True)
class LiveBatch:
    frames: tuple
    flags: int
    position: tuple[int,int,int]
    line: int
    feed: int
    spindle: int
    rpm: float
    emitted_frames: int


class LivePlanner:
    def __init__(self,source,config,initial,offset,feed=100,restore='',*,prepared_code=None,on_failure=None):
        config.validate()
        if not 10<=feed<=200: raise ValueError('Feed override must be 10–200 percent')
        self.initial_counts=tuple(round(initial[i]*config.steps_per_mm[i]) for i in range(3))
        # Windows antivirus/indexing may briefly retain the closed input file.
        # A cleanup-only lock must not turn completed motion into a run fault.
        self._scratch=tempfile.TemporaryDirectory(prefix='contour-live-',ignore_cleanup_errors=True)
        path=Path(self._scratch.name)/'program.nc'
        path.write_text(prepared_code if prepared_code is not None else program_input(source,offset,restore,config.effective_tool_lengths(),
            work_offsets=config.get_work_offsets(),active_fixture=config.active_fixture)[0],encoding='ascii')
        command=[str(resources()/'bin/contour-engine.exe'),str(path),'-',
                 *map(str,config.steps_per_mm),*map(str,config.max_feed),*map(str,config.acceleration),
                 *map(str,self.initial_counts),str(feed)]
        self.process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
            creationflags=0x08000000,bufsize=0)
        self._replies=queue.Queue(); self._closed=False; self._done=False; self._lock=threading.Lock()
        self._on_failure=on_failure; self._aborted=False
        self.on_close_wait=None
        self._requests=queue.Queue(); self._position=self.initial_counts; self._frames=0
        self._reader=threading.Thread(target=self._read,name='grblHAL response',daemon=True); self._reader.start()

    def _exact(self,size):
        chunks=[]
        while size:
            value=self.process.stdout.read(size)
            if not value:
                error=self.process.stderr.read().decode(errors='replace').strip()
                raise RuntimeError(error or 'grblHAL stream ended before a complete response')
            chunks.append(value); size-=len(value)
        return b''.join(chunks)

    def _read(self):
        try:
            if self._exact(8)!=b'CTSTRM02': raise RuntimeError('Incompatible grblHAL streaming engine')
            while True:
                values=REPLY.unpack(self._exact(REPLY.size))
                magic,version,count,flags,*_=values
                if magic!=b'RSP2' or version!=1 or count>64 or flags&~15:
                    raise RuntimeError('Invalid grblHAL stream response')
                rows=tuple(RECORD.iter_unpack(self._exact(count*RECORD.size)))
                batch=LiveBatch(rows,flags,tuple(values[4:7]),values[7],values[8],values[9],values[10],values[11])
                quota=self._requests.get_nowait()
                if count>quota or not 10<=batch.feed<=200 or batch.spindle&~3 or not math.isfinite(batch.rpm) or not 0<=batch.rpm<=24000:
                    raise RuntimeError('Invalid grblHAL stream header or response quota')
                if any(row[4]&~3 or not math.isfinite(row[5]) or not 0<=row[5]<=24000 or
                       any(abs(value)>125 for value in row[:3]) for row in rows):
                    raise RuntimeError('Invalid spindle event in live plan')
                position=tuple(self._position[i]+sum(row[i] for row in rows) for i in range(3))
                if position!=batch.position or self._frames+count!=batch.emitted_frames:
                    raise RuntimeError('grblHAL frame/counter accounting differs from its output')
                self._position=position; self._frames=batch.emitted_frames
                self._replies.put(batch)
                if flags&DONE: return
        except Exception as exc:
            if not self._closed: self._replies.put(exc)

    def pull(self,*,action=0,feed=100,frames=28,timeout=2.,stop_event=None,on_wait=None,service_interval=.04):
        if action not in (0,1,2,3) or not 10<=feed<=200 or not 1<=frames<=64:
            raise ValueError('Invalid live planner request')
        with self._lock:
            if self._closed or self._done: raise RuntimeError('Planner session is closed or complete')
            try:
                self._requests.put(frames)
                self.process.stdin.write(COMMAND.pack(b'CMD2',frames,action,feed)); self.process.stdin.flush()
                deadline=time.monotonic()+timeout; next_service=time.monotonic()+service_interval
                while True:
                    if stop_event is not None and stop_event.is_set():
                        raise RuntimeError('Stopped while waiting for the planner')
                    remaining=deadline-time.monotonic()
                    if remaining<=0: raise queue.Empty
                    try: result=self._replies.get(timeout=min(.01,remaining)); break
                    except queue.Empty:
                        if on_wait is not None and time.monotonic()>=next_service:
                            on_wait(); next_service=time.monotonic()+service_interval
            except (BrokenPipeError,queue.Empty) as exc:
                self.abort(); raise RuntimeError('grblHAL did not return the requested motion batch') from exc
            except BaseException:
                self.abort(); raise
            if isinstance(result,Exception): self.abort(); raise result
            self._done=bool(result.flags&DONE)
            return result

    def close(self):
        if self._closed: return
        self._closed=True
        def service():
            if self.on_close_wait is not None and not self._aborted: self.on_close_wait()
        def wait_exit(seconds):
            deadline=time.monotonic()+seconds
            while self.process.poll() is None:
                service()
                remaining=deadline-time.monotonic()
                if remaining<=0: raise subprocess.TimeoutExpired(self.process.args,seconds)
                try: self.process.wait(timeout=min(.025,remaining))
                except subprocess.TimeoutExpired: pass
        try:
            if self.process.poll() is None:
                self.process.terminate()
                try: wait_exit(2)
                except subprocess.TimeoutExpired:
                    self.process.kill(); wait_exit(2)
            for pipe in (self.process.stdin,self.process.stdout,self.process.stderr):
                try: pipe.close()
                except Exception: pass
            deadline=time.monotonic()+1
            while self._reader.is_alive() and time.monotonic()<deadline:
                service(); self._reader.join(timeout=.025)
            self._scratch.cleanup()
        except BaseException:
            # Stop before any unserviced fallback cleanup, including failures
            # in the heartbeat callback. Do not leave an enabled stale session.
            if not self._aborted and self._on_failure is not None:
                self._aborted=True
                try: self._on_failure()
                except Exception: pass
            if self.process.poll() is None:
                self.process.kill()
                try: self.process.wait(timeout=2)
                except Exception: pass
            for pipe in (self.process.stdin,self.process.stdout,self.process.stderr):
                try: pipe.close()
                except Exception: pass
            self._reader.join(timeout=1); self._scratch.cleanup()
            raise

    def abort(self):
        if not self._aborted:
            self._aborted=True
            if self._on_failure is not None:
                try: self._on_failure()
                except Exception: pass
        self.close()

    def __enter__(self): return self
    def __exit__(self,*args): self.abort() if args[0] is not None else self.close()
