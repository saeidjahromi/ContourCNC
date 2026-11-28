"""Persistent motion process: Qt and its GIL never own the physical feeder.

Only the child constructs PoKeysBackend. Jobs, reviewed configuration and small
control messages cross the boundary; pulse packets and native pointers do not.
Progress has its own coalescing publisher, independent of Stop and RPC replies.
"""
from __future__ import annotations

import atexit
import copy
import itertools
import multiprocessing as mp
import os
import threading
import time
from pathlib import Path

from .execution import JogControl, RunControl
from .pokeys import MotionStopped, PoKeysError
from .runner import Stopped


class MotionServiceError(RuntimeError):
    pass


_METHODS = frozenset(('discover','connect_ethernet','connect_usb','connect_discovered',
    'reconnect_discovered','configuration','verify_configuration','prepare_configuration',
    'arm','status','probe_input','spindle','spindle_stop_remaining','disconnect'))


def _error(error):
    return dict(message=str(error),kind=type(error).__name__,code=getattr(error,'code',None))


def _raise_remote(value):
    if not value:return
    cls=MotionStopped if value['kind']=='MotionStopped' else PoKeysError if value.get('code') is not None else MotionServiceError
    if issubclass(cls,PoKeysError):raise cls(value['message'],value['code'])
    raise cls(value['message'])


def _service_main(rpc,control_pipe,progress_pipe,heartbeat,dll_path,parent_lease,diagnostic_directory,backend_factory):
    # No Qt import or GUI object is allowed in this process.
    from .pokeys import CtypesTransport,PoKeysBackend
    from .execution import run_live
    from .recovery import RecoveryJournal
    backend=None;closing=threading.Event();state_lock=threading.RLock()
    shutdown_owner=threading.Lock();shutdown_finished=threading.Event();shutdown_code=[2]
    rpc_send=threading.Lock();control_send=threading.Lock()
    active=[None];latest=[None];progress_ready=threading.Event()
    early_controls={};completed={};stop_receipts={};last_fault=[None];service_failed=threading.Event()
    parent=mp.parent_process()

    def snapshot():
        if backend is None:return dict(stamp=time.perf_counter_ns(),connected=False,armed=False,faulted=True,session_generation=0)
        with backend._lock:
            try:diagnostics=backend.diagnostics()
            except Exception:diagnostics=dict(available=False,connected=backend.connected,armed=backend.armed)
            return dict(stamp=time.perf_counter_ns(),connected=backend.connected,armed=backend.armed,
                faulted=backend.faulted,held=backend.held,commissioning=backend.commissioning,
                session_generation=backend.session_generation,last_disconnect_error=backend.last_disconnect_error,
                diagnostics=diagnostics,last_fault=last_fault[0])

    def remember_fault(error,origin):
        # Cancellation is normal control flow. Preserve the first actual fault
        # even when subsequent status/Stop calls produce less useful errors.
        if isinstance(error,MotionStopped) or not (backend.faulted or service_failed.is_set()):return
        with state_lock:
            if last_fault[0] is None:
                last_fault[0]=dict(id=time.perf_counter_ns(),generation=backend.session_generation,
                    message=str(error),origin=origin,diagnostics=backend.diagnostics())

    def remember_stop(generation):
        with backend._lock:
            diagnostics=backend.diagnostics()
            if (backend.connected and not backend.armed and not backend.faulted and
                    diagnostics.get('available') and diagnostics.get('stop_confirmed') and
                    not any(diagnostics.get(k) for k in ('faulted','backend_faulted','fault_code','motion_ack_uncertain'))):
                stop_receipts[generation]=dict(source_generation=generation,
                    session_generation=backend.session_generation,diagnostics=diagnostics)
                if len(stop_receipts)>16:stop_receipts.pop(next(iter(stop_receipts)))

    def stop_receipt(generation):
        # The runner can be finishing its own guarded STOP when the priority
        # request arrives. Wait for that exact operation, without holding the
        # state/native lock or issuing another controller command.
        with state_lock:operation=active[0]
        if operation is not None and operation['generation']==generation and operation['control'].stop.is_set():
            thread=operation.get('thread')
            if thread is not None and thread is not threading.current_thread():thread.join(2.5)
        with state_lock:
            receipt=stop_receipts.get(generation)
            if (receipt is not None and backend.connected and not backend.armed and not backend.faulted
                    and receipt['session_generation']==backend.session_generation):return receipt
        return None

    def reply(pipe,lock,ident,result=None,error=None,**extra):
        packet=dict(id=ident,result=result,error=_error(error) if error else None,state=snapshot(),**extra)
        with lock:pipe.send(packet)

    def stop_owned(generation=None):
        operation=active[0]
        if generation is not None and backend.session_generation!=generation:return False
        original=backend.session_generation
        if operation is not None:operation['control'].stop.set()
        try:
            if generation is None:
                backend.disarm();result=True
            else:result=backend.disarm_if_current(generation)
            if result:
                with state_lock:
                    remember_stop(original)
                    if operation is active[0] and operation is not None:remember_stop(operation['generation'])
            return result
        except Exception as error:
            remember_fault(error,'stop');raise

    def shutdown(reason=None):
        if not shutdown_owner.acquire(blocking=False):
            shutdown_finished.wait(8.)
            os._exit(shutdown_code[0])
        shutdown_code[0]=2 if reason else 0
        closing.set()
        try:
            if backend is not None and backend.connected:stop_owned()
        except Exception:pass
        operation=active[0]
        thread=operation.get('thread') if operation is not None else None
        if thread is not None and thread is not threading.current_thread():thread.join(2.5)
        if reason:
            state=snapshot()
            if diagnostic_directory:
                try:
                    import json
                    path=Path(diagnostic_directory);path.mkdir(parents=True,exist_ok=True)
                    (path/f'service-loss-{os.getpid()}-{time.time_ns()}.json').write_text(
                        json.dumps(dict(error=reason,state=state),indent=2),encoding='utf-8')
                except Exception:pass
            # Reporting must not delay controller shutdown if the parent died
            # with an unread full pipe. A daemon owns this best-effort notice.
            def notify():
                try:reply(control_pipe,control_send,None,error=MotionServiceError(reason),service_lost=True)
                except Exception:pass
            threading.Thread(target=notify,daemon=True).start()
        try:
            if backend is not None:backend.close()
        except Exception:pass
        # Daemon publishers may be blocked on a vanished parent. Never wait for
        # them, and never leave a worker alive feeding after its owner is lost.
        shutdown_finished.set()
        os._exit(shutdown_code[0])

    def monitor():
        previous=heartbeat.value;last=time.perf_counter();idle_read=0.
        while not closing.wait(.025):
            if parent is not None and not parent.is_alive():
                shutdown('Motion service parent process exited; STOP requested');return
            value=heartbeat.value
            if value!=previous:previous=value;last=time.perf_counter()
            elif time.perf_counter()-last>parent_lease:
                shutdown('Motion service parent heartbeat expired; STOP requested');return
            # A connected, disabled controller also needs continuity monitoring
            # while Qt plans/draws. Neither mode depends on a GUI poll thread.
            # Active operations service themselves and are never polled here.
            now=time.perf_counter()
            published=False
            with state_lock:
                if backend.connected and not backend.faulted and active[0] is None and now-idle_read>=.04:
                    try:backend.status()
                    except Exception as error:remember_fault(error,'idle status')
                    idle_read=now
                    latest[0]=dict(id=None,update=None,state=snapshot());published=True
            if published:progress_ready.set()

    def publish():
        while not closing.is_set():
            progress_ready.wait(.04);progress_ready.clear()
            with state_lock:packet=latest[0];latest[0]=None
            if packet is not None:
                try:progress_pipe.send(packet)
                except (EOFError,OSError):return
            closing.wait(.02)

    def start_operation(ident,spec):
        with state_lock:
            if active[0] is not None:raise MotionServiceError('Another motion operation is still active')
            if service_failed.is_set():raise MotionServiceError('Motion service failed; a fresh explicit connection is required')
            control=JogControl() if spec.get('jog') else RunControl(spec.get('feed',100))
            operation=dict(id=ident,control=control,update=None,generation=backend.session_generation)
            early=early_controls.pop(ident,{})
            if early.get('stop'):control.stop.set()
            if isinstance(control,JogControl) and early.get('release'):control.release()
            if early.get('action')==1:control.pause()
            if 'feed' in early:control.override(early['feed'])
            active[0]=operation
        def update(value):
            operation['update']=value
            with state_lock:latest[0]=dict(id=ident,update=value,state=snapshot())
            progress_ready.set()
        def run():
            journal=None;failure=None;result=None
            try:
                kind=spec['kind']
                if kind=='job':
                    generation=spec.get('session_generation')
                    if generation is None:generation=backend.session_generation
                    if spec.get('recovery_directory'):
                        journal=RecoveryJournal(spec['recovery_directory'],spec['job'],spec['config'],False,spec['reference'],
                            service=lambda:backend.status(session_generation=generation),stop_event=control.stop,
                            spindle_inhibited=spec.get('spindle_inhibited',False),source_name=spec.get('source_name',''))
                    def report(value):
                        if journal:journal.record(value)
                        update(value)
                    result=run_live(spec['job'],spec['config'],spec['reference'],control,report,backend=backend,
                        session_generation=generation,spindle_inhibited=spec.get('spindle_inhibited',False))
                elif kind in ('first_jog','probe_z','stream_frames'):
                    kwargs=dict(spec['kwargs']);kwargs['stop_event']=control.stop
                    if kind=='stream_frames':kwargs['on_progress']=lambda done,total:update((done,total))
                    result=getattr(backend,kind)(*spec['args'],**kwargs)
                else:raise MotionServiceError('Unsupported service motion operation')
            except BaseException as exc:
                failure=exc
                if backend.connected and backend.armed:
                    try:backend.disarm_if_current(spec.get('session_generation',backend.session_generation))
                    except Exception:pass
                remember_fault(exc,'motion operation')
            finally:
                if journal:
                    try:
                        journal.close(str(failure) if failure else '')
                        if not failure:journal.check()
                    except Exception as exc:failure=failure or exc
                with state_lock:
                    if active[0] is operation and isinstance(failure,(MotionStopped,Stopped)):remember_stop(operation['generation'])
                    if active[0] is operation:active[0]=None
                    completed[ident]=operation['generation']
                    if len(completed)>16:completed.pop(next(iter(completed)))
                try:reply(rpc,rpc_send,ident,result,failure,final_update=operation['update'],
                    phase=control.phase,motion_diagnostics=control.motion_diagnostics)
                except (EOFError,OSError):pass
        operation['thread']=threading.Thread(target=run,name='Isolated motion operation',daemon=True)
        operation['thread'].start()

    def controls():
        while not closing.is_set():
            try:message=control_pipe.recv()
            except (EOFError,OSError):shutdown('Motion service control channel closed');return
            ident,method,args,kwargs=message
            try:
                if method=='__control__':
                    # Classification and early queueing must be atomic with
                    # start_operation's queue pop and active assignment.
                    with state_lock:
                        operation=active[0]
                        if operation is None or operation['id']!=args[0]:
                            run_id,command=args
                            if run_id in completed:
                                if command.get('stop') and active[0] is None:stop_owned(completed[run_id])
                            else:
                                old=early_controls.setdefault(run_id,{})
                                # Feed-only updates cannot cancel a queued
                                # Pause/Resume. Stop and release remain sticky.
                                action=command.get('action',0) or old.get('action',0)
                                stop=old.get('stop',False) or command.get('stop',False)
                                release=old.get('release',False) or command.get('release',False)
                                old.update(command);old.update(action=action,stop=stop,release=release)
                                if len(early_controls)>16:early_controls.pop(next(iter(early_controls)))
                            operation=None
                    if operation is not None:
                        control=operation['control'];command=args[1]
                        if command.get('stop'):stop_owned(operation['generation'])
                        elif not control.stop.is_set():
                            if isinstance(control,JogControl):
                                if command.get('release'):control.release()
                                elif command.get('keep_alive'):control.keep_alive()
                            else:
                                action=command.get('action',0)
                                if action==1:control.pause()
                                elif action==2:control.resume()
                                if 'feed' in command:control.override(command['feed'])
                    if args[1].get('stop'):
                        with state_lock:latest[0]=dict(id=None,update=None,state=snapshot())
                        progress_ready.set()
                    continue
                if method=='__fail_stop__':
                    service_failed.set()
                    if backend.connected:stop_owned()
                    continue
                if method=='disarm':result=stop_owned()
                elif method=='disarm_if_current':result=stop_owned(args[0])
                elif method=='stop_receipt':result=stop_receipt(args[0])
                elif method=='close':
                    if backend.connected:stop_owned()
                    backend.close();reply(control_pipe,control_send,ident)
                    shutdown();return
                else:raise MotionServiceError('Unsupported priority motion command')
                reply(control_pipe,control_send,ident,result)
            except Exception as exc:
                remember_fault(exc,method)
                if ident is not None:
                    try:reply(control_pipe,control_send,ident,error=exc)
                    except (EOFError,OSError):return

    try:
        backend=backend_factory() if backend_factory is not None else PoKeysBackend(CtypesTransport(dll_path))
        threading.Thread(target=controls,name='Motion priority control',daemon=True).start()
        threading.Thread(target=monitor,name='Motion parent monitor',daemon=True).start()
        threading.Thread(target=publish,name='Motion progress publisher',daemon=True).start()
        while not closing.is_set():
            ident,method,args,kwargs=rpc.recv()
            try:
                if method=='__hello__':result=os.getpid()
                elif service_failed.is_set():raise MotionServiceError('Motion service failed; no further commands are accepted')
                elif method=='__operation__':start_operation(ident,args[0]);continue
                elif method not in _METHODS:raise MotionServiceError('Unsupported motion service method: '+method)
                elif active[0] is not None and method not in ('status','spindle_stop_remaining'):
                    raise MotionServiceError('Finish or Stop the active motion operation before changing controller state')
                else:
                    result=getattr(backend,method)(*args,**kwargs)
                    if method in ('connect_ethernet','connect_usb','connect_discovered','reconnect_discovered'):
                        with state_lock:
                            if not backend.faulted:last_fault[0]=None
                            stop_receipts.clear()
                reply(rpc,rpc_send,ident,result)
            except Exception as exc:
                remember_fault(exc,method);reply(rpc,rpc_send,ident,error=exc)
    except (EOFError,OSError) as exc:
        shutdown('Motion service initialization failed: '+str(exc) if backend is None else 'Motion service request channel closed: '+str(exc))
    except BaseException as exc:
        try:reply(rpc,rpc_send,None,error=exc,service_lost=True)
        except Exception:pass
        shutdown(str(exc))
    finally:
        # A daemon may own shutdown after parent/pipe loss. Returning from this
        # main thread would kill it before STOP/diagnostic/close completed.
        if closing.is_set():
            shutdown_finished.wait(8.)
            os._exit(shutdown_code[0])


class MotionServiceBackend:
    """PoKeys facade; all hardware state and complete execution stay in child."""
    isolated_motion_service=True

    def __init__(self,dll_path=None,*,parent_lease=3.,diagnostic_directory=None,_backend_factory=None):
        if parent_lease<1.:raise ValueError('Parent lease must tolerate at least 500 ms of GUI scheduling delay')
        ctx=mp.get_context('spawn');self._closed=False;self._closing=False
        self._lock=threading.RLock();self._send_lock=threading.Lock();self._control_lock=threading.Lock()
        self._pending={};self._progress={};self._ids=itertools.count(1);self._lost=None;self._seen_fault=None
        self._state=dict(stamp=0,connected=False,armed=False,faulted=False,held=False,
            commissioning=None,session_generation=0,last_disconnect_error='',diagnostics={'available':False},last_fault=None)
        self._heartbeat_stop=threading.Event();self._heartbeat=ctx.RawValue('I',0)
        self._rpc,child_rpc=ctx.Pipe();self._control,child_control=ctx.Pipe()
        self._progress_pipe,child_progress=ctx.Pipe(duplex=False)
        self._process=ctx.Process(target=_service_main,args=(child_rpc,child_control,child_progress,self._heartbeat,
            str(dll_path) if dll_path is not None else None,float(parent_lease),
            str(diagnostic_directory) if diagnostic_directory is not None else None,_backend_factory),name='ContourCNC motion service')
        self._process.start();child_rpc.close();child_control.close();child_progress.close()
        for pipe in (self._rpc,self._control):
            threading.Thread(target=self._receive,args=(pipe,),daemon=True).start()
        threading.Thread(target=self._receive_progress,daemon=True).start()
        threading.Thread(target=self._heartbeat_loop,daemon=True).start()
        try:self._call('__hello__',timeout=10.)
        except Exception:
            try:self.close()
            except Exception:pass
            raise
        atexit.register(self.close)

    def _heartbeat_loop(self):
        while not self._heartbeat_stop.is_set():
            self._heartbeat.value=(self._heartbeat.value+1)&0xffffffff
            self._heartbeat_stop.wait(.05)

    def _state_update(self,state):
        if self._lost or self._closed:return
        if state and state.get('stamp',0)>=self._state.get('stamp',0):self._state=state

    def _broken(self,reason):
        with self._lock:
            if self._closing:return
            self._lost=self._lost or str(reason)
            if self._state.get('last_fault') is None:
                self._state['last_fault']=dict(id=time.perf_counter_ns(),generation=self._state['session_generation'],
                    message=self._lost,origin='motion service',diagnostics=copy.deepcopy(self._state.get('diagnostics',{})))
            self._state.update(connected=False,armed=False,faulted=True,commissioning=None)
            for waiter in self._pending.values():
                waiter['packet']=dict(error=dict(message=self._lost,kind='MotionServiceError'))
                waiter['event'].set()

    def _receive(self,pipe):
        try:
            while not self._closed:
                packet=pipe.recv()
                with self._lock:
                    self._state_update(packet.get('state'))
                    if packet.get('service_lost'):
                        self._broken(packet['error']['message']);return
                    waiter=self._pending.get(packet['id'])
                    if waiter is not None:waiter['packet']=packet;waiter['event'].set()
        except (EOFError,OSError):self._broken('Motion service connection closed; no motion can be replayed')

    def _receive_progress(self):
        try:
            while not self._closed:
                packet=self._progress_pipe.recv()
                with self._lock:
                    self._state_update(packet.get('state'))
                    if packet['id'] in self._pending:self._progress[packet['id']]=packet['update']
        except (EOFError,OSError):pass

    def _request(self,method,args=(),kwargs=None,*,priority=False):
        with self._lock:
            if self._closed or (self._lost and not self._closing):raise MotionServiceError(self._lost or 'Motion service is closed')
            ident=next(self._ids);waiter=dict(event=threading.Event(),packet=None);self._pending[ident]=waiter
        pipe,lock=(self._control,self._control_lock) if priority else (self._rpc,self._send_lock)
        try:
            with lock:pipe.send((ident,method,args,kwargs or {}))
        except (EOFError,OSError) as exc:self._broken(str(exc));raise MotionServiceError(str(exc)) from exc
        return ident,waiter

    def _finish(self,ident,waiter):
        with self._lock:self._pending.pop(ident,None);self._progress.pop(ident,None)
        packet=waiter['packet'];_raise_remote(packet.get('error'))
        return packet.get('result')

    def _call(self,method,*args,timeout=10.,priority=False,**kwargs):
        ident,waiter=self._request(method,args,kwargs,priority=priority)
        if not waiter['event'].wait(timeout):
            message='Motion service did not acknowledge '+method+'; no command was retried'
            self._broken(message);self._heartbeat_stop.set()
            try:
                with self._control_lock:self._control.send((None,'__fail_stop__',(),{}))
            except (EOFError,OSError):pass
            with self._lock:self._pending.pop(ident,None)
            raise MotionServiceError(message)
        return self._finish(ident,waiter)

    def _send_control(self,ident,command):
        try:
            with self._control_lock:self._control.send((None,'__control__',(ident,command),{}))
        except (EOFError,OSError) as exc:self._broken(str(exc))

    def _operation(self,spec,control,update=None):
        ident,waiter=self._request('__operation__',(spec,))
        last_feed=None;last_jog=0.;stop_sent=False
        try:
            while not waiter['event'].is_set():
                if control.stop.is_set() and not stop_sent:
                    self._send_control(ident,{'stop':True});stop_sent=True
                if not stop_sent:
                    if isinstance(control,JogControl):
                        now=time.perf_counter()
                        if now-last_jog>=.04:
                            self._send_control(ident,{'release':True} if control.released else {'keep_alive':True});last_jog=now
                    else:
                        action,feed=control.command()
                        if action or feed!=last_feed:
                            self._send_control(ident,dict(action=action,feed=feed));last_feed=feed
                with self._lock:value=self._progress.pop(ident,None)
                if value is not None:
                    if hasattr(value,'phase'):control.set_phase(value.phase)
                    if update:update(value)
                waiter['event'].wait(.01)
            packet=waiter['packet']
            control.motion_diagnostics=packet.get('motion_diagnostics',{})
            if packet.get('phase'):control.set_phase(packet['phase'])
            value=packet.get('final_update')
            if value is not None and update:update(value)
            return self._finish(ident,waiter)
        except BaseException:
            self._send_control(ident,{'stop':True})
            control.set_phase('Stopped' if control.stop.is_set() else 'Fault')
            with self._lock:self._pending.pop(ident,None);self._progress.pop(ident,None)
            raise

    def run_job(self,job,config,reference,control,update,*,session_generation=None,spindle_inhibited=False,
                recovery_directory=None,source_name='',speed=1.):
        spec=dict(kind='job',job=job,config=config,reference=reference,jog=isinstance(control,JogControl),
            feed=control.feed,session_generation=self.session_generation if session_generation is None else session_generation,
            spindle_inhibited=spindle_inhibited,recovery_directory=recovery_directory,source_name=source_name)
        return self._operation(spec,control,update)

    def first_jog(self,*args,stop_event=None,**kwargs):
        return self._operation(dict(kind='first_jog',args=args,kwargs=kwargs),RunControl(stop_event=stop_event))

    def probe_z(self,*args,stop_event=None,**kwargs):
        return self._operation(dict(kind='probe_z',args=args,kwargs=kwargs),RunControl(stop_event=stop_event))

    def stream_frames(self,*args,stop_event=None,on_progress=None,**kwargs):
        return self._operation(dict(kind='stream_frames',args=args,kwargs=kwargs),RunControl(stop_event=stop_event),
            (lambda value:on_progress(*value)) if on_progress else None)

    def submit_frames(self,*args,**kwargs):
        raise MotionServiceError('Per-packet RPC is prohibited; submit the complete checked job with run_job')

    def disarm(self):return self._call('disarm',priority=True)
    stop=disarm
    def disarm_if_current(self,session_generation):return self._call('disarm_if_current',session_generation,priority=True)
    def stop_receipt(self,session_generation):return self._call('stop_receipt',session_generation,priority=True)

    def take_fault(self):
        """Consume retained fault evidence once; this performs no controller I/O."""
        with self._lock:
            event=self._state.get('last_fault')
            if event is None or event['id']==self._seen_fault:return None
            self._seen_fault=event['id'];return copy.deepcopy(event)

    @property
    def last_error(self):
        with self._lock:return self._lost or (self._state.get('last_fault') or {}).get('message','')

    def diagnostics(self):
        with self._lock:
            result=copy.deepcopy(self._state.get('diagnostics',{'available':False}))
            if self._lost:result.update(faulted=True,backend_faulted=True,continuation_valid=False,reference_invalidated=True)
            return result

    @property
    def service_pid(self):return self._process.pid
    @property
    def service_alive(self):return self._process.is_alive()
    @property
    def service_failed(self):return bool(self._lost or not self._process.is_alive())

    def __getattr__(self,name):
        if name in _METHODS:return lambda *args,**kwargs:self._call(name,*args,**kwargs)
        if name in ('connected','armed','faulted','held','commissioning','session_generation','last_disconnect_error'):
            with self._lock:return copy.deepcopy(self._state[name])
        raise AttributeError(name)

    def close(self):
        if self._closed or self._closing:return
        self._closing=True
        failure=(MotionServiceError('Motion service was lost; STOP/OFF could not be confirmed. '+self._lost)
            if self._lost and not self._state.get('diagnostics',{}).get('stop_confirmed') else None)
        try:
            if self._process.is_alive():
                try:self._call('close',priority=True,timeout=5.)
                except Exception as exc:failure=exc
                self._process.join(3.)
                if self._process.is_alive():self._process.terminate();self._process.join(2.)
        finally:
            self._heartbeat_stop.set();self._closed=True
            for pipe in (self._rpc,self._control,self._progress_pipe):
                try:pipe.close()
                except OSError:pass
            with self._lock:self._state.update(connected=False,armed=False,commissioning=None)
            with self._lock:
                for waiter in self._pending.values():
                    if not waiter['event'].is_set():
                        waiter['packet']=dict(error=dict(message='Motion service closed; operation cannot resume',kind='MotionServiceError'))
                        waiter['event'].set()
        if failure:raise failure
