"""Interactive original-grblHAL execution, shared by simulation and hardware."""
from __future__ import annotations
from dataclasses import dataclass, asdict
import hashlib, threading, time
from .live_planner import LivePlanner,HELD,DONE,PROGRAM_PAUSE
from .runner import Stopped
from .planner import config_signature


def _motion_wait(stop_event, seconds):
    """Short streaming yield, with Stop checked on either side of the sleep.

    Windows Event.wait(.001) can consume a whole ~16 ms timer tick. Python's
    high-resolution sleep avoids that avoidable loss of FIFO time. Request at
    most 5 ms; this is not a real-time guarantee and native deadlines still
    reject an actual scheduling stall. No spin or global timer change is used.
    """
    if stop_event.is_set(): return True
    time.sleep(min(.005,max(0.,seconds)))
    return stop_event.is_set()


class _PumpTiming:
    """Bounded memory-only diagnostics; never perform log I/O in the pump."""
    def __init__(self):
        self.started=time.perf_counter_ns(); self.last_submit=None; self.failure=None
        self.values={'version':1,'stage':'preflight','submit_calls':0,'accepted_slots':0}

    def call(self,stage,operation,*args,**kwargs):
        self.values['stage']=stage; started=time.perf_counter_ns()
        try: return operation(*args,**kwargs)
        finally:
            elapsed=(time.perf_counter_ns()-started)//1000
            self.values['last_'+stage+'_us']=elapsed
            key='max_'+stage+'_us'; self.values[key]=max(self.values.get(key,0),elapsed)

    def before_submit(self,diagnostics,requested,streaming):
        now=time.perf_counter_ns()
        if streaming and self.last_submit is not None:
            gap=(now-self.last_submit)//1000
            self.values['last_submit_gap_us']=gap
            self.values['max_submit_gap_us']=max(self.values.get('max_submit_gap_us',0),gap)
        self.last_submit=now
        horizon=diagnostics.get('motion_horizon_us')
        self.values['pre_submit_horizon_us']=horizon
        if streaming and horizon is not None:
            self.values['min_submit_horizon_us']=min(self.values.get('min_submit_horizon_us',horizon),horizon)
        self.values['last_requested_slots']=requested
        self.values['last_accepted_slots']=None
        self.values['submit_calls']+=1

    def accepted(self,count):
        self.values['last_accepted_slots']=count; self.values['accepted_slots']+=count

    def wait(self,stop_event,seconds):
        requested=round(min(.005,max(0.,seconds))*1_000_000)
        self.values['last_wait_requested_us']=requested
        try: return self.call('wait',_motion_wait,stop_event,seconds)
        finally:
            overshoot=max(0,self.values['last_wait_us']-requested)
            self.values['max_wait_overshoot_us']=max(self.values.get('max_wait_overshoot_us',0),overshoot)

    def snapshot(self,backend=None,*,fault=False):
        if self.failure is not None: return dict(self.failure)
        result=dict(self.values); result['elapsed_us']=(time.perf_counter_ns()-self.started)//1000
        if backend is not None:
            try:
                diagnostics=backend.diagnostics()  # Cached native data; no status request.
                result['native']={key:diagnostics[key] for key in (
                    'accepted_slots','submitted_batches','motion_horizon_us','last_requested_slots',
                    'last_accepted_slots','last_transfer_us','max_transfer_us','faulted',
                    'motion_ack_uncertain','stop_confirmed','last_positions') if key in diagnostics}
            except Exception: pass  # Preserve the original fault if diagnostics fail too.
        if fault: self.failure=result
        return result


class RunControl:
    def __init__(self,feed=100,stop_event=None):
        self.stop=stop_event if stop_event is not None else threading.Event()
        self._lock=threading.RLock(); self.feed=int(feed); self.action=0; self.phase='Running'
        self.motion_diagnostics={}
    def pause(self):
        with self._lock:
            if self.phase!='Running': return False
            self.action=1; self.phase='Pausing'; return True
    def resume(self):
        with self._lock:
            if self.phase!='Paused': return False
            self.action=2; self.phase='Resuming'; return True
    def override(self,percent):
        if isinstance(percent,bool) or not 10<=percent<=200: raise ValueError('Feed override must be 10–200%')
        with self._lock: self.feed=int(percent)
    def command(self):
        with self._lock:
            action=self.action; self.action=0; return action,self.feed
    def set_phase(self,phase):
        with self._lock: self.phase=phase


class JogControl(RunControl):
    """One hold-to-jog gesture. Release is permanent; another press is a new job.

    The GUI renews a short lease. A stalled GUI therefore requests the same
    planned deceleration as key release, even while the motion worker is live.
    """
    def __init__(self,stop_event=None):
        super().__init__(100,stop_event)
        self._released=False; self._deadline=time.monotonic()+.25

    def keep_alive(self):
        with self._lock:
            if not self._released and time.monotonic()<self._deadline:
                self._deadline=time.monotonic()+.25

    def release(self):
        with self._lock: self._released=True

    @property
    def released(self):
        with self._lock:
            if time.monotonic()>=self._deadline: self._released=True
            return self._released

    def command(self): return (1 if self.released else 0),100
    def pause(self): self.release(); return True
    def resume(self): return False
    def override(self,percent): pass  # Jog speed is selected before key-down.


@dataclass(frozen=True)
class RunUpdate:
    phase: str
    position: tuple
    line: int
    feed_percent: int
    rpm: float
    elapsed: float
    diagnostics: dict
    programmed_pause: bool = False
    wait_message: str = ''
    wait_remaining: float = 0.


def run_live(job,config,reference,control: RunControl,update,*,backend=None,speed=1.,session_generation=None,
             spindle_inhibited=False):
    if backend is not None and getattr(backend,'isolated_motion_service',False):
        return backend.run_job(job,config,reference,control,update,
            session_generation=session_generation,spindle_inhibited=spindle_inhibited)
    # Include preflight in the stop guard: a changed file/setup must not leave
    # an already enabled controller or manually started spindle energized.
    generation=(backend.session_generation if session_generation is None else session_generation) if backend is not None else None
    timing=_PumpTiming(); control.motion_diagnostics={}
    cleanup_failure=None
    def abort_owned():
        nonlocal cleanup_failure
        if backend is None: return False
        try: return backend.disarm_if_current(generation)
        except Exception as error:
            # Planner shutdown callbacks intentionally preserve the initiating
            # exception. Retain the STOP failure so it cannot disappear with it.
            cleanup_failure=error
            raise
    try:
        return _run_live(job,config,reference,control,update,backend=backend,speed=speed,
                         _generation=generation,_abort=abort_owned,spindle_inhibited=spindle_inhibited,_timing=timing)
    except BaseException as cause:
        if backend is not None: control.motion_diagnostics=timing.snapshot(backend,fault=True)
        if backend is not None:
            try: abort_owned()
            except Exception: pass
        control.set_phase('Stopped' if control.stop.is_set() else 'Fault')
        if cleanup_failure is not None:
            raise RuntimeError(f'{cause}. STOP/OFF could not be confirmed: {cleanup_failure}. Use the physical E-stop.') from cause
        raise


def _run_live(job,config,reference,control: RunControl,update,*,backend=None,speed=1.,_generation=None,_abort=None,
              spindle_inhibited=False,_timing=None):
    """Preflighted source is interpreted again by the same original engine.

    Hardware receives acknowledged suffixes only. A hold consists of original
    grblHAL deceleration, twenty zero slots, a drained verified checkpoint,
    then periodic status reads. Stop/fault is never a resumable hold.
    """
    if type(spindle_inhibited) is not bool:
        raise ValueError('Spindle inhibition must be an explicit boolean')
    if not job.source or hashlib.sha256(job.source.encode()).hexdigest()!=job.source_hash:
        raise ValueError('Source changed since planning; regenerate before running')
    if not job.limits_checked or (config.soft_limits_enabled and job.limit_violations):
        raise ValueError('Preview only: correct the work zero / soft-limit violations and regenerate before running')
    if job.config_signature and config_signature(config)!=job.config_signature:
        raise ValueError('Machine settings changed since planning; regenerate before running')
    physical=backend is not None
    timing=_timing if _timing is not None else _PumpTiming()
    expectation=backend.commissioning if physical else None
    if physical and (not backend.armed or expectation is None): raise RuntimeError('Enable the reviewed controller first')
    if physical and not spindle_inhibited and job.spindle_used and (not expectation.spindle_verified or
            job.spindle_peak_rpm>expectation.spindle_max_rpm or (job.spindle_ccw and not expectation.direction_pin)):
        raise ValueError('Program spindle settings exceed the reviewed machine configuration')
    if speed<=0: raise ValueError('Simulation speed must be positive')
    started=time.monotonic(); last_update=0.; rpm=0.; flags=0; line=0
    wait_message=''; wait_remaining=0.
    counts=[round(job.start[i]*config.steps_per_mm[i]) for i in range(3)]
    raw_offset=[round(reference[i]*config.steps_per_mm[i]) for i in range(3)]; inactive=[]; raw_target=counts.copy()
    submitted=False; moved=False; paused=False; simulated_deadline=time.monotonic(); packet_frames=0

    def check_stop():
        if control.stop.is_set(): raise Stopped('Stopped by operator. Review the reference before another job.')
        if physical and backend.session_generation!=_generation: raise Stopped('Controller session changed; the previous job cannot continue')
        if physical and not backend.armed: raise Stopped('Controller is no longer enabled; job aborted')

    def report(force=False,programmed=False):
        nonlocal last_update
        now=time.monotonic()
        if force or now-last_update>=.04:
            diagnostics=backend.diagnostics() if physical else {}
            actual=diagnostics.get('last_positions')
            position=tuple((actual[i]-raw_offset[i])/config.steps_per_mm[i] for i in range(3)) if actual else tuple(counts[i]/config.steps_per_mm[i] for i in range(3))
            if physical:
                control.motion_diagnostics=timing.snapshot()
                diagnostics['host_timing']=control.motion_diagnostics
            timing.call('progress',update,RunUpdate(control.phase,position,line,control.feed,rpm,now-started,diagnostics,
                             programmed,wait_message,wait_remaining))
            last_update=now

    def serviced_wait(seconds,message):
        nonlocal wait_message,wait_remaining
        if seconds<=0: return
        end=time.monotonic()+seconds
        wait_message=message; wait_remaining=seconds
        try:
            check_stop(); report(True)
            while time.monotonic()<end:
                check_stop()
                if physical: backend.status(session_generation=_generation)
                wait_remaining=max(0.,end-time.monotonic())
                report()
                control.stop.wait(min(.025,wait_remaining))
        finally:
            wait_message=''; wait_remaining=0.

    def drain():
        nonlocal submitted
        if physical and submitted: timing.call('drain',backend.finish_motion,control.stop,session_generation=_generation)
        submitted=False

    def spindle(new_flags,new_rpm):
        nonlocal flags,rpm
        if spindle_inhibited:
            # The original planner retains M3/M4/S, line numbers and pulses.
            # Only their output effect is inhibited for this immutable run.
            flags=0; rpm=0.
            return
        if (new_flags,new_rpm)==(flags,rpm): return
        drain(); check_stop()
        if physical:
            reverse=bool(flags&1 and new_flags&1 and (flags&2)!=(new_flags&2))
            if flags&1 and (not new_flags&1 or reverse):
                backend.spindle(0,0,session_generation=_generation)
                flags=0; rpm=0.
                serviced_wait(expectation.spindle_stop_delay,'Spindle OFF wait')
            if new_flags&1:
                if not expectation.spindle_verified: raise RuntimeError('Spindle operation has not been verified')
                backend.spindle(new_rpm,-1 if new_flags&2 else 1,session_generation=_generation)
                flags=new_flags; rpm=new_rpm
                serviced_wait(expectation.spindle_start_delay,'Spindle speed wait')
        flags=new_flags; rpm=new_rpm if new_flags&1 else 0.

    def validate_rows(rows):
        # Verify every live slot before any part of this response is sent.
        trial=counts.copy()
        for row in rows:
            for axis in range(3):
                if row[axis] and not config.enabled_axes[axis]:
                    raise RuntimeError(f'{"XYZ"[axis]} motor is disabled; job aborted')
                trial[axis]+=row[axis]
                mm=trial[axis]/config.steps_per_mm[axis]; tolerance=.51/config.steps_per_mm[axis]
                if config.soft_limits_enabled and not config.minimum[axis]-tolerance<=mm<=config.maximum[axis]+tolerance:
                    raise RuntimeError(f'{"XYZ"[axis]} live soft limit exceeded; job aborted')
            if physical and not spindle_inhibited and (row[4]&1) and (not expectation.spindle_verified or row[5]>expectation.spindle_max_rpm or (row[4]&2 and not expectation.direction_pin)):
                raise RuntimeError('Live spindle event exceeds the reviewed configuration')

    def output_state(row):
        # Inhibited spindle events are one OFF segment; do not introduce
        # needless drains or short FIFO startups at suppressed M3/M4/S changes.
        return (0,0.) if spindle_inhibited else (row[4],row[5])

    def wait_for_packet_room(frame_count):
        # Pace refills using acknowledged time, never inferred acceptance.
        # The estimate is conservative: the device may still accept a prefix.
        # Small buffers must not be paced down toward the 20 ms pull reserve.
        while physical and submitted:
            check_stop()
            diagnostics=backend.diagnostics()
            capacity=min(128,diagnostics.get('buffer_capacity_slots',0))
            target=(capacity-frame_count)*expectation.slot_us
            horizon=diagnostics.get('motion_horizon_us')
            if target<=40000 or horizon is None or horizon<=target: return
            report()
            timing.wait(control.stop,min(.005,(horizon-target)/1_000_000))

    def accept_batch(batch,pull_more):
        nonlocal counts,line,raw_target,submitted,moved,simulated_deadline
        rows=list(batch.frames); cursor=0
        checkpoints=[(len(rows),batch.position)]
        def check_checkpoint():
            while checkpoints and checkpoints[0][0]==cursor:
                _,position=checkpoints.pop(0)
                if tuple(counts)!=position:
                    raise RuntimeError('Executed motion differs from live planner counters')
        validate_rows(rows); check_checkpoint()
        while cursor<len(rows):
            check_stop()
            if isinstance(control,JogControl) and control.released and not moved: return None
            state=output_state(rows[cursor]); end=cursor+1
            while end<len(rows) and output_state(rows[end])==state: end+=1
            spindle(*state)
            if physical:
                # A spindle barrier can leave only 1..63 slots at the end of
                # a planner response. Fetch while still drained, before that
                # short tail starts the native streaming clock. Keep at most
                # 127 unaccepted original slots, and never pull past a known
                # hold/end. No extra drain, padding or resampling is inserted.
                if (not submitted and end==len(rows) and end-cursor<64 and
                        not batch.flags&(HELD|DONE)):
                    if isinstance(control,JogControl) and control.released and not moved: return None
                    rows=rows[cursor:]
                    checkpoints=[(index-cursor,position) for index,position in checkpoints]
                    cursor=0
                    batch=pull_more()
                    if not batch.frames and not batch.flags&(HELD|DONE):
                        raise RuntimeError('Live planner returned an empty unfinished batch')
                    rows.extend(batch.frames)
                    checkpoints.append((len(rows),batch.position))
                    validate_rows(rows)
                    continue
                stalled_since=None
                while cursor<end:
                    check_stop()
                    if isinstance(control,JogControl) and control.released and not moved: return None
                    part=rows[cursor:min(end,cursor+packet_frames)]
                    wait_for_packet_room(len(part)); check_stop()
                    if isinstance(control,JogControl) and control.released and not moved: return None
                    frames=[tuple(row[:3])+(0,)*(expectation.axes-3) for row in part]
                    timing.before_submit(backend.diagnostics(),len(frames),submitted)
                    accepted=timing.call('submit',backend.submit_frames,frames,session_generation=_generation)
                    timing.accepted(accepted)
                    if accepted: stalled_since=None
                    elif stalled_since is None: stalled_since=time.monotonic()
                    elif time.monotonic()-stalled_since>.15:
                        raise RuntimeError('Controller buffer stopped accepting motion; job aborted')
                    for row in part[:accepted]:
                        moved|=any(row[:3])
                        for axis in range(3): counts[axis]+=row[axis]
                        if row[3]: line=row[3]
                        cursor+=1; check_checkpoint()
                    submitted|=bool(accepted)
                    raw_target=[counts[i]+raw_offset[i] for i in range(3)]+inactive
                    report()
                    # A positive partial ACK can establish only a few slots
                    # of runway. Refill its unaccepted suffix immediately;
                    # the normal room check already paces a nearly full FIFO.
                    # Back off only when the controller accepted nothing.
                    if not accepted: timing.wait(control.stop,.001)
            else:
                while cursor<end:
                    if isinstance(control,JogControl) and control.released and not moved: return None
                    check_stop(); row=rows[cursor]
                    moved|=any(row[:3])
                    for axis in range(3): counts[axis]+=row[axis]
                    if row[3]: line=row[3]
                    cursor+=1; check_checkpoint(); simulated_deadline+=.001/speed
                    report()
                    remaining=simulated_deadline-time.monotonic()
                    if remaining>0 and control.stop.wait(remaining): check_stop()
        return batch

    try:
        check_stop()
        if physical:
            status=backend.status(session_generation=_generation); positions=status['positions']
            packet_frames=status['max_batch']
            if type(packet_frames) is not int or packet_frames<1:
                raise RuntimeError('Controller reported an invalid motion packet capacity')
            actual=[positions[i]/config.steps_per_mm[i]-reference[i] for i in range(3)]
            if any(abs(actual[i]-job.start[i])>.51/config.steps_per_mm[i] for i in range(3)):
                raise RuntimeError('Machine moved since planning; regenerate the plan')
            raw_offset=[positions[i]-counts[i] for i in range(3)]; inactive=positions[3:expectation.axes]
            raw_target=positions[:expectation.axes]
            if expectation.spindle_verified or spindle_inhibited:
                backend.spindle(0,0,session_generation=_generation)
                serviced_wait(backend.spindle_stop_remaining(session_generation=_generation),'Spindle OFF wait')
        report(True)
        if isinstance(control,JogControl) and control.released:
            control.set_phase('Complete'); report(True); return
        with LivePlanner(job.execution_source or job.source,config,job.start,job.offset,control.feed,job.restore,
                prepared_code=job.prepared_code or None,on_failure=_abort if physical else None) as engine:
            def cleanup_service():
                check_stop()
                if physical: backend.status(session_generation=_generation)
            engine.on_close_wait=cleanup_service
            def finish_unstarted_jog():
                drain(); engine.close(); check_stop()
                if physical and backend.status(session_generation=_generation)['positions'][:expectation.axes]!=raw_target:
                    raise RuntimeError('Jog start counters changed before release was confirmed')
                control.set_phase('Complete'); report(True)
            def pull_batch(action=None,feed=None):
                check_stop()
                if action is None: action,feed=control.command()
                # Process startup can be slower than a motion-buffer horizon.
                # Drained pulls service the watchdog; queued pulls retain the
                # same strict horizon guard and deadline as ordinary streaming.
                timeout=2.
                if physical and submitted:
                    timing.values['stage']='planner_reserve'
                    horizon=backend.diagnostics()['motion_horizon_us']/1_000_000
                    timing.values['pre_pull_horizon_us']=round(horizon*1_000_000)
                    if horizon<=.020: raise RuntimeError('Insufficient motion buffer time for the next batch; job aborted')
                    timeout=min(.1,horizon-.020)
                return timing.call('stream_pull' if submitted else 'drained_pull',engine.pull,
                    action=action,feed=feed,frames=64,timeout=timeout,stop_event=control.stop,
                    on_wait=(lambda:backend.status(session_generation=_generation)) if physical else None,service_interval=.01 if submitted else .04)
            while True:
                check_stop()
                action,feed=control.command()
                if paused:
                    if action==2:
                        if physical: backend.resume_from_hold(session_generation=_generation)
                        paused=False; control.set_phase('Running'); simulated_deadline=time.monotonic()
                    else:
                        if physical: backend.status(session_generation=_generation)
                        report(); control.stop.wait(.025)
                        continue
                batch=pull_batch(action,feed)
                if isinstance(control,JogControl) and control.released and not moved:
                    # Key-up may arrive during process startup/the first pull.
                    # No pulse has been accepted: discard this unstarted move.
                    finish_unstarted_jog(); return
                batch=accept_batch(batch,pull_batch)
                if batch is None: finish_unstarted_jog(); return
                if tuple(counts)!=batch.position: raise RuntimeError('Executed motion differs from live planner counters')
                if batch.flags&HELD:
                    control.set_phase('Pausing'); report(True, bool(batch.flags&PROGRAM_PAUSE))
                    if physical:
                        timing.call('hold',backend.hold_at_rest,raw_target,stop_event=control.stop,session_generation=_generation)
                        submitted=False
                    if isinstance(control,JogControl):
                        engine.close(); check_stop()
                        # Drop the unused planner suffix. This API only releases
                        # a verified empty hold; it writes no state or motion.
                        if physical: backend.resume_from_hold(session_generation=_generation)
                        check_stop(); control.set_phase('Complete'); report(True); return
                    paused=True; control.set_phase('Paused'); report(True,bool(batch.flags&PROGRAM_PAUSE))
                elif batch.flags&DONE:
                    drain(); engine.close(); check_stop()
                    if physical:
                        final=backend.status(session_generation=_generation)
                        if final['positions'][:expectation.axes]!=raw_target:
                            raise RuntimeError('Final controller counters differ from the plan')
                    if any(abs(counts[i]/config.steps_per_mm[i]-job.end[i])>.51/config.steps_per_mm[i] for i in range(3)):
                        raise RuntimeError('Final endpoint differs from the preview')
                    control.set_phase('Complete'); report(True); return
                else: report()
    except BaseException:
        if physical: control.motion_diagnostics=timing.snapshot(backend,fault=True)
        if physical:
            try: _abort()
            except Exception: pass
        control.set_phase('Stopped' if control.stop.is_set() else 'Fault')
        try: report(True)
        except Exception: pass  # Preserve the initiating fault if its sink failed.
        raise
