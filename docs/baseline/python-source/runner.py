"""Run the same planned slots in simulation or through the verified PoKeys API."""
from __future__ import annotations
import math, threading, time
from collections.abc import Sequence
from .planner import MotionPlan

class Stopped(RuntimeError): pass

def simulate(plan: MotionPlan, steps, stop: threading.Event, update, speed=1.):
    position=[round(plan.start[i]*steps[i]) for i in range(3)]
    started=time.monotonic()
    for n,row in enumerate(plan.frames()):
        if stop.is_set(): raise Stopped('Stopped. Run from the beginning after reviewing the new position.')
        for i in range(3): position[i]+=row[i]
        if n%20==0:
            update(n/plan.frame_count,[position[i]/steps[i] for i in range(3)],row[5] if row[4]&1 else 0)
            delay=started+(n+1)/1000/speed-time.monotonic()
            if delay>0 and stop.wait(delay): raise Stopped('Simulation stopped')
    update(1.,list(plan.end),0.)

class FrameSlice(Sequence):
    """Slice of packed frames without expanding millions of Python tuples."""
    def __init__(self, data, start, end, record, slots=3):
        if not 3 <= slots <= 8: raise ValueError('Expected 3–8 controller slots')
        self.data,self.start,self.end,self.record=data,start,end,record
        self.padding=(0,)*(slots-3)
    def __len__(self): return self.end-self.start
    def __getitem__(self, index):
        if isinstance(index,slice):
            a,b,step=index.indices(len(self))
            return [self[i] for i in range(a,b,step)]
        if index<0: index+=len(self)
        if not 0<=index<len(self): raise IndexError(index)
        return self.record.unpack_from(self.data,8+(self.start+index)*self.record.size)[:3]+self.padding

def run_hardware(plan: MotionPlan, backend, steps, reference, stop: threading.Event, update):
    import mmap
    from .planner import RECORD
    if not plan.limits_checked or plan.limit_violations: raise RuntimeError('Preview-only plan cannot run on hardware')
    if not backend.armed: raise RuntimeError('Enable the commissioned controller first')
    expectation=backend.commissioning
    if not 3<=expectation.axes<=8 or not 1<=expectation.controlled_axes_mask<=7:
        raise RuntimeError('This build controls XYZ only within 3–8 controller slots')
    if plan.spindle_used and not expectation.spindle_verified: raise RuntimeError('The program uses an unconfigured spindle')
    def check_stop():
        if stop.is_set() or not backend.armed:
            raise Stopped('Stopped by operator; re-establish the machine reference')
    def spindle_delay(seconds):
        # Motion is already drained at every spindle barrier. Keep the device
        # watchdog alive while allowing Stop to interrupt startup/coast time.
        deadline=time.monotonic()+seconds
        while True:
            check_stop()
            remaining=deadline-time.monotonic()
            if remaining<=0: return
            backend.status()
            if stop.wait(min(.025,remaining)): check_stop()
    last_report=0.
    def progress(done,total,base=0):
        nonlocal last_report
        if time.monotonic()-last_report>.05:
            status=backend.status()
            update((base+done)/plan.frame_count,
                   [status['positions'][i]/steps[i]-reference[i] for i in range(3)],current_rpm)
            last_report=time.monotonic()
    current_rpm=0.; current_flags=0
    try:
        check_stop()
        start_status=backend.status()
        inactive_start=tuple(start_status['positions'][3:expectation.axes])
        if len(start_status['positions'])<expectation.axes:
            raise RuntimeError('Controller status omits configured position counters')
        actual=[start_status['positions'][i]/steps[i]-reference[i] for i in range(3)]
        if any(abs(actual[i]-plan.start[i])>0.51/steps[i] for i in range(3)):
            raise RuntimeError('Machine moved since planning; regenerate the plan')
        # A previous manual spindle command is independent of this plan's
        # first record. Establish OFF explicitly, even for spindle-free jobs.
        check_stop()
        if expectation.spindle_verified:
            backend.spindle(0,0)
            spindle_delay(expectation.spindle_stop_delay)
        with plan.path.open('rb') as f, mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as data:
            if data[:8]!=b'CTPLAN01' or len(data)!=8+plan.frame_count*RECORD.size:
                raise RuntimeError('Motion plan length or header changed; regenerate the plan')
            # Index spans before feeding the first pulse. Large files can take
            # longer than the device failsafe timeout to scan; service status
            # while no motion buffer is active. Never scan a large future span
            # between two live buffer fills.
            spans=[]; base=0; previous=None; heartbeat=time.monotonic()
            total_counts=[0,0,0]
            for n in range(plan.frame_count):
                row=RECORD.unpack_from(data,8+n*RECORD.size)
                flags,rpm=row[4],row[5]
                if flags&~3 or not math.isfinite(rpm) or rpm<0:
                    raise RuntimeError('Invalid spindle state in motion plan')
                if flags&1 and (not expectation.spindle_verified or rpm>expectation.spindle_max_rpm):
                    raise RuntimeError('Motion plan exceeds the commissioned spindle configuration')
                if flags&3==3 and not expectation.direction_pin:
                    raise RuntimeError('Counterclockwise spindle requires a commissioned direction output')
                if any(abs(row[i])>expectation.max_pulses_per_slot for i in range(3)):
                    raise RuntimeError('Motion plan exceeds the commissioned pulse rate')
                for i in range(3): total_counts[i]+=row[i]
                state=(flags,rpm)
                if previous is not None and state!=previous:
                    spans.append((base,n,*previous)); base=n
                previous=state
                if n%1024==0:
                    check_stop()
                    if time.monotonic()-heartbeat>.05:
                        backend.status(); heartbeat=time.monotonic()
            if previous is not None: spans.append((base,plan.frame_count,*previous))
            for i in range(3):
                if abs(plan.start[i]+total_counts[i]/steps[i]-plan.end[i])>0.51/steps[i]:
                    raise RuntimeError('Motion plan endpoint changed; regenerate the plan')
            for cursor,end,flags,rpm in spans:
                check_stop()
                if flags!=current_flags or rpm!=current_rpm:
                    if expectation.spindle_verified:
                        reverse=bool(current_flags&1 and flags&1 and (flags&2)!=(current_flags&2))
                        if current_flags&1 and (not flags&1 or reverse):
                            check_stop(); backend.spindle(0,0)
                            spindle_delay(expectation.spindle_stop_delay)
                        if flags&1:
                            check_stop()
                            backend.spindle(rpm,-1 if flags&2 else 1)
                            spindle_delay(expectation.spindle_start_delay)
                    elif flags&1: raise RuntimeError('Spindle mapping is required')
                    current_flags,current_rpm=flags,rpm
                segment=FrameSlice(data,cursor,end,RECORD,expectation.axes)
                backend.stream_frames(segment,stop_event=stop,on_progress=lambda a,b,base=cursor:progress(a,b,base))
                # stream_frames includes its drain; cancellation during that
                # drain must never be followed by the next spindle command.
                check_stop()
        check_stop()
        if expectation.spindle_verified and current_flags&1:
            backend.spindle(0,0)
            spindle_delay(expectation.spindle_stop_delay)
            current_flags=0; current_rpm=0.
        check_stop()
        status=backend.status()
        if tuple(status['positions'][3:expectation.axes])!=inactive_start:
            raise RuntimeError('An uncontrolled axis counter changed during the job')
        final=[status['positions'][i]/steps[i]-reference[i] for i in range(3)]
        if any(abs(final[i]-plan.end[i])>.51/steps[i] for i in range(3)): raise RuntimeError('Final position differs from plan')
        update(1.,final,0.)
    except BaseException:
        try: backend.disarm()
        except Exception: pass  # Preserve the fault that caused the stop.
        raise
    finally:
        if backend.armed and expectation.spindle_verified and current_flags&1: backend.spindle(0,0)
