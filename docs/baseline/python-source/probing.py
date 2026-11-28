"""Transactional Z touch-off based on the operator's Mach3 M900 sequence.

The PoKeys adapter owns hardware trigger/latch/stop. This module plans bounded
approaches and retracts with grblHAL and commits no work offset on failure.
"""
from dataclasses import dataclass,replace
import math,threading,time
from .planner import plan,PlanError
from .execution import run_live,RunControl
from .runner import Stopped


@dataclass(frozen=True)
class ProbeSettings:
    pin_number: int = 0
    active_low: bool = True
    plate_thickness: float | None = None
    tool_length: float = 0.
    first_travel: float = 20.
    first_feed: float = 100.
    retract: float = 2.
    second_travel: float = 5.
    second_feed: float = 40.
    clearance: float = 10.
    agreement: float = .05

    def validate(self,physical=True):
        if physical and (isinstance(self.pin_number,bool) or not 1<=self.pin_number<=55):
            raise ValueError('Select the verified physical PoKeys probe pin (1–55)')
        if self.plate_thickness is None or not math.isfinite(self.plate_thickness) or not 0<self.plate_thickness<=100:
            raise ValueError('Enter the measured probe plate thickness before probing')
        if not math.isfinite(self.tool_length) or abs(self.tool_length)>1000:
            raise ValueError('Invalid active tool Z length')
        if (self.first_travel,self.first_feed,self.retract,self.second_travel,self.second_feed,self.clearance,self.agreement)!=(20.,100.,2.,5.,40.,10.,.05):
            raise ValueError('This build uses the reviewed Mach3 two-touch sequence')


@dataclass(frozen=True)
class ProbeUpdate:
    phase: str
    message: str
    position: tuple
    active: bool | None = None
    session_generation: int | None = None


@dataclass(frozen=True)
class TouchOffResult:
    first_contact: tuple
    second_contact: tuple
    final_position: tuple
    work_offset_z: float
    difference: float
    simulation: bool
    session_generation: int | None = None


@dataclass
class ProbeSession:
    """One transaction's current arm/stop identity, also usable by UI guards."""
    generation: int
    _abort_attempted: bool = False

    def stop(self, backend):
        previous=self.generation
        try:
            stopped=backend.disarm_if_current(previous)
        except BaseException:
            # A conditional Stop increments exactly once before doing I/O.
            # Never adopt a separately observed, possibly newer arm identity.
            self.generation=previous+1
            raise
        if stopped: self.generation=previous+1
        return stopped

    def abort(self, backend):
        if self._abort_attempted: return False
        self._abort_attempted=True
        return self.stop(backend)


def touch_release_test(backend,mapping,stop,update,timeout=20.,*,session_generation=None,service=None):
    generation=backend.session_generation if session_generation is None else session_generation
    def active():
        if stop.is_set(): raise Stopped('Probe check cancelled')
        if service is not None: service()
        return bool(backend.probe_input(mapping,session_generation=generation)['active'])
    if active(): raise RuntimeError('Probe is already active. Release it before starting the touch test.')
    for desired,message in ((True,'Touch the plate to the tool by hand'),(False,'Release the plate from the tool')):
        update(message,not desired); deadline=time.monotonic()+timeout
        while active()!=desired:
            if stop.is_set(): raise Stopped('Probe check cancelled')
            if time.monotonic()>=deadline: raise RuntimeError('Probe touch/release check timed out; no motion was sent')
            stop.wait(.025)
        update('Contact seen' if desired else 'Release seen',desired)


def touch_off(config,initial,offset,reference,settings:ProbeSettings,stop,update,*,backend=None,simulation_contact=None,session=None):
    if backend is not None and session is None: session=ProbeSession(backend.session_generation)
    try:
        return _touch_off(config,initial,offset,reference,settings,stop,update,backend=backend,simulation_contact=simulation_contact,session=session)
    except BaseException:
        if backend is not None:
            try: session.abort(backend)
            except Exception: pass
        raise


def _touch_off(config,initial,offset,reference,settings:ProbeSettings,stop,update,*,backend=None,simulation_contact=None,session=None):
    physical=backend is not None; settings.validate(physical)
    config.validate()
    if stop.is_set(): raise Stopped('Probing stopped; work zero has not changed')
    position=list(initial); contact_positions=[]
    expected=backend.commissioning if physical else None
    if physical and (expected is None or not backend.armed): raise RuntimeError('Enable the reviewed controller before probing')
    if len(initial)!=3 or any(not math.isfinite(v) for v in initial): raise ValueError('Invalid probe start position')
    if len(reference)!=3 or any(not math.isfinite(v) for v in reference): raise ValueError('Invalid machine reference for probing')
    if physical and math.ceil(settings.first_travel*config.steps_per_mm[2])>3200:
        raise ValueError('This bounded probe supports at most 3200 Z pulses per search. The configured 20 mm search exceeds that limit; no probe input check or motion was started.')
    # Reserve the entire first search, second search after the first retract,
    # and the highest possible final clearance before making any movement.
    low=initial[2]-settings.first_travel-settings.second_travel+settings.retract
    high=initial[2]+settings.clearance
    if low<config.minimum[2] or high>config.maximum[2]:
        raise PlanError(f'Z soft limit: probing needs room from {low:.3f} to {high:.3f} mm; reposition before probing')
    for axis in (0,1):
        if not config.minimum[axis]<=initial[axis]<=config.maximum[axis]: raise PlanError('XY position is outside the soft limits')
    if not physical and simulation_contact is None: simulation_contact=initial[2]-12.
    mapping=None
    inactive=None
    def check():
        if stop.is_set(): raise Stopped('Probing stopped; work zero has not changed')
        if physical and backend.session_generation!=session.generation:
            raise Stopped('Controller session changed; the previous probe transaction cannot continue')
    def report(phase,message,active=None):
        update(ProbeUpdate(phase,message,tuple(position),active,session.generation if physical else None))
    def status():
        check()
        return backend.status(session_generation=session.generation)
    def confirmed_position(armed=True):
        nonlocal inactive
        value=status()
        if value.get('engine_state')!=(3 if armed else 0) or bool(value.get('armed'))!=armed or value.get('faulted'):
            raise RuntimeError('Probe controller state is not confirmed; work zero has not changed')
        raw=value['positions']
        actual=[raw[i]/config.steps_per_mm[i]-reference[i] for i in range(3)]
        if any(abs(actual[i]-position[i])>.51/config.steps_per_mm[i] for i in range(3)):
            raise RuntimeError('Controller counters differ from the probe position; review the reference before probing')
        unused=tuple(raw[3:expected.axes])
        if inactive is not None and unused!=inactive:
            raise RuntimeError('Unused controller counters changed during probing')
        inactive=unused
        check()
        return value
    def arm_after_probe(result):
        if not result.stop_confirmed or not result.positions_verified:
            raise RuntimeError('Probe stop/position was not confirmed; re-establish machine reference')
        position[:]=[result.stopped_positions[i]/config.steps_per_mm[i]-reference[i] for i in range(3)]
        confirmed_position(armed=False)
        backend.verify_configuration(expected,session_generation=session.generation)
        check()
        armed=backend.arm(session_generation=session.generation)
        session.generation=armed['session_generation']
        check(); confirmed_position()
    def move_z(target,feed,phase):
        check()
        if not config.minimum[2]<=target<=config.maximum[2]: raise PlanError('Probe clearance exceeds the Z soft limit')
        source=f'G21G90G1Z{target:.9f}F{feed:g}\n'
        job=plan(source,config,position,[0,0,0],service=status if physical else None,stop_event=stop)
        try:
            def progress(value):
                position[:]=value.position; report(phase,'Moving to the checked clearance')
            run_live(job,config,reference,RunControl(100,stop),progress,backend=backend,speed=20 if not physical else 1,
                     session_generation=session.generation if physical else None)
        finally: job.path.unlink(missing_ok=True)
    try:
        if physical:
            from .pokeys import ProbeMapping
            confirmed_position()
            mapping=ProbeMapping(pin_number=settings.pin_number,active_low=settings.active_low,input_verified=False)
            backend.spindle(0,0,session_generation=session.generation)
            end=time.monotonic()+expected.spindle_stop_delay
            while time.monotonic()<end: confirmed_position(); stop.wait(.025)
            report('Check input','Touch, then release the plate; the machine remains still')
            touch_release_test(backend,mapping,stop,lambda message,active:report('Check input',message,active),
                               session_generation=session.generation,service=confirmed_position)
            confirmed_position()
            mapping=replace(mapping,input_verified=True)
        else: report('Check input','Simulated touch and release verified',False)
        for index,(travel,feed) in enumerate(((settings.first_travel,settings.first_feed),(settings.second_travel,settings.second_feed))):
            check(); target=position[2]-travel
            report(f'Touch {index+1}',f'Z search up to {travel:g} mm at {feed:g} mm/min')
            job=plan(f'G21G90G1Z{target:.9f}F{feed:g}',config,position,[0,0,0],service=status if physical else None,stop_event=stop)
            try:
                if physical:
                    slots=expected.axes
                    frames=[]; budget=0; serviced=time.monotonic()
                    for row in job.frames():
                        frames.append(tuple(row[:3])+(0,)*(slots-3)); budget-=row[2]
                        if len(frames)%256==0:
                            check()
                            if time.monotonic()-serviced>=.04: status(); serviced=time.monotonic()
                    confirmed_position()
                    result=backend.probe_z(mapping,frames,max_pulses=budget,stop_event=stop,
                                           session_generation=session.generation)
                    if not result.triggered:
                        if result.positions_verified: position[:]=[result.stopped_positions[i]/config.steps_per_mm[i]-reference[i] for i in range(3)]
                        raise RuntimeError(f'No probe contact within {travel:g} mm; work zero has not changed')
                    contact=tuple(result.latched_positions[i]/config.steps_per_mm[i]-reference[i] for i in range(3))
                    arm_after_probe(result)
                else:
                    if not target<=simulation_contact<position[2]:
                        position[2]=target; raise RuntimeError('No simulated probe contact; work zero has not changed')
                    move_z(simulation_contact,feed,f'Touch {index+1}')
                    contact=tuple(position)
                contact_positions.append(contact)
                report(f'Touch {index+1}',f'Contact at machine Z {contact[2]:.3f} mm',True)
            finally: job.path.unlink(missing_ok=True)
            if index==0:
                move_z(contact[2]+settings.retract,100,'Retract')
                if physical:
                    confirmed_position()
                    if backend.probe_input(mapping,session_generation=session.generation)['active']: raise RuntimeError('Probe stayed active after retract; work zero has not changed')
        difference=abs(contact_positions[1][2]-contact_positions[0][2])
        if difference>settings.agreement:
            raise RuntimeError(f'Touches differ by {difference:.3f} mm (limit {settings.agreement:g}); work zero has not changed')
        move_z(contact_positions[1][2]+settings.clearance,100,'Clearance')
        if physical:
            confirmed_position()
            if backend.probe_input(mapping,session_generation=session.generation)['active']: raise RuntimeError('Probe remained active after clearance; work zero has not changed')
        check()
        if physical:
            # This is the final Stop attempt too; an uncertain result must not
            # cause a second Python cleanup to repeat it.
            if not session.abort(backend): raise Stopped('Controller session changed before the final probe stop')
            final=confirmed_position(armed=False)
            if final.get('engine_state')!=0 or final.get('armed') or final.get('faulted'):
                raise RuntimeError('Final probe STOPPED state is not confirmed; work zero has not changed')
            stopped=[final['positions'][i]/config.steps_per_mm[i]-reference[i] for i in range(3)]
            if any(abs(stopped[i]-position[i])>.51/config.steps_per_mm[i] for i in range(3)):
                raise RuntimeError('Counters changed at final probe stop; work zero has not changed')
            position[:]=stopped
        check()
        result=TouchOffResult(contact_positions[0],contact_positions[1],tuple(position),
            contact_positions[1][2]-settings.plate_thickness-settings.tool_length,difference,not physical,
            session.generation if physical else None)
        report('Complete','Both touches agree; ready to save G54 Z',False)
        check()
        return result
    except BaseException:
        if physical:
            try: session.abort(backend)
            except Exception: pass
        try: report('Aborted','Work zero has not changed. Review the position before further motion.')
        except Exception: pass  # Preserve the initiating failure if its sink failed.
        raise
