"""A local operator record, never a command replay queue.

Every run has a separate directory. Publish the pointer only after its source
and initial state exist, so a crash or slow writer cannot pair different runs.
"""
from dataclasses import asdict
from datetime import datetime,timezone
import hashlib,json,os,queue,threading,time,uuid
from pathlib import Path
from .model import MachineConfig
from .planner import config_signature,fixture_table,normalize,WORDS


def checksum(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,allow_nan=False).encode()).hexdigest()


def recovery_config_compatible(saved,current,source):
    """Check equivalent cutter lengths when changing the touch-off workflow."""
    previous=MachineConfig(**saved);previous.validate();current.validate()
    fields=('enabled_axes','steps_per_mm','max_feed','acceleration','minimum','maximum','active_fixture','soft_limits_enabled')
    if any(getattr(previous,k)!=getattr(current,k) for k in fields):return False
    if previous.get_work_offsets()!=current.get_work_offsets():return False
    normalized,_=normalize(source)
    tools={str(int(float(value))) for key,value in WORDS.findall(normalized) if key in 'TH'}
    a=previous.effective_tool_lengths();b=current.effective_tool_lengths()
    return all(tool in a and tool in b and a[tool]==b[tool] for tool in tools)


def atomic_json(path,value):
    target=Path(path); target.parent.mkdir(parents=True,exist_ok=True)
    temporary=target.with_suffix('.tmp')
    temporary.write_text(json.dumps(value,indent=2,allow_nan=False),encoding='utf-8')
    os.replace(temporary,target)


class RecoveryJournal:
    def __init__(self,directory,job,config,simulation,reference,*,service=None,stop_event=None,
                 spindle_inhibited=False,source_name=''):
        if type(spindle_inhibited) is not bool:
            raise ValueError('Spindle inhibition must be an explicit boolean')
        root=Path(directory); self.session=uuid.uuid4().hex
        self.directory=root/'runs'/self.session
        self.error=''; self._queue=queue.Queue(maxsize=1); self._closing=threading.Event()
        self._ready=threading.Event(); self._service=service
        self.last=dict(session=self.session,phase='Preparing',position=job.start,line=0,
            automatic_resume=False,positions_are='Checked start position; no execution status received')
        self._job=dict(version=4,session=self.session,created=datetime.now(timezone.utc).isoformat(),
            simulation=simulation,source=job.source,source_hash=job.source_hash,initial=job.source_start or job.start,
            offset=job.offset,reference=reference,config_signature=job.config_signature,
            machine_config=asdict(config),start_line=job.start_line,
            active_fixture=job.active_fixture,work_offsets=job.work_offsets or fixture_table(config,job.offset),
            automatic_resume=False,spindle_inhibited=spindle_inhibited,source_name=str(source_name))
        self._thread=threading.Thread(target=self._write,name='Run recovery record',daemon=True); self._thread.start()
        try:
            deadline=time.monotonic()+10
            while not self._ready.wait(.04):
                if stop_event is not None and stop_event.is_set(): raise RuntimeError('Stopped while preparing the recovery record')
                if service: service()
                if time.monotonic()>=deadline: raise OSError('Recovery record storage timed out; no motion was sent')
            self.check()
            if stop_event is not None and stop_event.is_set(): raise RuntimeError('Stopped while preparing the recovery record')
            atomic_json(root/'current.json',dict(version=4,session=self.session,job_checksum=self._job_checksum))
        except BaseException:
            self._closing.set()
            raise

    def check(self):
        if self.error: raise OSError('Recovery record could not be saved: '+self.error)

    def record(self,update):
        self.check()
        state=asdict(update)
        state.update(session=self.session,recorded=datetime.now(timezone.utc).isoformat(),automatic_resume=False,
            line_meaning='Latest submitted source line; queued motion may not have executed',
            positions_are='Simulated pulse counters' if self._job['simulation'] else 'Controller pulse counters, not encoder feedback')
        self._enqueue(state)

    def _enqueue(self,state):
        self.last=state
        try: self._queue.put_nowait(state)
        except queue.Full:
            try: self._queue.get_nowait()
            except queue.Empty: pass
            try: self._queue.put_nowait(state)
            except queue.Full: pass

    def _write(self):
        try:
            self._job_checksum=checksum(self._job)
            atomic_json(self.directory/'job.json',self._job)
            atomic_json(self.directory/'state.json',self.last)
        except Exception as exc: self.error=str(exc)
        finally: self._ready.set()
        while not self._closing.is_set() or not self._queue.empty():
            try: state=self._queue.get(timeout=.05)
            except queue.Empty: continue
            try: atomic_json(self.directory/'state.json',state)
            except Exception as exc: self.error=str(exc)

    def close(self,error=''):
        if error: self._enqueue({**self.last,'error':str(error),'automatic_resume':False})
        self._closing.set(); deadline=time.monotonic()+2
        while self._thread.is_alive() and time.monotonic()<deadline:
            self._thread.join(timeout=.04)
            if self._thread.is_alive() and self._service:
                try: self._service()
                except Exception as exc: self.error=self.error or str(exc)
        if self._thread.is_alive(): self.error='Recovery record writer did not finish'


def read_recovery(directory):
    directory=Path(directory)
    pointer=directory/'current.json'
    if pointer.exists():
        pointer_data=json.loads(pointer.read_text(encoding='utf-8')); session=pointer_data['session']
        if not isinstance(session,str) or len(session)!=32 or any(c not in '0123456789abcdef' for c in session):
            raise ValueError('Invalid recovery session identifier')
        directory=directory/'runs'/session
    else: session=None
    if not (directory/'state.json').exists() or not (directory/'job.json').exists():
        if session: raise ValueError('Recovery record is incomplete; the submitted line is unknown')
        return None
    job=json.loads((directory/'job.json').read_text(encoding='utf-8'))
    state=json.loads((directory/'state.json').read_text(encoding='utf-8'))
    verified=bool(session and pointer_data.get('job_checksum'))
    if job.get('version') in (3,4) and not verified: raise ValueError('Recovery setup checksum is missing')
    if verified and checksum(job)!=pointer_data['job_checksum']: raise ValueError('Recovery setup checksum does not match; source or coordinates changed')
    if session and (job.get('session')!=session or state.get('session')!=session):
        raise ValueError('Recovery program and status belong to different runs')
    if hashlib.sha256(job['source'].encode()).hexdigest()!=job['source_hash']:
        raise ValueError('Recovery source does not match its recorded checksum')
    config=MachineConfig(**job['machine_config']); config.validate()
    legacy_fixtures=job.get('version',1)<4 and not any(name in job['machine_config'] for name in ('active_fixture','work_offsets'))
    if legacy_fixtures:
        fields=('steps_per_mm','max_feed','acceleration','minimum','maximum','tool_lengths')
        signature=hashlib.sha256(json.dumps({k:getattr(config,k) for k in fields},sort_keys=True).encode()).hexdigest()
    else: signature=config_signature(config)
    if signature!=job['config_signature']: raise ValueError('Recovery machine configuration does not match its recorded signature')
    import math
    for name,value in [('initial',job['initial']),('offset',job['offset']),('reference',job['reference']),('position',state['position'])]:
        if not isinstance(value,(list,tuple)) or len(value)!=3 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in value):
            raise ValueError('Invalid recovery '+name)
    if type(state['line']) is not int or not 0<=state['line']<=len(job['source'].splitlines()): raise ValueError('Invalid recovery source line')
    if type(job['simulation']) is not bool: raise ValueError('Invalid recovery operating mode')
    if type(job.get('spindle_inhibited',False)) is not bool:
        raise ValueError('Invalid recovery spindle inhibition mode')
    if legacy_fixtures:
        normalized,_=normalize(job['source'])
        if any(k=='G' and 55<=float(v)<=59 for k,v in WORDS.findall(normalized)):
            raise ValueError('Legacy recovery has no verified offsets for its fixture selections')
        # Migrate only in memory after the old signature/checksum has passed.
        # Do not turn a legacy record into an approved multi-fixture setup.
        job={**job,'machine_config':asdict(config),'config_signature':config_signature(config),
            'active_fixture':'G54','work_offsets':fixture_table(config,job['offset'])}
        state={**state,'line':0,'phase':'Legacy fixture record — regenerate and review G54'}
    elif job.get('active_fixture')!=config.active_fixture or job.get('work_offsets')!=fixture_table(config,job['offset']):
        raise ValueError('Recovery fixture table does not match its recorded machine configuration and offset')
    if not session: state={**state,'line':0,'phase':'Legacy record — submitted line unverified'}
    # Default older records only after validating their original checksum.
    # Never rewrite the stored record or silently change its operating mode.
    job={**job,'spindle_inhibited':job.get('spindle_inhibited',False)}
    return dict(job=job,state=state,interrupted=state.get('phase')!='Complete',metadata_verified=verified,
        fixture_metadata_verified=verified and not legacy_fixtures,requires_fixture_review=legacy_fixtures)
