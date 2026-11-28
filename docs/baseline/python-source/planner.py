"""grblHAL drives all executed geometry. This module only gates the v0.1
supported language, launches the native planner and checks its pulse output.
No independent G-code interpreter is used for the preview.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from pathlib import Path
import hashlib, json, math, re, struct, subprocess, tempfile, time
from .model import MachineConfig, resources, data_directory, FIXTURES

RECORD = struct.Struct('<iiiIIf')
WORDS = re.compile(r'([A-Z])([+-]?(?:\d+(?:\.\d*)?|\.\d+))')
SUPPORTED_G = {0.,1.,2.,3.,4.,17.,18.,19.,20.,21.,40.,43.,49.,54.,55.,56.,57.,58.,59.,80.,90.,91.,91.1,94.}
SUPPORTED_M = {0.,2.,3.,4.,5.,6.,30.}

class PlanError(ValueError): pass

def normalize(source: str) -> tuple[str, list[int]]:
    """Do not silently ignore macros, tool changes, offsets, or output commands."""
    out, mapping = [], []; tool=None; changed=False; operation=False
    for number, raw in enumerate(source.splitlines(), 1):
        text=[]; comment=False
        for ch in raw.upper():
            if ch==';' and not comment: break
            if ch=='(':
                if comment: raise PlanError(f'Line {number}: nested comments are not supported')
                comment=True
            elif ch==')':
                if not comment: raise PlanError(f'Line {number}: unmatched comment end')
                comment=False
            elif not comment: text.append(ch)
        if comment: raise PlanError(f'Line {number}: unclosed comment')
        line=''.join(text).strip()
        if not line or line == '%': continue
        compact = re.sub(r'\s+', '', line)
        if WORDS.sub('', compact): raise PlanError(f'Line {number}: unsupported syntax or macro: {raw.strip()}')
        for letter, value in WORDS.findall(compact):
            v = float(value)
            if not math.isfinite(v): raise PlanError(f'Line {number}: nonfinite value')
            if letter not in 'NGMXYZIJKRFSPTH': raise PlanError(f'Line {number}: {letter} words are not supported in this three-axis build')
            if letter == 'G' and v not in SUPPORTED_G: raise PlanError(f'Line {number}: G{value} is not supported in this build')
            if letter == 'M' and v not in SUPPORTED_M:
                raise PlanError(f'Line {number}: M{value} requires an unsupported operation (tool change, pause, coolant or macro). Split the program into explicitly prepared operations.')
            if letter == 'S' and not 0 <= v <= 24000: raise PlanError(f'Line {number}: spindle RPM must be 0–24000')
            if letter in 'TH' and (v!=int(v) or not 1<=v<=32): raise PlanError(f'Line {number}: tool numbers must be 1–32')
        words=WORDS.findall(compact)
        selected=[int(float(v)) for k,v in words if k=='T']
        if selected:
            if tool is not None and selected[0]!=tool: raise PlanError(f'Line {number}: split multiple tools into separately prepared files')
            tool=selected[0]
        if any(k=='M' and float(v)==6 for k,v in words):
            if tool is None or changed or operation or any(k in 'XYZ' or k=='M' and float(v) in (3,4) for k,v in words):
                raise PlanError(f'Line {number}: M6 requires one selected tool before any motion or spindle start')
            changed=True
        operation|=any(k in 'XYZ' or k=='M' and float(v) in (3,4) for k,v in words)
        # The execution wrapper assigns the original editor line as its N word.
        out.append(re.sub(r'N[+-]?(?:\d+(?:\.\d*)?|\.\d+)', '', compact))
        mapping.append(number)
    if not out: raise PlanError('The file contains no G-code')
    return '\n'.join(out) + '\n', mapping

@dataclass
class MotionPlan:
    path: Path
    frame_count: int
    start: tuple[float, float, float]
    end: tuple[float, float, float]
    points: list[tuple[float, float, float]]
    point_frames: list[int]
    minimum: tuple[float, float, float]
    maximum: tuple[float, float, float]
    source_hash: str
    offset: tuple[float, float, float]
    feed_percent: int
    spindle_used: bool
    source: str = ''
    parser_states: list[dict] = field(default_factory=list)
    spindle_peak_rpm: float = 0.
    spindle_ccw: bool = False
    execution_source: str = ''
    restore: str = ''
    config_signature: str = ''
    tool_numbers: tuple = ()
    start_line: int = 1
    prepared_code: str = ''
    source_start: tuple = ()
    source_parser_states: list[dict] = field(default_factory=list)
    limits_checked: bool = True
    limit_violations: list[str] = field(default_factory=list)
    active_fixture: str = 'G54'
    work_offsets: dict = field(default_factory=dict)

    @property
    def duration(self): return self.frame_count / 1000.

    def frames(self):
        with self.path.open('rb') as f:
            if f.read(8) != b'CTPLAN01': raise PlanError('Invalid motion plan header')
            while chunk := f.read(RECORD.size * 4096):
                if len(chunk) % RECORD.size: raise PlanError('Truncated motion plan')
                yield from RECORD.iter_unpack(chunk)


def config_signature(config):
    fields=('enabled_axes','steps_per_mm','max_feed','acceleration','minimum','maximum','tool_lengths')
    values={k:getattr(config,k) for k in fields}
    if not config.soft_limits_enabled:values['soft_limits_enabled']=False
    if config.tool_length_mode!='table':
        values.update(tool_length_mode=config.tool_length_mode,tool_lengths=config.effective_tool_lengths())
    values.update(active_fixture=config.active_fixture,work_offsets=config.get_work_offsets())
    return hashlib.sha256(json.dumps(values,sort_keys=True).encode()).hexdigest()


def fixture_table(config,offset):
    table=config.get_work_offsets()
    if len(offset)!=3 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in offset):
        raise PlanError('Invalid work offset')
    table[config.active_fixture]=list(offset)
    return table


def program_input(source,offset,restore='',tool_lengths=None,*,work_offsets=None,active_fixture='G54'):
    code,mapping=normalize(source)
    if active_fixture not in FIXTURES: raise PlanError('Choose a fixture from G54 to G59')
    table={name:[0.,0.,0.] for name in FIXTURES} if work_offsets is None else {k:list(v) for k,v in work_offsets.items()}
    if set(table)!=set(FIXTURES): raise PlanError('Work offset table must contain exactly G54 to G59')
    table[active_fixture]=list(offset)
    if any(len(v)!=3 or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in v) for v in table.values()):
        raise PlanError('Invalid work offset table')
    prefix='N0G21G90G17G94\n'
    for number,name in enumerate(FIXTURES,1):
        prefix+=f'N0G10L2P{number}'+''.join(f'{a}{v:.9f}' for a,v in zip('XYZ',table[name]))+'\n'
    prefix+=f'N0{active_fixture}\n'
    for tool,length in (tool_lengths or {}).items(): prefix+=f'N0G10L1P{int(tool)}Z{length:.9f}\n'
    if restore: prefix+='\n'.join('N0'+line for line in restore.splitlines() if line.strip())+'\n'
    numbered='\n'.join(f'N{line}{code_line}' for line,code_line in zip(mapping,code.splitlines()))
    return prefix+numbered+'\nN0M5\n',mapping

def plan(source: str, config: MachineConfig, initial, offset, feed_percent=100, enforce_limits=True,*,restore='',service=None,stop_event=None,allow_limit_preview=False,planning_timeout=180) -> MotionPlan:
    config.validate()
    if isinstance(feed_percent,bool) or not isinstance(feed_percent,int) or not 10<=feed_percent<=200:
        raise PlanError('Feed override must be an integer from 10 to 200 percent')
    if len(initial)!=3 or len(offset)!=3 or any(not math.isfinite(v) for v in (*initial,*offset)):
        raise PlanError('Invalid starting coordinates')
    normalized,_=normalize(source)
    tools=tuple(sorted({int(float(v)) for k,v in WORDS.findall(normalized) if k in 'TH'}))
    tool_lengths=config.effective_tool_lengths()
    for tool in tools:
        if str(tool) not in tool_lengths: raise PlanError(f'Tool {tool}: enter its Z length in Tool settings, or select Touch off installed cutter when work Z is set with that cutter')
    if any(tool_lengths.values()):
        for block in normalized.splitlines():
            words=WORDS.findall(block)
            if any(k=='G' and float(v) in (43,49) for k,v in words) and any(k in 'XYZ' for k,v in words):
                raise PlanError('Put G43 H… or G49 on a separate line before motion when using nonzero tool lengths; this engine applies the new length after calculating same-block coordinates')
    if any(k=='G' and float(v)==43 for k,v in WORDS.findall(normalized)) and not tools and not restore:
        raise PlanError('G43 requires an explicit reviewed T or H tool number')
    offsets=fixture_table(config,offset)
    code, mapping = program_input(source,offset,restore,tool_lengths,work_offsets=offsets,active_fixture=config.active_fixture)
    initial_counts=[round(initial[i]*config.steps_per_mm[i]) for i in range(3)]
    if any(not -2147483648<=v<=2147483647 for v in initial_counts): raise PlanError('Starting counts exceed the controller range')
    initial=[initial_counts[i]/config.steps_per_mm[i] for i in range(3)]
    engine = resources() / 'bin/contour-engine.exe'
    cache = data_directory() / 'plans'; cache.mkdir(exist_ok=True)
    fd, output_name = tempfile.mkstemp(suffix='.ctplan', dir=cache)
    import os
    os.close(fd)
    output = Path(output_name)
    try:
        with tempfile.TemporaryDirectory(prefix='contour-plan-') as scratch:
            src = Path(scratch) / 'program.nc'; src.write_text(code, encoding='ascii')
            metadata=Path(scratch)/'parser-states.jsonl'
            cmd = [str(engine), str(src), str(output), *map(str,config.steps_per_mm), *map(str,config.max_feed),
                   *map(str,config.acceleration), *map(str,initial_counts), str(feed_percent),str(metadata)]
            with subprocess.Popen(cmd,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,creationflags=0x08000000) as process:
                deadline=time.monotonic()+planning_timeout
                try:
                    while True:
                        if stop_event is not None and stop_event.is_set(): raise PlanError('Planning stopped; no motion was sent')
                        if time.monotonic()>=deadline: raise PlanError('Planning timed out; no motion was sent')
                        try: stdout,stderr=process.communicate(timeout=min(.04 if service or stop_event is not None else planning_timeout,max(.001,deadline-time.monotonic()))); break
                        except subprocess.TimeoutExpired:
                            if service: service()
                except BaseException:
                    process.kill(); process.communicate(); raise
            if process.returncode:
                detail = (stderr or stdout or f'Native engine exit {process.returncode}').strip()
                match = re.search(r'Line (\d+)',detail)
                if match:
                    # The host's input_line-1 is zero-based; subtract only
                    # the generated prefix, then map to editor line numbers.
                    idx = int(match[1])-(len(code.splitlines())-len(mapping)-1)
                    if 0 <= idx < len(mapping): detail = detail.replace(match[0],f'Source line {mapping[idx]}',1)
                raise PlanError(detail)
            states=[json.loads(line) for line in metadata.read_text().splitlines() if line]
        size = output.stat().st_size
        if size < 8 or (size-8)%RECORD.size: raise PlanError('The planner produced an incomplete file')
        count = (size-8)//RECORD.size
        position = [round(initial[i]*config.steps_per_mm[i]) for i in range(3)]
        lo=list(initial); hi=list(initial); points=[tuple(initial)]; indices=[0]; spindle=False
        stride=max(1, count//30000)
        result=MotionPlan(output,count,tuple(initial),tuple(initial),points,indices,tuple(lo),tuple(hi),
                          hashlib.sha256(source.encode()).hexdigest(),tuple(offset),feed_percent,False,source,states)
        result.restore=restore; result.config_signature=config_signature(config); result.tool_numbers=tools; result.prepared_code=code; result.source_start=tuple(initial)
        result.active_fixture=config.active_fixture; result.work_offsets=offsets
        next_service=time.monotonic()+.04
        for n,row in enumerate(result.frames()):
            if any(row[axis] and not config.enabled_axes[axis] for axis in range(3)):
                raise PlanError('Program moves a disabled motor; enable it in Motor settings before running')
            if n%2048==0:
                if stop_event is not None and stop_event.is_set(): raise PlanError('Planning stopped; no motion was sent')
                if service and time.monotonic()>=next_service: service(); next_service=time.monotonic()+.04
            if row[4] & ~3 or not math.isfinite(row[5]) or not 0<=row[5]<=24000: raise PlanError('Invalid spindle event in plan')
            spindle |= bool(row[4]&1)
            if row[4]&1: result.spindle_peak_rpm=max(result.spindle_peak_rpm,row[5])
            result.spindle_ccw |= row[4]&3==3
            for axis in range(3):
                if abs(row[axis])>125: raise PlanError('Pulse rate exceeds the conservative per-slot hardware limit')
                position[axis]+=row[axis]
            mm=tuple(position[i]/config.steps_per_mm[i] for i in range(3))
            for i in range(3):
                lo[i]=min(lo[i],mm[i]); hi[i]=max(hi[i],mm[i])
                tolerance=0.51/config.steps_per_mm[i]
                if config.soft_limits_enabled and enforce_limits and not allow_limit_preview and not config.minimum[i]-tolerance<=mm[i]<=config.maximum[i]+tolerance:
                    raise PlanError(f'{"XYZ"[i]} soft limit: planned {mm[i]:.3f} mm, allowed {config.minimum[i]:g} to {config.maximum[i]:g}')
            if n%stride==0 and mm!=points[-1]: points.append(mm); indices.append(n)
        result.end=tuple(position[i]/config.steps_per_mm[i] for i in range(3))
        if result.end!=points[-1]: points.append(result.end); indices.append(max(0,count-1))
        result.minimum=tuple(lo); result.maximum=tuple(hi); result.spindle_used=spindle
        result.limit_violations=[f'{"XYZ"[i]} path {lo[i]:.3f} to {hi[i]:.3f} mm; allowed {config.minimum[i]:g} to {config.maximum[i]:g}'
            for i in range(3) if lo[i]<config.minimum[i]-.51/config.steps_per_mm[i] or hi[i]>config.maximum[i]+.51/config.steps_per_mm[i]]
        result.limits_checked=bool(enforce_limits and (not config.soft_limits_enabled or not result.limit_violations))
        return result
    except BaseException:
        output.unlink(missing_ok=True)
        raise
