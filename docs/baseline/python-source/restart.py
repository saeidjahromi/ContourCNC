"""Reviewed block restart using modal checkpoints produced by grblHAL itself."""
from dataclasses import dataclass
import hashlib, math, struct
from .planner import PlanError,plan,normalize,config_signature,fixture_table,WORDS
from .model import FIXTURES


@dataclass(frozen=True)
class RestartPoint:
    line: int
    position: tuple
    restore: str
    description: str


def _float32(value):
    return struct.unpack('<f',struct.pack('<f',value))[0]


def _checkpoint_position(state,config):
    # Match the core's float32 multiplication and lroundf, not Python's
    # tie-to-even round. A restart initializes the parser from pulse counts;
    # silently losing a fractional-step parser position changes later G91
    # moves and arc centers. Only accept positions that round-trip exactly
    # through that same float32 count-to-coordinate conversion.
    position=[]
    for axis in range(3):
        steps=_float32(config.steps_per_mm[axis])
        parser_position=_float32(state['position'][axis])
        pulses=_float32(parser_position*steps)
        count=math.floor(pulses+.5) if pulses>=0 else math.ceil(pulses-.5)
        if _float32(count/steps)!=parser_position:
            raise PlanError('This checkpoint contains a fractional-step parser position. Choose a block start exactly on the motor-step grid, or restart from the beginning; rounding it could change the remaining path.')
        position.append(count/config.steps_per_mm[axis])
    return tuple(position)


def restart_point(original,line,config,offset):
    if original.config_signature!=config_signature(config):
        raise PlanError('Machine, tool or fixture settings changed. Generate a fresh complete-file preview first.')
    if tuple(offset)!=original.offset:
        raise PlanError('Work offsets changed. Generate a fresh complete-file preview first.')
    if original.work_offsets and original.work_offsets!=fixture_table(config,offset):
        raise PlanError('Fixture offsets changed. Generate a fresh complete-file preview first.')
    if hashlib.sha256(original.source.encode()).hexdigest()!=original.source_hash:
        raise PlanError('The file differs from the checked program')
    normalized,mapping=normalize(original.source)
    if isinstance(line,bool) or line not in mapping: raise PlanError('Choose an executable source line, not a comment or blank line')
    states=original.source_parser_states or original.parser_states
    indices=[i for i,s in enumerate(states) if s['line']==line]
    if len(indices)!=1: raise PlanError('This line was not executed exactly once in the checked program')
    index=indices[0]
    state=dict(states[index-1]) if index else dict(position=original.source_start or original.start,motion=0,plane=0,inches=0,
        incremental=0,feed_mode=0,feed=0,spindle=0,rpm=0,tool_length_mode=0,tool=0,tool_length=[0,0,0],fixture=original.active_fixture)
    if state['feed_mode']!=0 or state['motion'] not in (0,10,20,30,800) or state['plane'] not in (0,1,2):
        raise PlanError('The checkpoint uses a modal state this restart workflow cannot restore')
    position=_checkpoint_position(state,config)
    if config.soft_limits_enabled and not all(config.minimum[i]<=position[i]<=config.maximum[i] for i in range(3)):
        raise PlanError('The required restart position is outside the machine travel')
    fixture=state.get('fixture')
    if fixture not in FIXTURES:
        raise PlanError('The checkpoint has no supported fixture metadata. Generate a fresh complete-file preview with the current engine.')
    lines=['G21G90G94',fixture,f'G{17+state["plane"]}']
    if state.get('tool'): lines.append(f'T{state["tool"]}M6')
    # The native checkpoint contains the installed tool, not a pending T
    # selection. Preserve selection without treating T alone as a tool change.
    selected=state.get('tool',0)
    for block,source_line in zip(normalized.splitlines(),mapping):
        if source_line>=line: break
        for key,value in WORDS.findall(block):
            if key=='T': selected=int(float(value))
    state['selected_tool']=selected
    if selected and selected!=state.get('tool',0): lines.append(f'T{selected}')
    length=state.get('tool_length',[0,0,0])
    if any(abs(v)>1e-9 for v in length[:2]): raise PlanError('Restart supports Z tool lengths only')
    lines.append(f'G43.1Z{length[2]:.9f}' if state.get('tool_length_mode') else 'G49')
    if state['feed']>0: lines.append(f'F{state["feed"]:.9f}')
    # S is modal even while M5 is active. A later M3 may omit S entirely.
    lines.append(f'S{state["rpm"]:.9f}'+(('M4' if state['spindle']&2 else 'M3') if state['spindle']&1 else 'M5'))
    lines.append('G20' if state['inches'] else 'G21')
    lines.append('G91' if state['incremental'] else 'G90')
    # G2/G3 alone is not a valid arc in grblHAL. Restore motion by prefixing the
    # first source block only when it does not select its own motion mode.
    lines.append('G80' if state['motion']==800 else f'G{state["motion"]//10}' if state['motion'] in (0,10) else 'G1')
    description=f'{fixture}, {"inches" if state["inches"] else "mm"}, {"incremental" if state["incremental"] else "absolute"}, G{17+state["plane"]}, feed {state["feed"]:g} mm/min, spindle {state["rpm"] if state["spindle"]&1 else 0:g} rpm'
    return RestartPoint(line,position,'\n'.join(lines),description),state


def restart_plan(original,line,config,offset,feed_percent=100,*,stop_event=None,service=None):
    point,state=restart_point(original,line,config,offset)
    rows=original.source.splitlines()
    # Suffix preflight is deliberately independent. Make a pending selection
    # explicit on its M6 block so a valid T / M6 split is accepted there too.
    normalized,mapping=normalize(original.source)
    for block,source_line in zip(normalized.splitlines(),mapping):
        if source_line<line: continue
        words=WORDS.findall(block)
        if state['selected_tool'] and any(k=='M' and float(v)==6 for k,v in words) and not any(k=='T' for k,v in words):
            rows[source_line-1]=f'T{state["selected_tool"]} '+rows[source_line-1]
    if state['motion'] in (20,30):
        normalized,mapping=normalize('\n'.join(rows[line-1:]))
        for block,relative in zip(normalized.splitlines(),mapping):
            words=WORDS.findall(block)
            if any(k=='G' and float(v) in (0,1,2,3,80) for k,v in words): break
            # Feed, spindle, dwell and pause blocks must stay nonmotion blocks.
            if any(k in 'XYZIJKR' for k,v in words):
                rows[line+relative-2]=f'G{state["motion"]//10} '+rows[line+relative-2]
                break
    suffix='\n'*(line-1)+'\n'.join(rows[line-1:])+'\n'
    result=plan(suffix,config,point.position,offset,feed_percent,restore=point.restore,stop_event=stop_event,service=service)
    result.execution_source=suffix; result.source=original.source; result.source_hash=original.source_hash
    result.source_start=original.source_start or original.start
    result.source_parser_states=original.source_parser_states or original.parser_states
    result.tool_numbers=original.tool_numbers; result.start_line=line
    return result,point


def require_restart_position(point,current,config):
    if len(current)!=3 or any(not math.isfinite(v) for v in current): raise PlanError('Invalid current position')
    if any(abs(current[i]-point.position[i])>.51/config.steps_per_mm[i] for i in range(3)):
        xyz='  '.join(f'{a} {v:.3f}' for a,v in zip('XYZ',point.position))
        raise PlanError('Position at the reviewed block start before running: '+xyz+' mm. No automatic approach is made.')
