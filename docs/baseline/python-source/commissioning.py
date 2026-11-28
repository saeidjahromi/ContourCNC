"""Small supervised tests, separate from normally commissioned machining."""
from __future__ import annotations
import copy
from dataclasses import replace
from pathlib import Path
import json, time
from .planner import plan
from .pokeys import Commissioning


def first_jog_plan(config,positions,axis,direction,slots,distance=0.1,feed=30.):
    """Use the original planner for an explicitly sized and paced test move."""
    if axis not in (0,1,2) or direction not in (-1,1) or not 3<=slots<=8 or len(positions)<slots:
        raise ValueError('Invalid first-jog axis, direction or controller slots')
    cfg=copy.deepcopy(config)
    cfg.validate()
    if distance not in (0.1,1.,20.):
        raise ValueError('Choose an explicit test distance of 0.1, 1 or 20 mm')
    pulse_limit=round(distance*cfg.steps_per_mm[axis])
    if not 1<=pulse_limit<=3200 or abs(pulse_limit/cfg.steps_per_mm[axis]-distance)>1e-9:
        raise ValueError('Requested test distance must be exact and at most 3200 pulses')
    frame_limit=2000 if distance==0.1 else 60000
    if feed not in (30.,300.): raise ValueError('Choose a test feed of 30 or 300 mm/min')
    min_spacing=10 if feed==30 else 1
    feed=min(feed,(80 if min_spacing==10 else 800)*60/cfg.steps_per_mm[axis],cfg.max_feed[axis])
    initial=[positions[i]/cfg.steps_per_mm[i] for i in range(3)]
    # Before reference, pulse counters are not machine coordinates. Bound
    # this explicit commissioning step relative to its current counters,
    # just as the coordinated air tests do. Preserve the real machine setup.
    target=initial.copy(); target[axis]+=direction*distance
    cfg.minimum=[min(a,b)-1/cfg.steps_per_mm[i] for i,(a,b) in enumerate(zip(initial,target))]
    cfg.maximum=[max(a,b)+1/cfg.steps_per_mm[i] for i,(a,b) in enumerate(zip(initial,target))]
    job=plan(f'G21G91G1{"XYZ"[axis]}{direction*distance:.10f}F{feed:.10f}\n',cfg,initial,[0,0,0])
    try:
        frames=[]; pulse_slots=[]; total=0
        for index,row in enumerate(job.frames()):
            if row[4]&1 or row[5] or any(row[i] for i in range(3) if i!=axis):
                raise ValueError('First-jog planner produced another axis or spindle command')
            if row[axis] not in (0,direction):
                raise ValueError('First-jog pulse direction or rate differs from the request')
            if row[axis]: pulse_slots.append(index); total+=1
            frames.append(tuple(row[:3])+(0,)*(slots-3))
        if not 1<=len(frames)<=frame_limit or total!=pulse_limit or any(b-a<min_spacing for a,b in zip(pulse_slots,pulse_slots[1:])):
            raise ValueError('First-jog plan exceeds the adapter test limits')
        return frames,job
    except Exception:
        job.path.unlink(missing_ok=True)
        raise


def run_first_jog_check(backend,config,axis,direction,stop_event,report_path: Path,*,
                       physical_estop_confirmed=False,saved_setup_reviewed=False,
                       clearance_confirmed=False,fault_inputs_reviewed=False,distance=0.1,feed=30.):
    """An explicitly approved test; no normal commissioning flags are saved."""
    if not all((physical_estop_confirmed,saved_setup_reviewed,clearance_confirmed,fault_inputs_reviewed)):
        raise ValueError('Review the independent E-stop, saved setup, fault inputs and clearance before a first jog')
    report={'axis':'XYZ'[axis],'direction':direction,'serial':config.device_serial,'passed':False,
            'requested_distance_mm':distance,'requested_feed_mm_min':feed,
            'physical_direction_and_distance_verified':False,'started_local':time.strftime('%Y-%m-%d %H:%M:%S')}
    job=None
    try:
        if stop_event.is_set(): raise RuntimeError('First motion test cancelled before preparation')
        before=backend.status(); snapshot=backend.configuration()
        frames,job=first_jog_plan(config,before['positions'],axis,direction,snapshot['axes'],distance,feed)
        pulse_limit=round(distance*config.steps_per_mm[axis]); frame_limit=2000 if distance==0.1 else 60000
        report.update(before=before,planned_pulses=pulse_limit,planned_duration=job.duration)
        expected=Commissioning(config.device_serial,snapshot['fingerprint'],axes=snapshot['axes'],
            physical_estop_verified=True,fault_inputs_reviewed=True,**config.fault_input_setup,**config.spindle_setup)
        if stop_event.is_set(): raise RuntimeError('First motion test cancelled before preparation')
        prepared=backend.prepare_configuration(expected)
        expected=replace(expected,fingerprint=prepared['fingerprint'])
        if stop_event.is_set(): raise RuntimeError('First motion test cancelled before movement')
        final=backend.first_jog(expected,frames,axis=axis,saved_setup_reviewed=True,stop_event=stop_event,
                                pulse_limit=pulse_limit,frame_limit=frame_limit,min_pulse_spacing=10 if feed==30 else 1)
        report['after']=final
        target=before['positions'].copy(); target[axis]+=pulse_limit*direction
        if final['positions']!=target: raise RuntimeError('First-jog counters differ from the planned move')
        report['passed']=True
        return final
    except Exception as exc:
        report['error']=str(exc); raise
    finally:
        try: backend.disconnect()
        except Exception as exc:
            report['disconnect_error']=str(exc); report['passed']=False; raise
        finally:
            if job: job.path.unlink(missing_ok=True)
            report_path.parent.mkdir(parents=True,exist_ok=True)
            report_path.write_text(json.dumps(report,indent=2),encoding='utf-8')
