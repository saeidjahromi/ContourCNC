"""Refill pacing retains native FIFO timing and all original engine frames."""
import math
import time
import pytest
from contourcnc.execution import RunControl,run_live
from contourcnc.live_planner import LivePlanner,DONE
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from test_execution import hardware_fixture


def test_refills_use_full_packets_and_preserve_original_motion():
    cfg=MachineConfig(); source='G1X5F300\nG1X0\nG4P1\nM30\n'
    job=plan(source,cfg,[0,0,0],[0,0,0]); expected=[]
    with LivePlanner(job.execution_source or source,cfg,job.start,job.offset,100,job.restore,
                     prepared_code=job.prepared_code or None) as engine:
        while True:
            batch=engine.pull(frames=64)
            expected.extend(tuple(row[:3]) for row in batch.frames)
            if batch.flags&DONE: break
    backend,mock=hardware_fixture(); submit=backend.transport.submit
    packets=[]; accepted=[]
    def delayed(frames,axes):
        count=submit(frames,axes)
        packets.append((len(frames),count)); accepted.extend(tuple(row[:3]) for row in frames[:count])
        time.sleep(.001)
        return count
    backend.transport.submit=delayed
    try:
        mock.pkm_buffered_mode(128)
        control=RunControl(); run_live(job,cfg,[0,0,0],control,lambda value:None,backend=backend)
        assert control.phase=='Complete' and accepted==expected
        # At most four packets per64 slots (three full/suffix packets plus
        # scheduling headroom), instead of attempting hundreds of full-FIFO writes.
        assert len(packets)<=4*math.ceil(len(expected)/64)
        assert backend.status()['positions']==[0]*8 and mock.pkm_queued()==0
    finally: backend.close();job.path.unlink(missing_ok=True)


def test_stop_during_refill_wait_never_submits_another_packet(monkeypatch):
    from contourcnc import execution
    cfg=MachineConfig(); job=plan('G1X5F300\nM30\n',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); stopped=[]
    wait=execution._motion_wait
    def interrupt(stop_event,timeout):
        if timeout is not None and 0<timeout<=.005 and backend.diagnostics()['motion_horizon_us']>100000:
            stopped.append(mock.pkm_submits());control.stop.set()
            return True
        return wait(stop_event,timeout)
    monkeypatch.setattr(execution,'_motion_wait',interrupt)
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError,match='Stopped'):
            run_live(job,cfg,[0,0,0],control,lambda value:None,backend=backend)
        assert stopped and mock.pkm_submits()==stopped[0]
        assert not backend.armed and backend.diagnostics()['stop_confirmed']
        assert mock.pkm_queued()==0 and mock.pkm_pwm_value(5)==0 and mock.pkm_oc()&4==0
    finally: backend.close();job.path.unlink(missing_ok=True)
