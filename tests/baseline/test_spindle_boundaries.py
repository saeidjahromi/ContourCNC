"""Original engine frames across spindle barriers, buffered native mock only."""
from dataclasses import replace
import queue
import time
import pytest
from contourcnc import execution
from contourcnc.execution import RunControl,run_live
from contourcnc.live_planner import LivePlanner,HELD,DONE
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from test_execution import hardware_fixture


SHORT_SOURCE='G21G90G17G94G49\nM5\nM3S9000\nG4P.2\nM3S18000\nG4P.2\nM5\nG4P.2\nM30\n'


def run_checked(monkeypatch,source,*,delay_ms=1,wait_seconds=.015,update=None,control=None,accept_limit=None,pulls=None):
    config=MachineConfig(); job=plan(source,config,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); generated=[]; accepted=[]; requests=[]; commands=[]; batches=[]; horizons=[]
    class Observe(LivePlanner):
        previous_flags=0
        def pull(self,**kwargs):
            assert not self.previous_flags&DONE
            if self.previous_flags&HELD: assert kwargs['action']==2
            if pulls is not None: pulls.append((kwargs['action'],kwargs['feed']))
            batch=super().pull(**kwargs); generated.extend(batch.frames)
            self.previous_flags=batch.flags
            assert len(generated)-len(accepted)<=127
            batches.append((len(batch.frames),batch.flags,batch.position,
                            batch.frames[0][4:] if batch.frames else (),batch.frames[-1][4:] if batch.frames else ()))
            return batch
    monkeypatch.setattr(execution,'LivePlanner',Observe)
    submit=backend.submit_frames; spindle=backend.spindle; state=[0,0.]
    transport_submit=backend.transport.submit
    def delayed_ack(frames,axes):
        result=transport_submit(frames,axes)
        # Python's Windows waitable timer avoids native Sleep's possible
        # 15.6 ms rounding. The FIFO and native expiry clock remain real.
        time.sleep(delay_ms/1000)
        return result
    backend.transport.submit=delayed_ack
    def send(frames,**kwargs):
        if accept_limit is not None:
            mock.pkm_accept(min(len(frames),accept_limit) if mock.pkm_queued()>=80 else -1)
        result=submit(frames,**kwargs); requests.append((len(frames),result))
        horizons.append(backend.diagnostics()['motion_horizon_us'])
        accepted.extend((*row[:3],*state) for row in frames[:result])
        return result
    def set_spindle(rpm,direction=1,**kwargs):
        assert mock.pkm_queued()==0, 'Spindle changed before the preceding motion drained'
        spindle(rpm,direction,**kwargs)
        state[:]=[1 if rpm and direction>0 else 3 if rpm else 0,rpm if rpm else 0.]
        commands.append((rpm,tuple(backend.status()['positions'])))
    backend.submit_frames=send; backend.spindle=set_spindle
    backend.commissioning=replace(backend.commissioning,spindle_start_delay=wait_seconds,spindle_stop_delay=wait_seconds)
    control=control or RunControl()
    try:
        mock.pkm_buffered_mode(128)
        run_live(job,config,[0,0,0],control,update or (lambda value:None),backend=backend)
        assert control.phase=='Complete' and backend.armed
        normalized=[(*row[:3],row[4] if row[4]&1 else 0,row[5] if row[4]&1 else 0.) for row in generated]
        assert accepted==normalized
        assert backend.diagnostics()['accepted_slots']==len(generated)
        final=backend.status()['positions']
        assert final[:3]==[round(job.end[i]*config.steps_per_mm[i]) for i in range(3)]
        assert final[3:]==[0]*5 and mock.pkm_queued()==0 and mock.pkm_pwm_value(5)==0 and mock.pkm_oc()&4==0
        return generated,requests,commands
    except BaseException:
        print('boundary trace',batches[-5:],requests[-8:],horizons[-8:],commands)
        raise
    finally: backend.close(); job.path.unlink(missing_ok=True)


@pytest.mark.parametrize('delay_ms,accept_limit',[(1,16),(4,None),(7,None)])
def test_spindle_only_short_barrier_remainder_completes_exact_frames(monkeypatch,delay_ms,accept_limit):
    generated,requests,commands=run_checked(monkeypatch,SHORT_SOURCE,delay_ms=delay_ms,accept_limit=accept_limit)
    assert all(not any(row[:3]) for row in generated)
    assert [rpm for rpm,_ in commands]==[0,9000,18000,0]
    if accept_limit: assert any(accepted<requested for requested,accepted in requests)


def test_moving_segments_around_spindle_changes_keep_original_frames_and_order(monkeypatch):
    source='G1X1F300\nM3S9000\nG1X3\nM3S18000\nG1Y1\nM5\nG1X4\nG4P.05\nM30\n'
    generated,_,commands=run_checked(monkeypatch,source,delay_ms=4)
    assert any(any(row[:3]) for row in generated)
    assert commands==[(0,(0,)*8),(9000,(200,0,0,0,0,0,0,0)),
                     (18000,(600,0,0,0,0,0,0,0)),(0,(600,200,0,0,0,0,0,0))]


def test_pause_and_override_received_during_spindle_wait_are_delivered(monkeypatch):
    control=RunControl(); paused=[]; requested=[]; resumed=[]; pulls=[]
    def update(value):
        if value.wait_message=='Spindle speed wait' and not requested:
            requested.append(1); control.override(200); assert control.pause()
        if value.phase=='Paused':
            paused.append(value.position); control.override(50); assert control.resume(); resumed.append(1)
    source='M3S9000\nG1X3F300\nM5\nG4P.05\nM30\n'
    generated,_,_=run_checked(monkeypatch,source,delay_ms=1,control=control,update=update,pulls=pulls)
    assert requested and len(paused)==len(resumed)==1 and control.feed==50
    assert (1,200) in pulls and (2,50) in pulls
    assert sum(row[0] for row in generated)==600


@pytest.mark.parametrize('injection',['stop','limit','checkpoint'])
def test_prefetch_abort_never_continues_or_replays(injection,monkeypatch):
    config=MachineConfig(); job=plan(SHORT_SOURCE,config,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); before=[]
    class Inject(LivePlanner):
        calls=0
        def pull(self,**kwargs):
            self.calls+=1
            if self.calls==2:
                assert not backend.status()['streaming'] and mock.pkm_queued()==0
                before.append(mock.pkm_submits())
                if injection=='stop':
                    def interrupted(**kwargs): control.stop.set(); raise queue.Empty
                    self._replies.get=interrupted
            batch=super().pull(**kwargs)
            if self.calls==2:
                if injection=='limit':
                    rows=list(batch.frames); rows[0]=(*rows[0][:2],1,*rows[0][3:])  # Positive Z exceeds max zero.
                    batch=replace(batch,frames=tuple(rows),position=(batch.position[0],batch.position[1],1))
                elif injection=='checkpoint': batch=replace(batch,position=(1,*batch.position[1:]))
            return batch
    monkeypatch.setattr(execution,'LivePlanner',Inject)
    try:
        mock.pkm_buffered_mode(128)
        match={'stop':'Stopped','limit':'soft limit','checkpoint':'differs from live planner'}[injection]
        with pytest.raises(RuntimeError,match=match):
            run_live(job,config,[0,0,0],control,lambda value:None,backend=backend)
        assert before and not backend.armed and backend.diagnostics()['stop_confirmed']
        assert backend.status()['positions']==[0]*8
        if injection!='checkpoint': assert mock.pkm_submits()==before[0]
        submits=mock.pkm_submits(); backend.status(); assert mock.pkm_submits()==submits
        assert mock.pkm_pwm_value(5)==0 and mock.pkm_oc()&4==0
    finally: backend.close(); job.path.unlink(missing_ok=True)
