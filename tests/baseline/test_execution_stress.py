"""Offline integration stress: original planner + native simulated PoKeys only."""
from collections import deque
from dataclasses import replace
from pathlib import Path
import ctypes
import math
import queue
import time

import pytest

from contourcnc.execution import JogControl, RunControl, run_live
from contourcnc.keyboard_jog import jog_target
from contourcnc.live_planner import LivePlanner, DONE
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.pokeys import Commissioning, CtypesTransport, PoKeysBackend, PoKeysError
from test_execution import hardware_fixture

ROOT=Path(__file__).resolve().parents[1]


def dense_source(segments=320):
    """Tiny coordinated changes, all inside a 2 mm square below Z zero."""
    rows=['G21 G90 G17 G94', 'G1 X1 Y1 Z-1 F600']
    for i in range(1,segments+1):
        angle=2*math.pi*i/80
        rows.append(f'G1 X{1+.4*math.cos(angle):.6f} Y{1+.4*math.sin(angle):.6f} Z{-1+.2*math.sin(angle/2):.6f}')
    rows.append('G1 X1 Y1 Z-1')
    return '\n'.join(rows)+'\n'


def usb_mock():
    """The explicitly loaded mock DLL never opens USB/HID or any socket."""
    transport=CtypesTransport(ROOT/'native/bin/ContourPoKeysMock.dll')
    mock=ctypes.CDLL(str(ROOT/'native/bin/PoKeysMock.dll')); mock.pkm_reset()
    backend=PoKeysBackend(transport); backend.connect_usb(12345)
    mock.pkm_axes(8)
    expected=Commissioning(12345,backend.configuration()['fingerprint'],axes=8,
        physical_estop_verified=True,direction_and_scale_verified=True,fault_inputs_reviewed=True)
    backend.verify_configuration(expected); backend.arm()
    return backend,mock


def test_live_stream_respects_usb_packet_capacity():
    cfg=MachineConfig(); job=plan('G1X.2F300',cfg,[0,0,0],[0,0,0])
    backend,mock=usb_mock(); requested=[]
    submit=backend.submit_frames
    def record(frames,**kwargs):
        requested.append(len(frames)); return submit(frames,**kwargs)
    backend.submit_frames=record
    try:
        mock.pkm_buffered_mode(128)
        capacity=backend.status()['max_batch']
        assert capacity==3
        control=RunControl()
        run_live(job,cfg,[0,0,0],control,lambda update:None,backend=backend)
        assert control.phase=='Complete' and backend.armed
        assert requested and max(requested)<=capacity
        assert backend.status()['positions']==[40]+[0]*7
    finally:
        backend.close(); job.path.unlink(missing_ok=True)


def test_jog_release_at_full_fifo_drains_then_allows_immediate_next_gesture():
    cfg=MachineConfig(); backend,mock=hardware_fixture()
    try:
        mock.pkm_buffered_mode(128)
        for direction in (1,-1,1,-1):
            initial=tuple(v/cfg.steps_per_mm[i] for i,v in enumerate(backend.status()['positions'][:3]))
            control=JogControl(); release=[]; requests=[]; forced_partial=[]; submit=backend.submit_frames
            def record(frames,**kwargs):
                # Pacing now normally leaves room for a full packet. Still
                # exercise a partial acknowledgement after release explicitly.
                if release and not forced_partial and len(frames)>1:
                    mock.pkm_accept(len(frames)//2); forced_partial.append(1)
                try: accepted=submit(frames,**kwargs)
                finally: mock.pkm_accept(-1)
                requests.append((len(frames),accepted))
                if not release and mock.pkm_queued()>=120:
                    release.append(backend.status()['positions'][0]); control.release()
                return accepted
            backend.submit_frames=record
            updates=[]
            def update(value):
                updates.append(value); control.keep_alive()
            run_live(jog_target(cfg,initial,0,direction,300),cfg,[0,0,0],control,update,backend=backend)
            backend.submit_frames=submit
            final=backend.status()
            assert release and control.phase=='Complete' and backend.armed and not backend.held
            assert final['positions'][1:]==[0]*7 and mock.pkm_queued()==0
            # 128 queued + <=64 not-yet-accepted slots, then 5 mm/s at 50 mm/s²
            # deceleration gives <1.3 mm; retain a small scheduling/rounding margin.
            assert abs(final['positions'][0]-release[0])/cfg.steps_per_mm[0]<1.5
            assert any(accepted<requested for requested,accepted in requests)
            assert updates[-1].position[0]==final['positions'][0]/cfg.steps_per_mm[0]
    finally: backend.close()


def test_stop_during_jog_hold_never_unlocks_or_submits_another_segment():
    cfg=MachineConfig(); backend,mock=hardware_fixture(); control=JogControl(); stopped=[]
    step=backend.transport.hold_step
    def stop_drain():
        result=step()
        stopped.append(mock.pkm_submits()); control.stop.set()
        return result
    backend.transport.hold_step=stop_drain
    def update(value):
        control.keep_alive()
        if value.position[0]>.1: control.release()
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError):
            run_live(jog_target(cfg,[0,0,0],0,1,300),cfg,[0,0,0],control,update,backend=backend)
        assert stopped and mock.pkm_submits()==stopped[-1]
        assert not backend.armed and not control.resume()
        assert backend.diagnostics()['reference_invalidated']
    finally: backend.close()


def test_live_stop_failure_is_reported_as_unconfirmed_shutdown_without_motion_replay():
    cfg=MachineConfig(); job=plan('G1X2F300',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); submit=backend.submit_frames
    stop_requests=[]; disarm=backend.transport.disarm
    def stop_after_ack(frames,**kwargs):
        accepted=submit(frames,**kwargs); control.stop.set(); return accepted
    backend.submit_frames=stop_after_ack
    def record_stop():
        stop_requests.append(True); return disarm()
    backend.transport.disarm=record_stop
    try:
        mock.pkm_buffered_mode(128); mock.pkm_refuse_stop(1)
        events_before=mock.pkm_event_count()
        with pytest.raises(RuntimeError,match='STOP/OFF could not be confirmed.*physical E-stop'):
            run_live(job,cfg,[0,0,0],control,lambda value:None,backend=backend)
        events=[mock.pkm_event(i) for i in range(events_before,mock.pkm_event_count())]
        # The native disarm retains its best-effort OFF/STOP cleanup policy.
        # Execution invokes it once and never replays motion or rearms.
        assert len(stop_requests)==1 and events.count(3)>=1 and 9 not in events
        assert mock.pkm_submits()==1
        assert backend.faulted and not backend.armed
        assert not backend.diagnostics()['stop_confirmed']
    finally:
        mock.pkm_refuse_stop(0); backend.close(); job.path.unlink(missing_ok=True)


def test_planner_response_timeout_aborts_before_replaying_accepted_frames(monkeypatch):
    from contourcnc import execution
    cfg=MachineConfig(); job=plan('G1X10F300',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); interrupted=[]
    class MissingReply(LivePlanner):
        pulls=0
        def pull(self,**kwargs):
            self.pulls+=1
            if self.pulls==3:
                interrupted.append((mock.pkm_submits(),time.monotonic()))
                def unavailable(*,timeout):
                    time.sleep(timeout); raise queue.Empty
                # The actual grblHAL process still runs. Hide its reply to
                # exercise the real bounded wait and watchdog-service path.
                self._replies.get=unavailable
            return super().pull(**kwargs)
    monkeypatch.setattr(execution,'LivePlanner',MissingReply)
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError,match='did not return|buffer'):
            run_live(job,cfg,[0,0,0],control,lambda value:None,backend=backend)
        assert interrupted and mock.pkm_submits()==interrupted[0][0]
        assert time.monotonic()-interrupted[0][1]<.5
        assert not backend.armed and backend.diagnostics()['reference_invalidated']
    finally: backend.close(); job.path.unlink(missing_ok=True)


def test_stop_wins_over_queued_resume_and_override_at_native_hold():
    cfg=MachineConfig(); job=plan('G1X5F300',cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); stopped=[]
    def update(value):
        if value.phase=='Running' and value.position[0]>.1: control.pause()
        if value.phase=='Paused':
            stopped.append((mock.pkm_submits(),backend.status()['positions']))
            control.override(200); assert control.resume(); control.stop.set()
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError,match='Stopped'):
            run_live(job,cfg,[0,0,0],control,update,backend=backend)
        assert stopped and mock.pkm_submits()==stopped[-1][0]
        assert backend.status()['positions']==stopped[-1][1]
        assert not backend.armed and control.phase=='Stopped' and not control.resume()
    finally: backend.close(); job.path.unlink(missing_ok=True)


@pytest.mark.parametrize('kind',['lost_ack','late_ack','zero_ack','status_loss'])
def test_jog_failure_at_buffer_pressure_aborts_without_replay(kind):
    cfg=MachineConfig(); backend,mock=hardware_fixture(); control=JogControl(); injected=[]
    submit=backend.submit_frames
    def fault(frames,**kwargs):
        if not injected and mock.pkm_queued()>=100:
            injected.append(mock.pkm_submits())
            if kind=='lost_ack': mock.pkm_fail_after_accept(1)
            elif kind=='late_ack': mock.pkm_submit_delay(160)
            elif kind=='zero_ack': mock.pkm_accept(0)
            else: mock.pkm_fail_status(1); control.release()
        return submit(frames,**kwargs)
    backend.submit_frames=fault
    def update(value): control.keep_alive()
    try:
        mock.pkm_buffered_mode(128)
        with pytest.raises(RuntimeError):
            run_live(jog_target(cfg,[0,0,0],0,1,300),cfg,[0,0,0],control,update,backend=backend)
        attempts=mock.pkm_submits()
        assert injected and not backend.armed and not control.resume()
        assert backend.diagnostics()['reference_invalidated']
        with pytest.raises(PoKeysError): backend.submit_frames([(1,0,0,0,0,0,0,0)])
        assert mock.pkm_submits()==attempts
        if kind=='lost_ack':
            assert attempts==injected[0]+1 and backend.diagnostics()['motion_ack_uncertain']
    finally:
        mock.pkm_fail_status(0); backend.close()


@pytest.mark.parametrize('feed',[10,50,100,200])
def test_dense_live_override_obeys_each_axis_rate_and_exact_endpoint(feed):
    cfg=MachineConfig(max_feed=[600.,480.,180.],acceleration=[50.,45.,30.])
    source=dense_source(160); windows=[deque(maxlen=100) for _ in range(3)]
    with LivePlanner(source,cfg,[0,0,0],[0,0,0]) as engine:
        for n in range(20000):
            batch=engine.pull(frames=64,feed=100 if n<3 else feed)
            for row in batch.frames:
                for axis in range(3):
                    windows[axis].append(abs(row[axis]))
                    if len(windows[axis])==100:
                        # Counter quantization costs at most a pulse per edge.
                        limit=cfg.max_feed[axis]/60*.1*cfg.steps_per_mm[axis]+2
                        assert sum(windows[axis])<=limit
            if batch.flags&DONE: break
        else: pytest.fail('Dense stream did not complete')
    assert batch.position==(200,200,-200)


def test_native_dense_contour_multiple_holds_and_feed_extremes():
    cfg=MachineConfig(); job=plan(dense_source(80),cfg,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); pauses=[]; last_pause=0.
    def update(value):
        nonlocal last_pause
        if value.phase=='Running' and len(pauses)<4 and value.elapsed>last_pause+.15:
            control.pause()
        if value.phase=='Paused':
            pauses.append(tuple(backend.status()['positions']))
            assert backend.held and mock.pkm_queued()==0
            control.override((200,50,100,10)[len(pauses)-1]); control.resume()
            last_pause=value.elapsed
    try:
        mock.pkm_buffered_mode(128)
        run_live(job,cfg,[0,0,0],control,update,backend=backend)
        assert len(pauses)==4 and control.phase=='Complete'
        assert backend.status()['positions']==[200,200,-200,0,0,0,0,0]
        assert backend.armed and mock.pkm_queued()==0
    finally: backend.close(); job.path.unlink(missing_ok=True)
