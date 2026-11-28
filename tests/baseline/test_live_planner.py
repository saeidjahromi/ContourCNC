import pytest
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.live_planner import LivePlanner,HELD,DONE,PROGRAM_PAUSE


def config(): return MachineConfig(minimum=[-100]*3,maximum=[200]*3)


def finish(engine,feed=100):
    rows=[]
    for _ in range(10000):
        batch=engine.pull(feed=feed); rows.extend(batch.frames)
        if batch.flags&DONE: return batch,rows
    pytest.fail('Live planner did not finish')


def hold(engine):
    batch=engine.pull(action=1)
    rows=list(batch.frames)
    for _ in range(1000):
        if batch.flags&HELD: return batch,rows
        batch=engine.pull(); rows.extend(batch.frames)
    pytest.fail('Original grblHAL feed hold did not reach rest')


def test_live_matches_preview_path_and_executing_lines():
    source='G21G90\nG1X10F600\nG3X0Y10I-10J0\nG1Z-2\n'
    preview=plan(source,config(),[0,0,0],[0,0,0])
    with LivePlanner(source,config(),[0,0,0],[0,0,0]) as engine:
        result,rows=finish(engine)
    expected=[row[:3] for row in preview.frames() if any(row[:3])]
    assert [row[:3] for row in rows if any(row[:3])]==expected
    assert result.position==(0,2000,-400)
    assert {row[3] for row in rows if any(row[:3])}=={2,3,4}


def test_original_feed_hold_preserves_position_then_resumes_arc():
    source='G1X20F600\nG3X0Y20I-20J0\nG1Z-2\n'
    cfg=config()
    with LivePlanner(source,cfg,[0,0,0],[0,0,0]) as engine:
        for _ in range(90): before=engine.pull()
        paused,tail=hold(engine)
        assert paused.flags&HELD and len(tail)>=20
        assert all(row[:3]==(0,0,0) for row in tail[-20:])
        assert paused.position!=before.position  # Planner decelerates along its path.
        for _ in range(4):
            stationary=engine.pull()
            assert stationary.position==paused.position and stationary.frames==()
        engine.pull(action=2,feed=50)
        result,_=finish(engine,50)
        assert result.position==(0,4000,-400)


def test_live_override_changes_timing_without_endpoint_change():
    totals=[]
    for override in (50,100,150):
        with LivePlanner('G1X30F600',config(),[0,0,0],[0,0,0]) as engine:
            for _ in range(15): engine.pull()
            end,_=finish(engine,override)
            totals.append(end.emitted_frames)
            assert end.position==(6000,0,0)
    assert totals[0]>totals[1]*1.7 and totals[2]<totals[1]*.8


def test_programmed_pause_requires_explicit_resume_and_preview_finishes():
    source='G1X1F300\nM0\nG1X2\n'
    preview=plan(source,config(),[0,0,0],[0,0,0])
    assert preview.end==(2,0,0)
    with LivePlanner(source,config(),[0,0,0],[0,0,0]) as engine:
        for _ in range(100):
            paused=engine.pull()
            if paused.flags&HELD: break
        assert paused.flags&(HELD|PROGRAM_PAUSE)==HELD|PROGRAM_PAUSE
        assert paused.position==(200,0,0)
        engine.pull(action=2)
        result,_=finish(engine)
        assert result.position==(400,0,0)


def test_parser_checkpoints_capture_incremental_inches_feed_and_spindle():
    result=plan('G20G91\nM3S9000\nG1X.1F10\nG17\n',config(),[0,0,0],[2,3,0])
    state=[s for s in result.parser_states if s['line']==3][-1]
    assert state['inches']==1 and state['incremental']==1 and state['feed']==pytest.approx(254)
    assert state['position']==pytest.approx([2.54,0,0]) and state['rpm']==9000 and state['spindle']&1
