import pytest
from contourcnc.model import MachineConfig
from contourcnc.planner import plan,PlanError
from contourcnc.restart import restart_plan,restart_point,require_restart_position
from contourcnc.execution import RunControl,run_live


@pytest.fixture(autouse=True)
def isolated_plan_cache(tmp_path,monkeypatch):
    monkeypatch.setattr('contourcnc.planner.data_directory',lambda:tmp_path)


def test_restart_restores_units_relative_offset_feed_and_spindle(tmp_path):
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3)
    source='G21G90G1X10F600\nG20G91\nX0.1\nY0.2\nG21G90X0Y0\n'
    full=plan(source,cfg,[0,0,0],[3,4,0])
    resumed,point=restart_plan(full,4,cfg,[3,4,0])
    assert point.position==pytest.approx((15.54,0,0),abs=.006)
    assert resumed.end==full.end
    require_restart_position(point,point.position,cfg)
    with pytest.raises(PlanError,match='Position'): require_restart_position(point,[0,0,0],cfg)
    updates=[]
    run_live(resumed,cfg,[0,0,0],RunControl(),updates.append,speed=200)
    assert updates[-1].position==full.end and updates[-1].line==5
    from contourcnc.recovery import RecoveryJournal,read_recovery
    journal=RecoveryJournal(tmp_path,resumed,cfg,True,[0,0,0]); journal.record(updates[-1]); journal.close()
    assert read_recovery(tmp_path)['job']['initial']==list(full.start)


def test_arc_modal_restart_and_config_changes_are_checked():
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3)
    source='G0X10\nG3X0Y10I-10J0F300\nX-10Y0I0J-10\n'
    full=plan(source,cfg,[0,0,0],[0,0,0])
    resumed,point=restart_plan(full,3,cfg,[0,0,0])
    assert resumed.end==full.end and resumed.start==point.position==(0,10,0)
    cfg.steps_per_mm[0]=160
    with pytest.raises(PlanError,match='settings changed'): restart_point(full,3,cfg,[0,0,0])


def test_tool_table_is_explicit_and_original_engine_applies_g43():
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3)
    source='T20M6\nG43H20\nG0Z20\nM3S12000\nG1Z-5F100\nM5\n'
    with pytest.raises(PlanError,match='Tool 20'): plan(source,cfg,[0,0,0],[0,0,-30])
    cfg.tool_lengths={'20':5.}
    full=plan(source,cfg,[0,0,0],[0,0,-30])
    assert full.end==(0,0,-30) and full.maximum[2]==0
    assert any(s['tool']==20 and s['tool_length'][2]==5 for s in full.parser_states)
    resumed,point=restart_plan(full,5,cfg,[0,0,-30])
    assert resumed.start==(0,0,-5) and resumed.end==full.end
    assert resumed.spindle_used and resumed.spindle_peak_rpm==12000
    with pytest.raises(PlanError,match='separate line'): plan('T20M6\nG0G43Z20H20',cfg,[0,0,0],[0,0,-30])
    for invalid in ('G1X1F100\nT20M6','T20M6\nT21M6','T20M6G0Z1'):
        with pytest.raises(PlanError): plan(invalid,cfg,[0,0,0],[0,0,-30])


def test_restart_preserves_rpm_while_spindle_is_off():
    cfg=MachineConfig()
    source='S12000\nM5\nM3\nG1X1F300\nM5\n'
    full=plan(source,cfg,[0,0,0],[0,0,0])
    resumed,_=restart_plan(full,3,cfg,[0,0,0])
    assert resumed.spindle_peak_rpm==full.spindle_peak_rpm==12000


def test_restart_in_arc_mode_before_nonmotion_blocks():
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3)
    source='G0X10\nG3X0Y10I-10J0F300\nF200\nM0\nX-10Y0I0J-10\n'
    full=plan(source,cfg,[0,0,0],[0,0,0])
    resumed,_=restart_plan(full,3,cfg,[0,0,0])
    assert resumed.end==full.end
    assert resumed.minimum==(-10,0,0)


def test_restart_preserves_pending_tool_until_separate_m6():
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3,tool_lengths={'2':5.})
    source='T2\nG21\nM6\nG43\nG1Z10F300\nZ20\n'
    full=plan(source,cfg,[0,0,0],[0,0,0])
    for line in (2,3,4):
        resumed,point=restart_plan(full,line,cfg,[0,0,0])
        assert resumed.end==full.end==(0,0,25)
        assert point.position==(0,0,0)
        state=next(s for s in resumed.parser_states if s['line']==4)
        assert state['tool']==2
        if line<4:
            assert 'T2\n' in point.restore
            assert 'T2M6' not in point.restore


def test_restart_does_not_install_a_selected_but_unchanged_tool():
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3,tool_lengths={'2':5.})
    source='T2\nG43\nG1Z10F300\n'
    full=plan(source,cfg,[0,0,0],[0,0,0])
    resumed,point=restart_plan(full,2,cfg,[0,0,0])
    assert 'T2\n' in point.restore and 'M6' not in point.restore
    assert resumed.end==full.end==(0,0,10)


@pytest.mark.parametrize('steps',[10.,200.,10000.,333.3])
@pytest.mark.parametrize('fraction',[.3,-.3,.5,-.5])
def test_restart_rejects_fractional_step_checkpoints(steps,fraction):
    cfg=MachineConfig(steps_per_mm=[steps]*3,max_feed=[100]*3,minimum=[-100]*3,maximum=[100]*3)
    delta=fraction/steps
    source=f'G91G1X{delta:.12f}F100\n'+f'X{delta:.12f}\n'*3
    full=plan(source,cfg,[0,0,0],[0,0,0])
    with pytest.raises(PlanError,match='fractional-step parser position'):
        restart_plan(full,2,cfg,[0,0,0])
    # A complete replay begins at the exact initial count and remains valid.
    replay,point=restart_plan(full,1,cfg,[0,0,0])
    assert point.position==(0,0,0) and replay.end==full.end


@pytest.mark.parametrize('steps',[10.,200.,10000.,333.3])
@pytest.mark.parametrize('counts',[1,17,-17,200001])
def test_restart_accepts_float32_roundtrip_on_grid_checkpoints(steps,counts):
    cfg=MachineConfig(steps_per_mm=[steps]*3,max_feed=[100]*3,
        minimum=[-30000]*3,maximum=[30000]*3)
    initial=[counts/steps,0,0]
    source='G91G1X0F100\nX0\n'
    full=plan(source,cfg,initial,[0,0,0])
    resumed,point=restart_plan(full,2,cfg,[0,0,0])
    assert point.position==full.start and resumed.end==full.end


@pytest.mark.parametrize('line',[1,2,3,4])
def test_repeated_restart_keeps_original_units_feed_tool_length_and_start(line):
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3,tool_lengths={'2':5.})
    source='T2M6\nG20G43H2\nG1Z1F5\nZ2\n'
    full=plan(source,cfg,[3,4,-5],[0,0,0])
    first,point=restart_plan(full,line,cfg,[0,0,0])
    second,again=restart_plan(first,line,cfg,[0,0,0])
    assert second.end==first.end==full.end==(3,4,55.8)
    assert again==point
    assert second.source_start==full.start
    assert second.source_parser_states==full.parser_states
    replay,start=restart_plan(second,1,cfg,[0,0,0])
    assert start.position==full.start and replay.end==full.end


@pytest.mark.parametrize('plane,source',[('G17','G17G0X10\nG3X0Y10I-10J0F300\nX-10Y0I0J-10\n'),
    ('G18','G18G0X10\nG2X0Z10I-10K0F300\nX-10Z0I0K-10\n'),
    ('G19','G19G0Y10\nG3Y0Z10J-10K0F300\nY-10Z0J0K-10\n')])
def test_repeated_arc_restart_keeps_plane_and_implicit_arc_mode(plane,source):
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3)
    full=plan(source,cfg,[0,0,0],[0,0,0])
    first,point=restart_plan(full,3,cfg,[0,0,0])
    second,again=restart_plan(first,3,cfg,[0,0,0])
    assert second.end==first.end==full.end
    assert again==point and plane in point.restore
