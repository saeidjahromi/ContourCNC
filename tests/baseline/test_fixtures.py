"""G54–G59 integration through the original engine, with no hardware access."""
import hashlib
import json
from dataclasses import asdict

import pytest

from contourcnc.model import MachineConfig, FIXTURES
from contourcnc.planner import plan, program_input, config_signature, PlanError
from contourcnc.live_planner import LivePlanner, DONE
from contourcnc.restart import restart_plan, restart_point
from contourcnc.execution import run_live, RunControl
from contourcnc.recovery import RecoveryJournal, read_recovery, checksum


@pytest.fixture(autouse=True)
def isolated_data(tmp_path,monkeypatch):
    monkeypatch.setattr('contourcnc.model.data_directory',lambda:tmp_path)
    monkeypatch.setattr('contourcnc.planner.data_directory',lambda:tmp_path)


def machine():
    cfg=MachineConfig(minimum=[-200]*3,maximum=[200]*3)
    cfg.set_work_offset([10,20,-30],'G54')
    cfg.set_work_offset([40,50,-60],'G55')
    cfg.set_work_offset([-20,-30,-40],'G59')
    return cfg


def finish(engine):
    rows=[]
    for _ in range(100000):
        batch=engine.pull(); rows.extend(batch.frames)
        if batch.flags&DONE: return batch,rows
    pytest.fail('Fixture program failed to complete')


def test_legacy_config_migrates_g54_only_and_roundtrips_all_fixtures(tmp_path):
    old=asdict(MachineConfig(work_offset=[7,8,-9]))
    del old['work_offsets']; del old['active_fixture']
    (tmp_path/'machine.json').write_text(json.dumps(old))
    cfg=MachineConfig.load()
    assert cfg.active_fixture=='G54' and cfg.get_work_offset()==[7,8,-9]
    assert all(cfg.get_work_offset(fixture)==[0,0,0] for fixture in FIXTURES[1:])
    cfg.select_fixture('G57'); cfg.set_work_offset([1,2,-3]); cfg.save()
    loaded=MachineConfig.load()
    assert loaded.active_fixture=='G57' and loaded.get_work_offset()==[1,2,-3]
    assert loaded.work_offset==loaded.get_work_offset('G54')==[7,8,-9]
    assert loaded.get_work_offsets()==cfg.get_work_offsets()
    assert config_signature(loaded)==config_signature(cfg)


def test_fixture_setter_isolated_and_g54_legacy_alias_is_preserved():
    cfg=machine(); cfg.select_fixture('G55'); cfg.set_work_offset([1,2,3])
    assert cfg.work_offset==[10,20,-30] and cfg.get_work_offset()==[1,2,3]
    returned=cfg.get_work_offset(); returned[0]=999
    table=cfg.get_work_offsets(); table['G54'][0]=999
    assert cfg.get_work_offset()==[1,2,3] and cfg.work_offset==[10,20,-30]
    cfg.work_offset=[4,5,6]; cfg.validate()
    assert cfg.work_offsets['G54']==cfg.get_work_offset('G54')==[4,5,6]
    assert MachineConfig(**asdict(cfg)).get_work_offsets()==cfg.get_work_offsets()


@pytest.mark.parametrize('kwargs',[{'active_fixture':'G59.1'},{'work_offsets':{'G60':[0,0,0]}},
    {'work_offsets':{'G55':[0,float('nan'),0]}},{'work_offsets':{'G54':None}},
    {'work_offsets':{'G55':[True,0,0]}},{'work_offsets':{'G55':[0,0]}},
    {'work_offset':[1,0,0],'work_offsets':{'G54':[2,0,0]}}])
def test_invalid_or_ambiguous_fixture_configuration_rejected(kwargs):
    with pytest.raises(ValueError): MachineConfig(**kwargs).validate()


def test_selected_fixture_and_explicit_program_fixtures_are_distinct():
    cfg=machine(); cfg.select_fixture('G55')
    source='G90G1X1Y2Z3F600\nG54X4Y5Z6\nG59X7Y8Z9\n'
    job=plan(source,cfg,[0,0,0],[41,51,-61])
    states={s['line']:s for s in job.parser_states if s['line']}
    assert states[1]['fixture']=='G55' and states[1]['position']==[42,53,-58]
    assert states[1]['work_offset']==[41,51,-61]
    assert states[2]['fixture']=='G54' and states[2]['position']==[14,25,-24]
    assert states[3]['fixture']=='G59' and job.end==(-13,-22,-31)
    assert cfg.get_work_offset()==[40,50,-60]  # Temporary override is not saved.
    assert job.active_fixture=='G55' and job.work_offsets['G55']==[41,51,-61]


@pytest.mark.parametrize('fixture',FIXTURES)
def test_every_fixture_is_loaded_into_original_engine(fixture):
    cfg=machine(); cfg.set_work_offset([4,5,-6],fixture)
    job=plan(f'{fixture}G90G1X1Y2Z3F600',cfg,[0,0,0],cfg.get_work_offset())
    assert job.end==(5,7,-3)
    state=next(s for s in job.parser_states if s['line']==1)
    assert state['fixture']==fixture and state['work_offset']==[4,5,-6]


@pytest.mark.parametrize('source',['G10L2P1X1','G92X1','G59.1X1','G53G0X1'])
def test_fixture_support_does_not_open_coordinate_writes_or_other_modes(source):
    with pytest.raises(PlanError): plan(source,machine(),[0,0,0],[0,0,0])


def test_fixture_switch_in_incremental_mode_does_not_add_an_offset_move():
    cfg=machine()
    source='G54G90G1X0Y0Z0F600\nG91X1\nG55\nY2\nG59Z3\n'
    job=plan(source,cfg,[0,0,0],cfg.get_work_offset())
    assert job.end==(11,22,-27)
    states={s['line']:s for s in job.parser_states if s['line']}
    assert states[3]['position']==states[2]['position']==[11,20,-30]
    resumed,point=restart_plan(job,4,cfg,cfg.get_work_offset())
    assert 'G55' in point.restore and resumed.end==job.end


@pytest.mark.parametrize('plane,axes,centers',[('G17','X0Y10','I-10J0'),
    ('G18','X0Z10','I-10K0'),('G19','Y0Z10','J-10K0')])
def test_arc_plane_and_offsets_survive_fixture_switch_and_restart(plane,axes,centers):
    cfg=MachineConfig(minimum=[-100]*3,maximum=[100]*3)
    cfg.set_work_offset([20,20,20],'G55')
    start='Y10' if plane=='G19' else 'X10'
    direction='G2' if plane=='G18' else 'G3'
    source=f'G55{plane}G0{start}\n{direction}{axes}{centers}F600\nG54\nG91G1X1\n'
    job=plan(source,cfg,[20,20,20],cfg.get_work_offset())
    for line in (2,3,4):
        resumed,point=restart_plan(job,line,cfg,cfg.get_work_offset())
        assert resumed.end==job.end
        assert ('G54' if line==4 else 'G55') in point.restore


def test_units_tlo_fixture_switch_and_repeated_restart():
    cfg=machine(); cfg.tool_lengths={'2':5}
    source='T2M6\nG43H2\nG20G55G1X1Y1Z1F20\nG54\nG91X0.1\nG21G90Z0\n'
    job=plan(source,cfg,[0,0,0],cfg.get_work_offset())
    assert job.end==pytest.approx((67.94,75.4,-25))
    for line in (3,4,5,6):
        resumed,point=restart_plan(job,line,cfg,cfg.get_work_offset())
        repeated,_=restart_plan(resumed,line,cfg,cfg.get_work_offset())
        assert repeated.end==resumed.end==job.end


@pytest.mark.parametrize('change',['inactive','selected','temporary'])
def test_fixture_edits_invalidate_restart_and_prepared_execution(change):
    cfg=machine(); job=plan('G1X1F600\nX2',cfg,[0,0,0],cfg.get_work_offset())
    offset=cfg.get_work_offset()
    if change=='inactive': cfg.set_work_offset([1,2,3],'G59')
    elif change=='selected': cfg.select_fixture('G55')
    else: offset[0]+=1
    with pytest.raises(PlanError,match='changed'): restart_point(job,2,cfg,offset)
    if change!='temporary':
        with pytest.raises(ValueError,match='settings changed'):
            run_live(job,cfg,[0,0,0],RunControl(),lambda update:None,speed=200)


def test_live_fixture_program_matches_preview_and_original_engine_counters():
    cfg=machine(); cfg.select_fixture('G55')
    source='G90G1X1Y2Z3F600\nG54X2Y3Z4\nG91G59X1\n'
    job=plan(source,cfg,[0,0,0],cfg.get_work_offset())
    with LivePlanner(source,cfg,[0,0,0],cfg.get_work_offset()) as engine:
        result,rows=finish(engine)
    assert result.position==tuple(round(v*200) for v in job.end)
    assert [row[:3] for row in rows if any(row[:3])]==[row[:3] for row in job.frames() if any(row[:3])]
    updates=[]; resumed,_=restart_plan(job,2,cfg,cfg.get_work_offset())
    run_live(resumed,cfg,[0,0,0],RunControl(),updates.append,speed=200)
    assert updates[-1].position==job.end


def test_machine_jog_prefix_retains_zero_g54_when_no_table_is_supplied():
    text,_=program_input('G90G1X1F100',(0,0,0))
    assert 'N0G10L2P1X0.000000000Y0.000000000Z0.000000000\n' in text
    assert 'N0G54\n' in text


@pytest.mark.parametrize('axis,sign',[(0,1),(1,-1),(2,1)])
def test_continuous_jog_ignores_selected_and_other_fixture_offsets(axis,sign,tmp_path,monkeypatch):
    from contourcnc.keyboard_jog import jog_target
    monkeypatch.setattr('contourcnc.keyboard_jog.data_directory',lambda:tmp_path)
    cfg=MachineConfig(minimum=[-1]*3,maximum=[1]*3)
    cfg.set_work_offset([40,50,-60],'G54')
    cfg.set_work_offset([-80,-90,100],'G55')
    cfg.set_work_offset([120,-130,140],'G59')
    cfg.select_fixture('G55')
    initial=[.2,-.3,.4]
    job=jog_target(cfg,initial,axis,sign,300)
    expected=list(initial); expected[axis]=sign
    assert job.end==tuple(expected)
    assert job.offset==(0,0,0) and job.active_fixture=='G54'
    assert not job.path.exists()
    updates=[]
    # Run the exact prepared continuous-jog path to its bounded endpoint using
    # the real streaming engine, without a key-release lease or any controller.
    run_live(job,cfg,[0,0,0],RunControl(),updates.append,speed=200)
    assert updates[-1].position==tuple(expected)
    assert all(update.position[i]==initial[i] for update in updates for i in range(3) if i!=axis)


@pytest.mark.parametrize('source,line',[('G1X1\n',1),('(comment)\nG21\n\nG55G1X1\n',4)])
def test_generated_fixture_prefix_preserves_native_error_source_line(source,line):
    with pytest.raises(PlanError,match=f'Source line {line}:.*Feed rate'):
        plan(source,machine(),[0,0,0],[0,0,0])


def test_recovery_records_exact_fixture_setup_and_detects_changed_table(tmp_path):
    cfg=machine(); cfg.select_fixture('G55')
    job=plan('G54G1X1F600\nG59X2',cfg,[0,0,0],[41,51,-61])
    journal=RecoveryJournal(tmp_path/'recovery',job,cfg,True,[0,0,0]); journal.close()
    record=read_recovery(tmp_path/'recovery')
    saved=record['job']
    assert saved['active_fixture']=='G55' and saved['work_offsets']==job.work_offsets
    assert record['fixture_metadata_verified'] and not record['requires_fixture_review']
    restored=MachineConfig(**saved['machine_config'])
    replay=plan(saved['source'],restored,saved['initial'],saved['offset'])
    assert replay.end==job.end and replay.work_offsets==job.work_offsets
    path=journal.directory/'job.json'; saved=json.loads(path.read_text())
    saved['work_offsets']['G59'][0]+=1
    path.write_text(json.dumps(saved))
    with pytest.raises(ValueError,match='checksum'): read_recovery(tmp_path/'recovery')


def test_legacy_recovery_requires_explicit_g54_review_without_modifying_record(tmp_path):
    cfg=machine(); job=plan('G1X1F600',cfg,[0,0,0],cfg.get_work_offset())
    journal=RecoveryJournal(tmp_path/'recovery',job,cfg,True,[0,0,0]); journal.close()
    path=journal.directory/'job.json'; saved=json.loads(path.read_text())
    saved['version']=3
    del saved['active_fixture']; del saved['work_offsets']
    del saved['machine_config']['active_fixture']; del saved['machine_config']['work_offsets']
    fields=('steps_per_mm','max_feed','acceleration','minimum','maximum','tool_lengths')
    saved['config_signature']=hashlib.sha256(json.dumps({k:saved['machine_config'][k] for k in fields},sort_keys=True).encode()).hexdigest()
    path.write_text(json.dumps(saved))
    pointer=tmp_path/'recovery/current.json'; current=json.loads(pointer.read_text())
    current.update(version=3,job_checksum=checksum(saved)); pointer.write_text(json.dumps(current))
    unchanged=path.read_bytes()
    record=read_recovery(tmp_path/'recovery')
    assert record['requires_fixture_review'] and not record['fixture_metadata_verified']
    assert record['state']['line']==0 and 'review G54' in record['state']['phase']
    assert record['job']['active_fixture']=='G54'
    assert record['job']['work_offsets']['G54']==cfg.work_offset
    assert all(record['job']['work_offsets'][fixture]==[0,0,0] for fixture in FIXTURES[1:])
    assert path.read_bytes()==unchanged
