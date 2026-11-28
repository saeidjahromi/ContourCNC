import json, threading, time
import pytest
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.execution import RunUpdate
from contourcnc import recovery


@pytest.fixture
def job():
    cfg=MachineConfig()
    job=plan('G1X1F300',cfg,[0,0,0],[0,0,0])
    yield cfg,job
    job.path.unlink(missing_ok=True)


def completed(journal):
    journal.record(RunUpdate('Complete',(1,0,0),1,100,0,1,{})); journal.close()


def test_new_job_never_inherits_previous_status(tmp_path,job):
    cfg,job=job
    old=recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0]); completed(old)
    fresh=recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0])
    try:
        record=recovery.read_recovery(tmp_path)
        assert record['state']['phase']=='Preparing' and record['state']['line']==0
        assert record['state']['session']==fresh.session!=old.session
        assert json.loads((old.directory/'state.json').read_text())['phase']=='Complete'
    finally: fresh.close()


def test_failed_creation_preserves_previous_recovery(tmp_path,job,monkeypatch):
    cfg,job=job
    old=recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0]); completed(old)
    def fail(*args): raise OSError('Disk full')
    monkeypatch.setattr(recovery,'atomic_json',fail)
    with pytest.raises(OSError,match='Disk full'): recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0])
    assert recovery.read_recovery(tmp_path)['job']['session']==old.session


def test_slow_storage_services_heartbeat_and_can_cancel(tmp_path,job,monkeypatch):
    cfg,job=job; stop=threading.Event(); heartbeat=[]; release=threading.Event()
    original=recovery.atomic_json
    def slow(path,value):
        if path.name=='job.json': release.wait(.3)
        original(path,value)
    monkeypatch.setattr(recovery,'atomic_json',slow)
    def service(): heartbeat.append(1); stop.set()
    try:
        with pytest.raises(RuntimeError,match='Stopped'):
            recovery.RecoveryJournal(tmp_path,job,cfg,False,[0,0,0],service=service,stop_event=stop)
        assert heartbeat and not (tmp_path/'current.json').exists()
    finally: release.set()


def test_mixed_or_changed_record_is_rejected(tmp_path,job):
    cfg,job=job
    journal=recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0]); completed(journal)
    path=journal.directory/'state.json'; state=json.loads(path.read_text())
    path.write_text(json.dumps({**state,'session':'0'*32}))
    with pytest.raises(ValueError,match='different runs'): recovery.read_recovery(tmp_path)
    path.write_text(json.dumps(state))
    path=journal.directory/'job.json'; saved=json.loads(path.read_text()); saved['source']='M3S18000'
    path.write_text(json.dumps(saved))
    with pytest.raises(ValueError,match='checksum'): recovery.read_recovery(tmp_path)


def test_writer_error_is_visible_to_executor(tmp_path,job,monkeypatch):
    cfg,job=job
    journal=recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0])
    monkeypatch.setattr(recovery,'atomic_json',lambda *args:(_ for _ in ()).throw(OSError('write failed')))
    completed(journal)
    with pytest.raises(OSError,match='write failed'): journal.check()


@pytest.mark.parametrize('field,value',[('initial',[25,0,0]),('offset',[10,0,0]),('simulation',False),('reference',[0,0,25])])
def test_recovery_setup_changes_are_detected(tmp_path,job,field,value):
    cfg,job=job
    journal=recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0]); journal.close()
    path=journal.directory/'job.json'; saved=json.loads(path.read_text()); saved[field]=value
    path.write_text(json.dumps(saved))
    with pytest.raises(ValueError,match='setup checksum'): recovery.read_recovery(tmp_path)


@pytest.mark.parametrize('field,value',[('position',[0,float('nan'),0]),('position',[0,0]),('line',-1),('line',500)])
def test_invalid_recovery_status_is_rejected(tmp_path,job,field,value):
    cfg,job=job
    journal=recovery.RecoveryJournal(tmp_path,job,cfg,True,[0,0,0]); journal.close()
    path=journal.directory/'state.json'; state=json.loads(path.read_text()); state[field]=value
    path.write_text(json.dumps(state))
    with pytest.raises(ValueError,match='Invalid recovery'): recovery.read_recovery(tmp_path)
