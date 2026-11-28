"""Run mode belongs to the checksummed recovery setup, not mutable UI state."""
import json
import pytest

from contourcnc import recovery
from test_recovery import job


@pytest.mark.parametrize('flag',[False,True])
def test_recovery_records_and_checksums_air_run_mode(tmp_path,job,flag):
    cfg,plan=job
    journal=recovery.RecoveryJournal(tmp_path,plan,cfg,True,[0,0,0],spindle_inhibited=flag)
    journal.close()
    assert recovery.read_recovery(tmp_path)['job']['spindle_inhibited'] is flag
    path=journal.directory/'job.json'; saved=json.loads(path.read_text())
    saved['spindle_inhibited']=not flag; path.write_text(json.dumps(saved))
    with pytest.raises(ValueError,match='setup checksum'): recovery.read_recovery(tmp_path)


def test_old_checksummed_record_defaults_to_normal_without_rewriting(tmp_path,job):
    cfg,plan=job
    journal=recovery.RecoveryJournal(tmp_path,plan,cfg,True,[0,0,0]); journal.close()
    path=journal.directory/'job.json'; saved=json.loads(path.read_text())
    del saved['spindle_inhibited']; path.write_text(json.dumps(saved))
    pointer=tmp_path/'current.json'; current=json.loads(pointer.read_text())
    current['job_checksum']=recovery.checksum(saved); pointer.write_text(json.dumps(current))
    before=path.read_bytes()
    assert recovery.read_recovery(tmp_path)['job']['spindle_inhibited'] is False
    assert path.read_bytes()==before


@pytest.mark.parametrize('flag',[None,0,1,'false',[],{}])
def test_recovery_rejects_invalid_mode_even_with_matching_checksum(tmp_path,job,flag):
    cfg,plan=job
    journal=recovery.RecoveryJournal(tmp_path,plan,cfg,True,[0,0,0]); journal.close()
    path=journal.directory/'job.json'; saved=json.loads(path.read_text())
    saved['spindle_inhibited']=flag; path.write_text(json.dumps(saved))
    pointer=tmp_path/'current.json'; current=json.loads(pointer.read_text())
    current['job_checksum']=recovery.checksum(saved); pointer.write_text(json.dumps(current))
    with pytest.raises(ValueError,match='Invalid recovery spindle inhibition'): recovery.read_recovery(tmp_path)


@pytest.mark.parametrize('flag',[None,0,1,'false'])
def test_invalid_mode_is_rejected_before_creating_journal(tmp_path,job,flag):
    cfg,plan=job
    with pytest.raises(ValueError,match='explicit boolean'):
        recovery.RecoveryJournal(tmp_path,plan,cfg,True,[0,0,0],spindle_inhibited=flag)
    assert not (tmp_path/'current.json').exists()
