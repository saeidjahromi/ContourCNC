"""GUI/engine integration must submit whole jobs, never GUI-paced packets."""
from types import SimpleNamespace
from unittest.mock import Mock
from contourcnc import app as ui, execution
from test_ui import qt, window, wait


def test_backend_construction_uses_persistent_service(window,monkeypatch):
    service=SimpleNamespace(connected=False,close=lambda:None)
    factory=Mock(return_value=service)
    monkeypatch.setattr(ui,'MotionServiceBackend',factory)
    assert window.ensure_backend() is service
    assert window.ensure_backend() is service
    factory.assert_called_once()
    assert str(factory.call_args.args[0]).endswith('ContourPoKeys.dll')


def test_failed_service_replacement_requires_explicit_backend_action(window,monkeypatch):
    old=SimpleNamespace(isolated_motion_service=True,service_failed=True,connected=False,close=Mock())
    fresh=SimpleNamespace(connected=False,close=lambda:None)
    factory=Mock(return_value=fresh);monkeypatch.setattr(ui,'MotionServiceBackend',factory)
    window.hardware=old
    assert factory.call_count==0
    assert window.ensure_backend() is fresh
    old.close.assert_called_once();factory.assert_called_once()
    assert not window.enabled


def test_generic_physical_execution_dispatches_whole_job():
    run=Mock(return_value='complete')
    backend=SimpleNamespace(isolated_motion_service=True,run_job=run)
    control=execution.RunControl();update=Mock();job=object();config=object()
    result=execution.run_live(job,config,[1,2,3],control,update,backend=backend,
        session_generation=17,spindle_inhibited=True)
    assert result=='complete'
    run.assert_called_once_with(job,config,[1,2,3],control,update,
        session_generation=17,spindle_inhibited=True)


def test_window_moves_physical_journal_to_service(window,qt,monkeypatch,tmp_path):
    window.timer.stop()
    window.editor.setPlainText('G21 G90\nG1 X0.1 F300')
    window.generate();wait(qt,lambda:not window.busy)
    job=window.current_plan;assert job
    service=SimpleNamespace(isolated_motion_service=True,session_generation=23,
        armed=True,connected=True,faulted=False,run_job=Mock(),close=lambda:None)
    window.hardware=service;window.enabled=True;window.coords.referenced=True;window.simulation=False
    window.mode.blockSignals(True);window.mode.setCurrentIndex(1);window.mode.blockSignals(False)
    window.air_run.setChecked(True);window.filename='test-part.nc'
    work=[];monkeypatch.setattr(window,'task',lambda fn,*args,**kwargs:work.append(fn))
    local_journal=Mock(side_effect=AssertionError('Journal must belong to motion service'))
    monkeypatch.setattr(ui,'RecoveryJournal',local_journal)
    window.run_plan(job)
    assert len(work)==1
    emit=Mock();work[0](emit)
    options=service.run_job.call_args.kwargs
    assert options['session_generation']==23 and options['spindle_inhibited'] is True
    assert options['source_name']=='test-part.nc'
    assert options['recovery_directory']==tmp_path/'recovery'
    assert service.run_job.call_args.args[0] is job
    local_journal.assert_not_called()
    window.hardware=None;window.running=False;window.enabled=False
