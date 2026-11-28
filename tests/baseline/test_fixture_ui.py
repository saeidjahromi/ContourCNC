"""Fixture/recovery UI transactions with no controller construction or I/O."""
import copy
from dataclasses import asdict

import pytest
from PySide6 import QtWidgets as W

from contourcnc import app as ui, planner, model
from contourcnc.planner import config_signature
from contourcnc.probing import ProbeSettings, TouchOffResult
from test_ui import qt,window,wait


@pytest.fixture(autouse=True)
def never_construct_hardware(monkeypatch):
    def forbidden(*args,**kwargs):
        pytest.fail('Fixture UI tests must not construct a hardware backend')
    monkeypatch.setattr(ui,'PoKeysBackend',forbidden)
    monkeypatch.setattr(ui,'CtypesTransport',forbidden)


def preview(window,qt):
    window.editor.setPlainText('G1X1F300\nX2\n')
    window.generate(); wait(qt,lambda:not window.busy)
    assert window.restart_original is not None
    return window.restart_original


def test_simulation_fixture_selection_zero_and_mode_switch_never_save_hardware_offsets(window):
    original=asdict(window.config)
    window.simulation_offsets['G55']=[20,30,-40]
    window.select_fixture('G55'); window.coords.machine=[5,6,-7]; window.zero_all()
    assert window.coords.offset==window.motion_config().get_work_offset()==[5,6,-7]
    assert window.motion_config().active_fixture=='G55'
    assert asdict(window.config)==original
    assert not (ui.data_directory()/'machine.json').exists()
    copied=window.motion_config(); copied.set_work_offset([99,99,99])
    assert window.selected_offset()==[5,6,-7]
    window.change_mode(1)
    assert window.hardware is None and window.current_fixture()=='G54'
    assert window.coords.offset==[0,0,0]
    window.select_fixture('G56')
    saved=model.MachineConfig.load()
    assert saved.active_fixture=='G56' and saved.get_work_offset('G55')==[0,0,0]
    window.change_mode(0)
    assert window.current_fixture()=='G55' and window.coords.offset==[5,6,-7]
    assert window.config.active_fixture=='G56' and window.hardware is None


@pytest.mark.parametrize('simulation',[True,False])
def test_fixture_editor_commits_only_to_selected_mode(window,monkeypatch,simulation):
    if not simulation: window.change_mode(1)
    hardware_before=window.config.get_work_offsets()
    simulation_before=copy.deepcopy(window.simulation_offsets)
    class Dialog:
        def __init__(self,config,sim,parent):
            assert sim is simulation
            self.offsets=config.get_work_offsets(); self.offsets['G59']=[12,13,-14]
            self.active='G59'
        def exec(self): return W.QDialog.Accepted
    monkeypatch.setattr(ui,'FixtureDialog',Dialog)
    window.edit_fixtures()
    assert window.current_fixture()=='G59' and window.coords.offset==[12,13,-14]
    assert window.current_plan is None and window.hardware is None
    if simulation:
        assert window.config.get_work_offsets()==hardware_before
        assert not (ui.data_directory()/'machine.json').exists()
    else:
        assert window.simulation_offsets==simulation_before
        assert model.MachineConfig.load().get_work_offset('G59')==[12,13,-14]


def test_simulated_probe_updates_only_selected_simulation_fixture(window,qt,monkeypatch):
    original=asdict(window.config)
    window.simulation_offsets['G55']=[5,6,-7]; window.select_fixture('G55')
    window.coords.machine=[10,20,-20]; window.enable()
    class Dialog:
        def __init__(self,*args): pass
        def exec(self): return W.QDialog.Accepted
        def settings(self): return ProbeSettings(plate_thickness=10)
    def probe(config,initial,offset,*args,**kwargs):
        assert config.active_fixture=='G55' and offset==[5,6,-7]
        assert kwargs['backend'] is None
        return TouchOffResult((10,20,-32),(10,20,-32),(10,20,-22),-42,0,True)
    monkeypatch.setattr(ui,'ProbeDialog',Dialog); monkeypatch.setattr(ui,'touch_off',probe)
    window.probe_z(); wait(qt,lambda:not window.busy)
    assert window.coords.offset==window.simulation_offsets['G55']==[5,6,-42]
    assert window.simulation_offsets['G54']==[0,0,0] and asdict(window.config)==original
    assert not (ui.data_directory()/'machine.json').exists() and window.hardware is None


def test_manual_reference_sets_machine_coordinates_without_motion_or_fixture_changes(window,monkeypatch):
    window.simulation_offsets['G55']=[2,3,-4]; window.select_fixture('G55')
    window.coords.machine=[5,6,-7]
    before=window.motion_config().get_work_offsets()
    class Value:
        def value(self): return 0.
    class Dialog:
        values=[Value(),Value(),Value()]
        def __init__(self,*args): pass
        def exec(self): return W.QDialog.Accepted
    monkeypatch.setattr(ui,'ReferenceDialog',Dialog)
    monkeypatch.setattr(ui,'plan',lambda *args,**kwargs:pytest.fail('Manual reference must not plan motion'))
    window.set_reference()
    assert window.coords.machine==[0,0,0] and window.coords.reference==[5,6,-7]
    assert window.coords.referenced and window.hardware is None and not window.busy
    assert window.coords.offset==[2,3,-4] and window.motion_config().get_work_offsets()==before


def test_failed_new_file_clears_previous_restart_and_preserves_editor(window,qt):
    preview(window,qt); text=window.editor.toPlainText()
    window.filename='previous.nc'; window.file_label.setText(window.filename)
    window.load_path(ui.data_directory()/'missing.nc')
    assert window.editor.toPlainText()==text and window.filename=='previous.nc'
    assert window.current_plan is None and window.restart_original is None
    assert not window.start_btn.isEnabled() and not window.restart_btn.isEnabled()
    assert 'File could not be loaded' in window.status.text()


def test_failed_regeneration_clears_previous_restart_checkpoint(window,qt,monkeypatch):
    preview(window,qt)
    def rejected(*args,**kwargs): raise planner.PlanError('Deliberate preview rejection')
    monkeypatch.setattr(ui,'plan',rejected)
    window.generate(); wait(qt,lambda:not window.busy)
    assert window.current_plan is None and window.restart_original is None
    assert not window.restart_btn.isEnabled()
    assert 'Deliberate preview rejection' in window.status.text()


@pytest.mark.parametrize('legacy',[False,True])
def test_failed_recovery_replan_drops_old_restart_without_discarding_reference(window,qt,monkeypatch,legacy):
    # Hardware *mode* only; no backend is ever constructed or connected.
    window.change_mode(1); window.coords.referenced=True
    previous=preview(window,qt)
    cfg=window.motion_config()
    saved=dict(source=previous.source,active_fixture='G54',offset=list(previous.offset),
        config_signature=config_signature(cfg),simulation=False,machine_config=asdict(cfg),initial=[50,0,0])
    record=dict(metadata_verified=True,requires_fixture_review=legacy,fixture_metadata_verified=not legacy,
        state={'line':0 if legacy else 2},job=saved)
    def rejected(*args,**kwargs): raise planner.PlanError('Deliberate recovery rejection')
    monkeypatch.setattr(ui,'read_recovery',lambda _:record); monkeypatch.setattr(ui,'plan',rejected)
    window.load_recovery(); wait(qt,lambda:not window.busy)
    assert window.editor.toPlainText()==previous.source
    assert window.restart_original is None and window.current_plan is None
    assert not window.restart_btn.isEnabled()
    assert window.coords.referenced and not window.enabled and window.hardware is None
    assert 'Deliberate recovery rejection' in window.status.text()


def test_legacy_recovery_rechecks_original_path_and_requires_new_restart_review(window,qt,monkeypatch):
    previous=preview(window,qt); cfg=window.motion_config()
    saved=dict(source=previous.source,active_fixture='G54',offset=list(previous.offset),
        config_signature=config_signature(cfg),simulation=True,machine_config=asdict(cfg),initial=[5,0,0])
    record=dict(metadata_verified=True,requires_fixture_review=True,fixture_metadata_verified=False,
        state={'line':0},job=saved)
    monkeypatch.setattr(ui,'read_recovery',lambda _:record)
    window.load_recovery(); wait(qt,lambda:not window.busy)
    assert window.restart_original is not previous
    assert window.restart_original.source_start==(5,0,0)
    assert window.current_plan is None and window.current_restart is None
    assert not window.start_btn.isEnabled() and window.restart_line.value()==1
    assert 'Legacy G54' in window.status.text()
