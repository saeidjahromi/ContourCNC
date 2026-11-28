import pytest
from contourcnc.model import MachineConfig
from contourcnc.planner import plan,PlanError
from contourcnc.execution import RunControl,run_live
from test_ui import qt,window,wait,ReviewBackend


def test_out_of_range_preview_keeps_path_but_cannot_execute():
    cfg=MachineConfig()
    with pytest.raises(PlanError,match='soft limit'):
        plan('G1Z2F300',cfg,[0,0,0],[0,0,0])
    job=plan('G1Z2F300',cfg,[0,0,0],[0,0,0],allow_limit_preview=True)
    assert len(job.points)>1 and job.maximum[2]==2 and not job.limits_checked
    assert job.limit_violations and job.limit_violations[0].startswith('Z path')
    with pytest.raises(ValueError,match='Preview only'):
        run_live(job,cfg,[0,0,0],RunControl(),lambda value:None)


def test_regenerated_preview_with_correct_work_offset_can_run():
    cfg=MachineConfig(tool_lengths={'16':0})
    source='T16M6\nG0X1\nG43Z2H16\n'
    job=plan(source,cfg,[0,0,-10],[0,0,-10],allow_limit_preview=True)
    assert job.limits_checked and not job.limit_violations and job.end==(1,0,-8)


def test_disabling_limit_checks_never_creates_runnable_plan():
    job=plan('G1X1F300',MachineConfig(),[0,0,0],[0,0,0],enforce_limits=False)
    assert not job.limits_checked


def test_preview_limit_warning_is_visible_and_run_is_blocked(window,qt):
    window.enable(); window.editor.setPlainText('G1Z2F300'); window.generate()
    wait(qt,lambda:not window.busy)
    assert window.preview_plan and window.current_plan is None
    assert len(window.toolpath.points)>1 and 'PREVIEW ONLY' in window.plan_info.text()
    assert 'Z path' in window.plan_info.text() and not window.start_btn.isEnabled()
    window.run_plan(window.preview_plan)
    assert not window.running and window.enabled and window.coords.referenced


def test_missing_tool_preview_preserves_enabled_controller_and_reference(window,qt):
    class Backend(ReviewBackend):
        armed=True; stops=0
        def disarm(self): self.stops+=1; self.armed=False
    backend=Backend(); window.hardware=backend; window.simulation=False
    window.enabled=True; window.coords.referenced=True
    window.editor.setPlainText('T16M6\nG43H16\nG1X1F300'); window.generate()
    wait(qt,lambda:not window.busy)
    assert backend.armed and backend.stops==0 and window.enabled and window.coords.referenced
    assert 'Tool 16' in window.plan_info.text() and window.current_plan is None
    assert window.run_state.text()=='Preview blocked'
    backend.armed=False
