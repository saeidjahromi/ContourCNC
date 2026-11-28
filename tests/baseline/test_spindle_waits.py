"""Offline native-mock checks of spindle waits, display state and cancellation."""
from dataclasses import replace
import threading
import time

import pytest

from contourcnc import app as ui
from contourcnc.execution import RunControl, RunUpdate, run_live
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from test_execution import hardware_fixture
from test_ui import qt, window, wait, ReviewBackend


SOURCE = 'M3S9000\nG4P0.001\nM3S18000\nG4P0.001\nM5\n'


def test_spindle_waits_report_acknowledged_rpm_and_leave_axes_still():
    config=MachineConfig(); job=plan(SOURCE,config,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); observations=[]
    backend.commissioning=replace(backend.commissioning,spindle_start_delay=.12,spindle_stop_delay=.12)
    backend.spindle(9000)  # A manually running spindle must stop before a new job.
    def update(value):
        if value.wait_message:
            assert 0<=value.wait_remaining<=.12
            assert value.position==(0,0,0)
            assert mock.pkm_pwm_value(5)==round(value.rpm/18000*1250)
            assert bool(mock.pkm_oc()&4)==bool(value.rpm)
            key=(value.wait_message,value.rpm)
            if not observations or observations[-1]!=key: observations.append(key)
    try:
        run_live(job,config,[0,0,0],RunControl(),update,backend=backend)
        assert observations==[('Spindle OFF wait',0),('Spindle speed wait',9000),
                              ('Spindle speed wait',18000),('Spindle OFF wait',0)]
        assert backend.status()['positions']==[0]*8 and mock.pkm_pwm_value(5)==0
    finally: backend.close()


@pytest.mark.parametrize('stop_at_rpm',[0,9000,18000])
def test_stop_during_each_spindle_wait_confirms_off_without_axis_movement(stop_at_rpm):
    config=MachineConfig(); job=plan(SOURCE,config,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); control=RunControl(); seen=[]
    backend.commissioning=replace(backend.commissioning,spindle_start_delay=.08,spindle_stop_delay=.08)
    backend.spindle(9000)
    def update(value):
        if value.wait_message:
            seen.append(value.rpm)
            if value.rpm==stop_at_rpm: control.stop.set()
    try:
        with pytest.raises(RuntimeError,match='Stopped by operator'):
            run_live(job,config,[0,0,0],control,update,backend=backend)
        assert stop_at_rpm in seen and max(seen)==stop_at_rpm
        assert not backend.armed and backend.diagnostics()['stop_confirmed']
        assert backend.status()['positions']==[0]*8
        assert mock.pkm_pwm_value(5)==0 and mock.pkm_oc()&4==0
    finally: backend.close()


def test_already_stopped_spindle_does_not_delay_subsequent_motion():
    config=MachineConfig(); job=plan('G1X0.1F300\n',config,[0,0,0],[0,0,0])
    backend,mock=hardware_fixture(); updates=[]
    backend.commissioning=replace(backend.commissioning,spindle_stop_delay=.15)
    try:
        backend.spindle(0,0)
        end=time.monotonic()+.18
        while time.monotonic()<end:
            backend.status(); time.sleep(.01)
        run_live(job,config,[0,0,0],RunControl(),updates.append,backend=backend)
        assert updates[-1].phase=='Complete' and updates[-1].position==(0.1,0,0)
        assert all(not update.wait_message for update in updates)
        assert mock.pkm_pwm_value(5)==0 and mock.pkm_oc()&4==0
    finally: backend.close()


def test_enable_remains_enable_before_home_without_automatic_review(window,monkeypatch):
    backend=ReviewBackend(); window.hardware=backend; window.simulation=False
    window.coords.referenced=False; calls=[]
    monkeypatch.setattr(window,'set_reference',lambda:calls.append('review'))
    window.refresh()
    assert window.enable_btn.text()=='Reset'
    window.enable_btn.click()
    assert calls==[] and not window.enabled and not backend.armed
    window.coords.referenced=True; window.refresh()
    assert window.enable_btn.text()=='Reset'


def test_main_window_displays_wait_countdown_and_acknowledged_spindle_speed(window,qt,monkeypatch):
    release=threading.Event()
    def run(job,config,reference,control,update,**kwargs):
        update(RunUpdate('Running',(0,0,0),1,100,9000,1,{},False,'Spindle speed wait',12.4))
        assert release.wait(3)
    monkeypatch.setattr(ui,'run_live',run)
    window.enable()
    job=plan(SOURCE,window.config,[0,0,0],[0,0,0])
    try:
        window.run_plan(job)
        wait(qt,lambda:window.run_state.text()=='Spindle speed wait')
        assert '13 s remaining' in window.line_status.text()
        assert window.spindle_status.text()=='Commanded  9000 rpm'
        assert window.stop_btn.isEnabled()
    finally:
        release.set(); wait(qt,lambda:not window.busy)


def test_idle_polling_is_suspended_during_stop(window,monkeypatch):
    backend=ReviewBackend(); window.hardware=backend; window.simulation=False; window.stopping=True
    calls=[]
    monkeypatch.setattr(window.idle_status,'configure',lambda *args:calls.append(args))
    window.sync_idle_status()
    assert calls==[()] and not window.polling
    window.stopping=False
