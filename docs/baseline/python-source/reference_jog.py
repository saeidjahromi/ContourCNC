"""Operator-controlled positioning before a known machine reference exists."""
from __future__ import annotations
import copy
import json
import threading
import time
from PySide6 import QtCore as C, QtGui as G, QtWidgets as W
from .commissioning import first_jog_plan, run_first_jog_check
from .model import MachineConfig, resources, data_directory
from .pokeys import CtypesTransport, PoKeysBackend, MotionStopped
from .test_panel import TestSignals, TestStopButton


def reference_step(config, axis, direction, distance, stop, report_path, *,
                   simulation=False, operator_ready=False, backend=None):
    if not simulation and operator_ready is not True:
        raise ValueError('Confirm physical clearance and E-stop readiness before positioning')
    if axis not in (0,1,2) or direction not in (-1,1) or distance not in (.1,1.,20.):
        raise ValueError('Choose one XYZ direction and a 0.1, 1 or 20 mm step')
    preset=MachineConfig(); preset.apply_preset(resources()/'presets/pokeys-10001.json')
    if (config.device_serial!=10001 or config.steps_per_mm!=preset.steps_per_mm or
            config.spindle_setup!=preset.spindle_setup or config.fault_input_setup!=preset.fault_input_setup):
        raise ValueError('Load the reviewed PoKeys 10001 setup before positioning')
    report=dict(kind='reference_positioning',simulation=simulation,axis='XYZ'[axis],
        direction=direction,distance_mm=distance,feed_mm_min=300,passed=False,
        reference_established=False,normal_commissioning_changed=False)
    job=None
    try:
        if stop.is_set(): raise MotionStopped('Positioning stopped before connection')
        if simulation:
            frames,job=first_jog_plan(config,[0]*8,axis,direction,8,distance,300.)
            deadline=time.monotonic()+job.duration
            while time.monotonic()<deadline:
                if stop.wait(.02): raise MotionStopped('Positioning stopped')
        else:
            if backend is None:
                backend=PoKeysBackend(CtypesTransport(resources()/'native/bin/ContourPoKeys.dll'))
            devices=[d for d in backend.discover(800) if d.serial==config.device_serial]
            if len(devices)!=1: raise RuntimeError('PoKeys 10001 was not uniquely discovered')
            if stop.is_set(): raise MotionStopped('Positioning stopped before connection')
            state=backend.connect_discovered(devices[0]); cfg=backend.configuration()
            report.update(before=state,configuration=cfg)
            if state['engine_state'] not in (0,101) or state['axis_enabled_mask']:
                raise RuntimeError('Axes must already be stopped and disabled')
            if not 3<=cfg['axes']<=8 or [v&~128 for v in cfg['axis_config'][:3]]!=[1,3,3]:
                raise RuntimeError('Controller axis direction settings differ from the tested setup')
            if cfg['pwm_duty'][5] or cfg['pe_oc_outputs']&4:
                raise RuntimeError('Spindle must be stopped before positioning')
            # The existing native bounded-jog path owns Stop, timeout, exact
            # counts and disconnect. No normal arm or reference is granted.
            run_first_jog_check(backend,config,axis,direction,stop,report_path,
                physical_estop_confirmed=True,saved_setup_reviewed=True,
                clearance_confirmed=True,fault_inputs_reviewed=True,distance=distance,feed=300.)
            report['native_test']=json.loads(report_path.read_text(encoding='utf-8'))
        if stop.is_set(): raise MotionStopped('Positioning stopped')
        report['passed']=True
        return report
    except BaseException as exc:
        report['error']=str(exc)
        if report_path.exists(): report['native_test']=json.loads(report_path.read_text(encoding='utf-8'))
        raise
    finally:
        try:
            if backend is not None: backend.close()
        finally:
            if job: job.path.unlink(missing_ok=True)
            report_path.parent.mkdir(parents=True,exist_ok=True)
            report_path.write_text(json.dumps(report,indent=2),encoding='utf-8')


class ReferenceJogWindow(W.QWidget):
    def __init__(self,config,parent=None):
        super().__init__(parent,C.Qt.Window)
        self.config=copy.deepcopy(config)
        self.active=False; self.stop_event=threading.Event()
        self.setWindowTitle('ContourCNC · manual positioning')
        self.setObjectName('machineTestPanel')
        self.setStyleSheet('QWidget#machineTestPanel { background: #EDF0F2; }')
        self.resize(740,590)
        self.signals=TestSignals(self)
        self.signals.completed.connect(self.complete)
        self.signals.failed.connect(self.failed)
        self.signals.finished.connect(self.finished)
        box=W.QVBoxLayout(self); box.setContentsMargins(24,24,24,24); box.setSpacing(14)
        title=W.QLabel('Manual positioning · no reference needed'); title.setObjectName('title'); box.addWidget(title)
        text=W.QLabel('Not referenced · spindle OFF · 300 mm/min\nEach click makes one bounded step, then disables and disconnects.\nUse 20 mm only in clear travel; reduce to 1 or 0.1 mm near the reference.\nFull machine soft limits are not available until the reference is established.')
        text.setWordWrap(True); box.addWidget(text)
        self.mode=W.QComboBox(); self.mode.addItems(['Simulation — no hardware','PoKeys 10001 — physical movement']); box.addWidget(self.mode)
        row=W.QHBoxLayout(); row.addWidget(W.QLabel('Step per click'))
        self.distance=W.QComboBox()
        for value in (.1,1.,20.): self.distance.addItem(f'{value:g} mm',value)
        self.distance.setCurrentIndex(1); row.addWidget(self.distance); box.addLayout(row)
        self.ready=W.QCheckBox('Spindle is stopped; other CNC/PoKeys apps are closed; physical E-stop is within reach.\nI will check clearance for the selected direction and full step before every click.')
        box.addWidget(self.ready)
        grid=W.QGridLayout(); self.jogs=[]
        for axis,name in enumerate('XYZ'):
            for column,direction in enumerate((-1,1)):
                button=W.QPushButton(name+(' −' if direction<0 else ' +'))
                button.setMinimumHeight(48)
                button.clicked.connect(lambda checked=False,a=axis,d=direction:self.start(a,d))
                grid.addWidget(button,axis,column); self.jogs.append(button)
        box.addLayout(grid)
        self.stop_button=TestStopButton('STOP — Esc'); self.stop_button.setMinimumHeight(76)
        self.stop_button.clicked.connect(self.stop); box.addWidget(self.stop_button)
        self.status=W.QLabel('Opening this window does not connect or move the machine.'); self.status.setWordWrap(True); box.addWidget(self.status)
        done=W.QPushButton('Done positioning · return to main screen'); done.clicked.connect(self.close); box.addWidget(done)
        self.escape=G.QShortcut(G.QKeySequence('Escape'),self); self.escape.activated.connect(self.stop)
        for widget in (self.mode,self.distance): widget.currentIndexChanged.connect(self.changed)
        self.ready.toggled.connect(self.refresh); self.refresh()

    def changed(self,*_):
        self.ready.setChecked(False); self.refresh()

    def refresh(self,*_):
        for widget in (self.mode,self.distance,self.ready): widget.setEnabled(not self.active)
        for button in self.jogs: button.setEnabled(not self.active and (self.mode.currentIndex()==0 or self.ready.isChecked()))
        self.stop_button.setEnabled(self.active)

    def start(self,axis,direction):
        if self.active or self.mode.currentIndex()!=0 and not self.ready.isChecked(): return
        self.active=True; self.stop_event.clear()
        simulation=self.mode.currentIndex()==0; distance=self.distance.currentData()
        self.status.setText(f'{"XYZ"[axis]} {direction*distance:+g} mm · spindle OFF')
        self.refresh()
        path=data_directory()/'reference-positioning'/f'{time.time_ns()}.json'
        def work():
            try:
                result=reference_step(self.config,axis,direction,distance,self.stop_event,path,
                    simulation=simulation,operator_ready=True)
                self.signals.completed.emit(result)
            except BaseException as exc: self.signals.failed.emit(str(exc))
            finally: self.signals.finished.emit()
        self.worker=threading.Thread(target=work,name='ContourCNC reference positioning',daemon=False)
        self.worker.start()

    def complete(self,result):
        self.status.setText('Step complete · '+('simulation only.' if result['simulation'] else 'controller stopped and disconnected.')+' Check clearance before the next click.')

    def failed(self,error):
        self.ready.setChecked(False); self.status.setText(str(error))

    def finished(self):
        self.active=False; self.refresh()

    def stop(self):
        if self.active:
            self.stop_event.set(); self.status.setText('STOP requested · waiting for controller confirmation…')

    def closeEvent(self,event):
        if self.active: self.stop(); event.ignore()
        else: event.accept()
