from __future__ import annotations
from dataclasses import asdict
from pathlib import Path
import bisect, copy, json, math, sys, threading, time, traceback
from PySide6 import QtCore as C, QtGui as G, QtWidgets as W
from . import __version__
from .model import MachineConfig, Coordinates, FIXTURES, resources, data_directory
from .planner import plan, MotionPlan, config_signature
from .execution import RunControl,JogControl,run_live
from .keyboard_jog import KeyboardJogger,jog_target,vector_jog_target
from .pointer_jog import PointerJogger
from .idle_status import IdleStatus
from .restart import restart_plan,restart_point,require_restart_position
from .recovery import RecoveryJournal,read_recovery,recovery_config_compatible
from .probing import touch_off,ProbeSession
from .ui_widgets import CodeEditor,ReferenceDialog,ToolTableDialog,ProbeDialog,PositionReadout,FixtureDialog,ElidedLabel
from .pokeys import PoKeysBackend, CtypesTransport, Commissioning
from .motion_service import MotionServiceBackend
from .commissioning import run_first_jog_check
from .enable_control import enable_reviewed
from .jogging import jogging_config,home_in_place
from .motor_settings import MotorSettingsDialog
from .operator_controls import JogControls,FeedOverrideControl
from .console_layout import build_layout
from .operator_input import OperatorInputFilter
from .mdi import plan_command
from .reference import ReferenceStore,reference_identity
from .operator_features import OperatorFeatures
from .resume import suggest_resume
from .theme import STYLE, apply_theme as apply_operator_theme



def label(text, name=None):
    q=W.QLabel(text)
    if name: q.setObjectName(name)
    return q

def button(text, fn, name=None):
    q=W.QPushButton(text); q.clicked.connect(fn)
    q.setMinimumHeight(32)
    if name: q.setObjectName(name)
    return q

def panel(title):
    frame=W.QFrame(); frame.setObjectName('panel'); box=W.QVBoxLayout(frame)
    box.setContentsMargins(16,14,16,14); box.setSpacing(10)
    box.addWidget(label(title,'section'))
    return frame,box

class Signals(C.QObject):
    result=C.Signal(object); error=C.Signal(str); finished=C.Signal(); progress=C.Signal(object)

class Task(C.QRunnable):
    def __init__(self,fn): super().__init__(); self.fn=fn; self.signals=Signals()
    def run(self):
        try: self.signals.result.emit(self.fn(self.signals.progress.emit))
        except Exception as e: self.signals.error.emit(str(e))
        finally: self.signals.finished.emit()

class Toolpath(W.QWidget):
    def __init__(self):
        super().__init__(); self.setMinimumSize(380,150)
        self._points=[]; self.machine=[0,0,0]; self.offset=[0,0,0]; self.fixture='G54'; self.iso=True; self.zoom=1.
        self._view_cache=None; self._layer_cache=None;self.notice='Load a G-code file to generate its toolpath.'
        self.setAccessibleName('Planned toolpath preview')
        self.setToolTip('Double-click to fit. Cyan = planned path; amber = tool position. XY / 3D changes the view.')
    @property
    def points(self): return self._points
    @points.setter
    def points(self,value):
        self._points=value; self._view_cache=None; self._layer_cache=None; self.update()
    def set_position(self,machine,offset):
        machine=list(machine); offset=list(offset)
        if self.machine==machine and self.offset==offset: return
        self.machine=machine; self.offset=offset; self.update()
    def projection(self,p):
        x,y,z=p
        return ((x-y)*.866, -(x+y)*.40-z*.90) if self.iso else (x,-y)
    def wheelEvent(self,e):
        e.accept()
    def reset_view(self): self.zoom=1.; self._view_cache=None; self.update()
    def mouseDoubleClickEvent(self,e): self.reset_view()
    def path_geometry(self):
        key=(id(self.points),len(self.points),tuple(self.offset),self.width(),self.height(),self.iso,self.zoom,
             tuple(self.machine) if not self.points else None)
        if self._view_cache and self._view_cache[0]==key: return self._view_cache[1:]
        proj=[self.projection(q) for q in self.points+[tuple(self.offset),tuple(self.machine)]]
        xs=[q[0] for q in proj]; ys=[q[1] for q in proj]
        xmin,xmax=min(xs,default=0),max(xs,default=100); ymin,ymax=min(ys,default=0),max(ys,default=100)
        scale=min((self.width()-100)/max(xmax-xmin,20),(self.height()-90)/max(ymax-ymin,20))*self.zoom
        center=((xmin+xmax)/2,(ymin+ymax)/2)
        def projected(q): return C.QPointF(self.width()/2+(q[0]-center[0])*scale,self.height()/2+(q[1]-center[1])*scale)
        path=G.QPainterPath()
        if self.points:
            path.moveTo(projected(proj[0]))
            for q in proj[1:len(self.points)]: path.lineTo(projected(q))
        self._view_cache=(key,path,scale,center)
        return path,scale,center
    def path_layer(self):
        path,scale,center=self.path_geometry()
        ratio=self.devicePixelRatioF(); key=(self._view_cache[0],ratio)
        if self._layer_cache and self._layer_cache[0]==key:
            return self._layer_cache[1],scale,center
        # Stroking a dense CAM path is expensive even when its geometry is
        # cached. Rasterize once per view change, then draw the live marker
        # separately. Physical-pixel sizing keeps high-DPI previews sharp.
        layer=G.QPixmap(max(1,round(self.width()*ratio)),max(1,round(self.height()*ratio)))
        layer.setDevicePixelRatio(ratio); layer.fill(G.QColor('#192E3C'))
        p=G.QPainter(layer); p.setRenderHint(G.QPainter.Antialiasing)
        p.setPen(G.QPen(G.QColor('#263E4D'),1))
        for x in range(0,self.width(),30): p.drawLine(x,0,x,self.height())
        for y in range(0,self.height(),30): p.drawLine(0,y,self.width(),y)
        if len(self.points)>1:
            p.setPen(G.QPen(G.QColor('#84C6D5'),1.4)); p.drawPath(path)
        p.end(); self._layer_cache=(key,layer)
        return layer,scale,center
    def paintEvent(self,e):
        layer,scale,center=self.path_layer()
        p=G.QPainter(self); p.drawPixmap(0,0,layer); p.setRenderHint(G.QPainter.Antialiasing)
        def screen(q):
            x,y=self.projection(q)
            return C.QPointF(self.width()/2+(x-center[0])*scale,self.height()/2+(y-center[1])*scale)
        origin=screen(self.offset)
        p.setPen(G.QPen(G.QColor('#C9D6E5'),1,C.Qt.DashLine))
        p.drawLine(origin+C.QPointF(-14,0),origin+C.QPointF(14,0)); p.drawLine(origin+C.QPointF(0,-14),origin+C.QPointF(0,14))
        p.drawText(origin+C.QPointF(8,-10),self.fixture+' · 0')
        tool=screen(self.machine); p.setPen(G.QPen(G.QColor('#FFD591'),2)); p.setBrush(G.QColor('#C17C22'))
        p.drawEllipse(tool,5,5); p.drawLine(tool+C.QPointF(0,-18),tool+C.QPointF(0,-6))
        p.setPen(G.QColor('#B7C8DC')); p.setFont(G.QFont('Segoe UI',10))
        p.drawText(18,26,'ISOMETRIC  /  XYZ' if self.iso else 'TOP VIEW  /  XY')
        p.drawText(18,self.height()-18,'Planned pulse path  ·  mm')
        if not self.points:
            p.setPen(G.QColor('#E1EAF6'));p.drawText(self.rect().adjusted(24,44,-24,-34),C.Qt.AlignCenter|C.Qt.TextWordWrap,self.notice)

class SettingsDialog(W.QDialog):
    def __init__(self,config,parent):
        super().__init__(parent); self.config=copy.deepcopy(config); self.setWindowTitle('Machine setup · ContourCNC'); self.resize(640,440)
        box=W.QVBoxLayout(self); box.addWidget(label('Axis calibration and travel','title'))
        note=label('These are independent settings. Verify them against the machine before enabling hardware.','muted'); note.setWordWrap(True); box.addWidget(note)
        self.table=W.QTableWidget(3,6); self.table.setHorizontalHeaderLabels(['Axis','Steps / mm','Max mm/min','Accel mm/s²','Min mm','Max mm'])
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        for i,a in enumerate('XYZ'):
            for j,v in enumerate([a,config.steps_per_mm[i],config.max_feed[i],config.acceleration[i],config.minimum[i],config.maximum[i]]):
                item=W.QTableWidgetItem(str(v)); self.table.setItem(i,j,item)
                if j==0: item.setFlags(item.flags() & ~C.Qt.ItemIsEditable)
        box.addWidget(self.table)
        self.preset_btn=button('Load PoKeys 10001 setup · 160 steps/mm',self.load_preset)
        self.preset_btn.setEnabled(config.device_serial in (0,10001)); box.addWidget(self.preset_btn)
        self.source_label=label(config.setup_source or 'Current values are independent of Mach3.','muted')
        self.source_label.setWordWrap(True); box.addWidget(self.source_label)
        box.addWidget(label('Work zero is separate from machine reference. Soft limits apply to machine coordinates.','muted'))
        actions=W.QDialogButtonBox(W.QDialogButtonBox.Save|W.QDialogButtonBox.Cancel); actions.accepted.connect(self.save); actions.rejected.connect(self.reject); box.addWidget(actions)
    def load_preset(self):
        try:
            self.config.apply_preset(resources()/'presets/pokeys-10001.json')
            for i in range(3):
                for j,key in enumerate(('steps_per_mm','max_feed','acceleration','minimum','maximum'),1):
                    self.table.item(i,j).setText(str(getattr(self.config,key)[i]))
            self.source_label.setText('160 steps/mm from Mach3; lower initial test speeds. Relay 1 / pin 17 / 18,000 RPM. Hardware verification remains required.')
        except Exception as e: W.QMessageBox.warning(self,'Preset not loaded',str(e))
    def save(self):
        try:
            for j,key in enumerate(['steps_per_mm','max_feed','acceleration','minimum','maximum'],1):
                setattr(self.config,key,[float(self.table.item(i,j).text()) for i in range(3)])
            self.config.validate(); self.accept()
        except Exception as e: W.QMessageBox.warning(self,'Check settings',str(e))

class FaultInputsDialog(W.QDialog):
    def __init__(self,values,parent):
        super().__init__(parent); self.setWindowTitle('External fault inputs'); self.resize(510,300)
        box=W.QVBoxLayout(self)
        note=label('Choose the connected fault signals and their active level. Unassigned inputs are not monitored. Controller engine, axis and limit faults are always checked.','muted')
        note.setWordWrap(True); box.addWidget(note)
        form=W.QFormLayout(); box.addLayout(form); self.inputs=[]
        for title,mask_key,low_key,bit in [('X driver','driver_error_mask','driver_error_active_low_mask',1),
                ('Y driver','driver_error_mask','driver_error_active_low_mask',2),
                ('Z driver','driver_error_mask','driver_error_active_low_mask',4),
                ('Spindle','misc_error_mask','misc_error_active_low_mask',128)]:
            combo=W.QComboBox(); combo.addItems(['Not assigned','Fault when LOW','Fault when HIGH'])
            combo.setCurrentIndex((1 if values.get(low_key,0)&bit else 2) if values.get(mask_key,0)&bit else 0)
            form.addRow(title,combo); self.inputs.append((combo,mask_key,low_key,bit))
        actions=W.QDialogButtonBox(W.QDialogButtonBox.Save|W.QDialogButtonBox.Cancel)
        actions.accepted.connect(self.accept); actions.rejected.connect(self.reject); box.addWidget(actions)

    def values(self):
        result=dict(driver_error_mask=0,driver_error_active_low_mask=0,misc_error_mask=0,misc_error_active_low_mask=0)
        for combo,mask_key,low_key,bit in self.inputs:
            if combo.currentIndex(): result[mask_key]|=bit
            if combo.currentIndex()==1: result[low_key]|=bit
        return result


class HardwareDialog(W.QDialog):
    def __init__(self,snapshot,serial,existing,parent,prepare=False):
        super().__init__(parent); self.prepare=prepare; self.snapshot=snapshot; self.serial=serial
        self.setWindowTitle('Prepare controller' if prepare else 'Review controller & spindle');self.resize(760,640)
        outer=W.QVBoxLayout(self);tabs=W.QTabWidget();outer.addWidget(tabs)
        content=W.QWidget();box=W.QVBoxLayout(content);tabs.addTab(content,'Controller / checks');controller_box=box
        box.addWidget(label(f'PoKeys57CNC · serial {serial}','title'))
        intro=('Preparation turns the selected spindle output OFF, sets speed PWM to 20 kHz at zero output, and enables a 300 ms communication timeout. '
               'It leaves motion disabled. No settings are saved to controller flash memory.' if prepare else
               'Review the machine settings and record only checks that have been performed. Saving this review does not enable motion or write controller settings.')
        text=label(intro,'muted'); text.setWordWrap(True); box.addWidget(text)
        timeout=f"{snapshot['failsafe_ticks']*100} ms" if snapshot['failsafe_ticks'] else 'OFF'
        summary=label(f"Controller slots: {snapshot['axes']} · Motors controlled: X / Y / Z\nCommunication timeout now: {timeout}",'banner')
        summary.setWordWrap(True); box.addWidget(summary)
        self.fault_policy={k:existing.get(k,0) for k in ('driver_error_mask','driver_error_active_low_mask','misc_error_mask','misc_error_active_low_mask')}
        fault_row=W.QHBoxLayout(); self.fault_summary=label('','muted'); self.fault_summary.setWordWrap(True); fault_row.addWidget(self.fault_summary,1)
        fault_row.addWidget(button('Fault inputs…',self.edit_fault_inputs)); box.addLayout(fault_row)
        self.fault_review=W.QCheckBox('I have reviewed which external fault inputs are monitored')
        box.addWidget(self.fault_review); self.show_fault_summary()
        spindle_page=W.QWidget();box=W.QVBoxLayout(spindle_page);tabs.addTab(spindle_page,'Spindle mapping')
        self.spindle_mode=W.QCheckBox('Use spindle control'); self.spindle_mode.setChecked(existing.get('pwm_channel',-1)>=0); box.addWidget(self.spindle_mode)
        self.mapping=W.QWidget(); form=W.QFormLayout(self.mapping); form.setContentsMargins(0,0,0,0); box.addWidget(self.mapping)
        self.pwm=W.QComboBox()
        for channel,pin in enumerate(snapshot['pwm_pin_number']):
            self.pwm.addItem(f'Pin {pin}'+(' · isolated 0–10 V' if pin==17 else ''),channel)
        self.pwm.setCurrentIndex(max(0,self.pwm.findData(existing.get('pwm_channel',5))))
        form.addRow('Speed output',self.pwm)
        self.run_output=W.QComboBox()
        for title,bit in [('Digital pin',-1),('Relay 1',2),('Relay 2',1),('OC 1',3),('OC 2',4),('OC 3',5),('OC 4',6),('SSR 1',7),('SSR 2',0)]:
            self.run_output.addItem(title,bit)
        self.run_output.setCurrentIndex(max(0,self.run_output.findData(existing.get('enable_pe_output',-1)))); form.addRow('Run output',self.run_output)
        self.fields={}
        for key,title,default,maximum in [('enable_pin','Run digital pin (only for Digital pin)',0,55),('direction_pin','Direction pin (0 = CW only)',0,55),('spindle_max_rpm','RPM at full speed output',24000,100000)]:
            entry=W.QSpinBox(); entry.setRange(0,maximum); entry.setValue(int(existing.get(key,default))); self.fields[key]=entry; form.addRow(title,entry)
        self.active_high=W.QCheckBox('Run output active high'); self.active_high.setChecked(existing.get('enable_active_high',True)); form.addRow(self.active_high)
        self.cw_level=W.QCheckBox('CW direction output high'); self.cw_level.setChecked(bool(existing.get('cw_level',1))); form.addRow(self.cw_level)
        for key,title in [('spindle_start_delay','Spindle start wait (s)'),('spindle_stop_delay','Spindle stop wait (s)')]:
            entry=W.QDoubleSpinBox(); entry.setRange(0,60); entry.setDecimals(1); entry.setValue(existing.get(key,1.)); self.fields[key]=entry; form.addRow(title,entry)
        self.estop=W.QCheckBox('Independent E-stop and axis communication-loss stop have been tested')
        self.scale=W.QCheckBox('XYZ order, direction, steps/mm and travel have been verified')
        self.spindle=W.QCheckBox('Spindle wiring, off state and speed scaling have been verified')
        self.relay_failsafe=W.QCheckBox('Dedicated spindle output switches OFF on communication loss (tested)')
        for w in [self.estop,self.scale,self.spindle,self.relay_failsafe]:
            controller_box.addWidget(w);w.setVisible(not prepare)
        controller_box.addStretch();box.addStretch()
        details=W.QWidget();detail_box=W.QVBoxLayout(details);tabs.addTab(details,'Snapshot')
        read=W.QPlainTextEdit(json.dumps(snapshot,indent=2));read.setReadOnly(True);read.setVerticalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff);read.setHorizontalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff);detail_box.addWidget(read)
        pages=W.QHBoxLayout();detail_box.addLayout(pages)
        pages.addWidget(button('Previous page',lambda:read.verticalScrollBar().setValue(read.verticalScrollBar().value()-read.verticalScrollBar().pageStep())))
        pages.addWidget(button('Next page',lambda:read.verticalScrollBar().setValue(read.verticalScrollBar().value()+read.verticalScrollBar().pageStep())))
        actions=W.QDialogButtonBox(W.QDialogButtonBox.Save|W.QDialogButtonBox.Cancel)
        if prepare: actions.button(W.QDialogButtonBox.Save).setText('Prepare · outputs OFF')
        actions.accepted.connect(self.save); actions.rejected.connect(self.reject); outer.addWidget(actions)
        self.spindle_mode.toggled.connect(self.update_fields); self.run_output.currentIndexChanged.connect(self.update_fields); self.update_fields()

    def show_fault_summary(self):
        mapped=[]
        for title,key,low_key,bit in [('X','driver_error_mask','driver_error_active_low_mask',1),('Y','driver_error_mask','driver_error_active_low_mask',2),
                                     ('Z','driver_error_mask','driver_error_active_low_mask',4),('Spindle','misc_error_mask','misc_error_active_low_mask',128)]:
            if self.fault_policy[key]&bit: mapped.append(title+(' LOW' if self.fault_policy[low_key]&bit else ' HIGH'))
        self.fault_summary.setText('External fault feedback: '+(', '.join(mapped) if mapped else 'none assigned. Driver and spindle fault feedback is not monitored.'))

    def edit_fault_inputs(self):
        dialog=FaultInputsDialog(self.fault_policy,self)
        if dialog.exec()==W.QDialog.Accepted:
            self.fault_policy=dialog.values(); self.fault_review.setChecked(False); self.show_fault_summary()

    def update_fields(self,*args):
        on=self.spindle_mode.isChecked(); dedicated=self.run_output.currentData()!=-1
        self.mapping.setEnabled(on); self.fields['enable_pin'].setEnabled(on and not dedicated)
        self.spindle.setEnabled(on); self.relay_failsafe.setEnabled(on and dedicated)

    def save(self):
        try:
            on=self.spindle_mode.isChecked(); channel=self.pwm.currentData() if on else -1
            pe_output=self.run_output.currentData() if on else -1
            values={k:w.value() for k,w in self.fields.items()}
            values.update(pwm_channel=channel,pwm_pin_number=self.snapshot['pwm_pin_number'][channel] if on else 0,
                enable_pin=values['enable_pin'] if on and pe_output==-1 else 0,enable_pe_output=pe_output,
                direction_pin=values['direction_pin'] if on else 0,cw_level=int(self.cw_level.isChecked()),
                pe_output_failsafe_verified=on and pe_output!=-1 and self.relay_failsafe.isChecked())
            self.expected=Commissioning(serial=self.serial,fingerprint=self.snapshot['fingerprint'],axes=self.snapshot['axes'],
                physical_estop_verified=self.estop.isChecked(),direction_and_scale_verified=self.scale.isChecked(),
                fault_inputs_reviewed=self.fault_review.isChecked(),**self.fault_policy,
                enable_active_high=self.active_high.isChecked(),spindle_verified=on and self.spindle.isChecked(),**values)
            self.expected.validate(for_prepare=self.prepare); self.accept()
        except Exception as e: W.QMessageBox.warning(self,'Configuration incomplete',str(e))

class FirstJogDialog(W.QDialog):
    def __init__(self,config,parent):
        super().__init__(parent); self.setWindowTitle('First motion test'); self.resize(590,460)
        box=W.QVBoxLayout(self); box.addWidget(label('One small move · spindle OFF','title'))
        note=label('This test prepares the controller with outputs OFF, then sends one slow move on one axis. It ends disabled and disconnected. It does not establish a machine reference or approve normal G-code operation.','muted')
        note.setWordWrap(True); box.addWidget(note)
        form=W.QFormLayout(); box.addLayout(form)
        self.axis=W.QComboBox(); self.axis.addItems(['X','Y','Z']); form.addRow('Axis',self.axis)
        self.direction=W.QComboBox(); self.direction.addItem('Positive (+)',1); self.direction.addItem('Negative (−)',-1); form.addRow('Direction',self.direction)
        self.distance_choice=W.QComboBox()
        for value in (.1,1.,20.): self.distance_choice.addItem(f'{value:g} mm',value)
        form.addRow('Distance',self.distance_choice)
        self.test_feed=W.QComboBox()
        for value in (30.,300.): self.test_feed.addItem(f'{value:g} mm/min',value)
        form.addRow('Feed',self.test_feed)
        self.distance=label('','banner'); self.distance.setWordWrap(True); box.addWidget(self.distance)
        def description():
            steps=config.steps_per_mm[self.axis.currentIndex()]
            distance=self.distance_choice.currentData()
            self.distance.setText(f'{distance:.4f} mm at the saved {steps:g} steps/mm. Feed: {self.test_feed.currentData():g} mm/min.\nConfirm clearance for the entire selected distance; the machine reference is not yet verified.')
            if hasattr(self,'clear'): self.clear.setChecked(False)
        self.axis.currentIndexChanged.connect(description); self.direction.currentIndexChanged.connect(description)
        self.distance_choice.currentIndexChanged.connect(description); self.test_feed.currentIndexChanged.connect(description); description()
        self.estop=W.QCheckBox('The independent physical E-stop works and is within reach')
        self.setup=W.QCheckBox('I reviewed the saved XYZ calibration and motor connections')
        self.clear=W.QCheckBox('The tool and axes have clearance for this signed move')
        self.faults=W.QCheckBox('I understand that external driver/spindle fault feedback is unassigned')
        for widget in (self.estop,self.setup,self.clear,self.faults): box.addWidget(widget)
        note=label('The reviewed serial-10001 setup uses Relay 1 and PWM pin 17. Both stay OFF throughout this test. Controller engine, axis, limit and communication faults remain checked.','muted')
        note.setWordWrap(True); box.addWidget(note)
        actions=W.QDialogButtonBox(W.QDialogButtonBox.Ok|W.QDialogButtonBox.Cancel)
        self.go=actions.button(W.QDialogButtonBox.Ok); self.go.setText('Run one test move'); self.go.setEnabled(False)
        def ready(): self.go.setEnabled(all(w.isChecked() for w in (self.estop,self.setup,self.clear,self.faults)))
        for widget in (self.estop,self.setup,self.clear,self.faults): widget.toggled.connect(ready)
        actions.accepted.connect(self.accept); actions.rejected.connect(self.reject); box.addWidget(actions)


class MainWindow(OperatorFeatures,W.QMainWindow):
    def __init__(self):
        super().__init__(); self.setWindowTitle(f'ContourCNC · Development build {__version__}'); self.setMinimumSize(1000,720)
        available=W.QApplication.primaryScreen().availableGeometry(); self.resize(min(1440,available.width()-32),min(940,available.height()-48))
        self.config=MachineConfig.load(); self.simulation_offsets=self.config.get_work_offsets(); self.simulation_fixture=self.config.active_fixture
        self.coords=Coordinates(offset=self.config.get_work_offset(),referenced=True,homed_axes=[True]*3)
        self.pending_work_zeros={name:set() for name in FIXTURES}
        self.hardware=None; self.simulation=True; self.enabled=False; self.busy=False; self.polling=False; self.running=False; self.stopping=False
        self.idle_status=IdleStatus(); self.idle_poll_failed=False; self.controller_state=None; self.enable_attempt=None
        self.current_plan=None; self.preview_plan=None; self.stop_event=threading.Event(); self.jobs=[]; self.filename='No file loaded'; self.rpm=0
        self.mdi_plan=None;self.mdi_command='';self.reference_store=ReferenceStore(data_directory()/'machine-reference.json')
        self.reference_continuity=False;self.reference_decision=None;self._reference_checkpoint_key=None;self.last_controller_status=None
        self._last_recovery_notice=None;self._stop_position_verified=False
        self.run_control=None; self.restart_original=None; self.current_restart=None; self.last_line=0
        self.programmed_feed=None;self.programmed_motion=None;self.programmed_spindle=None;self.programmed_spindle_flags=0;self.readout_preview=False
        self.pool=C.QThreadPool.globalInstance(); self.error_message=''; self.completed_runs=0
        self.init_operator_features()
        build_layout(self,label,button,panel,Toolpath)
        self.timer=C.QTimer(self); self.timer.timeout.connect(self.poll); self.timer.start(100)
        self.setFocusPolicy(C.Qt.StrongFocus)
        self.keyboard=KeyboardJogger(self,self.keyboard_toggle,
            lambda:self.enabled and not (self.busy or self.running or self.stopping or self.rpm),
            self.keyboard_jog,self.stop,self.keyboard_jog_vector)
        self.input_filter=OperatorInputFilter(self)
        self.pointer=PointerJogger(self,lambda:self.jog_mode.currentIndex()==1,
            lambda:self.enabled and not (self.busy or self.running or self.stopping or self.rpm),self.keyboard_jog)
        for b in self.jog_buttons: self.pointer.bind(b,b.property('jog_axis'),b.property('jog_sign'))
        self.stop_shortcut=G.QShortcut(G.QKeySequence(C.Qt.Key_Escape),self)
        self.stop_shortcut.activated.connect(lambda:self.stop() if self.busy or self.enabled or self.stopping else None)
        self.start_operator_timers();self.refresh_recent_files()
        self.jog_mode_changed();self.refresh(); self.message('ContourCNC started in simulation. Hardware is not contacted automatically.'); self.refresh_recovery()

    def keyboard_state_changed(self,on):
        self.keyboard_toggle.setText('Keyboard jog')
        self.keyboard_toggle.setToolTip('Arrow keys move X/Y; Page Up/Down moves Z. Release stops.' if on else 'Click to enable keyboard jogging. Green means ON.')

    def finish_speed_entry(self):
        focus=W.QApplication.focusWidget()
        if focus in (self.jog_feed.editor,self.jog_feed.editor.lineEdit()):
            self.jog_feed.editor.interpretText()
            # Qt's Return handling can restore the editor's focus after its
            # editingFinished signal; transfer only after that event finishes.
            C.QTimer.singleShot(0,lambda:self.setFocus(C.Qt.OtherFocusReason) if W.QApplication.focusWidget() in (self.jog_feed.editor,self.jog_feed.editor.lineEdit()) else None)

    def page_text(self,editor,direction):
        bar=editor.verticalScrollBar();bar.setValue(bar.value()+direction*max(1,bar.pageStep()))

    def view_code_line(self):
        block=self.editor.document().findBlockByNumber(self.restart_line.value()-1)
        if block.isValid():self.editor.setTextCursor(G.QTextCursor(block));self.editor.centerCursor()

    def zoom_view(self,factor):
        self.toolpath.zoom=min(8,max(.2,self.toolpath.zoom*factor));self.toolpath.update()

    def clear_mdi_review(self,*args):
        if self.mdi_plan:
            try:self.mdi_plan.path.unlink(missing_ok=True)
            except OSError:pass
        self.mdi_plan=None
        if hasattr(self,'mdi_run_btn'):self.mdi_run_btn.setEnabled(False)

    def review_mdi(self):
        if self.busy or self.running or self.stopping:return
        self.clear_mdi_review();command=self.mdi_input.text().strip()
        if not self.coords.referenced:
            self.mdi_info.setText('Restore the saved machine position or set machine Home before an absolute command.');return
        cfg=self.motion_config();initial=self.coords.machine.copy();offset=self.coords.offset.copy();feed=self.jog_feed.value()
        self.stop_event.clear();self.mdi_info.setText('Checking command and travel limits…')
        def ready(job):
            self.mdi_plan=job;self.mdi_command=command
            work=[job.end[a]-offset[a] for a in range(3)]
            self.mdi_info.setText('Destination · work '+ '  '.join(f'{a}{v:.3f}' for a,v in zip('XYZ',work))+f' mm\nMachine '+ '  '.join(f'{a}{v:.3f}' for a,v in zip('XYZ',job.end))+' mm\nCheck the whole route is clear, then Run command. The spindle stays OFF.')
        def rejected(error):self.mdi_info.setText('Command blocked: '+str(error))
        self.task(lambda emit:plan_command(command,cfg,initial,offset,feed,stop_event=self.stop_event),ready,error_handler=rejected)

    def execute_mdi(self):
        job=self.mdi_plan
        if self.busy or self.running or self.stopping or not self.enabled or not self.coords.referenced or self.rpm or not job:return
        if self.position_warning:self.review_current_position(self.execute_mdi);return
        if (job.config_signature!=config_signature(self.motion_config()) or tuple(self.coords.offset)!=job.offset or
                any(abs(self.coords.machine[a]-job.start[a])>.51/self.config.steps_per_mm[a] for a in range(3))):
            self.clear_mdi_review();self.mdi_info.setText('Position or setup changed. Review this command again.');return
        self.mdi_plan=None;self.invalidate();self.stop_event.clear()
        self.run_plan(job,record_job=False)

    def checkpoint_reference(self,status,*,clean_shutdown=False):
        if self.simulation or not self.config.device_serial or not self.reference_continuity or self.position_warning or not status:return
        backend=self.hardware
        if backend is not None and (not backend.connected or backend.faulted or
                ('session_generation' in status and status['session_generation']!=backend.session_generation)):
            raise RuntimeError('Cannot checkpoint a stale or faulted controller session')
        if not status.get('connected') or status.get('serial')!=self.config.device_serial:
            raise RuntimeError('Reference checkpoint requires the current controller serial and connection')
        if (any(status.get(k) for k in ('faulted','pending_motion','streaming','held','hold_pending','probe_active','first_jog_active'))
                or status.get('engine_state') not in (0,3,101)):
            if clean_shutdown:raise RuntimeError('Cannot save a clean reference while controller position is unsettled')
            return
        identity=reference_identity(self.config)
        if self._reference_checkpoint_key is not None and self._reference_checkpoint_key[0]!=identity:
            self.invalidate_reference('Machine calibration or controller mapping changed before checkpoint')
            raise RuntimeError('Review the saved machine reference after changing calibration or controller mapping')
        key=(identity,tuple(status.get('positions',())),tuple(self.coords.reference),
             tuple(self.coords.homed_axes),self.coords.referenced,clean_shutdown)
        if key==self._reference_checkpoint_key:return
        if self.coords.referenced or any(self.coords.homed_axes):
            coords=copy.deepcopy(self.coords);coords.machine=[status['positions'][a]/self.config.steps_per_mm[a]-coords.reference[a] for a in range(3)]
            self.reference_store.checkpoint(self.config,coords,status,clean_shutdown=clean_shutdown)
        else:
            self.reference_store.checkpoint_existing(self.config,status,continuity_verified=True,clean_shutdown=clean_shutdown)
        self._reference_checkpoint_key=key

    def invalidate_reference(self,reason):
        # In-memory permission is revoked even when the required disk update
        # fails. Callers must propagate that failure before starting any move.
        self.cancel_position_review()
        self.reference_continuity=False;self.reference_decision=None;self._reference_checkpoint_key=None
        if not self.simulation:self.clear_home()
        self.invalidate()
        self.reference_store.mark_uncertain(reason)

    def assess_saved_reference(self,status):
        self.cancel_position_review()
        self.reference_continuity=False;self._reference_checkpoint_key=None;self._stop_position_verified=False
        if (self.hardware is not None and 'session_generation' in status and
                status['session_generation']!=self.hardware.session_generation):
            self.clear_home();self.position_warning='';self.reference_decision=None
            raise RuntimeError('Controller session changed before saved Home could be assessed')
        self.reference_decision=self.reference_store.assess(self.config,status,controller_reset=self.idle_poll_failed)
        decision=self.reference_decision
        if decision.action=='restore':
            self.coords=decision.restore_coordinates(self.config);self.reference_continuity=True
            self.position_warning=''
            self.message('Saved machine home restored. Work offsets are unchanged.')
        elif decision.action=='confirm':
            record=decision.record
            self.coords=Coordinates(machine=[status['positions'][a]/self.config.steps_per_mm[a]-record.reference[a] for a in range(3)],offset=self.selected_offset(),reference=list(record.reference),referenced=all(record.homed_axes),homed_axes=list(record.homed_axes))
            self.position_warning=decision.reason;self.reference_continuity=False
            self.message('Machine Home retained. Review current reported position before the next cycle.',severity='warning')
            self.reference_restore_btn.setFocus()
        else:
            self.clear_home();self.position_warning=''
            self.message(decision.reason,severity='warning')

    def restore_saved_reference(self):
        if self.simulation or self.busy or self.running or self.stopping or self.enabled:return
        backend=self.hardware
        if not backend or not backend.connected or backend.faulted:return
        try:record=self.reference_store.load()
        except Exception as exc:self.message(str(exc));return
        if record is None:self.message('No saved home yet. Set machine Home once; it will then be retained.');return
        position='  '.join(f'{a} {v:.3f}' for a,v in zip('XYZ',record.machine))
        question=f'Saved machine position: {position} mm\nRecorded: {record.checkpoint_recorded}\n\nIs the machine physically still at this position? Confirm only if it has not moved since this record. This restores the saved machine home and keeps all work offsets. It does not move the machine.'
        if W.QMessageBox.question(self,'Restore saved machine position',question,W.QMessageBox.Yes|W.QMessageBox.Cancel,W.QMessageBox.Cancel)!=W.QMessageBox.Yes:return
        generation=backend.session_generation
        def apply(status):
            if backend is not self.hardware or generation!=backend.session_generation:raise RuntimeError('Connection changed during position confirmation')
            self.coords=self.reference_store.confirm_saved_position(self.config,status,confirmed=True)
            self.reference_continuity=True;self._reference_checkpoint_key=None;self.invalidate();self.update_status(status)
            self.position_warning='';self.reference_decision=None;self.cancel_position_review()
            self.message('Saved machine home restored. No movement; all work offsets retained.')
        self.task(lambda emit:backend.status(session_generation=generation),apply)

    def message(self,text,severity='info'):
        text=str(text); self.status.setText(text); self.status.setToolTip(text)
        self.log.append_notice(time.strftime('%H:%M:%S')+'  '+text,severity)
        try:
            with (data_directory()/'session.log').open('a',encoding='utf-8') as f: f.write(time.strftime('%Y-%m-%d %H:%M:%S')+' '+text+'\n')
        except OSError as exc:
            # Logging must never prevent Stop or hide the original fault.
            if not getattr(self,'log_error',False): self.log.appendPlainText('Session log could not be saved: '+str(exc))
            self.log_error=True

    def current_fixture(self):
        return self.simulation_fixture if self.simulation else self.config.active_fixture

    def motion_config(self):
        config=copy.deepcopy(self.config)
        if self.simulation:
            for fixture,offset in self.simulation_offsets.items(): config.set_work_offset(offset,fixture)
            config.select_fixture(self.simulation_fixture)
            config.soft_limits_enabled=self.simulation_soft_limits
        return config

    def clear_home(self):
        self.coords.referenced=False;self.coords.homed_axes=[False]*3
        self.pending_work_zeros={name:set() for name in FIXTURES}

    def jog_config(self):
        homed=[True]*3 if self.coords.referenced else self.coords.homed_axes
        return jogging_config(self.motion_config(),self.coords.machine,homed)

    def home(self,axis=None):
        if self.busy or self.running or self.stopping or self.rpm: return
        axes=tuple(range(3)) if axis is None else (axis,)
        backend=None if self.simulation else self.hardware
        if backend is not None and (not backend.connected or backend.faulted):
            self.message('Connect a healthy controller before setting Home');return
        if not self.simulation and backend is None:return
        self.cancel_position_review();review=object();self._position_review_token=review
        identity=reference_identity(self.config)
        generation=None if backend is None else backend.session_generation
        def apply(status):
            if self._position_review_token is not review or reference_identity(self.config)!=identity:return
            if backend is not None and (backend is not self.hardware or generation!=backend.session_generation
                    or not backend.connected or backend.faulted):
                self.message('Connection changed while setting Home');return
            if any(status.get(key) for key in ('pending_motion','streaming','faulted','held','hold_pending','probe_active','first_jog_active')):
                raise RuntimeError('Home requires stationary motors')
            next_coords=copy.deepcopy(self.coords);candidate=self.motion_config()
            home_in_place(next_coords,candidate,status['positions'],axes)
            shifted=False
            for fixture,pending in self.pending_work_zeros.items():
                values=candidate.get_work_offset(fixture)
                for a in set(axes)&pending:
                    values[a]-=next_coords.reference[a]-self.coords.reference[a];shifted=True
                candidate.set_work_offset(values,fixture)
            if backend is not None:
                self.reference_store.mark_uncertain('Machine home is being explicitly redefined')
                self.reference_continuity=False;self._reference_checkpoint_key=None
            previous_config=None
            if shifted:
                if self.simulation:self.simulation_offsets=candidate.get_work_offsets()
                else:
                    previous_config=copy.deepcopy(self.config)
                    if not self.save_config(candidate):return
            next_coords.offset=candidate.get_work_offset()
            if backend is not None:
                next_coords.machine=[status['positions'][a]/self.config.steps_per_mm[a]-next_coords.reference[a] for a in range(3)]
                try:self.reference_store.checkpoint(self.config,next_coords,status)
                except Exception as checkpoint_error:
                    # Pre-Home work zeros may have been shifted to the new
                    # coordinate frame. Do not keep those offsets if its Home
                    # checkpoint was not committed. The old reference remains
                    # dirty and the original storage failure stays visible.
                    if previous_config is not None:
                        try:previous_config.save()
                        except Exception as rollback_error:
                            raise RuntimeError(f'{checkpoint_error}; previous work offsets could not be restored: {rollback_error}') from checkpoint_error
                        self.config=previous_config
                    raise
            self.coords=next_coords
            if backend is not None:self.reference_continuity=True
            for pending in self.pending_work_zeros.values():pending.difference_update(axes)
            self.position_warning='';self.reference_decision=None
            self.cancel_position_review()
            self.invalidate();self.message('Home '+('/'.join('XYZ'[a] for a in axes))+' set here. No movement.'+(' Saved for future sessions.' if not self.simulation else ''),severity='success');self.refresh()
        if backend is None:
            counts=[round((self.coords.machine[i]+self.coords.reference[i])*self.config.steps_per_mm[i]) for i in range(3)]+[0]*5
            apply({'positions':counts})
        else:self.task(lambda emit:backend.status(session_generation=generation),apply)

    def selected_offset(self):
        return list(self.simulation_offsets[self.simulation_fixture]) if self.simulation else self.config.get_work_offset()

    def reset_jog_inputs(self):
        self.keyboard.reset()
        if hasattr(self,'pointer'): self.pointer.reset()

    def jog_finished(self,control):
        self.keyboard.finished(control); self.pointer.finished(control)

    def jog_mode_changed(self,*args):
        if hasattr(self,'pointer'): self.pointer.release()
        if not hasattr(self,'jog_hint'): return
        held=self.jog_mode.currentIndex()==1
        self.jog_hint.setText(('Hold to move; release to stop. ' if held else 'One step per click. ')+
            '←/→ X · ↓/↑ Y · PgDn/PgUp Z. Esc stops.')
        self.refresh()

    def jog_button_clicked(self,axis,sign):
        if self.jog_mode.currentIndex()==0: self.jog(axis,sign)

    def select_fixture(self,name):
        if name not in FIXTURES: return
        if self.busy or self.running or self.stopping:
            self.fixture_select.blockSignals(True); self.fixture_select.setCurrentText(self.current_fixture()); self.fixture_select.blockSignals(False); return
        if self.simulation: self.simulation_fixture=name
        else:
            candidate=copy.deepcopy(self.config); candidate.select_fixture(name)
            if not self.save_config(candidate):
                self.fixture_select.blockSignals(True); self.fixture_select.setCurrentText(self.current_fixture()); self.fixture_select.blockSignals(False); return
        self.coords.offset=self.selected_offset(); self.invalidate(); self.refresh()
        self.message(f'{name} selected. No movement; regenerate the toolpath.'+(' Simulation fixture only.' if self.simulation else ''))

    def edit_fixtures(self):
        if self.busy or self.running or self.stopping or self.enabled: return
        dialog=FixtureDialog(self.motion_config(),self.simulation,self)
        if dialog.exec()!=W.QDialog.Accepted: return
        candidate=self.motion_config()
        for name,offset in dialog.offsets.items(): candidate.set_work_offset(offset,name)
        candidate.select_fixture(dialog.active); candidate.validate()
        if self.simulation:
            self.simulation_offsets=candidate.get_work_offsets(); self.simulation_fixture=candidate.active_fixture
        elif not self.save_config(candidate): return
        self.coords.offset=self.selected_offset(); self.invalidate(); self.refresh()
        self.message('Fixture offsets updated without movement. Regenerate the toolpath.'+(' Simulation only.' if self.simulation else ''))

    def work_editable(self):
        return not (self.busy or self.running or self.stopping) and (self.simulation or bool(self.hardware and self.hardware.connected and not getattr(self.hardware,'faulted',False)))

    def save_work_zero(self,offset,axes=()):
        if self.simulation: self.simulation_offsets[self.simulation_fixture]=list(offset)
        else:
            candidate=copy.deepcopy(self.config); candidate.set_work_offset(offset)
            if not self.save_config(candidate): return False
        for axis in axes:
            if not (self.coords.referenced or self.coords.homed_axes[axis]):self.pending_work_zeros[self.current_fixture()].add(axis)
        self.coords.offset=list(offset); self.invalidate(); self.refresh(); return True

    def zero_all(self):
        if not self.work_editable():return
        if self.save_work_zero(self.coords.machine,range(3)):
            self.message(f'{self.current_fixture()} XYZ work zero set. No movement; regenerate the toolpath.'+(' Simulation only.' if self.simulation else ''))

    def save_config(self,candidate=None,**changes):
        candidate=copy.deepcopy(candidate or self.config)
        for key,value in changes.items(): setattr(candidate,key,value)
        try:
            candidate.validate()
            mapping_changed=reference_identity(candidate)!=reference_identity(self.config)
            if mapping_changed:self.invalidate_reference('Machine calibration or reviewed controller mapping changed')
            candidate.save()
        except Exception as exc:
            self.failure('Settings were not saved; previous values retained: '+str(exc)); return False
        self.config=candidate
        return True

    def task(self,fn,result=None,progress=None,busy=True,error_handler=None):
        if busy and self.busy: return
        if busy: self.busy=True; self.refresh()
        task=Task(fn); self.jobs.append(task)
        handle_error=error_handler or self.failure
        failed=[False]
        def guarded(callback):
            def invoke(value):
                if failed[0]: return
                try: callback(value)
                except Exception as exc:
                    failed[0]=True; self.stop_event.set(); handle_error(str(exc))
            return invoke
        if result: task.signals.result.connect(guarded(result))
        if progress: task.signals.progress.connect(guarded(progress))
        task.signals.error.connect(handle_error)
        def done():
            if busy: self.busy=False
            self.jobs.remove(task); self.refresh()
        task.signals.finished.connect(done); self.pool.start(task)

    def failure(self,text):
        self.cancel_position_review()
        self.reset_jog_inputs()
        was_running=self.running
        if was_running: self.stop_event.set()
        self.running=False
        self.run_control=None
        operator_stop=(self.stop_event.is_set() and str(text).startswith('Stopped by operator')
            and not getattr(self.hardware,'faulted',False))
        notice=('Cycle stopped. Home and stopped position retained.' if self._stop_position_verified else
            'Cycle stopped. Verifying the stopped position.' if self.stopping else text) if operator_stop else text
        self.error_message='' if operator_stop else text
        self.message(notice,severity='info' if operator_stop else 'error'); self.run_state.setText('Stopped' if self.stop_event.is_set() else 'Check')
        self.banner.setText(notice)
        if not self.simulation:
            self.enabled=False
            verified_stop=(self._stop_position_verified and self.reference_continuity and self.stop_event.is_set()
                and not getattr(self.hardware,'faulted',False) and str(text).startswith('Stopped by operator'))
            if not verified_stop:
                self.reference_continuity=False
                if self.coords.referenced:self.position_warning='Position is unconfirmed after: '+str(text)
                try:self.reference_store.mark_uncertain(str(text))
                except Exception as exc:self.message('Reference record could not be updated: '+str(exc))
            # A preflight/storage failure can happen before the runner's own
            # stop guard is entered. Do not merely change the UI enable flag.
            if self.hardware and self.hardware.armed:
                self.stop_event.set()
                self.request_disarm()
        if was_running: self.invalidate(); self.refresh_recovery()
        self.refresh()

    def invalidate(self,*args):
        for result in (self.current_plan,self.preview_plan):
            if result:
                try: result.path.unlink(missing_ok=True)
                except OSError: pass  # A locked cache file cannot keep Run enabled.
        self.current_plan=None; self.preview_plan=None
        self.current_restart=None
        if hasattr(self,'plan_info'): self.plan_info.setText('Generate the toolpath after changing the file, position, offsets or machine setup.')
        if hasattr(self,'start_btn'): self.refresh()

    def run_blockers(self):
        if self.stopping:return ['Wait for the controller to stop.']
        if self.busy or self.running:return ['Wait for the current operation to finish.']
        reasons=[]
        if not self.simulation and not (self.hardware and self.hardware.connected):reasons.append('Connect the controller.')
        elif not self.simulation and getattr(self.hardware,'faulted',False):reasons.append('Reconnect the faulted controller.')
        if not self.coords.referenced:
            axes='/'.join('XYZ'[a] for a in range(3) if not self.coords.homed_axes[a])
            reasons.append('Confirm saved Home below the coordinates.' if self.reference_decision and self.reference_decision.action=='confirm' else f'Set machine Home {axes or "XYZ"} once; it will be saved for future sessions.')
        if self.editor.document().isEmpty():reasons.append('Load G-code.')
        elif self.current_plan is None:
            reasons.append('; '.join(self.preview_plan.limit_violations)+'. Change job placement or the soft-limit setting, then regenerate.' if self.preview_plan and self.preview_plan.limit_violations else 'Generate the toolpath.')
        elif any(abs(self.coords.machine[a]-self.current_plan.start[a])>.51/self.config.steps_per_mm[a] for a in range(3)):
            reasons.append('Position changed: generate the toolpath again.')
        if not self.enabled:reasons.append('Click Reset to enable motion.')
        return reasons

    def refresh(self):
        self.sync_idle_status()
        idle=not self.busy and not self.stopping; connected=bool(self.hardware and self.hardware.connected)
        if self.hardware and not self.hardware.armed and not self.simulation: self.enabled=False
        if connected and not self.simulation and not self.enabled and idle and not self.error_message:
            detail=('Home retained; review the current position before a cycle.' if self.position_warning else
                    'Click Reset to enable jogging. Set Home once at its physical origin.' if not self.coords.referenced else
                    'Click Reset to enable motion. No move starts automatically.')
            if not self.config.hardware: detail='Open Controller setup to review the machine I/O once.'
            self.banner.setText(f'POKEYS {self.config.device_serial} · Connected · Controller disabled. '+detail)
        for i in range(3):
            self.dros[i].setText(f'{self.coords.work[i]:.3f}')
            self.machine_labels[i].setText(f'{self.coords.machine[i]:.3f}')
            self.zero_buttons[i].setEnabled(self.work_editable());self.dros[i].setEnabled(self.work_editable())
        fixture=self.current_fixture()
        self.offset_summary.setText(f'{fixture} offsets: '+ ' · '.join(f'{a} {v:.3f}' for a,v in zip('XYZ',self.coords.offset)))
        self.fixture_select.blockSignals(True); self.fixture_select.setCurrentText(fixture); self.fixture_select.blockSignals(False)
        self.fixture_select.setEnabled(idle); self.fixtures_btn.setEnabled(idle and not self.enabled)
        self.zero_all_btn.setEnabled(self.work_editable())
        if self.toolpath.fixture!=fixture: self.toolpath.fixture=fixture; self.toolpath.update()
        self.toolpath.set_position(self.coords.machine,self.coords.offset)
        for b in self.jog_buttons:
            held=hasattr(self,'pointer') and self.pointer.button is b and isinstance(self.run_control,JogControl)
            b.setEnabled((idle or held) and self.enabled and self.config.enabled_axes[b.property('jog_axis')])
        jogging=isinstance(self.run_control,JogControl)
        if not self.enabled or self.running and not jogging:self.keyboard_toggle.setChecked(False)
        self.keyboard_toggle.setEnabled((idle or jogging) and self.enabled and not self.rpm)
        self.jog_mode.setEnabled(idle); self.increment.setEnabled(idle and self.jog_mode.currentIndex()==0); self.jog_feed.setEnabled(idle)
        blockers=self.run_blockers();self.start_btn.setEnabled(not blockers)
        readiness='To run: '+' '.join(blockers) if blockers else 'Ready to run · spindle OFF (Air run).' if self.air_run.isChecked() else 'Ready to run · program controls spindle.'
        self.start_btn.setToolTip(readiness)
        self.load_btn.setEnabled(idle); self.regen_btn.setEnabled(idle); self.feed.setEnabled((idle or self.running and self.run_control is not None) and not jogging); self.editor.setReadOnly(not idle)
        self.close_file_btn.setEnabled(idle and (not self.editor.document().isEmpty() or self.filename!='No file loaded'))
        self.air_run.setEnabled(idle and not self.running and not self.rpm)
        phase=self.run_control.phase if self.run_control else ''
        self.pause_btn.setEnabled(self.running and not jogging and phase in ('Running','Paused'))
        self.feed_reset.setEnabled(self.feed.isEnabled())
        self.spindle_settings_btn.setEnabled(idle and not self.running)
        self.controller_tools_btn.setEnabled(idle and not self.running)
        self.restart_btn.setEnabled(idle and self.restart_original is not None); self.restart_line.setEnabled(idle)
        self.tools_btn.setEnabled(idle and not self.enabled)
        self.probe_btn.setEnabled(idle and self.enabled and self.coords.referenced and not self.rpm and self.config.enabled_axes[2])
        self.recovery_load.setEnabled(idle and not self.enabled)
        self.recovery_review_btn.setEnabled(idle and self.restart_original is not None)
        self.mdi_review_btn.setEnabled(idle and not self.running)
        self.mdi_input.setEnabled(idle and not self.running)
        self.mdi_run_btn.setEnabled(idle and not self.running and self.enabled and self.coords.referenced and not self.rpm and self.mdi_plan is not None)
        self.setup_btn.setEnabled(idle and not self.enabled); self.reference_btn.setEnabled(idle and (connected or self.simulation) and not self.enabled)
        self.position_reference_btn.setEnabled(idle and not self.enabled)
        self.manual_position_btn.setEnabled(idle and not self.enabled)
        for b in self.home_buttons+[self.home_all_btn]: b.setEnabled(idle and not self.running and not self.rpm and (self.simulation or connected))
        for a,b in enumerate(self.home_buttons):b.setText('Home '+'XYZ'[a])
        self.setup_menu.setEnabled(idle and not self.enabled and (connected or self.simulation))
        self.io_review_action.setEnabled(connected and not self.simulation);self.outputs_off_action.setEnabled(connected and not self.simulation)
        self.review_btn.setEnabled(idle and connected and not self.enabled); self.mode.setEnabled(idle and not self.enabled)
        self.prepare_btn.setEnabled(idle and connected and not self.enabled)
        self.first_jog_btn.setEnabled(idle and connected and not self.enabled and self.config.device_serial==10001)
        self.air_tests_btn.setEnabled(idle and not connected and not self.enabled)
        self.first_test_action.setEnabled(self.first_jog_btn.isEnabled()); self.air_test_action.setEnabled(self.air_tests_btn.isEnabled())
        self.tests_menu.setEnabled(self.first_test_action.isEnabled() or self.air_test_action.isEnabled())
        self.discover_btn.setEnabled(idle and not self.simulation and not connected); self.devices.setEnabled(idle and not connected)
        self.connect_btn.setEnabled(idle and not self.simulation and not self.enabled)
        self.connect_btn.setText('Reconnect' if self.hardware and getattr(self.hardware,'faulted',False) else 'Disconnect' if connected else 'Connect')
        if not self.running:self.buffer_info.setText('Buffer · idle' if connected and not self.simulation else 'Buffer · simulation')
        # refresh_operator_features owns Reset's enabled state. Toggling it
        # off/on during each active-cycle refresh cancels a pressed button.
        self.stop_btn.setEnabled(self.busy or self.enabled or self.stopping)
        spindle_ready=self.simulation or bool(self.hardware and self.hardware.commissioning and self.hardware.commissioning.spindle_verified)
        self.spindle_start.setEnabled(idle and self.enabled and spindle_ready and not self.air_run.isChecked()); self.spindle_stop.setEnabled(idle and self.enabled and spindle_ready)
        spindle_settings=self.config.hardware or self.config.spindle_setup
        self.spindle_rpm.setMaximum(int(spindle_settings.get('spindle_max_rpm',24000)) or 24000)
        self.spindle_status.setText('AIR RUN · spindle held OFF' if self.air_run.isChecked() else f'Commanded  {self.rpm:g} rpm')
        self.refresh_operator_features()

    def ensure_backend(self):
        # Called by explicit discovery/connection actions, never a motion
        # heartbeat. Replacing a failed process cannot reconnect or rearm it.
        if self.hardware is not None and getattr(self.hardware,'isolated_motion_service',False) and self.hardware.service_failed:
            previous=self.hardware
            try:previous.close()
            except Exception as exc:self.message(str(exc),severity='error')
            self.hardware=None;self.enabled=False
        if self.hardware is None:
            self.hardware=MotionServiceBackend(resources()/'native/bin/ContourPoKeys.dll',
                diagnostic_directory=data_directory()/'motion-faults')
        return self.hardware

    def change_mode(self,index):
        self.reset_jog_inputs()
        if self.hardware and self.hardware.connected:
            self.mode.blockSignals(True); self.mode.setCurrentIndex(1); self.mode.blockSignals(False)
            self.message('Disconnect the controller before switching to simulation'); return
        self.simulation=index==0; self.enabled=False; self.rpm=0; self.coords=Coordinates(offset=self.selected_offset(),referenced=self.simulation,homed_axes=[self.simulation]*3)
        self.pending_work_zeros={name:set() for name in FIXTURES}
        self.reference_continuity=False;self.reference_decision=None;self._reference_checkpoint_key=None
        self.position_warning=''
        self.restart_original=None
        self.invalidate(); self.banner.setText('SIMULATION · No hardware connection.' if self.simulation else 'HARDWARE · Disconnected. Find your controller, then connect without enabling outputs.')
        self.refresh()

    def discover(self):
        def found(devices):
            self.devices.clear()
            for d in devices: self.devices.addItem(f'{d.serial}  ·  {d.ip}',d)
            for i,d in enumerate(devices):
                if d.serial==self.config.device_serial: self.devices.setCurrentIndex(i)
            self.message(f'Found {len(devices)} PoKeys controller(s). Select by serial number.')
        self.task(lambda emit:self.ensure_backend().discover(800),found)

    def connect_device(self):
        if self.busy or self.stopping: return
        self.enable_attempt=None
        if self.hardware and self.hardware.connected and not self.hardware.faulted:
            backend=self.hardware
            def close(emit):
                try:
                    status=backend.status();self.checkpoint_reference(status,clean_shutdown=True)
                finally:backend.disconnect()
            self.task(close,lambda _:self.disconnected());return
        d=self.devices.currentData()
        if d is None and not self.config.device_serial:self.message('Find and select a controller first');return
        backend=self.ensure_backend();recovering=bool(backend.faulted)
        self.idle_status.configure();self.reference_continuity=False;self._reference_checkpoint_key=None
        def open_connection(emit):
            selected=d
            if recovering or selected is None:
                serial=d.serial if d else self.config.device_serial
                selected=next((item for item in backend.discover(800) if item.serial==serial),None)
                if selected is None:raise RuntimeError(f'PoKeys {serial} was not found. Check power/Ethernet and click Connect again.')
            status=backend.reconnect_discovered(selected) if recovering else backend.connect_discovered(selected)
            return selected,status
        def connected(payload):
            selected,status=payload
            if not self.save_config(device_serial=selected.serial): return
            self.error_message=''
            self.devices.clear();self.devices.addItem(f'{selected.serial} · {selected.ip}',selected)
            self.clear_home();self.pending_work_zeros={name:set() for name in FIXTURES}
            self.assess_saved_reference(status);self.update_status(status)
            self.banner.setText(f'POKEYS {selected.serial} · Connected. Motion is disabled.')
            if status.get('previous_disconnect_error'):self.message('Previous connection ended without a stop acknowledgement. New connection is ready; no motion was replayed.')
            self.idle_poll_failed=False;self.timer.start(100);self.message('Connected. Enable motion when ready.');self.refresh()
        self.task(open_connection,connected)

    def disconnected(self):
        self.enable_attempt=None
        self.reference_continuity=False
        self.enabled=False; self.clear_home(); self.invalidate(); self.banner.setText('HARDWARE · Disconnected'); self.refresh()

    def update_status(self,status):
        self.last_controller_status=dict(status)
        self.controller_state=status.get('engine_state')
        self.coords.machine=[status['positions'][i]/self.config.steps_per_mm[i]-self.coords.reference[i] for i in range(3)]
        if status.get('faulted'): self.failure('Controller fault: reconnect and review the reference')
        elif not self.running and not self.stopping:
            try:self.checkpoint_reference(status)
            except Exception as exc:self.reference_continuity=False;self.message('Machine home could not be saved: '+str(exc))
        self.refresh()

    def sync_idle_status(self):
        backend=self.hardware
        if (self.simulation or self.running or self.stopping or self.idle_poll_failed or not backend or not backend.connected
                or getattr(backend,'faulted',False)):
            self.idle_status.configure(); self.polling=False
        elif self.idle_status.configure(backend,getattr(backend,'session_generation',None)):
            self.polling=True

    def poll(self):
        retained=getattr(self.hardware,'take_fault',None)
        if retained is not None:
            fault=retained()
            if fault is not None and (getattr(self.hardware,'faulted',False) or
                    fault['generation']==getattr(self.hardware,'session_generation',None)):
                self.poll_failed(fault['message']);return
        result=self.idle_status.take_result()
        if result is not None:
            self.polling=False
            backend,generation,status,error=result
            current=backend is self.hardware and getattr(backend,'session_generation',None)==generation
            if error is not None:
                if backend is self.hardware and (current or getattr(backend,'faulted',False)): self.poll_failed(error)
            elif current and not self.running: self.update_status(status)
        self.sync_idle_status()

    def poll_failed(self,error):
        self.idle_poll_failed=True; self.idle_status.configure(); self.polling=False
        self.timer.stop(); self.failure(error+' · Click Reconnect to open a fresh connection.')

    def enable(self):
        if self.busy or self.stopping: return
        if self.enabled:
            if self.simulation: self.enabled=False; self.rpm=0; self.refresh()
            else:
                backend=self.hardware
                def idle_disable(emit):
                    before=backend.status();backend.disarm();after=backend.status()
                    return (before.get('positions')==after.get('positions') and not after.get('faulted')
                            and not before.get('pending_motion') and not before.get('streaming'))
                self.task(idle_disable,lambda preserve:self.disabled(preserve_home=preserve))
            return
        if self.simulation: self.enabled=True; self.banner.setText('SIMULATION · Enabled. Run and jog operate only the simulated machine.'); self.refresh(); return
        if not self.config.hardware:
            self.banner.setText('Save Motor settings for the connected controller before enabling.')
            self.message('Open Motor settings to use the connected controller setup.'); return
        if not self.hardware or not self.hardware.connected:
            self.message('Find and connect the controller first');return
        self.stop_event.clear()
        backend=self.hardware; generation=backend.session_generation
        attempt=object(); self.enable_attempt=attempt
        cfg=copy.deepcopy(self.config)
        known_counts=[round((self.coords.machine[i]+self.coords.reference[i])*cfg.steps_per_mm[i]) for i in range(3)]
        def enable_hardware(emit):
            return enable_reviewed(backend,Commissioning(**cfg.hardware),cfg.spindle_setup,
                known_counts,self.stop_event,session_generation=generation)
        def armed(status):
            if self.enable_attempt is not attempt or backend is not self.hardware or backend.session_generation!=status['session_generation']:
                self.message('Controller session changed during Enable; review the connection and reference.'); return
            if self.stop_event.is_set():
                self.request_disarm(); return
            self.error_message=''; self.enabled=True; self.update_status(status); self.banner.setText('ENABLED · Hold jog controls to move. Release to stop. '+('XYZ homed.' if self.coords.referenced else 'Jog to home, then click Home X/Y/Z.')); self.message('Controller enabled')
        def failed(error):
            if (self.enable_attempt is not attempt or backend is not self.hardware or
                    backend.session_generation!=generation and backend.armed):
                self.message('Previous Enable ended after the controller session changed; its error did not change the current session.'); return
            if (error.startswith('Controller configuration needs review before Enable:') and
                    backend.session_generation==generation and backend.connected and not backend.faulted and not backend.armed):
                # This rejection precedes all output writes. Keep the known
                # stationary reference; a configuration review is not motion.
                self.enabled=False; self.error_message=error; self.banner.setText(error)
                self.run_state.setText('Review setup'); self.message(error); self.refresh()
            else: self.failure(error)
        self.task(enable_hardware,armed,error_handler=failed)

    def disabled(self,preserve_home=False):
        self.reset_jog_inputs()
        self.enabled=False; self.rpm=0
        if not preserve_home:
            if self.coords.referenced:self.position_warning='Stopped position has not been verified. Review the current readings before another cycle.'
            self.invalidate()
        if preserve_home:
            message='Disabled. Position unchanged; Home and prepared toolpath retained.' if self.coords.referenced else 'Disabled. Position unchanged; machine Home is still required before G-code.'
        else:message='Stopped. Machine Home retained; review current readings before another cycle.' if self.coords.referenced else 'Stopped. Set machine Home once before the first cycle.'
        self.message(message);self.refresh()

    def stop(self):
        self.cancel_position_review()
        self.reset_jog_inputs()
        backend=self.hardware;generation=getattr(backend,'session_generation',None)
        self.stop_event.set(); self.message('Stop requested · the current job will not resume')
        if not self.simulation and backend and backend.connected and (backend.armed or self.running):
            self.request_disarm(preserve_home=not (self.busy or self.running),session_generation=generation)
        else: self.enabled=False; self.rpm=0; self.refresh()

    def request_disarm(self,preserve_home=False,*,session_generation=None):
        if self.stopping: return
        self.cancel_position_review();self._stop_position_verified=False
        self.stopping=True; self.enabled=False
        backend=self.hardware
        generation=getattr(backend,'session_generation',None) if session_generation is None else session_generation
        identity=reference_identity(self.config);reference=tuple(self.coords.reference)
        continuity=self.reference_continuity and not self.position_warning
        stop_failure_generation=[generation]
        counts=[round((self.coords.machine[a]+self.coords.reference[a])*self.config.steps_per_mm[a]) for a in range(3)]
        def disarm(emit):
            if backend is not self.hardware:return None
            owned=getattr(backend,'disarm_if_current',None)
            receipt=None
            try:
                if owned is not None and generation is not None:
                    if not owned(generation):
                        previous=getattr(backend,'stop_receipt',None)
                        receipt=previous(generation) if previous is not None else None
                        if (not receipt or receipt.get('source_generation')!=generation or
                                receipt.get('session_generation')!=backend.session_generation):return None
                elif getattr(backend,'session_generation',None)==generation:backend.disarm()
                else:return None
            finally:stop_failure_generation[0]=getattr(backend,'session_generation',None)
            stopped_generation=receipt['session_generation'] if receipt else getattr(backend,'session_generation',None)
            status=backend.status(session_generation=stopped_generation) if stopped_generation is not None else backend.status()
            diagnostics=backend.diagnostics() if hasattr(backend,'diagnostics') else {}
            verified=bool(backend is self.hardware and stopped_generation is not None and backend.session_generation==stopped_generation
                and diagnostics.get('available') and diagnostics.get('stop_confirmed')
                and not any(diagnostics.get(key) for key in ('motion_ack_uncertain','fault_code','faulted','backend_faulted'))
                and not any(status.get(key) for key in ('faulted','armed','axis_enabled_mask','pending_motion',
                    'streaming','held','hold_pending','probe_active','first_jog_active'))
                and status.get('engine_state') in (0,101)
                and diagnostics.get('last_positions')==status.get('positions'))
            return status,verified,verified and preserve_home and status.get('positions',[])[:3]==counts,stopped_generation
        task=Task(disarm); self.jobs.append(task)
        def stopped(payload):
            if payload is None:return
            status,verified,preserve,stopped_generation=payload
            if backend is not self.hardware or getattr(backend,'session_generation',None)!=stopped_generation:
                return  # An old Stop result cannot change a replacement session's Home.
            if reference_identity(self.config)!=identity or tuple(self.coords.reference)!=reference:
                verified=False;preserve=False
            if not verified:
                self.reference_continuity=False
                if self.coords.referenced:self.position_warning='Stop acknowledgement is uncertain; review current readings before another cycle.'
                try:self.reference_store.mark_uncertain('Stop has no verified acknowledgement for the current controller session')
                except Exception as exc:self.message('Reference uncertainty could not be saved: '+str(exc))
            if continuity and verified and self.config.device_serial:
                try:
                    record=self.reference_store.checkpoint_existing(self.config,status,continuity_verified=True)
                    self.coords=Coordinates(machine=list(record.machine),offset=self.selected_offset(),reference=list(record.reference),referenced=all(record.homed_axes),homed_axes=list(record.homed_axes))
                    self.reference_continuity=True;self._stop_position_verified=True;preserve=True
                    self.position_warning=''
                except Exception as exc:
                    self.reference_continuity=False;self._stop_position_verified=False;preserve=False
                    self.position_warning='Stopped position could not be saved: '+str(exc)
                    try:self.reference_store.mark_uncertain(self.position_warning)
                    except Exception:pass
                    self.message(self.position_warning)
            self.disabled(preserve_home=preserve)
        task.signals.result.connect(stopped)
        def failed(error):
            # An unreachable controller cannot be stopped by an endless retry
            # loop. Show uncertainty and leave reconnect/reference mandatory.
            if backend is not self.hardware or getattr(backend,'session_generation',None)!=stop_failure_generation[0]:return
            self.error_message='Stop could not be confirmed: '+error
            self.reference_continuity=False
            if self.coords.referenced:self.position_warning=self.error_message
            try:self.reference_store.mark_uncertain(self.error_message)
            except Exception:pass
            self.banner.setText(self.error_message); self.message(self.error_message)
        def done():
            self.stopping=False; self.jobs.remove(task); self.refresh()
        task.signals.error.connect(failed); task.signals.finished.connect(done)
        self.pool.start(task); self.refresh()

    def set_reference(self):
        if self.busy or self.running or self.enabled or self.stopping: return
        self.cancel_position_review();review=object();self._position_review_token=review
        self.enable_attempt=None
        backend=None if self.simulation else self.hardware
        if not self.simulation and (backend is None or not backend.connected or backend.faulted):
            self.message('Connect a healthy controller before setting its known machine position');return
        generation=backend.session_generation if backend is not None else None
        identity=reference_identity(self.config)
        dialog=ReferenceDialog(self.config,self.coords.machine,self)
        if dialog.exec()!=W.QDialog.Accepted:
            if getattr(dialog,'position_requested',False): self.open_reference_jog()
            return
        known=[v.value() for v in dialog.values]
        def apply(status=None):
            if self._position_review_token is not review or reference_identity(self.config)!=identity:return
            next_coords=copy.deepcopy(self.coords)
            if backend is not None:
                if (self.simulation or backend is not self.hardware or backend.session_generation!=generation
                        or backend.faulted or not backend.connected or backend.armed):
                    self.message('Connection changed during reference review. Reconnect and review the reference.'); self.refresh(); return
                if (status['axis_enabled_mask'] or status['engine_state'] not in (0,101) or
                        any(status.get(key) for key in ('faulted','pending_motion','streaming','held','hold_pending','probe_active','first_jog_active'))):
                    raise RuntimeError('Controller must be stationary and disabled before setting its reference')
                next_coords.reference=[status['positions'][i]/self.config.steps_per_mm[i]-known[i] for i in range(3)]
            else:
                next_coords.reference=[self.coords.reference[i]+self.coords.machine[i]-known[i] for i in range(3)]
            next_coords.machine=known;next_coords.referenced=True;next_coords.homed_axes=[True]*3
            if backend is not None:
                self.reference_store.mark_uncertain('Known machine position is being explicitly redefined')
                self.reference_continuity=False;self._reference_checkpoint_key=None
                self.reference_store.checkpoint(self.config,next_coords,status)
            self.coords=next_coords
            if backend is not None:self.reference_continuity=True
            self.position_warning='';self.reference_decision=None;self.cancel_position_review()
            self.invalidate(); self.message('Machine reference saved without commanding motion'); self.refresh()
        if backend is None: apply()
        elif (backend is not self.hardware or backend.session_generation!=generation or backend.faulted or not backend.connected):
            self.message('Connection changed during reference review. Reconnect before setting the reference.'); self.refresh()
        else: self.task(lambda emit:backend.status(session_generation=generation),apply)

    def zero(self,axis):
        if not self.work_editable():return
        offset=self.coords.offset.copy(); offset[axis]=self.coords.machine[axis]
        if self.save_work_zero(offset,(axis,)):
            self.message(f'{self.current_fixture()} {"XYZ"[axis]} zero set. Generate the toolpath to reflect the new offset.'+(' Simulation offset only.' if self.simulation else ''))

    def edit_work(self,axis):
        if not self.work_editable():return
        value,ok=W.QInputDialog.getDouble(self,'Set work '+ 'XYZ'[axis],f'{self.current_fixture()} work {"XYZ"[axis]} position here (mm):',self.coords.work[axis],-1000000,1000000,3)
        if not ok or not self.work_editable():return
        offset=list(self.coords.offset);offset[axis]=self.coords.machine[axis]-value
        if self.save_work_zero(offset,(axis,)):self.message(f'{self.current_fixture()} work {"XYZ"[axis]} set to {value:.3f} mm. No movement; regenerate the toolpath.')

    def air_run_changed(self,on):
        if self.busy or self.running or self.stopping or self.rpm:
            with C.QSignalBlocker(self.air_run):self.air_run.setChecked(not on)
            self.message('Stop motion and the spindle before changing Air run mode.');return
        self.air_run.setText('Air run')
        self.message('Air run ON: program spindle commands are inhibited; axis motion is unchanged.' if on else 'Normal run: program spindle commands are active.')
        self.refresh()

    def setup(self):
        if self.busy or self.running or self.stopping or self.enabled:return
        from .controller_setup import adopt_controller_setup,controller_motor_limits
        backend=self.hardware if not self.simulation and self.hardware and self.hardware.connected else None
        generation=None if backend is None else backend.session_generation
        def show(payload=None):
            limits=controller_motor_limits(payload[0],self.config.steps_per_mm) if payload else None
            dialog=MotorSettingsDialog(self.config,self,limits=limits,connected=backend is not None,snapshot=payload[0] if payload else None)
            if dialog.exec()!=W.QDialog.Accepted:return
            candidate=dialog.config
            if backend is not None:
                if backend is not self.hardware or backend.session_generation!=generation or backend.armed:
                    self.message('Connection changed while editing settings. Reopen Motor settings.');return
                if not self.config.hardware:
                    self.message('Review the machine I/O once before saving connected motor settings.');return
                current_limits=controller_motor_limits(payload[0],candidate.steps_per_mm)
                if any(candidate.max_feed[i]>current_limits.max_feed[i]+.01 for i in range(3)):
                    self.message('Motor speed exceeds the connected controller setting.');return
                if any(candidate.acceleration[i]>current_limits.acceleration[i]+.01 for i in range(3)):
                    self.message('Acceleration exceeds the connected controller setting.');return
                expected=adopt_controller_setup(payload[0],payload[1],Commissioning(**self.config.hardware),
                    enabled_axes=candidate.enabled_axes,steps_per_mm=candidate.steps_per_mm,spindle_setup=candidate.spindle_setup)
                candidate.hardware=asdict(expected)
            elif any(getattr(candidate,k)!=getattr(self.config,k) for k in ('enabled_axes','steps_per_mm')):
                candidate.hardware={}
            scale_changed=candidate.steps_per_mm!=self.config.steps_per_mm
            if scale_changed and candidate.hardware:candidate.hardware['direction_and_scale_verified']=False
            if not self.save_config(candidate):return
            if scale_changed:self.clear_home()
            self.error_message='';self.jog_feed.setMaximum(int(max(candidate.max_feed)))
            self.invalidate();self.message('Motor settings saved. Enable to jog; Home XYZ before G-code.');self.refresh()
        if backend is None:show()
        else:self.task(lambda emit:(backend.configuration(),backend.status(session_generation=generation)),show,
            error_handler=lambda error:(self.message(error),W.QMessageBox.warning(self,'Motor settings',error)))

    def review_hardware(self):
        def review(snapshot):
            (data_directory()/'controller-snapshot.json').write_text(json.dumps(snapshot,indent=2))
            d=HardwareDialog(snapshot,self.config.device_serial,self.hardware_defaults(),self)
            if d.exec()==W.QDialog.Accepted:
                if self.save_config(hardware=asdict(d.expected)): self.message('Reviewed configuration saved. Enable remains a separate action.')
        self.task(lambda emit:self.hardware.configuration(),review)

    def prepare_hardware(self):
        def review(snapshot):
            (data_directory()/'controller-before-prepare.json').write_text(json.dumps(snapshot,indent=2))
            dialog=HardwareDialog(snapshot,self.config.device_serial,self.preparation_defaults(),self,prepare=True)
            if dialog.exec()!=W.QDialog.Accepted: return
            expected=dialog.expected
            # The read task must finish before scheduling the explicit write.
            C.QTimer.singleShot(0,lambda:self.apply_preparation(expected))
        self.task(lambda emit:self.hardware.configuration(),review)

    def hardware_defaults(self):
        return {**self.config.spindle_setup,**self.config.fault_input_setup,**self.config.hardware}

    def preparation_defaults(self):
        # A motion-only approval removes spindle-ON permission, not the
        # independently recorded mapping needed to prepare spindle OFF.
        values=self.hardware_defaults()
        for key in ('pwm_channel','pwm_pin_number','enable_pin','enable_pe_output',
                    'enable_active_high','direction_pin','cw_level','spindle_max_rpm'):
            if key in self.config.spindle_setup: values[key]=self.config.spindle_setup[key]
        values['spindle_verified']=False; values['pe_output_failsafe_verified']=False
        return values

    def apply_preparation(self,expected):
        try:self.invalidate_reference('Controller setup is being prepared; saved position requires review')
        except Exception as exc:self.message('Cannot save reference uncertainty before controller preparation: '+str(exc));return
        if not self.save_config(hardware={}): return
        self.clear_home(); self.invalidate()
        def prepared(snapshot):
            (data_directory()/'controller-snapshot.json').write_text(json.dumps(snapshot,indent=2))
            self.message('Controller prepared with outputs OFF. Review commissioning and establish the machine reference before Enable.')
            self.banner.setText('CONTROLLER PREPARED · Motion disabled. Physical checks are still required.')
        self.task(lambda emit:self.hardware.prepare_configuration(expected),prepared)

    def first_jog(self):
        if self.simulation or self.enabled or self.busy or not (self.hardware and self.hardware.connected): return
        cfg=copy.deepcopy(self.config)
        preset=MachineConfig(); preset.apply_preset(resources()/'presets/pokeys-10001.json')
        if (cfg.device_serial!=10001 or cfg.steps_per_mm!=preset.steps_per_mm or
                cfg.spindle_setup!=preset.spindle_setup or cfg.fault_input_setup!=preset.fault_input_setup):
            self.message('Load and save the PoKeys 10001 setup in Machine setup before the first motion test.'); return
        dialog=FirstJogDialog(cfg,self)
        if dialog.exec()!=W.QDialog.Accepted: return
        axis=dialog.axis.currentIndex(); direction=dialog.direction.currentData(); distance=dialog.distance_choice.currentData(); feed=dialog.test_feed.currentData()
        try:self.invalidate_reference('Commissioning jog is starting; the saved position may no longer be current')
        except Exception as exc:self.message('Cannot save reference uncertainty before the commissioning jog: '+str(exc));return
        if not self.save_config(hardware={}): return
        self.clear_home(); self.invalidate()
        self.stop_event.clear(); self.running=True; self.run_state.setText('Test move')
        self.banner.setText(f'BOUNDED MOTION TEST · {"XYZ"[axis]} {direction*distance:+.3f} mm · spindle OFF')
        def execute(emit):
            report_path=data_directory()/f'first-jog-{time.time_ns()}.json'
            try:
                return run_first_jog_check(self.hardware,cfg,axis,direction,self.stop_event,report_path,
                    physical_estop_confirmed=True,saved_setup_reviewed=True,clearance_confirmed=True,fault_inputs_reviewed=True,distance=distance,feed=feed)
            finally:
                if report_path.exists():
                    (data_directory()/'first-jog-last.json').write_text(report_path.read_text(encoding='utf-8'),encoding='utf-8')
        def complete(status):
            self.running=False; self.update_status(status); self.disconnected(); self.run_state.setText('Test complete')
            self.message('First jog completed and disconnected. Compare physical direction/distance before any further move. Normal commissioning remains incomplete.')
        self.task(execute,complete)

    def open_reference_jog(self):
        if self.busy or self.stopping:return
        self.jog_mode.setCurrentIndex(1)
        self.message('Use the main jog controls. Enable to jog; hold to move and release to stop. Home XYZ at the physical home position.')
        self.jog_controls.setFocus();self.refresh()

    def open_air_tests(self):
        if self.busy or self.stopping or self.enabled or self.hardware and self.hardware.connected:
            self.message('Disconnect the main controller session before opening the test panel.'); return
        from .test_panel import AirTestWindow
        def before_hardware_start():
            self.invalidate_reference('Supervised physical tests are starting; the saved position may no longer be current')
            self.message('Physical test selected. Confirm the saved machine position before later program operation.');self.refresh()
        self.air_test_window=AirTestWindow(self.config,self,before_hardware_start=before_hardware_start)
        # Keep the main window from starting a second controller session.
        self.air_test_window.setWindowModality(C.Qt.ApplicationModal)
        self.air_test_window.show()

    def load_file(self):
        folder=self.file_history.folder if self.file_history.folder and Path(self.file_history.folder).is_dir() else str(resources()/'samples')
        path,_=W.QFileDialog.getOpenFileName(self,'Load G-code',folder,'G-code (*.nc *.tap *.gcode *.ngc);;All files (*)',options=W.QFileDialog.DontUseNativeDialog)
        if path: self.load_path(Path(path))

    def close_file(self):
        if self.busy or self.running or self.stopping:return
        self.invalidate();self.restart_original=None;self.editor.clear();self.editor.mark_line(0)
        self.filename='No file loaded';self.file_label.setText(self.filename);self.file_label.setToolTip('')
        self.toolpath.points=[];self.toolpath.notice='Load G-code, then generate its toolpath.';self.toolpath.reset_view();self.restart_line.setValue(1);self.last_line=0
        self.progress.setRange(0,1000);self.progress.setValue(0);self.run_state.setText('Idle');self.line_status.setText('Line — · 00:00')
        self.reset_program_readouts();self.program_fixture.setText('Program fixture —')
        self.error_message='';self.message('G-code closed. Machine and work coordinates are unchanged.');self.refresh()

    def load_path(self,path):
        if self.busy or self.running or self.stopping: return
        self.restart_original=None
        try:
            self.editor.setPlainText(path.read_text(encoding='utf-8-sig'));self.reset_program_readouts(); self.filename=path.name; self.file_label.setText(self.filename); self.file_label.setToolTip(str(path))
            self.note_file_opened(path);self.message(f'Loaded {path.name}'); self.generate()
        except Exception as e:
            self.invalidate(); self.toolpath.points=[]
            self.plan_info.setText('File could not be loaded: '+str(e)); self.run_state.setText('Load blocked')
            self.message('File could not be loaded: '+str(e),severity='error')

    def generate(self):
        if self.busy or self.running or self.stopping: return
        self.restart_original=None
        source=self.editor.toPlainText(); initial=self.coords.machine.copy(); offset=self.coords.offset.copy(); cfg=self.motion_config(); percent=self.feed.value()
        self.invalidate(); self.toolpath.points=[]; self.toolpath.update()
        self.stop_event.clear(); self.run_state.setText('Planning'); self.message('Calculating grblHAL pulse path and checking travel…')
        self.toolpath.notice='Generating toolpath…';self.toolpath.update()
        self.progress.setRange(0,0)
        def ready(result):
            self.progress.setRange(0,1000); self.progress.setValue(0)
            self.invalidate(); self.preview_plan=result; self.current_plan=result if result.limits_checked else None
            self.restart_original=result; self.toolpath.points=result.points; self.toolpath.update()
            self.preview_readouts(result)
            summary=f'{result.duration:.2f} s  ·  {result.frame_count:,} motion slots  ·  X {result.minimum[0]:.2f}…{result.maximum[0]:.2f}  Y {result.minimum[1]:.2f}…{result.maximum[1]:.2f}  Z {result.minimum[2]:.2f}…{result.maximum[2]:.2f} mm'
            self.error_message=''
            self.toolpath.notice=''
            if result.limit_violations and cfg.soft_limits_enabled:
                detail='PREVIEW ONLY · '+ '; '.join(result.limit_violations)+'. Set the work zero and regenerate before Run.'
                self.plan_info.setText(summary+'\n'+detail); self.run_state.setText('Preview only'); self.message(detail,severity='error')
            else:
                self.plan_info.setText(summary); self.run_state.setText('Ready'); self.message('Toolpath generated. Soft limits are disabled.' if not cfg.soft_limits_enabled else 'Toolpath generated. No motion was sent.',severity='warning' if not cfg.soft_limits_enabled else 'success')
            self.refresh()
        def rejected(error):
            self.progress.setRange(0,1000); self.progress.setValue(0)
            # Preview is read-only. Syntax/setup failures must not disarm a
            # stationary controller or discard a valid machine reference.
            # Real status faults still go through poll_failed/failure.
            self.error_message=error; self.current_plan=None; self.preview_plan=None
            self.run_state.setText('Preview blocked'); self.plan_info.setText('Toolpath not generated: '+error)
            self.toolpath.notice='Preview blocked\n\n'+str(error);self.toolpath.update()
            self.message('Toolpath not generated: '+error,severity='error'); self.refresh()
        self.task(lambda emit:plan(source,cfg,initial,offset,percent,stop_event=self.stop_event,allow_limit_preview=True),ready,error_handler=rejected)

    def run_plan(self,result,jog=False,control=None,jog_config=None,*,record_job=True):
        if not jog and self.position_warning:
            self.message('Review the current machine position before starting this cycle.',severity='warning');return
        if not jog and not self.coords.referenced:
            self.message('Home XYZ before running G-code. Jogging is available.');return
        if not result.limits_checked or (self.motion_config().soft_limits_enabled and result.limit_violations):
            self.message('Preview only: correct the work zero / limits and regenerate before running'); return
        if self.busy or self.stopping or self.stop_event.is_set() or not self.enabled:
            if jog: result.path.unlink(missing_ok=True)
            self.message('Run cancelled before motion started'); return
        if not self.simulation:
            try:self.reference_store.mark_uncertain('Motion in progress; last saved position may be earlier than the current tool position')
            except Exception as exc:self.message('Cannot save motion recovery state: '+str(exc));return
            self._reference_checkpoint_key=None;self._stop_position_verified=False
        self.running=True; self.run_state.setText('Jogging' if jog else 'Running command' if not record_job else 'Running'); self.progress.setValue(0)
        sim=self.simulation; cfg=jog_config if jog and jog_config is not None else self.motion_config(); reference=self.coords.reference.copy()
        spindle_inhibited=self.air_run.isChecked()
        backend=None if sim else self.hardware
        generation=None if sim else backend.session_generation
        def replaced():
            return not sim and (backend is not self.hardware or (backend.session_generation!=generation and backend.armed))
        def failed(error):
            self.jog_finished(control)
            self.save_motion_fault(error,control)
            if not record_job:result.path.unlink(missing_ok=True)
            if replaced():
                self.running=False; self.run_control=None; self.enabled=False; self.clear_home()
                self.invalidate(); self.run_state.setText('Session changed')
                self.message('Previous run ended after the controller session changed. Its commands and cleanup were discarded.'); self.refresh()
            else: self.failure(error)
        self.run_control=control or RunControl(100 if jog else self.feed.value(),self.stop_event)
        control=self.run_control; total_lines=max(1,len(result.source.splitlines())); last_phase=['']
        modal_by_line={state['line']:state for state in result.parser_states if state['line']}
        def run(emit):
            journal=None; error=''
            try:
                if not sim and getattr(backend,'isolated_motion_service',False):
                    # The device owner, planner pump and recovery journal stay
                    # together in the motion process. GUI painting cannot hold
                    # their Python interpreter lock or block a packet refill.
                    return backend.run_job(result,cfg,reference,control,emit,
                        session_generation=generation,spindle_inhibited=spindle_inhibited,
                        recovery_directory=data_directory()/'recovery' if not jog and record_job else None,
                        source_name=self.filename)
                if not jog and record_job: journal=RecoveryJournal(data_directory()/'recovery',result,cfg,sim,reference,
                    service=None if sim else lambda:backend.status(session_generation=generation),stop_event=control.stop,spindle_inhibited=spindle_inhibited,source_name=self.filename)
                def update(value):
                    if journal: journal.record(value)
                    emit(value)
                run_live(result,cfg,reference,control,update,backend=backend,session_generation=generation,spindle_inhibited=spindle_inhibited)
            except Exception as exc:
                error=str(exc)
                if not sim:
                    try: backend.disarm_if_current(generation)
                    except Exception: pass
                raise
            finally:
                if journal:
                    journal.close(error)
                    if not error: journal.check()
        def progress(data):
            if replaced(): return
            if control.stop.is_set() and data.phase not in ('Stopped','Fault'): return
            self.coords.machine=list(data.position); self.rpm=data.rpm; self.last_line=data.line
            self.progress.setValue(round(min(1,data.line/total_lines)*1000))
            waiting=data.wait_message if data.phase not in ('Stopped','Fault','Complete') else ''
            self.run_state.setText(waiting or data.phase)
            prefix=f'{math.ceil(data.wait_remaining)} s remaining · ' if waiting else ''
            self.line_status.setText(prefix+f'Line {data.line or "—"}  ·  {int(data.elapsed)//60:02d}:{int(data.elapsed)%60:02d}')
            # Jogging has its own feed and ignores the program override. Its
            # temporary source must not replace the loaded program's readout.
            if not jog and record_job and data.line in modal_by_line:
                state=modal_by_line[data.line]
                self.set_program_readouts(state)
                self.program_fixture.setText(f'Submitted fixture {state.get("fixture",result.active_fixture)}')
                self.program_fixture.setToolTip('Follows the submitted source line; buffered motion may lag. The work DROs use the fixture selected on the left.')
            if not jog and record_job:self.editor.mark_line(data.line)
            if data.phase!=last_phase[0]:
                last_phase[0]=data.phase
                if data.phase=='Paused': self.message('Program pause (M0)' if data.programmed_pause else 'Paused at a verified stationary checkpoint. Spindle state is preserved.')
            diag=data.diagnostics
            if diag:
                self.buffer_info.setText('Buffer · '+('held' if data.phase=='Paused' else 'idle' if data.phase in ('Complete','Stopped','Fault') else 'streaming'))
                self.buffer_info.setToolTip(f'{diag.get("accepted_slots",0):,} accepted slots; horizon estimate {diag.get("motion_horizon_us",0)/1000:.0f} ms; longest transfer {diag.get("max_transfer_us",0)/1000:.1f} ms. Exact queue occupancy is not reported; submitted lines may lead physical motion.')
            self.refresh()
        def complete(_):
            self.jog_finished(control)
            if replaced(): failed('Controller session changed'); return
            if control.stop.is_set() or (not sim and backend.session_generation!=generation):
                self.running=False; self.run_control=None; self.enabled=False
                if not sim and not self._stop_position_verified and self.coords.referenced:self.position_warning='Review the current readings after this stopped cycle.'
                self.run_state.setText('Stopped'); self.invalidate(); self.refresh_recovery()
                self.message('Run ended after Stop; review the position before another run.')
                if jog or not record_job: result.path.unlink(missing_ok=True)
                return
            self.running=False; self.run_control=None
            self.completed_runs+=1; self.run_state.setText('Jog stopped' if isinstance(control,JogControl) else 'Complete'); self.rpm=0
            self.message(('Jog stopped; ready for another key press' if isinstance(control,JogControl) else 'Completed in simulation' if sim else 'Completed; controller counts match the plan'))
            self.progress.setValue(1000); self.invalidate(); self.refresh_recovery()
            if jog or not record_job: result.path.unlink(missing_ok=True)
        self.task(run,complete,progress,error_handler=failed)

    def run_program(self):
        blockers=self.run_blockers()
        if blockers:
            self.message('Cannot start: '+' '.join(blockers),severity='error');return
        if self.position_warning:self.review_current_position(self.run_program);return
        if not self.busy and self.current_plan is not None and self.enabled:
            if any(abs(self.coords.machine[i]-self.current_plan.start[i])>.51/self.config.steps_per_mm[i] for i in range(3)):
                self.invalidate(); self.message('Position changed. Generate the toolpath again.'); return
            if not self.simulation and self.current_plan.tool_numbers:
                tools=', '.join(f'T{tool} ({self.config.effective_tool_lengths()[str(tool)]:g} mm)' for tool in self.current_plan.tool_numbers)
                if W.QMessageBox.question(self,'Confirm installed tool',f'Required tool/length: {tools}.\nConfirm the correct tool is installed and the work zero is set. M6 at the beginning does not change the tool automatically.',W.QMessageBox.Yes|W.QMessageBox.Cancel,W.QMessageBox.Cancel)!=W.QMessageBox.Yes: return
            self.stop_event.clear(); self.run_plan(self.current_plan)

    def change_feed(self,value):
        self.refresh_feed_readout()
        if self.running and self.run_control:
            self.run_control.override(value)
        elif self.current_plan:
            self.message(f'Feed override {value}% · preview duration was calculated at {self.current_plan.feed_percent}%')

    def refresh_feed_readout(self):
        feed=self.programmed_feed;motion=self.programmed_motion
        number=lambda value:f'{value:,.2f}'.rstrip('0').rstrip('.')
        if feed is None:
            self.feed_target.setText('— mm/min');self.program_feed.setText('Program F — mm/min')
        elif motion==0 and not self.readout_preview:
            self.feed_target.setText('Rapid · G0');self.program_feed.setText(f'Modal F {number(feed)} mm/min')
        else:
            self.feed_target.setText(f'{number(feed*self.feed.value()/100)} mm/min')
            self.program_feed.setText(('First feed' if self.readout_preview else 'Program')+f' F {number(feed)} mm/min × {self.feed.value()}%')
        self.feed_note.setText('Rapid move: uses motor speed limits. Feed override does not change G0.' if motion==0 and not self.readout_preview else
            'Requested after override; acceleration and axis limits may reduce actual speed.')

    def reset_program_readouts(self):
        self.programmed_feed=None;self.programmed_motion=None;self.programmed_spindle=None;self.programmed_spindle_flags=0;self.readout_preview=False
        self.refresh_feed_readout();self.program_spindle.setText('Program S — rpm')

    def set_program_readouts(self,state,preview=False):
        self.programmed_feed=float(state.get('feed',0));self.programmed_motion=state.get('motion')
        self.programmed_spindle=float(state.get('rpm',0));self.programmed_spindle_flags=state.get('spindle',0);self.readout_preview=preview
        self.refresh_feed_readout()
        direction='CCW' if self.programmed_spindle_flags&2 else 'CW'
        state_text=direction if self.programmed_spindle_flags&1 else 'OFF'
        self.program_spindle.setText(('First cut' if preview else 'Program')+f' S {self.programmed_spindle:,.0f} rpm · {state_text}')

    def preview_readouts(self,job):
        state=next((s for s in job.parser_states if s.get('motion') in (10,20,30) and s.get('feed',0)>0),None)
        if state:self.set_program_readouts(state,preview=True)
        else:self.reset_program_readouts()

    def show_spindle_settings(self):
        values=self.hardware_defaults()
        dialog=W.QDialog(self);dialog.setWindowTitle('Spindle settings');dialog.resize(480,380)
        box=W.QVBoxLayout(dialog);box.setContentsMargins(24,20,24,20);box.setSpacing(14)
        box.addWidget(label('Spindle settings','title'));form=W.QFormLayout()
        output={2:'Relay 1',3:'Relay 2'}.get(values.get('enable_pe_output'),f'Digital pin {values.get("enable_pin",0)}')
        rows=[('Full-scale speed',f'{values.get("spindle_max_rpm",0):g} rpm'),
            ('Speed output',f'Pin {values.get("pwm_pin_number",0)} · PWM / 0–10 V'),('Run output',output),
            ('PWM frequency',f'{values.get("pwm_frequency_hz",20000):g} Hz'),
            ('Start / speed wait',f'{values.get("spindle_start_delay",1):g} seconds'),
            ('Stop wait',f'{values.get("spindle_stop_delay",1):g} seconds')]
        for key,value in rows:form.addRow(key,label(value))
        box.addLayout(form)
        note=label('Saved settings only. Program S is the G-code request; the output command is shown separately. No speed-feedback sensor is configured.','muted');note.setWordWrap(True);box.addWidget(note)
        actions=W.QDialogButtonBox(W.QDialogButtonBox.Close);actions.rejected.connect(dialog.reject);box.addWidget(actions);dialog.exec()

    def pause_resume(self):
        if not self.run_control: return
        if self.run_control.phase=='Paused': self.run_control.resume()
        else: self.run_control.pause()
        self.refresh()

    def prepare_restart(self):
        original=self.restart_original
        if original is None or self.editor.toPlainText()!=original.source:
            self.message('Generate a complete-file toolpath before reviewing a line restart.'); return
        try:
            point,_=restart_point(original,self.restart_line.value(),self.motion_config(),self.coords.offset)
            required='  '.join(f'{a} {v:.3f}' for a,v in zip('XYZ',point.position))
            actual='  '.join(f'{a} {v:.3f}' for a,v in zip('XYZ',self.coords.machine))
            message=f'Begin at source line {point.line}\n\nRequired machine position: {required} mm\nCurrent machine position: {actual} mm\n\n{point.description}\n\nThe remaining path will be checked against soft limits. Position the tool at the required start using a clear, reviewed route. No approach move or automatic replay is made. Run remains a separate action.'
            if W.QMessageBox.question(self,'Review line restart',message,W.QMessageBox.Ok|W.QMessageBox.Cancel,W.QMessageBox.Cancel)!=W.QMessageBox.Ok: return
            def ready(value):
                job,point=value; self.invalidate(); self.current_plan=job; self.current_restart=point
                self.preview_readouts(job)
                self.toolpath.points=job.points; self.toolpath.update(); self.run_state.setText('Restart ready')
                self.plan_info.setText(f'FROM LINE {point.line} · {job.duration:.1f} s at {job.feed_percent}% · required start {required} mm')
                try: require_restart_position(point,self.coords.machine,self.config); self.message('Restart prepared. Review the preview, then Run.')
                except Exception as exc: self.message(str(exc))
            cfg=self.motion_config(); offset=self.coords.offset.copy()
            percent=self.feed.value(); self.stop_event.clear()
            self.task(lambda emit:restart_plan(original,point.line,cfg,offset,percent,stop_event=self.stop_event),ready)
        except Exception as exc: self.message(str(exc))

    def refresh_recovery(self):
        try:
            record=read_recovery(data_directory()/'recovery')
            if record:
                state=record['state']; position='  '.join(f'{a} {v:.3f}' for a,v in zip('XYZ',state['position']))
                mode='Simulation' if record['job']['simulation'] else 'Hardware'
                self.recovery_info.setText(f'{mode} · {"Interrupted job" if record["interrupted"] else "Completed job"}\nSaved state: {state["phase"]}\nLast submitted line: {state["line"]}\nLast reported machine position:\n{position} mm')
                self.recovery_info.setToolTip(state.get('error',''))
                notice=record['job'].get('session')
                if record['interrupted'] and not self.running and notice!=self._last_recovery_notice:
                    self._last_recovery_notice=notice;self.message('Previous job available in Resume. Review its saved position and restart point.')
                    if self.editor.document().isEmpty():self.tabs.setCurrentWidget(self.recovery_tab)
        except Exception as exc: self.recovery_info.setText('Recovery record could not be read: '+str(exc))

    def load_recovery(self):
        if self.busy or self.running or self.stopping or self.enabled: return
        self.restart_original=None; self.invalidate(); self.toolpath.points=[]
        def rejected(error):
            self.restart_original=None; self.invalidate()
            self.run_state.setText('Recovery blocked'); self.plan_info.setText('Recorded path could not be prepared: '+str(error))
            self.message(str(error)); self.refresh()
        try:
            record=read_recovery(data_directory()/'recovery')
            if not record: self.message('No recovery record is available'); return
            if not record['metadata_verified']: raise ValueError('This older recovery record has no complete setup checksum. Load the original G-code and generate a fresh preview instead.')
            saved=record['job']
            if not self.simulation and saved.get('simulation'): raise ValueError('This is a simulation record. Load the original file and generate a hardware preview instead.')
            if not self.simulation and saved['machine_config'].get('device_serial')!=self.config.device_serial: raise ValueError('This record belongs to a different controller serial.')
            cfg=self.motion_config();saved_cfg=MachineConfig(**saved['machine_config']);saved_cfg.validate()
            if cfg.active_fixture!=saved_cfg.active_fixture or cfg.get_work_offsets()!=saved_cfg.get_work_offsets():
                candidate=copy.deepcopy(cfg)
                for name,values in saved_cfg.get_work_offsets().items():candidate.set_work_offset(values,name)
                candidate.active_fixture=saved_cfg.active_fixture
                if not recovery_config_compatible(saved['machine_config'],candidate,saved['source']):
                    raise ValueError('Machine or tool settings differ from the recorded job; review them before restoring its work offsets.')
                summary='\n'.join(name+'  '+ '  '.join(f'{axis}{value:.3f}' for axis,value in zip('XYZ',values)) for name,values in candidate.get_work_offsets().items())
                if W.QMessageBox.question(self,'Restore this job’s work offsets',f'The saved job used {candidate.active_fixture} and these offsets (mm):\n\n{summary}\n\nRestore these work offsets? Machine Home and motor settings remain unchanged.',W.QMessageBox.Ok|W.QMessageBox.Cancel,W.QMessageBox.Cancel)!=W.QMessageBox.Ok:return
                if self.simulation:
                    self.simulation_offsets=candidate.get_work_offsets();self.simulation_fixture=candidate.active_fixture
                elif not self.save_config(work_offset=candidate.get_work_offset('G54'),work_offsets=candidate.get_work_offsets(),active_fixture=candidate.active_fixture):return
                self.coords.offset=candidate.get_work_offset()
                with C.QSignalBlocker(self.fixture_select):self.fixture_select.setCurrentText(candidate.active_fixture)
            if saved.get('config_signature')!=config_signature(self.motion_config()) and not recovery_config_compatible(saved['machine_config'],self.motion_config(),saved['source']):raise ValueError('Machine calibration, travel, speed, fixtures or effective tool lengths differ from the recorded job. Restore its reviewed settings before resuming.')
            if saved.get('spindle_inhibited',False):self.air_run.setChecked(True)
            self.editor.setPlainText(saved['source']); self.filename=saved.get('source_name') or 'Recorded program'; self.file_label.setText(self.filename); self.file_label.setToolTip('Saved recovery copy: '+self.filename)
            self.restart_line.setValue(max(1,record['state']['line']))
            def ready(value):
                job,suggestion=value
                self.invalidate(); self.restart_original=job; self.toolpath.points=job.points; self.toolpath.update()
                self.preview_readouts(job)
                self.run_state.setText('Review restart')
                if suggestion is None:
                    self.restart_line.setValue(next((state['line'] for state in job.parser_states if state.get('line')),1))
                    self.plan_info.setText('Legacy G54 path checked. Review fixtures and select a restart line.')
                    self.recovery_note.setText('This older record requires fresh fixture and restart review. No completed-line estimate is inferred.')
                else:
                    self.restart_line.setValue(suggestion.line)
                    required='  '.join(f'{axis}{value:.3f}' for axis,value in zip('XYZ',suggestion.required_position))
                    self.plan_info.setText(f'Suggested restart: line {suggestion.line} · required machine {required} mm')
                    self.recovery_info.setText(f'Saved job loaded · suggested line {suggestion.line}\nLast submitted: {suggestion.submitted_line}\nRequired machine position:\n{required} mm')
                    self.recovery_note.setText(('This block matches the recorded stopped position.' if suggestion.matched_recorded_position else 'This earlier block may repeat motion; queued lines may not have finished.')+' Confirm the physical position and a clear route to the required start. Run remains a separate action.')
                    self.recovery_note.setToolTip(suggestion.reason)
                self.tabs.setCurrentWidget(self.recovery_tab)
                self.message(('Legacy G54 record regenerated; review the fixture table and required restart position. ' if record.get('requires_fixture_review') else '')+
                    'Recorded full path checked. Review a safe source line; the last submitted line is not proof of completed motion.')
            cfg=self.motion_config()
            self.stop_event.clear()
            def check(emit):
                job=plan(saved['source'],cfg,saved['initial'],saved['offset'],100,stop_event=self.stop_event)
                try:return job,None if record.get('requires_fixture_review') else suggest_resume(job,record,cfg)
                except BaseException:job.path.unlink(missing_ok=True);raise
            self.task(check,ready,error_handler=rejected)
        except Exception as exc: rejected(exc)

    def tool_setup(self):
        dialog=ToolTableDialog(self.config,self)
        if dialog.exec()==W.QDialog.Accepted:
            if not self.save_config(tool_lengths=dialog.lengths,tool_length_mode=dialog.tool_length_mode): return
            self.invalidate();self.message('Tool mode saved. Regenerate the toolpath before running.')

    def probe_z(self):
        if not self.enabled or not self.coords.referenced or self.busy or not self.config.enabled_axes[2]: return
        if self.position_warning:self.review_current_position(self.probe_z);return
        dialog=ProbeDialog(self.config.probe_setup,self.simulation,self.motion_config(),self)
        if dialog.exec()!=W.QDialog.Accepted: return
        settings=dialog.settings()
        if not self.simulation:
            if not self.save_config(probe_setup=dict(pin_number=settings.pin_number,active_low=settings.active_low,plate_thickness=settings.plate_thickness)): return
        if not self.simulation:
            try:self.reference_store.mark_uncertain('Probing in progress');self._reference_checkpoint_key=None
            except Exception as exc:self.message('Cannot save probe recovery state: '+str(exc));return
        self.invalidate(); self.stop_event.clear(); self.run_control=None; self.running=True
        sim=self.simulation; cfg=self.motion_config(); initial=self.coords.machine.copy(); offset=self.coords.offset.copy(); reference=self.coords.reference.copy()
        backend=None if sim else self.hardware
        owner=None if sim else ProbeSession(backend.session_generation)
        def replaced(generation=None):
            return not sim and (backend is not self.hardware or backend.session_generation!=(owner.generation if generation is None else generation))
        def failed(error):
            if not sim and replaced() and (backend is not self.hardware or backend.armed):
                self.running=False
                self.message('Probe ended after the controller session changed. Work zero was not saved.'); self.refresh()
            else: self.failure(error)
        def progress(value):
            if replaced(value.session_generation): return
            self.coords.machine=list(value.position); self.probe_info.setText(value.message); self.run_state.setText(value.phase); self.refresh()
        def done(result):
            if replaced(result.session_generation):
                self.running=False
                self.message('Probe result belongs to a previous controller session; work zero was not saved.'); self.refresh(); return
            self.running=False; self.rpm=0; self.coords.machine=list(result.final_position)
            if self.stop_event.is_set():
                self.failure('Probe cancelled before saving work zero; the previous offset is unchanged.'); return
            if not sim:
                self.enabled=False;self.reference_continuity=False
                self.position_warning='Probing stopped the controller. Review current readings before another cycle; Home is retained.'
            offset=self.coords.offset.copy(); offset[2]=result.work_offset_z
            if not self.save_work_zero(offset): return
            self.run_state.setText('Probe complete'); self.message(f'{self.current_fixture()} Z saved from two matching touches (difference {result.difference:.3f} mm).'+(' Simulation only.' if sim else ' Controller stopped; Home retained. Review current position before another job.')); self.refresh()
        self.task(lambda emit:touch_off(cfg,initial,offset,reference,settings,self.stop_event,emit,backend=backend,session=owner),done,progress,error_handler=failed)

    def jog(self,axis,sign):
        if not self.enabled or self.busy or self.stopping or not self.config.enabled_axes[axis]: return
        self.stop_event.clear()
        distance=float(self.increment.currentText())*sign
        source=f'G21G91G1{"XYZ"[axis]}{distance:g}F{self.jog_feed.value()}\n'
        cfg=self.jog_config(); initial=self.coords.machine.copy(); offset=self.coords.offset.copy()
        # Planning is quick for a single bounded jog; never issue on mouse-down or key repeat.
        def ready(result):
            # The task-finished signal clears busy before this deferred invocation.
            C.QTimer.singleShot(0,lambda:self.run_plan(result,True,jog_config=cfg))
        def rejected(error):
            self.run_state.setText('Jog blocked');self.message(error);self.error_message=error;self.refresh()
        self.invalidate(); self.task(lambda emit:plan(source,cfg,initial,offset),ready,error_handler=rejected)

    def keyboard_jog(self,axis,sign,control):
        direction=[0,0,0];direction[axis]=sign
        return self.keyboard_jog_vector(tuple(direction),control)

    def keyboard_jog_vector(self,direction,control):
        if not self.enabled or self.busy or self.running or self.stopping or self.rpm: return False
        cfg=self.jog_config()
        try: job=vector_jog_target(cfg,self.coords.machine,direction,self.jog_feed.value())
        except Exception as exc: self.message(str(exc)); return False
        self.stop_event.clear(); self.invalidate(); self.run_plan(job,True,control,jog_config=cfg)
        return self.running

    def spindle(self,on):
        if not self.enabled: return
        if on and self.air_run.isChecked():self.message('Spindle start is blocked while Air run is ON.');return
        rpm=self.spindle_rpm.value() if on else 0
        if self.simulation: self.rpm=rpm; self.refresh(); self.message(f'Simulated spindle {rpm} rpm'); return
        self.task(lambda emit:self.hardware.spindle(rpm,1 if on else 0),lambda _:self.spindle_done(rpm))

    def spindle_done(self,rpm): self.rpm=rpm; self.refresh(); self.message(f'Spindle commanded to {rpm} rpm')
    def toggle_view(self): self.toolpath.iso=not self.toolpath.iso; self.toolpath.update()
    def fit(self): self.toolpath.reset_view()

    def closeEvent(self,event):
        self.cancel_position_review()
        self.message('Application close requested.')
        if self.busy or self.stopping:
            self.stop(); self.message('Stopping. Close again after the operation finishes.'); event.ignore(); return
        if not self.idle_status.close():
            self.stop(); self.message('Waiting for the controller status read to finish. Close again shortly.'); event.ignore(); return
        self.timer.stop()
        self.reset_timer.stop()
        self.input_filter.close()
        self.keyboard.close()
        self.pointer.close()
        if self.hardware:
            try:
                try:
                    if self.hardware.connected and not self.hardware.faulted:self.checkpoint_reference(self.hardware.status(),clean_shutdown=True)
                finally:self.hardware.close()
            except Exception as e:
                try:self.reference_store.mark_uncertain('Closing connection could not be confirmed: '+str(e))
                except Exception:pass
                self.message('Disconnect error: '+str(e))
        self.message('Application close completed.');event.accept()

def apply_theme(app):
    apply_operator_theme(app)


def main():
    app=W.QApplication(sys.argv); apply_theme(app)
    app.setApplicationName('ContourCNC'); app.setOrganizationName('ContourCNC')
    if '--machine-tests' in sys.argv:
        from .test_panel import AirTestWindow
        try: window=AirTestWindow()
        except Exception as e:
            W.QMessageBox.critical(None,'Machine tests could not start',str(e)); return 1
        window.show()
        if '--machine-tests-smoke' in sys.argv:
            # This branch can only use the startup Simulation selection.
            cfg=MachineConfig(); cfg.apply_preset(resources()/'presets/pokeys-10001.json')
            window.config=cfg
            window.simulation_speed=10.
            result={}
            window.signals.completed.connect(lambda value:result.update(value))
            def capture():
                window.grab().save(str(data_directory()/'machine-tests-ui.png'))
                (data_directory()/'machine-tests-smoke.json').write_text(json.dumps(result,indent=2))
                window.close(); app.exit(0 if result.get('passed') else 2)
            window.signals.finished.connect(lambda:C.QTimer.singleShot(200,capture))
            C.QTimer.singleShot(500,lambda:window.start((1,2,3)))
        return app.exec()
    try: window=MainWindow()
    except Exception as e:
        W.QMessageBox.critical(None,'ContourCNC could not start',str(e)); return 1
    window.show()
    if '--smoke' in sys.argv or '--smoke-run' in sys.argv:
        window.load_path(resources()/'samples/contour-demo.nc')
        started=time.monotonic()
        exercise='--smoke-run' in sys.argv
        exercise_started=False
        sample_frames=0
        sample_duration=0.
        capture_ready_at=None
        # Load and check the ABI only. Construction/destruction without a
        # connection performs no controller I/O.
        transport=CtypesTransport(resources()/'native/bin/ContourPoKeys.dll'); transport.close()
        timer=C.QTimer(); timer.setInterval(100)
        def smoke():
            nonlocal exercise_started,sample_frames,sample_duration,capture_ready_at
            if exercise and not exercise_started and not window.busy and window.current_plan:
                sample_frames=window.current_plan.frame_count; sample_duration=window.current_plan.duration
                exercise_started=True; window.enable(); window.run_program(); return
            if (not exercise and not window.busy and window.current_plan) or (exercise_started and window.completed_runs):
                # Let queued layout/paint updates settle before capturing and
                # closing, especially after the last changing DRO value.
                if capture_ready_at is None: capture_ready_at=time.monotonic()+.25; return
                if time.monotonic()<capture_ready_at: return
                window.repaint()
                path=data_directory()/'ui-smoke.png'; window.grab().save(str(path))
                (data_directory()/'ui-smoke.json').write_text(json.dumps({'plan_frames':sample_frames if exercise else window.current_plan.frame_count,'duration':sample_duration if exercise else window.current_plan.duration,'hardware_connected':False,'simulation_completed':bool(window.completed_runs),'final_machine':window.coords.machine,'pokeys_dll_loaded':True,'screenshot':str(path)}))
                timer.stop(); window.enabled=False; window.close(); app.quit()
            elif time.monotonic()-started>60:
                timer.stop(); app.exit(2)
        timer.timeout.connect(smoke); timer.start()
    return app.exec()

if __name__=='__main__': raise SystemExit(main())
