"""The operator's XYZ motor setup; saving does not move or enable hardware."""
import copy
from PySide6 import QtCore as C,QtWidgets as W

class MotorSettingsDialog(W.QDialog):
    def __init__(self,config,parent=None,*,limits=None,connected=False,snapshot=None):
        super().__init__(parent); self.config=copy.deepcopy(config)
        self.setWindowTitle('Motor settings'); self.resize(760,510)
        box=W.QVBoxLayout(self);box.setContentsMargins(18,18,18,18);box.setSpacing(12)
        title=W.QLabel('Motors & travel');title.setObjectName('title');box.addWidget(title)
        note=W.QLabel('Set the speed, calibration and travel for each motor. Save keeps the motors stopped.');note.setWordWrap(True);box.addWidget(note)
        grid=W.QGridLayout();grid.setHorizontalSpacing(20);grid.setVerticalSpacing(12)
        self.enabled=[];self.fields={}
        for axis,name in enumerate('XYZ'):
            enabled=W.QCheckBox(name+' motor');enabled.setChecked(config.enabled_axes[axis]);self.enabled.append(enabled);grid.addWidget(enabled,0,axis+1)
        specs=[('steps_per_mm','Steps / mm',1,100000,3),('max_feed','Maximum speed · mm/min',1,100000,0),
               ('acceleration','Acceleration · mm/s²',.1,10000,1),('minimum','Travel minimum · mm',-1000000,1000000,3),
               ('maximum','Travel maximum · mm',-1000000,1000000,3)]
        for row,(key,label,lo,hi,decimals) in enumerate(specs,1):
            grid.addWidget(W.QLabel(label),row,0);self.fields[key]=[]
            for axis in range(3):
                value=W.QDoubleSpinBox();value.setDecimals(decimals);value.setRange(lo,hi);value.setValue(getattr(config,key)[axis]);value.setMinimumHeight(38)
                self.fields[key].append(value);grid.addWidget(value,row,axis+1)
        box.addLayout(grid)
        if limits is not None:
            note=W.QLabel('Controller speed limits: '+', '.join(f'{a} {v:.0f}' for a,v in zip('XYZ',limits.max_feed))+' mm/min.');note.setWordWrap(True);box.addWidget(note)
            use=W.QPushButton('Use controller speed limits')
            use.clicked.connect(lambda:[self.fields['max_feed'][a].setValue(int(limits.max_feed[a])) for a in range(3)])
            box.addWidget(use)
        self.limits=limits;self.snapshot=snapshot
        info=W.QLabel('Save also adopts the connected controller setup for this machine.' if connected else 'Connect the controller to adopt its current settings.');info.setWordWrap(True);box.addWidget(info)
        actions=W.QDialogButtonBox(W.QDialogButtonBox.Save|W.QDialogButtonBox.Cancel);actions.accepted.connect(self.save);actions.rejected.connect(self.reject);box.addWidget(actions)
    def save(self):
        try:
            self.config.enabled_axes=[v.isChecked() for v in self.enabled]
            for key,widgets in self.fields.items():setattr(self.config,key,[w.value() for w in widgets])
            self.config.validate()
            limits=self.limits
            if self.snapshot is not None:
                from .controller_setup import controller_motor_limits
                limits=controller_motor_limits(self.snapshot,self.config.steps_per_mm)
            if limits is not None:
                if any(self.config.max_feed[a]>limits.max_feed[a]+.01 for a in range(3)):
                    raise ValueError('Maximum speed exceeds the connected controller setting')
                if any(self.config.acceleration[a]>limits.acceleration[a]+.01 for a in range(3)):
                    raise ValueError('Acceleration exceeds the connected controller setting')
            self.accept()
        except Exception as error:W.QMessageBox.warning(self,'Check motor settings',str(error))
