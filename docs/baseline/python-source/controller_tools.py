"""Local configuration overview and exclusive access to the vendor utility."""
import os
from pathlib import Path
from PySide6 import QtCore as C,QtGui as G,QtWidgets as W

DOWNLOADS='https://www.poscope.com/downloads-manuals/'


def installed_utility():
    for root in dict.fromkeys((os.environ.get('ProgramW6432'),os.environ.get('ProgramFiles'),os.environ.get('ProgramFiles(x86)'))):
        if root:
            for relative in ('PoLabs/PoKeys/PoKeys.exe','PoKeys/PoKeys.exe'):
                candidate=Path(root)/relative
                if candidate.is_file():return candidate
    return None


def utility_blocker(window):
    if window.busy or window.running or window.stopping or window.enabled or window.rpm:
        return 'Stop and disable motion before opening PoKeys configuration.'
    if window.hardware is not None and window.hardware.connected:
        return 'Disconnect ContourCNC first so the PoKeys application has exclusive controller access.'
    if window.hardware is not None and getattr(window.hardware,'service_failed',False) and getattr(window.hardware,'service_alive',False):
        return 'The previous controller owner is still stopping. Close its connection before opening PoKeys configuration.'
    return ''


class ControllerToolsDialog(W.QDialog):
    def __init__(self,window):
        super().__init__(window);self.window=window;self.process=None
        self.setWindowTitle('PoKeys configuration · ContourCNC');self.resize(680,560)
        box=W.QVBoxLayout(self);box.setContentsMargins(18,18,18,18);box.setSpacing(12)
        title=W.QLabel('PoKeys configuration');title.setObjectName('title');box.addWidget(title)
        tabs=W.QTabWidget();box.addWidget(tabs)
        def summary(text):
            value=W.QLabel(text);value.setWordWrap(True);value.setAlignment(C.Qt.AlignLeft|C.Qt.AlignTop)
            return value
        def prepare_form(form):
            form.setContentsMargins(18,18,18,18);form.setSpacing(12)
            form.setFieldGrowthPolicy(W.QFormLayout.AllNonFixedFieldsGrow)
            form.setRowWrapPolicy(W.QFormLayout.WrapLongRows)
            form.setLabelAlignment(C.Qt.AlignLeft|C.Qt.AlignTop)
        config=window.config
        page=W.QWidget();form=W.QFormLayout(page);prepare_form(form);tabs.addTab(page,'Machine')
        form.addRow('Controller',summary(f'PoKeys57CNC · serial {config.device_serial or "not selected"} · Ethernet discovery'))
        form.addRow('Axes',summary(' / '.join('XYZ'[a] for a,on in enumerate(config.enabled_axes) if on) or 'None enabled'))
        for a in range(3):
            form.addRow('XYZ'[a],summary(f'{config.steps_per_mm[a]:g} steps/mm · {config.max_feed[a]:g} mm/min · {config.acceleration[a]:g} mm/s²'))
        form.addRow('Machine travel',summary('\n'.join(f'{"XYZ"[a]}  {config.minimum[a]:g} to {config.maximum[a]:g} mm' for a in range(3))))
        form.addRow('Home',summary('Manual Home at the physical reference; no switch search.'))
        note=W.QLabel('Motor settings, Home and work offsets belong to ContourCNC.\nChanges here use the existing Motors, Controller mapping and Spindle settings dialogs.');note.setWordWrap(True);form.addRow(note)
        page=W.QWidget();form=W.QFormLayout(page);prepare_form(form);tabs.addTab(page,'I/O and motion')
        setup=config.hardware or config.spindle_setup
        form.addRow('Spindle',summary(f'Maximum {setup.get("spindle_max_rpm",18000):g} rpm · commanded speed, no speed feedback'))
        form.addRow('Motion',summary('grblHAL planning · separate PoKeys motion process'))
        form.addRow('Buffering',summary('Timed slots; acknowledgement and remaining-motion checks'))
        form.addRow('Communication loss',summary('Stop / disable; explicit reconnect. No automatic replay.'))
        form.addRow('Configuration ownership',summary('Controller mapping is reviewed again when it changes.'))
        text=W.QLabel('Use Controller mapping for spindle outputs and external fault inputs.\nUse Probe Z only after its input and plate thickness are configured.\nEncoder feedback, threading, plasma control and automatic tool changing are not configured for this machine.');text.setWordWrap(True);form.addRow(text)
        page=W.QWidget();form=W.QVBoxLayout(page);form.setContentsMargins(18,18,18,18);form.setSpacing(12);tabs.addTab(page,'PoLabs application')
        text=W.QLabel('Open the installed PoKeys application for vendor diagnostics and advanced device configuration. It runs in its own window. Close it before reconnecting ContourCNC.\n\nPoLabs’ Mach3/Mach4 plugins manage their own CNC configuration. The standalone utility is not a drop-in settings screen: changes there do not automatically replace ContourCNC motor calibration, offsets or spindle mapping.');text.setWordWrap(True);form.addWidget(text)
        self.path=installed_utility();self.path_label=W.QLabel(str(self.path) if self.path else 'PoKeys application was not found.');self.path_label.setWordWrap(True);form.addWidget(self.path_label)
        self.open_button=W.QPushButton('Open PoKeys application');self.open_button.clicked.connect(self.open_utility);form.addWidget(self.open_button)
        self.note=W.QLabel(utility_blocker(window) or 'ContourCNC is disconnected. The vendor application can own the device.');self.note.setWordWrap(True);form.addWidget(self.note)
        self.open_button.setEnabled(self.path is not None and not utility_blocker(window))
        downloads=W.QPushButton('PoLabs downloads and manuals');downloads.clicked.connect(lambda:G.QDesktopServices.openUrl(C.QUrl(DOWNLOADS)));form.addWidget(downloads);form.addStretch()
        self.close_button=W.QPushButton('Close');self.close_button.clicked.connect(self.reject);box.addWidget(self.close_button)

    def open_utility(self):
        blocked=utility_blocker(self.window)
        if blocked:self.note.setText(blocked);return
        if self.process is not None or self.path is None or not self.path.is_file():return
        process=C.QProcess(self);self.process=process
        process.setProgram(str(self.path));process.setWorkingDirectory(str(self.path.parent))
        process.finished.connect(self.utility_finished);process.errorOccurred.connect(self.utility_error)
        self.open_button.setEnabled(False);self.close_button.setEnabled(False)
        self.note.setText('PoKeys application is open. Close its window to return to ContourCNC.')
        # Remain modal throughout vendor ownership; no controller commands can
        # originate from the main window while the utility is running.
        process.start()

    def utility_finished(self,*args):
        if self.process is not None:self.process.deleteLater();self.process=None
        self.close_button.setEnabled(True);self.open_button.setEnabled(self.path is not None and not utility_blocker(self.window))
        self.note.setText('PoKeys application closed. Reconnect, then review any configuration you changed before enabling motion.')

    def utility_error(self,error):
        if error==C.QProcess.FailedToStart:
            reason=self.process.errorString();self.utility_finished();self.note.setText('PoKeys application could not open: '+reason)

    def reject(self):
        if self.process is not None and self.process.state()!=C.QProcess.NotRunning:
            self.note.setText('Close the PoKeys application first, then close this dialog.');return
        super().reject()

    def closeEvent(self,event):
        if self.process is not None and self.process.state()!=C.QProcess.NotRunning:event.ignore();self.reject()
        else:super().closeEvent(event)


def show_controller_tools(window):
    if window.busy or window.running or window.stopping:return
    ControllerToolsDialog(window).exec()
