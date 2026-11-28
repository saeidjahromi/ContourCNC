"""Numbered supervised tests. Opening the window never contacts hardware."""
from __future__ import annotations

import copy
from pathlib import Path
import threading
import time
from PySide6 import QtCore as C, QtGui as G, QtWidgets as W

from .air_tests import AirTestOptions, TEST_NAMES, run_air_tests
from .model import MachineConfig, data_directory, resources
from .pokeys import CtypesTransport, PoKeysBackend
from .reference import ReferenceStore
from .ui_widgets import PositionReadout


class TestSignals(C.QObject):
    progress = C.Signal(object)
    completed = C.Signal(object)
    failed = C.Signal(str)
    finished = C.Signal()


class TestStopButton(W.QPushButton):
    """Keep the stop label legible across Windows dark/light theme palettes."""
    def paintEvent(self, event):
        painter = G.QPainter(self)
        painter.setRenderHint(G.QPainter.Antialiasing)
        painter.setPen(C.Qt.NoPen)
        painter.setBrush(G.QColor('#922E31' if self.isDown() else '#AB383B' if self.isEnabled() else '#8B6264'))
        painter.drawRoundedRect(self.rect(), 4, 4)
        painter.setPen(G.QColor('white'))
        painter.setFont(G.QFont('Segoe UI', 14, G.QFont.Bold))
        metrics = painter.fontMetrics()
        value = self.text()
        x = (self.width()-sum(metrics.horizontalAdvance(char) for char in value))/2
        baseline = (self.height()+metrics.ascent()-metrics.descent())/2
        for char in value:
            painter.drawText(C.QPointF(x, baseline), char)
            x += metrics.horizontalAdvance(char)
        if self.hasFocus():
            painter.setPen(G.QPen(G.QColor('white'), 1, C.Qt.DashLine))
            painter.setBrush(C.Qt.NoBrush)
            painter.drawRoundedRect(self.rect().adjusted(4, 4, -4, -4), 2, 2)


class AirTestWindow(W.QWidget):
    def __init__(self, config=None, parent=None, *, before_hardware_start=None):
        super().__init__(parent, C.Qt.Window)
        self.setObjectName('machineTestPanel')
        self.setStyleSheet('QWidget#machineTestPanel { background: #EDF0F2; }')
        self.setWindowTitle('ContourCNC · supervised XYZ tests')
        self.resize(820, 700)
        self.config = copy.deepcopy(config or MachineConfig.load())
        self.before_hardware_start = before_hardware_start
        self.stop_event = threading.Event()
        self.active = False
        self.simulation_speed = 1.
        self.worker = None
        self.signals = TestSignals(self)
        self.signals.progress.connect(self.progress)
        self.signals.completed.connect(self.complete)
        self.signals.failed.connect(self.failed)
        self.signals.finished.connect(self.finished)
        box = W.QVBoxLayout(self)
        box.setContentsMargins(24, 20, 24, 20)
        box.setSpacing(12)
        title = W.QLabel('XYZ · machine tests')
        title.setObjectName('title')
        box.addWidget(title)
        self.mode = W.QComboBox()
        self.mode.addItems(['Simulation — no hardware', 'PoKeys 10001 — physical movement'])
        box.addWidget(self.mode)
        self.notice = W.QLabel('Opening this panel does not connect or move the machine.')
        self.notice.setObjectName('banner')
        self.notice.setWordWrap(True)
        box.addWidget(self.notice)
        form = W.QHBoxLayout()
        self.distance = W.QComboBox()
        for value in (1., 5., 10., 20., 30.):
            self.distance.addItem(f'X / Y / Z · {value:g} mm each', value)
        self.distance.setCurrentIndex(4)
        self.z_direction = W.QComboBox()
        self.z_direction.addItem('Z up (+)', 1)
        self.z_direction.addItem('Z down (−)', -1)
        form.addWidget(W.QLabel('Travel from start'))
        form.addWidget(self.distance, 1)
        form.addWidget(self.z_direction)
        box.addLayout(form)
        self.path_label = W.QLabel()
        self.path_label.setWordWrap(True)
        box.addWidget(self.path_label)
        self.setup = W.QCheckBox('XYZ setup matches the previous direction tests: 160 steps/mm; Y/Z inversion preserved.\nExternal drive/spindle fault feedback is unassigned. Spindle must already be stopped.')
        self.ready = W.QCheckBox('Tool and axes have clearance for the displayed travel and return.\nThe working physical E-stop is within reach; other CNC/PoKeys control apps are closed.')
        box.addWidget(self.setup)
        box.addWidget(self.ready)
        self.test_buttons = []
        self.results = []
        for number in (1, 2, 3):
            row = W.QHBoxLayout()
            button = W.QPushButton(f'Test {number} · {TEST_NAMES[number]}')
            button.setMinimumHeight(42)
            button.clicked.connect(lambda checked=False, n=number: self.start((n,)))
            result = W.QLabel('Not run')
            result.setMinimumWidth(105)
            row.addWidget(button, 1)
            row.addWidget(result)
            box.addLayout(row)
            self.test_buttons.append(button)
            self.results.append(result)
        self.all_button = W.QPushButton('Run all 3 tests')
        self.all_button.setObjectName('primary')
        self.all_button.setMinimumHeight(46)
        self.all_button.clicked.connect(lambda: self.start((1, 2, 3)))
        box.addWidget(self.all_button)
        self.spindle_button = W.QPushButton('Spindle test · no axis movement')
        self.spindle_button.setMinimumHeight(38)
        self.spindle_button.clicked.connect(self.open_spindle_test)
        box.addWidget(self.spindle_button)
        dro_row = W.QHBoxLayout()
        self.dros = []
        for axis in 'XYZ':
            dro_row.addWidget(W.QLabel(axis))
            dro = PositionReadout('0.000')
            dro.setObjectName('dro')
            dro.setMinimumSize(115, 42)
            dro_row.addWidget(dro, 1)
            self.dros.append(dro)
        box.addLayout(dro_row)
        self.status = W.QLabel('Relative position · mm from this test’s starting point')
        self.status.setWordWrap(True)
        box.addWidget(self.status)
        self.stop_button = TestStopButton('STOP TEST — Esc')
        self.stop_button.setObjectName('stop')
        self.stop_button.setMinimumHeight(76)
        self.stop_button.clicked.connect(self.stop)
        box.addWidget(self.stop_button)
        self.escape = G.QShortcut(G.QKeySequence('Escape'), self)
        self.escape.setContext(C.Qt.WindowShortcut)
        self.escape.activated.connect(self.stop)
        note = W.QLabel('Stop cancels the sequence at its current position. It will not return or continue.\n'
                        'The screen button requires a responsive PC and controller connection. Use the physical E-stop if needed.\n'
                        'These tests do not establish machine zero or validate full machine soft limits, spindle or probing.')
        note.setObjectName('muted')
        note.setWordWrap(True)
        box.addWidget(note)
        for widget in (self.distance, self.z_direction, self.mode):
            widget.currentIndexChanged.connect(self.changed)
        for widget in (self.setup, self.ready):
            widget.toggled.connect(self.refresh)
        self.changed()

    def options(self):
        return AirTestOptions(self.distance.currentData(), self.z_direction.currentData())

    def open_spindle_test(self):
        if self.active:
            return
        self.spindle_window = SpindleTestWindow(self.config, self)
        self.spindle_window.setWindowModality(C.Qt.ApplicationModal)
        self.spindle_window.show()

    def changed(self, *_):
        self.ready.setChecked(False)
        x, y, z = self.options().excursion
        self.path_label.setText(f'All three axes move together: X +{x:g}, Y +{y:g}, Z {z:+g} mm, then return.\n'
                               'Feed 300 mm/min maximum · spindle OFF · Run all takes about 75 seconds at 30 mm.')
        self.notice.setText('SIMULATION · No controller is contacted.' if self.mode.currentIndex() == 0 else
                            'PHYSICAL TEST · A test button prepares outputs OFF, enables XYZ, then stops and disconnects.')
        for result in self.results:
            result.setText('Not run')
        self.refresh()

    def refresh(self, *_):
        sim = self.mode.currentIndex() == 0
        allowed = not self.active and (sim or self.setup.isChecked() and self.ready.isChecked())
        for button in self.test_buttons + [self.all_button]:
            button.setEnabled(allowed)
        self.stop_button.setEnabled(self.active)
        self.spindle_button.setEnabled(not self.active)
        for widget in (self.mode, self.distance, self.z_direction, self.setup, self.ready):
            widget.setEnabled(not self.active)

    def start(self, numbers):
        if self.active:
            return
        simulation = self.mode.currentIndex() == 0
        if not simulation and (not self.setup.isChecked() or not self.ready.isChecked()):
            return
        if not simulation and self.config.device_serial != 10001:
            self.status.setText('Load the reviewed PoKeys 10001 machine setup first.')
            return
        if not simulation:
            try:
                if self.before_hardware_start is not None:
                    self.before_hardware_start()
                else:
                    # Standalone --machine-tests also shares this persisted
                    # controller reference, even without a main-window owner.
                    ReferenceStore(data_directory()/'machine-reference.json').mark_uncertain(
                        'Supervised physical tests are starting; saved position requires confirmation')
            except Exception as exc:
                self.status.setText('Cannot save reference uncertainty before the physical test: '+str(exc))
                return
        self.active = True
        self.stop_event.clear()
        options = self.options()
        config = copy.deepcopy(self.config)
        for result in self.results:
            result.setText('Not selected')
        for number in numbers:
            self.results[number-1].setText('Waiting')
        for dro in self.dros:
            dro.setText('0.000')
        self.refresh()
        report_path = data_directory()/'machine-tests'/f'{time.time_ns()}.json'

        def work():
            backend = None
            try:
                if not simulation:
                    backend = PoKeysBackend(CtypesTransport(resources()/'native/bin/ContourPoKeys.dll'))
                result = run_air_tests(backend, config, options, numbers, self.stop_event,
                    self.signals.progress.emit, report_path, operator_ready=True, setup_reviewed=True,
                    simulation=simulation, simulation_speed=self.simulation_speed)
                self.signals.completed.emit(result)
            except BaseException as exc:
                self.signals.failed.emit(str(exc))
            finally:
                self.signals.finished.emit()

        self.worker = threading.Thread(target=work, name='ContourCNC supervised tests', daemon=False)
        self.worker.start()

    def stop(self):
        if self.active:
            self.stop_event.set()
            self.status.setText('STOP requested · cancelling motion and all remaining tests…')
            self.stop_button.setText('STOP REQUESTED — waiting for controller')

    def progress(self, value):
        if self.stop_event.is_set():
            return
        if 'position' in value:
            for dro, mm in zip(self.dros, value['position']):
                dro.setText(f'{mm:.3f}')
            self.status.setText(f'Test {value["test"]} · {value.get("leg", "")} · {value["phase"]} · Feed {value["feed"]}% · {value["elapsed"]:.1f} s')
            self.results[value['test']-1].setText(value['phase'])
        if 'message' in value:
            self.status.setText(value['message'])
        if value.get('passed'):
            self.results[value['test']-1].setText('Complete')

    def complete(self, report):
        if self.stop_event.is_set():
            self.status.setText('Stopped · sequence ended. No further motion will run.')
            return
        suffix = 'Simulation finished.' if report['simulation'] else 'Controller stopped and disconnected.'
        self.status.setText(f'All selected tests complete. {suffix} Compare the actual movement with the displayed travel.')

    def failed(self, error):
        self.status.setText(error)
        for result in self.results:
            if result.text() not in ('Complete', 'Not selected'):
                result.setText('Cancelled' if self.stop_event.is_set() else 'Aborted')

    def finished(self):
        self.active = False
        self.ready.setChecked(False)
        self.stop_button.setText('STOP TEST — Esc')
        self.refresh()

    def closeEvent(self, event):
        if self.active:
            self.stop()
            event.ignore()
        else:
            event.accept()


class SpindleTestWindow(W.QWidget):
    def __init__(self, config, parent=None):
        super().__init__(parent, C.Qt.Window)
        self.config = copy.deepcopy(config)
        self.setWindowTitle('ContourCNC · supervised spindle test')
        self.setObjectName('machineTestPanel')
        self.setStyleSheet('QWidget#machineTestPanel { background: #EDF0F2; }')
        self.resize(720, 500)
        self.active = False
        self.stop_event = threading.Event()
        self.signals = TestSignals(self)
        self.signals.progress.connect(self.status_message)
        self.signals.completed.connect(lambda _: self.status_message('Output OFF confirmed. Wait for the spindle to stop physically.'))
        self.signals.failed.connect(self.status_message)
        self.signals.finished.connect(self.finished)
        box = W.QVBoxLayout(self)
        box.setContentsMargins(24, 24, 24, 24)
        box.setSpacing(16)
        title = W.QLabel('Spindle · start / stop check')
        title.setObjectName('title')
        box.addWidget(title)
        self.mode = W.QComboBox()
        self.mode.addItems(['Simulation — no hardware', 'PoKeys 10001 — physical spindle'])
        box.addWidget(self.mode)
        description = W.QLabel('Relay 1 · PWM pin 17 · CW only\n50% speed output (nominal 9,000 rpm) for five seconds, then OFF.\nAxes stay disabled. STOP / Esc switches the output off early.\nActual RPM and relay behavior on Ethernet loss remain unverified.')
        description.setWordWrap(True)
        box.addWidget(description)
        self.ready = W.QCheckBox('Spindle is stopped, cutter clear, enclosure clear and spindle cooling ready.\nI am beside the physical E-stop; other CNC/PoKeys control apps are closed.')
        box.addWidget(self.ready)
        self.start_button = W.QPushButton('Start five-second spindle test')
        self.start_button.setMinimumHeight(52)
        self.start_button.setObjectName('primary')
        self.start_button.clicked.connect(self.start)
        box.addWidget(self.start_button)
        self.stop_button = TestStopButton('SPINDLE OFF — Esc')
        self.stop_button.setMinimumHeight(76)
        self.stop_button.clicked.connect(self.stop)
        box.addWidget(self.stop_button)
        self.status = W.QLabel('Opening this window does not contact the controller.')
        self.status.setWordWrap(True)
        box.addWidget(self.status)
        note = W.QLabel('The screen STOP requires working communication. Use the physical E-stop if needed.\nThis check does not approve spindle calibration or normal G-code spindle control.')
        note.setObjectName('muted')
        note.setWordWrap(True)
        box.addWidget(note)
        self.escape = G.QShortcut(G.QKeySequence('Escape'), self)
        self.escape.activated.connect(self.stop)
        self.mode.currentIndexChanged.connect(lambda _: self.ready.setChecked(False))
        self.mode.currentIndexChanged.connect(self.refresh)
        self.ready.toggled.connect(self.refresh)
        self.refresh()

    def refresh(self, *_):
        self.mode.setEnabled(not self.active)
        self.ready.setEnabled(not self.active)
        self.start_button.setEnabled(not self.active and (self.mode.currentIndex() == 0 or self.ready.isChecked()))
        self.stop_button.setEnabled(self.active)

    def status_message(self, message):
        self.status.setText(str(message))

    def start(self):
        if self.active or (self.mode.currentIndex() != 0 and not self.ready.isChecked()):
            return
        from .spindle_test import run_spindle_test
        self.active = True
        self.stop_event.clear()
        simulation = self.mode.currentIndex() == 0
        self.refresh()
        report_path = data_directory()/'spindle-tests'/f'{time.time_ns()}.json'
        def work():
            transport = None
            try:
                if not simulation:
                    transport = CtypesTransport(resources()/'native/bin/ContourPoKeys.dll')
                run_spindle_test(transport, self.config, self.stop_event, self.signals.progress.emit,
                    report_path, operator_ready=True, simulation=simulation)
                self.signals.completed.emit(None)
            except BaseException as exc:
                self.signals.failed.emit(str(exc))
            finally:
                if transport is not None:
                    transport.close()
                self.signals.finished.emit()
        self.worker = threading.Thread(target=work, name='ContourCNC spindle test', daemon=False)
        self.worker.start()

    def stop(self):
        if self.active:
            self.stop_event.set()
            self.status_message('STOP requested · waiting for spindle OFF confirmation…')

    def finished(self):
        self.active = False
        self.ready.setChecked(False)
        self.refresh()

    def closeEvent(self, event):
        if self.active:
            self.stop()
            event.ignore()
        else:
            event.accept()
