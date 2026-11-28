"""Operator workflow actions; motion still uses the existing checked planner."""
from pathlib import Path
import copy,json,time
from PySide6 import QtCore as C,QtWidgets as W
from .file_history import FileHistory
from .console_widgets import set_state
from . import model
from .mdi import plan_command
from .reference import reference_identity


class OperatorFeatures:
    def init_operator_features(self):
        self.file_history=FileHistory(model.data_directory()/'ui-state.json')
        self.simulation_soft_limits=self.config.soft_limits_enabled
        self.position_warning='';self._reset_phase=False
        self._position_review_token=None;self._zero_move_token=None

    def start_operator_timers(self):
        self.reset_timer=C.QTimer(self);self.reset_timer.setInterval(650)
        self.reset_timer.timeout.connect(self.flash_reset);self.reset_timer.start()

    def flash_reset(self):
        self._reset_phase=not self._reset_phase if self.enabled else False
        set_state(self.enable_btn,'enabled-bright' if self.enabled and self._reset_phase else 'enabled' if self.enabled else 'disabled')

    def reset_motion(self):
        if self.enabled or self.running or self.busy:self.stop()
        elif not self.stopping:self.enable()

    def refresh_operator_features(self):
        idle=not(self.busy or self.running or self.stopping)
        active=self.simulation_soft_limits if self.simulation else self.config.soft_limits_enabled
        with C.QSignalBlocker(self.soft_limits):self.soft_limits.setChecked(active)
        self.soft_limits.setEnabled(idle)
        self.soft_limits.setToolTip('Configured travel checks enabled' if active else 'Configured travel checks DISABLED')
        self.enable_btn.setText('Reset')
        self.enable_btn.setEnabled(not self.stopping and (self.simulation or bool(self.hardware and self.hardware.connected)))
        self.enable_btn.setToolTip('Stop and disable motion' if self.enabled else 'Enable motion; no move starts automatically')
        if not self.enabled:set_state(self.enable_btn,'disabled')
        self.start_btn.setText('Cycle start');self.stop_btn.setText('Cycle stop')
        self.pause_btn.setText('Cycle resume' if self.run_control and self.run_control.phase=='Paused' else 'Cycle pause')
        self.spindle_output.setText(f'{self.rpm:,.0f} rpm')
        self.spindle_output.setToolTip('Commanded output; no spindle speed-feedback sensor is configured.')
        self.recent_btn.setEnabled(idle)
        for b in self.zero_move_buttons:b.setEnabled(idle and self.enabled and self.coords.referenced and not self.rpm)
        self.reference_restore_btn.setVisible(bool(self.position_warning) and not self.simulation)
        self.reference_restore_btn.setEnabled(idle and bool(self.hardware and self.hardware.connected and not getattr(self.hardware,'faulted',False)))
        if self.position_warning:
            self.reference_label.setText('Home retained · position needs review')
            self.reference_label.setToolTip(self.position_warning)
        elif self.coords.referenced:self.reference_label.setText('Home saved' if not self.simulation else 'Simulation Home')
        else:self.reference_label.setText('Set machine Home once at its physical origin')
        self.limit_status.setText('SOFT LIMITS: '+('ACTIVE' if active and self.coords.referenced else 'WAITING FOR HOME' if active else 'DISABLED'))
        blockers=self.run_blockers()
        warning=self.position_warning or ('Soft limits are disabled; configured travel will not block motion.' if not active else '')
        if self.running:
            message=('Jogging' if self.run_state.text()=='Jogging' else 'Cycle active')+(' · air run inhibits spindle output' if self.air_run.isChecked() else ' · Cycle stop ends motion and disables the controller')
        else:message='Cannot start: '+ ' '.join(blockers) if blockers else 'Position warning: '+warning if self.position_warning else warning or ('Ready · spindle inhibited for air run' if self.air_run.isChecked() else 'Ready for cycle start')
        self.program_hint.setText(message)
        set_state(self.program_hint,'ready' if self.running else 'blocked' if blockers else 'warning' if warning else 'ready')

    def toggle_soft_limits(self,on):
        if self.busy or self.running or self.stopping:return
        if self.simulation:self.simulation_soft_limits=bool(on)
        elif not self.save_config(soft_limits_enabled=bool(on)):
            self.refresh();return
        self.invalidate()
        self.message('Soft limits enabled. Regenerate the toolpath.' if on else 'Soft limits DISABLED. Configured travel no longer blocks G-code or jogs; hardware faults and STOP remain active.',severity='info' if on else 'warning')
        self.refresh()

    def refresh_recent_files(self):
        self.recent_menu.clear()
        for name in self.file_history.recent:
            action=self.recent_menu.addAction(Path(name).name)
            action.setToolTip(name);action.triggered.connect(lambda checked=False,p=name:self.load_path(Path(p)))
        if not self.file_history.recent:self.recent_menu.addAction('No recent files').setEnabled(False)

    def note_file_opened(self,path):
        try:self.file_history.opened(path);self.refresh_recent_files()
        except OSError as exc:self.message('File opened, but recent-file preferences could not be saved: '+str(exc),severity='warning')

    def select_restart_line(self):
        if not self.busy and not self.running:
            self.restart_line.setValue(self.editor.textCursor().blockNumber()+1)

    def cancel_position_review(self):
        self._position_review_token=None;self._zero_move_token=None

    def review_current_position(self,on_accept=None):
        if self.busy or self.running or self.stopping:return
        if not self.position_warning:
            if callable(on_accept) and not self.stop_event.is_set():on_accept()
            return
        backend=self.hardware
        if not backend or not backend.connected or backend.faulted:
            self.message('Reconnect the controller before reviewing current position.',severity='warning');return
        generation=backend.session_generation
        config=copy.deepcopy(self.config);identity=reference_identity(config)
        reference=tuple(self.coords.reference);homed=tuple(self.coords.homed_axes)
        warning=self.position_warning
        self.cancel_position_review();token=object();self._position_review_token=token
        def current():
            return (self._position_review_token is token and not self.simulation and
                backend is self.hardware and backend.session_generation==generation and
                backend.connected and not backend.faulted and not self.running and not self.stopping and
                reference_identity(self.config)==identity and tuple(self.coords.reference)==reference and
                tuple(self.coords.homed_axes)==homed)
        def continue_action():
            if not current() or self.stop_event.is_set() or self.position_warning:return
            if self.busy:C.QTimer.singleShot(10,continue_action);return
            self._position_review_token=None
            if callable(on_accept):on_accept()
        def ask(status):
            if not current():return
            reviewed=self.reference_store.current_coordinates(config,status)
            if tuple(reviewed.reference)!=reference or tuple(reviewed.homed_axes)!=homed:
                raise ValueError('Saved Home changed; review the current machine reference again')
            values=reviewed.machine
            counts=tuple(status['positions'])
            def show():
                if not current():return
                if self.busy:C.QTimer.singleShot(10,show);return
                xyz='  '.join(f'{a}{v:.3f}' for a,v in zip('XYZ',values))
                question=f'{warning}\n\nCurrent reported machine position: {xyz} mm\n\nUse these readings with the remembered Home? This does not redefine Home or move the machine. If the physical position differs, enter its known position instead.'
                if W.QMessageBox.question(self,'Review current machine position',question,W.QMessageBox.Yes|W.QMessageBox.Cancel,W.QMessageBox.Cancel)!=W.QMessageBox.Yes:
                    self._position_review_token=None;return
                if not current():return
                def accepted(fresh):
                    if not current():return
                    if tuple(fresh.get('positions',()))!=counts:
                        raise ValueError('Controller position changed during review; review the current readings again')
                    coords=self.reference_store.accept_current_position(self.config,fresh,
                        confirmed=True,expected_reference=reference,expected_homed_axes=homed)
                    if not current():
                        self.reference_store.mark_uncertain('Controller session or Home changed while accepting current position')
                        return
                    self.coords=coords;self.reference_continuity=True;self._reference_checkpoint_key=None
                    self.position_warning='';self.reference_decision=None
                    self.message('Current readings accepted. Machine Home and work offsets retained.');self.refresh()
                    if callable(on_accept):C.QTimer.singleShot(0,continue_action)
                    else:self._position_review_token=None
                self.task(lambda emit:backend.status(session_generation=generation),accepted)
            C.QTimer.singleShot(0,show)
        self.task(lambda emit:backend.status(session_generation=generation),ask)

    def go_zero(self,space,axes):
        if self.busy or self.running or self.stopping or not self.enabled or not self.coords.referenced or self.rpm:return
        if self.position_warning:
            self.review_current_position(lambda:self.go_zero(space,axes));return
        cfg=self.motion_config();initial=self.coords.machine.copy();offset=self.coords.offset.copy()
        token=object();self._zero_move_token=token
        backend=self.hardware;generation=getattr(backend,'session_generation',None)
        reference=self.coords.reference.copy();simulation=self.simulation
        def current():
            return (self._zero_move_token is token and not self.stop_event.is_set() and self.enabled
                and not self.stopping and self.simulation==simulation and self.hardware is backend
                and getattr(backend,'session_generation',None)==generation and self.coords.reference==reference)
        target=[0. if space=='work' else -offset[a] for a in axes]
        command='G90 G1 '+ ' '.join(f'{"XYZ"[a]}{v:.9f}' for a,v in zip(axes,target))+f' F{self.jog_feed.value()}'
        self.stop_event.clear()
        def ready(job):
            destination='  '.join(f'{"XYZ"[a]}{job.end[a]:.3f}' for a in axes)
            def confirm():
                if not current():
                    job.path.unlink(missing_ok=True);return
                if self.busy:C.QTimer.singleShot(10,confirm);return
                other='Z stays at its current height.' if axes==(0,1) else 'X and Y stay in place.'
                if W.QMessageBox.question(self,'Move to '+space+' zero',f'Move {"XY" if axes==(0,1) else "Z"} to {space} zero?\nMachine destination: {destination} mm\n{other}\nCheck the straight route is clear. Spindle stays OFF.',W.QMessageBox.Ok|W.QMessageBox.Cancel,W.QMessageBox.Cancel)!=W.QMessageBox.Ok:
                    job.path.unlink(missing_ok=True);return
                if not current():job.path.unlink(missing_ok=True);return
                self.clear_mdi_review()
                self.mdi_plan=job;self.mdi_command=command;self.execute_mdi()
            C.QTimer.singleShot(0,confirm)
        self.task(lambda emit:plan_command(command,cfg,initial,offset,self.jog_feed.value(),stop_event=self.stop_event),ready,error_handler=lambda error:self.message('Zero move blocked: '+str(error),severity='error'))

    def save_motion_fault(self,error,control):
        diagnostics=getattr(control,'motion_diagnostics',None)
        if not diagnostics:return
        try:
            directory=model.data_directory()/'motion-faults';directory.mkdir(exist_ok=True)
            path=directory/(time.strftime('%Y%m%d-%H%M%S')+f'-{time.time_ns()%1000000:06d}.json')
            path.write_text(json.dumps(dict(error=str(error),diagnostics=diagnostics),indent=2),encoding='utf-8')
            self.message('Motion diagnostics saved: '+path.name,severity='warning')
        except Exception:pass  # Fault recording must never delay STOP or mask it.
