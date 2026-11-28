"""Instrument console arranged to the operator's specified control order."""
from PySide6 import QtCore as C,QtWidgets as W
from . import __version__
from .model import FIXTURES
from .ui_widgets import CodeEditor,ElidedLabel
from .console_widgets import LcdReadout,MessageConsole
from .operator_controls import JogControls,FeedControl,FeedOverrideControl
from .icons import control_icon


def build_layout(self,label,button,panel,toolpath_type):
    def compact(text,fn,name='compact'):
        b=button(text,fn,name);b.setMinimumHeight(26);return b
    def group(title,name='instrumentPanel'):
        frame=W.QFrame();frame.setObjectName(name);box=W.QVBoxLayout(frame)
        box.setContentsMargins(10,5,10,5);box.setSpacing(3)
        if title:box.addWidget(label(title,'section'))
        return frame,box
    def compact_feed(control):
        control.layout().setSpacing(3);control.slider.setMinimumHeight(14)
        control.minimum_label.hide();control.maximum_label.hide()
        control.editor.setMinimumHeight(28)
        control.setMinimumHeight(53)
    root=W.QWidget();root.setObjectName('operatorRoot');self.setCentralWidget(root)
    layout=W.QVBoxLayout(root);layout.setContentsMargins(12,8,12,8);layout.setSpacing(5)
    layout.setSizeConstraint(W.QLayout.SetMinimumSize)
    header=W.QHBoxLayout();header.setSpacing(8);header.addWidget(label('ContourCNC','title'));header.addWidget(label(__version__,'muted'));header.addStretch()
    connection=W.QFrame();connection.setObjectName('connectionBar');connection_row=W.QHBoxLayout(connection);connection_row.setContentsMargins(5,3,5,3);connection_row.setSpacing(5);header.addWidget(connection)
    self.mode=W.QComboBox();self.mode.addItems(['Simulation','PoKeys57CNC · Ethernet']);self.mode.setAccessibleName('Controller mode');self.mode.currentIndexChanged.connect(self.change_mode);connection_row.addWidget(self.mode)
    self.discover_btn=compact('Find controller',self.discover);connection_row.addWidget(self.discover_btn)
    self.devices=W.QComboBox();self.devices.setMinimumWidth(155);self.devices.setAccessibleName('Discovered controllers');self.devices.setPlaceholderText('Select controller');connection_row.addWidget(self.devices)
    self.connect_btn=compact('Connect',self.connect_device);self.connect_btn.setToolTip('Open or close the controller connection. Reset enables motion separately.');connection_row.addWidget(self.connect_btn)
    self.enable_btn=button('Reset',self.reset_motion,'resetControl');self.enable_btn.setMinimumSize(100,38);header.addWidget(self.enable_btn)
    layout.addLayout(header)
    self.banner=ElidedLabel('Simulation · no hardware connection');self.banner.setObjectName('banner');self.banner.setMinimumHeight(27);layout.addWidget(self.banner)
    body=W.QHBoxLayout();body.setSpacing(10);layout.addLayout(body,1)

    left_widget=W.QWidget();left_widget.setFixedWidth(275);left=W.QVBoxLayout(left_widget);left.setContentsMargins(0,0,0,0);left.setSpacing(6);body.addWidget(left_widget)
    work,wbox=group('Work coordinates · mm','workPanel');left.addWidget(work)
    fixture=W.QHBoxLayout();self.fixture_select=W.QComboBox();self.fixture_select.addItems(FIXTURES);self.fixture_select.setCurrentText(self.config.active_fixture);self.fixture_select.currentTextChanged.connect(self.select_fixture)
    self.fixture_select.setAccessibleName('Active work fixture')
    fixture.addWidget(self.fixture_select,1);self.fixtures_btn=compact('Offsets',self.edit_fixtures);self.fixtures_btn.setToolTip('Disable motion with Reset to edit the fixture table. Work readouts can be zeroed while idle.');fixture.addWidget(self.fixtures_btn);wbox.addLayout(fixture)
    self.dros=[];self.zero_buttons=[];self.machine_labels=[];self.home_buttons=[];self.zero_move_buttons=[]
    for axis in range(3):
        row=W.QHBoxLayout();row.setSpacing(5);row.addWidget(label('XYZ'[axis],'lcdAxis'))
        value=LcdReadout('work',axis='XYZ'[axis]);value.clicked.connect(lambda checked=False,a=axis:self.edit_work(a));value.setToolTip('Click to set work coordinate without moving');row.addWidget(value,1);self.dros.append(value)
        zero=compact('Zero',lambda checked=False,a=axis:self.zero(a));zero.setMaximumWidth(48);row.addWidget(zero);self.zero_buttons.append(zero);wbox.addLayout(row)
    work_actions=W.QHBoxLayout();self.zero_all_btn=compact('Zero XYZ',self.zero_all);work_actions.addWidget(self.zero_all_btn)
    for text,axes in [('Go XY0',(0,1)),('Go Z0',(2,))]:
        b=compact(text,lambda checked=False,a=axes:self.go_zero('work',a));work_actions.addWidget(b);self.zero_move_buttons.append(b)
    wbox.addLayout(work_actions)
    self.offset_summary=ElidedLabel('');self.offset_summary.setObjectName('muted');wbox.addWidget(self.offset_summary)
    self.work_label=label('Click a Work value to edit');self.work_label.hide()

    machine,mbox=group('Machine coordinates · mm','machinePanel');left.addWidget(machine)
    for axis in range(3):
        row=W.QHBoxLayout();row.setSpacing(5);row.addWidget(label('XYZ'[axis],'lcdAxis'))
        value=LcdReadout('machine',axis='XYZ'[axis]);value.setToolTip('Controller count position relative to machine Home');row.addWidget(value,1);self.machine_labels.append(value)
        b=compact('Home '+ 'XYZ'[axis],lambda checked=False,a=axis:self.home(a));b.setMaximumWidth(65);row.addWidget(b);self.home_buttons.append(b);mbox.addLayout(row)
    home_actions=W.QHBoxLayout();self.home_all_btn=compact('Home XYZ',lambda:self.home());home_actions.addWidget(self.home_all_btn)
    for text,axes in [('Go XY0',(0,1)),('Go Z0',(2,))]:
        b=compact(text,lambda checked=False,a=axes:self.go_zero('machine',a));home_actions.addWidget(b);self.zero_move_buttons.append(b)
    mbox.addLayout(home_actions)
    self.reference_label=ElidedLabel('Set Home once');self.reference_label.setObjectName('muted');mbox.addWidget(self.reference_label)
    self.reference_restore_btn=compact('Review current position',self.review_current_position);mbox.addWidget(self.reference_restore_btn)
    self.soft_limits=W.QPushButton('Soft limits');self.soft_limits.setCheckable(True);self.soft_limits.setObjectName('stateToggle');self.soft_limits.toggled.connect(self.toggle_soft_limits);self.soft_limits.setMinimumHeight(27);mbox.addWidget(self.soft_limits)

    messages,msgbox=group('Messages');left.addWidget(messages,1)
    self.log=MessageConsole();msgbox.addWidget(self.log,1)

    middle=W.QVBoxLayout();middle.setSpacing(6);body.addLayout(middle,1)
    toolbar=W.QHBoxLayout();toolbar.setSpacing(5)
    self.load_btn=compact('Open G-code',self.load_file);self.load_btn.setIcon(control_icon('folder'));toolbar.addWidget(self.load_btn)
    self.recent_btn=W.QToolButton();self.recent_btn.setText('Recent');self.recent_btn.setPopupMode(W.QToolButton.InstantPopup);self.recent_menu=W.QMenu(self.recent_btn);self.recent_btn.setMenu(self.recent_menu);toolbar.addWidget(self.recent_btn)
    self.regen_btn=compact('Generate',self.generate);self.regen_btn.setIcon(control_icon('generate'));toolbar.addWidget(self.regen_btn)
    self.close_file_btn=compact('Close',self.close_file);toolbar.addWidget(self.close_file_btn)
    toolbar.addStretch();toolbar.addWidget(compact('XY / 3D',self.toggle_view));toolbar.addWidget(compact('Fit',self.fit));middle.addLayout(toolbar)
    self.file_label=ElidedLabel(self.filename);self.file_label.setObjectName('fileName');self.file_label.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Fixed);middle.addWidget(self.file_label)
    self.toolpath=toolpath_type();self.toolpath.setMaximumHeight(300);self.toolpath.setMinimumSize(300,145);middle.addWidget(self.toolpath,3)
    self.plan_info=ElidedLabel('Open a file to generate its toolpath');self.plan_info.setObjectName('muted');self.plan_info.setMinimumWidth(0);self.plan_info.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Fixed);middle.addWidget(self.plan_info)
    cycles=W.QHBoxLayout();cycles.setSpacing(7)
    self.start_btn=button('Cycle start',self.run_program,'primary');self.pause_btn=button('Cycle pause',self.pause_resume,'pause');self.stop_btn=button('Cycle stop',self.stop,'stop')
    self.start_btn.setIcon(control_icon('play','#FFFFFF'));self.pause_btn.setIcon(control_icon('pause','#715217'));self.stop_btn.setIcon(control_icon('stop','#FFFFFF'))
    self.stop_btn.setToolTip('Stop the cycle and disable motion. Click Reset to enable motion again.')
    for b in (self.start_btn,self.pause_btn,self.stop_btn):b.setMinimumHeight(38);cycles.addWidget(b)
    self.air_run=W.QPushButton('Air run');self.air_run.setCheckable(True);self.air_run.setObjectName('stateToggle');self.air_run.toggled.connect(self.air_run_changed);self.air_run.setToolTip('Green: inhibit spindle output; axes still move');cycles.addWidget(self.air_run)
    middle.addLayout(cycles)
    self.program_hint=label('Open a G-code file','cycleNotice');self.program_hint.setWordWrap(True);middle.addWidget(self.program_hint)
    self.progress=W.QProgressBar();self.progress.setRange(0,1000);self.progress.setValue(0);self.progress.setTextVisible(False);self.progress.setFixedHeight(5);middle.addWidget(self.progress)
    state=W.QHBoxLayout();self.run_state=label('Idle','runState');state.addWidget(self.run_state);state.addStretch();self.line_status=label('Line — · 00:00','muted');state.addWidget(self.line_status);middle.addLayout(state)
    self.tabs=W.QTabWidget();middle.addWidget(self.tabs,4)
    self.editor=CodeEditor();self.editor.setPlaceholderText('G21 G90\nG1 X10 F300');self.editor.textChanged.connect(self.invalidate);self.tabs.addTab(self.editor,'G-code');self.code_tab=self.editor;self.preview_tab=None
    self.mdi_tab=W.QWidget();mdi=W.QVBoxLayout(self.mdi_tab);mdi.setSpacing(5)
    self.mdi_input=W.QLineEdit();self.mdi_input.setPlaceholderText('G0 X100 Y50');self.mdi_input.textChanged.connect(self.clear_mdi_review);self.mdi_input.returnPressed.connect(self.review_mdi);mdi.addWidget(self.mdi_input)
    ma=W.QHBoxLayout();self.mdi_review_btn=compact('Review move',self.review_mdi);self.mdi_run_btn=compact('Run command',self.execute_mdi,'primary');ma.addWidget(self.mdi_review_btn);ma.addWidget(self.mdi_run_btn);mdi.addLayout(ma)
    self.mdi_info=label('Manual moves use the selected work fixture.','muted');self.mdi_info.setWordWrap(True);mdi.addWidget(self.mdi_info);mdi.addStretch();self.tabs.addTab(self.mdi_tab,'Command')
    self.recovery_tab=W.QWidget();rb=W.QVBoxLayout(self.recovery_tab);rb.setSpacing(4)
    self.recovery_info=label('No previous job','muted');self.recovery_info.setWordWrap(True);rb.addWidget(self.recovery_info)
    rr=W.QHBoxLayout();self.recovery_load=compact('Load previous job',self.load_recovery);self.recovery_review_btn=compact('Review restart',self.prepare_restart);rr.addWidget(self.recovery_load);rr.addWidget(self.recovery_review_btn);rb.addLayout(rr)
    self.recovery_note=label('Review the start position before resuming.','muted');self.recovery_note.setWordWrap(True);rb.addWidget(self.recovery_note);rb.addStretch();self.tabs.addTab(self.recovery_tab,'Recovery')
    restart=W.QHBoxLayout();restart.addWidget(label('From line','muted'));self.restart_line=W.QSpinBox();self.restart_line.setRange(1,10000000);self.restart_line.setMaximumWidth(95);restart.addWidget(self.restart_line)
    self.restart_btn=compact('Review line start',self.prepare_restart);restart.addWidget(self.restart_btn);restart.addStretch();self.program_fixture=ElidedLabel('Program fixture —');self.program_fixture.setObjectName('muted');restart.addWidget(self.program_fixture);middle.addLayout(restart)
    self.editor.cursorPositionChanged.connect(self.select_restart_line)

    right_widget=W.QWidget();right_widget.setFixedWidth(276);right=W.QVBoxLayout(right_widget);right.setContentsMargins(0,0,0,0);right.setSpacing(7);body.addWidget(right_widget)
    jog,jbox=group('');right.addWidget(jog)
    jog_heading=W.QHBoxLayout();jog_heading.addWidget(label('Jog','section'),1)
    self.keyboard_toggle=W.QPushButton('Keyboard jog');self.keyboard_toggle.setCheckable(True);self.keyboard_toggle.setObjectName('stateToggle');self.keyboard_toggle.toggled.connect(self.keyboard_state_changed);self.keyboard_toggle.setMinimumHeight(27);jog_heading.addWidget(self.keyboard_toggle,3);jbox.addLayout(jog_heading)
    self.jog_controls=JogControls();self.jog_controls.layout().setSpacing(3);self.jog_mode=self.jog_controls.mode;self.increment=self.jog_controls.increment;self.jog_feed=self.jog_controls.feed
    self.jog_feed.setMaximum(int(max(self.config.max_feed)));compact_feed(self.jog_feed)
    self.jog_mode.setStyleSheet('QPushButton#segment { padding: 2px 7px; min-height: 18px; }')
    # The step-distance row adds real height; never squash its feed editor or
    # slider underneath the axis buttons when a smaller window selects Step.
    self.jog_controls.setSizePolicy(W.QSizePolicy.Preferred,W.QSizePolicy.Minimum)
    self.jog_mode.currentIndexChanged.connect(self.jog_mode_changed);self.jog_feed.editingFinished.connect(self.finish_speed_entry);self.jog_feed.slider.sliderReleased.connect(self.finish_speed_entry);jbox.addWidget(self.jog_controls)
    grid=W.QGridLayout();grid.setSpacing(4);self.jog_buttons=[]
    for axis in range(3):
        for row,sign in enumerate((1,-1)):
            b=compact('XYZ'[axis]+('+' if sign>0 else '−'),lambda checked=False,a=axis,s=sign:self.jog_button_clicked(a,s));b.setProperty('jog_axis',axis);b.setProperty('jog_sign',sign);grid.addWidget(b,row,axis);self.jog_buttons.append(b)
    jbox.addLayout(grid);self.jog_hint=label('','muted');self.jog_hint.hide()
    feed,fbox=group('');right.addWidget(feed)
    feed_heading=W.QHBoxLayout();feed_heading.addWidget(label('Feed rate','section'))
    self.feed_target=label('— mm/min','feedReadout');self.feed_target.setAlignment(C.Qt.AlignRight|C.Qt.AlignVCenter);feed_heading.addWidget(self.feed_target,1);fbox.addLayout(feed_heading)
    self.program_feed=label('Program F —','muted');fbox.addWidget(self.program_feed)
    self.feed=FeedOverrideControl();compact_feed(self.feed);self.feed.setMinimumHeight(86);self.feed.valueChanged.connect(self.change_feed);self.feed_reset=self.feed.reset_button;fbox.addWidget(self.feed)
    self.feed_note=label('Requested feed; acceleration and motor limits apply.','muted');self.feed_note.hide();self.feed_target.setToolTip(self.feed_note.text())
    spindle,sbox=group('');right.addWidget(spindle)
    spindle_heading=W.QHBoxLayout();spindle_heading.addWidget(label('Spindle','section'))
    self.spindle_output=label('0 rpm','feedReadout');self.spindle_output.setAlignment(C.Qt.AlignRight|C.Qt.AlignVCenter);spindle_heading.addWidget(self.spindle_output,1);sbox.addLayout(spindle_heading)
    self.program_spindle=label('Program S —','muted');sbox.addWidget(self.program_spindle)
    self.spindle_rpm=FeedControl(minimum=0,maximum=18000,value=8000);self.spindle_rpm.title_label.setText('Manual');self.spindle_rpm.unit_label.setText('rpm');compact_feed(self.spindle_rpm);sbox.addWidget(self.spindle_rpm)
    self.spindle_rpm.editor.setAccessibleName('Manual spindle speed in RPM');self.spindle_rpm.slider.setAccessibleName('Manual spindle speed')
    self.spindle_rpm.editor.setToolTip('Set the requested RPM, then click Start / apply. Air run blocks spindle start.')
    speeds=W.QHBoxLayout();speeds.addWidget(compact('−1000',lambda:self.spindle_rpm.setValue(self.spindle_rpm.value()-1000)));speeds.addWidget(compact('+1000',lambda:self.spindle_rpm.setValue(self.spindle_rpm.value()+1000)));sbox.addLayout(speeds)
    actions=W.QHBoxLayout();self.spindle_start=compact('Start / apply',lambda:self.spindle(True));self.spindle_stop=compact('Stop spindle',lambda:self.spindle(False));actions.addWidget(self.spindle_start);actions.addWidget(self.spindle_stop);sbox.addLayout(actions)
    self.spindle_status=label('Commanded 0 rpm','muted');self.spindle_status.hide();right.addStretch()

    self.setup_btn=compact('Motors',self.setup);self.reference_btn=compact('Known position',self.set_reference);self.position_reference_btn=compact('Position for reference',self.open_reference_jog);self.manual_position_btn=compact('Manual position',self.open_reference_jog)
    self.setup_btn.setToolTip('Disable motion with Reset to edit motor calibration, speed and travel.')
    self.review_btn=compact('Review controller',self.review_hardware);self.prepare_btn=compact('Prepare outputs OFF',self.prepare_hardware);self.first_jog_btn=compact('First jog',self.first_jog);self.air_tests_btn=compact('Machine tests',self.open_air_tests)
    self.probe_btn=compact('Probe Z',self.probe_z);self.probe_info=label('Probe wiring and thickness required');self.tools_btn=compact('Tool settings',self.tool_setup);self.spindle_settings_btn=compact('Spindle settings',self.show_spindle_settings)
    for w in (self.reference_btn,self.position_reference_btn,self.manual_position_btn,self.review_btn,self.prepare_btn,self.first_jog_btn,self.air_tests_btn,self.probe_btn,self.probe_info,self.tools_btn,self.spindle_settings_btn):w.hide()
    footer=W.QHBoxLayout();footer.addWidget(self.setup_btn)
    from .controller_tools import show_controller_tools
    self.controller_tools_btn=compact('PoKeys tools',lambda:show_controller_tools(self));footer.addWidget(self.controller_tools_btn)
    self.setup_menu=W.QToolButton();self.setup_menu.setText('Setup');self.setup_menu.setPopupMode(W.QToolButton.InstantPopup);menu=W.QMenu(self.setup_menu)
    self.setup_menu.setToolTip('Disable motion with Reset to change machine settings.')
    self.io_review_action=menu.addAction('Controller mapping',self.review_hardware);self.outputs_off_action=menu.addAction('Prepare outputs OFF',self.prepare_hardware)
    menu.addAction('Enter known position',self.set_reference);menu.addAction('Review current position',self.review_current_position);menu.addAction('Tools / touch-off',self.tool_setup);menu.addAction('Spindle settings',self.show_spindle_settings);menu.addAction('Probe Z',self.probe_z);self.setup_menu.setMenu(menu);footer.addWidget(self.setup_menu)
    self.tests_menu=W.QToolButton();self.tests_menu.setText('Tests');self.tests_menu.setPopupMode(W.QToolButton.InstantPopup);menu=W.QMenu(self.tests_menu);self.first_test_action=menu.addAction('Single axis',self.first_jog);self.air_test_action=menu.addAction('XYZ / spindle',self.open_air_tests);self.tests_menu.setMenu(menu);footer.addWidget(self.tests_menu)
    self.status=ElidedLabel('Ready');self.status.setObjectName('muted');self.status.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Preferred);footer.addWidget(self.status,1)
    self.buffer_info=label('Buffer · idle','muted');footer.addWidget(self.buffer_info);self.limit_status=label('SOFT LIMITS','muted');footer.addWidget(self.limit_status);layout.addLayout(footer)
