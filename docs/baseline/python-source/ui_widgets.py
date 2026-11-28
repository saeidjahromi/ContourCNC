from PySide6 import QtCore as C,QtGui as G,QtWidgets as W
from .probing import ProbeSettings
from .model import FIXTURES


class ElidedLabel(W.QLabel):
    def setText(self,text):
        if self.text()==text:return
        super().setText(text);self.setToolTip(text)
    def paintEvent(self,event):
        # QFrame paints the stylesheet surface without QLabel painting the
        # full, unelided text. contentsRect includes the stylesheet padding.
        W.QFrame.paintEvent(self,event)
        painter=G.QPainter(self);painter.setPen(self.palette().color(G.QPalette.WindowText));painter.setFont(self.font())
        margin=self.margin();rect=self.contentsRect().adjusted(margin,margin,-margin,-margin)
        text=self.fontMetrics().elidedText(self.text(),C.Qt.ElideRight,max(0,rect.width()))
        painter.drawText(rect,self.alignment()|C.Qt.AlignVCenter,text)


class FixtureDialog(W.QDialog):
    def __init__(self,config,simulation,parent=None):
        super().__init__(parent); self.setWindowTitle('Fixture offsets · G54–G59'); self.resize(560,480)
        self.offsets=config.get_work_offsets(); self.active=config.active_fixture
        box=W.QVBoxLayout(self);box.setContentsMargins(18,18,18,18);box.setSpacing(12)
        title=W.QLabel('Workpiece offsets');title.setObjectName('title');box.addWidget(title)
        box.addWidget(note('Each row is the workpiece origin in machine coordinates, in millimetres. Editing offsets does not move the machine. Explicit G54–G59 commands in your file select their own row.'))
        self.table=W.QTableWidget(6,4); self.table.setHorizontalHeaderLabels(['Fixture','X origin','Y origin','Z origin'])
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.setVerticalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff);self.table.setHorizontalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff)
        self.table.setMinimumHeight(self.table.horizontalHeader().height()+6*self.table.verticalHeader().defaultSectionSize()+4)
        for row,name in enumerate(FIXTURES):
            item=W.QTableWidgetItem(name); item.setFlags(item.flags()&~C.Qt.ItemIsEditable); self.table.setItem(row,0,item)
            for axis,value in enumerate(self.offsets[name]): self.table.setItem(row,axis+1,W.QTableWidgetItem(str(value)))
        box.addWidget(self.table)
        row=W.QHBoxLayout(); row.addWidget(W.QLabel('Selected fixture')); self.selection=W.QComboBox(); self.selection.addItems(FIXTURES); self.selection.setCurrentText(self.active); row.addWidget(self.selection); box.addLayout(row)
        box.addWidget(note('Simulation offsets stay in this session. Saved machine offsets are unchanged.' if simulation else 'Save updates the fixture table. Regenerate the toolpath before running.'))
        actions=W.QDialogButtonBox(W.QDialogButtonBox.Save|W.QDialogButtonBox.Cancel); actions.accepted.connect(self.save); actions.rejected.connect(self.reject); box.addWidget(actions)
    def save(self):
        import math
        try:
            offsets={name:[float(self.table.item(row,col).text()) for col in (1,2,3)] for row,name in enumerate(FIXTURES)}
            if any(not math.isfinite(value) for row in offsets.values() for value in row): raise ValueError('Offsets must be finite numbers in millimetres')
            self.offsets=offsets; self.active=self.selection.currentText(); self.accept()
        except Exception as exc: W.QMessageBox.warning(self,'Check fixture offsets',str(exc))


class PositionReadout(W.QLabel):
    """Paint the complete numeric readout on every update.

    Avoid QLabel's cached multi-glyph layout leaving partial digits after many
    changing values on this Qt/Windows rendering combination.
    """
    def setText(self,text):
        if self.text()==text: return
        super().setText(text); self.update()
    def paintEvent(self,event):
        painter=G.QPainter(self); painter.setClipRect(self.rect())
        painter.fillRect(self.rect(),G.QColor('white')); painter.setPen(G.QColor('#172E39')); painter.setFont(self.font())
        metrics=self.fontMetrics(); value=self.text()
        x=self.width()-sum(metrics.horizontalAdvance(char) for char in value)
        baseline=(self.height()+metrics.ascent()-metrics.descent())/2
        for char in value:
            painter.drawText(C.QPointF(x,baseline),char); x+=metrics.horizontalAdvance(char)


class LineNumbers(W.QWidget):
    def __init__(self,editor): super().__init__(editor); self.editor=editor
    def sizeHint(self): return C.QSize(self.editor.gutter_width(),0)
    def paintEvent(self,event): self.editor.paint_gutter(event)


class CodeEditor(W.QPlainTextEdit):
    def __init__(self):
        super().__init__();self.setObjectName('programEditor');self.setAccessibleName('G-code program'); self.gutter=LineNumbers(self); self.run_line=0
        self.blockCountChanged.connect(self.update_margin); self.updateRequest.connect(self.update_gutter)
        self.setLineWrapMode(W.QPlainTextEdit.NoWrap); self.update_margin()
    def gutter_width(self): return 20+self.fontMetrics().horizontalAdvance('9')*max(3,len(str(self.blockCount())))
    def update_margin(self,*args): self.setViewportMargins(self.gutter_width(),0,0,0)
    def update_gutter(self,rect,dy):
        if dy: self.gutter.scroll(0,dy)
        else: self.gutter.update(0,rect.y(),self.gutter.width(),rect.height())
        if rect.contains(self.viewport().rect()): self.update_margin()
    def resizeEvent(self,event):
        super().resizeEvent(event); r=self.contentsRect(); self.gutter.setGeometry(C.QRect(r.left(),r.top(),self.gutter_width(),r.height()))
    def paint_gutter(self,event):
        painter=G.QPainter(self.gutter); painter.fillRect(event.rect(),G.QColor('#F2F5F7'))
        block=self.firstVisibleBlock(); top=round(self.blockBoundingGeometry(block).translated(self.contentOffset()).top())
        while block.isValid() and top<=event.rect().bottom():
            height=round(self.blockBoundingRect(block).height())
            if block.isVisible() and top+height>=event.rect().top():
                painter.setPen(G.QColor('#185B67' if block.blockNumber()+1==self.run_line else '#7C8995'))
                painter.drawText(0,top,self.gutter.width()-8,self.fontMetrics().height(),C.Qt.AlignRight,str(block.blockNumber()+1))
            top+=height; block=block.next()
    def mark_line(self,line):
        if line==self.run_line: return
        self.run_line=line; selections=[]
        block=self.document().findBlockByNumber(line-1)
        if block.isValid():
            item=W.QTextEdit.ExtraSelection(); item.cursor=G.QTextCursor(block)
            item.format.setBackground(G.QColor('#D6E9EB')); item.format.setProperty(G.QTextFormat.FullWidthSelection,True)
            selections=[item]; self.setTextCursor(item.cursor); self.ensureCursorVisible()
        self.setExtraSelections(selections); self.gutter.update()


def note(text):
    q=W.QLabel(text); q.setWordWrap(True); return q


class ReferenceDialog(W.QDialog):
    def __init__(self,config,current,parent):
        super().__init__(parent); self.setWindowTitle('Establish machine reference'); self.resize(540,460)
        self.position_requested=False
        box=W.QVBoxLayout(self);box.setContentsMargins(18,18,18,18);box.setSpacing(12)
        title=W.QLabel('Machine reference');title.setObjectName('title');box.addWidget(title)
        box.addWidget(note('Enter the machine coordinates of this known physical position. You do not need to move to zero. If the position is unknown, use manual positioning below. This dialog does not move an axis.'))
        form=W.QFormLayout();form.setSpacing(12);self.values=[]
        for i,a in enumerate('XYZ'):
            value=W.QDoubleSpinBox(); value.setDecimals(3); value.setRange(config.minimum[i],config.maximum[i]); value.setValue(current[i]); value.setSuffix(' mm')
            form.addRow(a,value); self.values.append(value)
        box.addLayout(form); box.addWidget(note('Travel: '+', '.join(f'{a} {config.minimum[i]:g} to {config.maximum[i]:g}' for i,a in enumerate('XYZ'))+' mm. X0/Y0 is the reference corner; Z0 is the top of travel. Use 0 only at that physical reference. Workpiece zero is separate.'))
        self.checked=W.QCheckBox('The physical position is known and matches these coordinates'); box.addWidget(self.checked)
        self.position_button=W.QPushButton('Manual positioning — no reference needed')
        def position():
            self.position_requested=True; self.reject()
        self.position_button.clicked.connect(position); box.addWidget(self.position_button)
        buttons=W.QDialogButtonBox(W.QDialogButtonBox.Ok|W.QDialogButtonBox.Cancel); buttons.accepted.connect(self.accept); buttons.rejected.connect(self.reject)
        buttons.button(W.QDialogButtonBox.Ok).setEnabled(False); self.checked.toggled.connect(buttons.button(W.QDialogButtonBox.Ok).setEnabled); box.addWidget(buttons)


class ToolTableDialog(W.QDialog):
    def __init__(self,config,parent):
        super().__init__(parent);self.setWindowTitle('Tool / touch-off settings');self.resize(560,430);self.lengths=dict(config.tool_lengths)
        self.tool_length_mode=config.tool_length_mode;self.selected_tool='1'
        box=W.QVBoxLayout(self);box.setContentsMargins(18,18,18,18);box.setSpacing(12)
        title=W.QLabel('Tools & touch-off');title.setObjectName('title');box.addWidget(title)
        self.mode=W.QComboBox();self.mode.addItem('Touch off installed cutter · no separate tool length','touch_off');self.mode.addItem('Use reviewed tool-table lengths','table')
        self.mode.setCurrentIndex(self.mode.findData(config.tool_length_mode));box.addWidget(self.mode)
        box.addWidget(note('Touch-off mode uses zero additional length for every tool number. Set work Z with the installed cutter. Table mode applies the selected tool’s reviewed Z length.'))
        form=W.QFormLayout();form.setSpacing(12);self.tool=W.QComboBox();self.tool.addItems([str(n) for n in range(1,33)]);form.addRow('Tool number',self.tool)
        self.length=W.QLineEdit(str(self.lengths.get('1','')));self.length.setPlaceholderText('Unconfigured');form.addRow('Z length · mm',self.length);box.addLayout(form)
        self.tool.currentTextChanged.connect(self.select_tool)
        self.mode.currentIndexChanged.connect(self.mode_changed);self.mode_changed()
        box.addWidget(note('One installed cutter per file. Mid-program tool changes still require separate files. The saved table is retained when touch-off mode is selected.'))
        buttons=W.QDialogButtonBox(W.QDialogButtonBox.Save|W.QDialogButtonBox.Cancel); buttons.accepted.connect(self.save); buttons.rejected.connect(self.reject); box.addWidget(buttons)
    def mode_changed(self,*args):
        table=self.mode.currentData()=='table';self.tool.setEnabled(table);self.length.setEnabled(table)
    def store_length(self):
        import math
        text=self.length.text().strip()
        if not text:self.lengths.pop(self.selected_tool,None);return
        value=float(text)
        if not math.isfinite(value) or abs(value)>1000:raise ValueError('Lengths must be finite and within ±1000 mm')
        self.lengths[self.selected_tool]=value
    def select_tool(self,tool):
        try:self.store_length()
        except Exception as exc:
            with C.QSignalBlocker(self.tool):self.tool.setCurrentText(self.selected_tool)
            W.QMessageBox.warning(self,'Check tool length',str(exc));return
        self.selected_tool=tool;self.length.setText(str(self.lengths.get(tool,'')))
    def save(self):
        try:
            self.store_length();self.tool_length_mode=self.mode.currentData()
            self.accept()
        except Exception as exc: W.QMessageBox.warning(self,'Check tool lengths',str(exc))


class ProbeDialog(W.QDialog):
    def __init__(self,settings,simulation,config,parent):
        super().__init__(parent); self.simulation=simulation; self.setWindowTitle('Z probe · two touches'); self.resize(620,520)
        box=W.QVBoxLayout(self);box.setContentsMargins(18,18,18,18);box.setSpacing(12)
        title=W.QLabel('Z probe · two touches');title.setObjectName('title');box.addWidget(title)
        box.addWidget(note('Spindle OFF → touch and release by hand → search 20 mm at F100 → retract 2 mm → search 5 mm at F40 → lift 10 mm. Work Z is saved only if both contacts agree within 0.05 mm.'))
        form=W.QFormLayout();form.setSpacing(12)
        self.pin=W.QSpinBox(); self.pin.setRange(0,55); self.pin.setSpecialValueText('Not configured'); self.pin.setValue(settings.get('pin_number',0)); self.pin.setEnabled(not simulation); form.addRow('Physical PoKeys pin',self.pin)
        self.low=W.QCheckBox('Active low'); self.low.setChecked(settings.get('active_low',True)); self.low.setEnabled(not simulation); form.addRow('Input polarity',self.low)
        self.thickness=W.QDoubleSpinBox(); self.thickness.setDecimals(3); self.thickness.setRange(0,100); self.thickness.setSpecialValueText('Enter measured thickness'); self.thickness.setSuffix(' mm'); self.thickness.setValue(10 if simulation else (settings.get('plate_thickness') or 0)); form.addRow('Plate thickness',self.thickness)
        self.tool=W.QComboBox(); self.tool.addItem('No length correction · 0 mm',0.)
        for tool,length in sorted(config.tool_lengths.items(),key=lambda p:int(p[0])): self.tool.addItem(f'Tool {tool} · {length:g} mm',length)
        form.addRow('Tool length applied to zero',self.tool); box.addLayout(form)
        if simulation: box.addWidget(note('SIMULATION: 10 mm is an example plate thickness. Contact is simulated 12 mm below the current position. Leave at least 10 mm of upward clearance and 23 mm below.'))
        else: box.addWidget(note('The pin is not inferred from Mach3’s logical port number. The input must already be configured as a normal digital input. The routine will ask you to touch and release the plate before moving.'))
        self.ready=W.QCheckBox('Plate is in place, Z travel is clear, and the tool length above is correct'); box.addWidget(self.ready)
        self.estop=W.QCheckBox('Physical E-stop is within reach'); self.estop.setVisible(not simulation); box.addWidget(self.estop)
        buttons=W.QDialogButtonBox(W.QDialogButtonBox.Ok|W.QDialogButtonBox.Cancel); self.go=buttons.button(W.QDialogButtonBox.Ok); self.go.setText('Start simulated probe' if simulation else 'Start probe check')
        self.go.setEnabled(False); buttons.accepted.connect(self.accept); buttons.rejected.connect(self.reject); box.addWidget(buttons)
        def valid(): self.go.setEnabled(self.ready.isChecked() and self.thickness.value()>0 and (simulation or self.pin.value()>0 and self.estop.isChecked()))
        for widget in (self.ready,self.estop): widget.toggled.connect(valid)
        self.pin.valueChanged.connect(valid); self.thickness.valueChanged.connect(valid)
    def settings(self):
        return ProbeSettings(pin_number=self.pin.value(),active_low=self.low.isChecked(),plate_thickness=self.thickness.value(),tool_length=self.tool.currentData())
