"""Light workshop console: slate surfaces, clear instruments and quiet chrome."""
from PySide6 import QtGui as G
from . import ui_resources_rc  # Register the embedded vector indicator.


STYLE = '''
QWidget { font-family: "Segoe UI"; font-size: 13px; color: #243746; }
QMainWindow, QDialog, QWidget#leftControls { background: #EFF2F5; }
QFrame#panel, QFrame#instrumentPanel, QFrame#workPanel, QFrame#machinePanel { background: #FFFFFF; border: 1px solid #D8E1E8; border-radius: 9px; }
QFrame#connectionBar { background: #FFFFFF; border: 1px solid #D8E1E8; border-radius: 8px; }
QFrame#workPanel { border-top: 2px solid #6A9663; }
QFrame#machinePanel { border-top: 2px solid #C69D56; }
QLabel#lcdAxis { font-family: "Consolas"; font-size: 19px; font-weight: 600; }
QPushButton#lcdReadout, QPushButton#lcdReadout:disabled { background: #21372D; border: 1px solid #17291E; border-radius: 5px; padding: 0; min-height: 32px; }
QPushButton#lcdReadout[role="machine"], QPushButton#lcdReadout[role="machine"]:disabled { background: #382F22; border-color: #2C261B; }
QPushButton#lcdReadout[role="work"]:hover { background: #304B38; border-color: #7CA568; }
QPushButton#lcdReadout[role="work"]:focus { border: 2px solid #BBED9D; }
QPushButton#stateToggle { background: #E8ECEE; color: #44565E; border-color: #ABBBC1; padding: 5px 8px; }
QPushButton#stateToggle:checked { background: #237844; color: white; border-color: #196035; }
QPushButton#stateToggle:checked:hover { background: #196035; }
QPushButton#stateToggle:hover { background: #DFE7EA; border-color: #8CA2AF; }
QPushButton#stateToggle:pressed { background: #CCD9DE; }
QPushButton#stateToggle:checked:pressed { background: #124D2B; }
QPushButton#stateToggle:focus { border: 2px solid #1A4D62; padding: 4px 7px; }
QPushButton#stateToggle:checked:focus { border-color: #B5E2C4; }
QPushButton#stateToggle:disabled { color: #78868D; }
QPushButton#stateToggle:checked:disabled { background: #537B60; color: #FFFFFF; }
QPushButton#resetControl { background: #DEE5E7; border-color: #ABBBC1; color: #44565E; font-size: 16px; }
QPushButton#resetControl[state="enabled"] { background: #237844; color: white; border-color: #196035; }
QPushButton#resetControl[state="enabled-bright"] { background: #27824B; color: white; border-color: #196035; }
QPushButton#resetControl:hover { border-color: #597683; }
QPushButton#resetControl:pressed { background: #CAD7DB; color: #243746; }
QPushButton#resetControl:focus { border: 2px solid #1A4D62; padding: 6px 9px; }
QPushButton#resetControl[state="enabled"]:focus, QPushButton#resetControl[state="enabled-bright"]:focus { border-color: #B5E2C4; }
QLabel#cycleNotice { border-radius: 5px; padding: 6px 8px; font-size: 12px; }
QLabel#cycleNotice[state="blocked"] { background: #F9E7E3; color: #87392C; }
QLabel#cycleNotice[state="warning"] { background: #FFF0CC; color: #73501E; }
QLabel#cycleNotice[state="ready"] { background: #E2F0E3; color: #2F633A; }
QTextEdit#messageConsole { background: #243137; color: #C8D7DB; border-color: #243137; padding: 5px; font-family: "Segoe UI"; font-size: 12px; }
QLabel { background: transparent; }
QLabel#title { font-family: "Segoe UI"; font-size: 24px; font-weight: 600; color: #192E3C; }
QLabel#runState { font-size: 17px; font-weight: 600; color: #213238; }
QLabel#readiness { color: #315D66; font-size: 12px; }
QPushButton#keyboardJogToggle { background: #E8ECEE; color: #44565E; border: 1px solid #ABBBC1; }
QPushButton#keyboardJogToggle:checked { background: #237844; color: #FFFFFF; border-color: #196035; }
QPushButton#keyboardJogToggle:checked:hover { background: #196035; }
QPushButton#keyboardJogToggle:disabled { background: #E8ECEE; color: #78868D; border-color: #CDD7DA; }
QLabel#muted { color: #576C7B; font-size: 12px; }
QLabel#fileName { color: #354F60; font-size: 13px; font-weight: 600; }
QLabel#section { color: #3A5363; font-size: 13px; font-weight: 600; }
QLabel#dro { font-family: "Consolas"; font-size: 30px; color: #172E39; }
QLabel#axisLabel { font-size: 18px; font-weight: 600; }
QLabel#feedReadout { font-family: "Consolas"; font-size: 23px; font-weight: 600; color: #126675; }
QLabel#machineValue { font-family: "Consolas"; font-size: 18px; color: #354D57; }
QPushButton#coordinateValue { font-family: "Consolas"; font-size: 20px; font-weight: 500; padding: 3px 0; border-color: transparent; text-align: right; color: #126875; }
QPushButton#coordinateValue:hover { background: #EEF7F7; border-color: #B7CDD1; }
QPushButton#coordinateValue:disabled { background: #FFFFFF; color: #126875; border-color: transparent; }
QPushButton#compact { padding: 5px; font-size: 12px; }
QPushButton#toggle:checked { background: #087B87; color: white; border-color: #087B87; }
QPushButton#toggle:checked:disabled { background: #5D8D92; color: white; border-color: #5D8D92; }
QLabel#banner { background: #DFEAEE; color: #285565; padding: 6px 10px; border-radius: 6px; }
QPushButton, QToolButton {
    background: #FFFFFF; border: 1px solid #C4D1DA; border-radius: 6px;
    padding: 7px 10px; font-weight: 500; min-height: 18px;
}
QPushButton:hover, QToolButton:hover { background: #EEF7F7; border-color: #7CA8AE; }
QPushButton:pressed, QToolButton:pressed { background: #D9ECEE; border-color: #477B83; }
QPushButton:focus, QToolButton:focus { border-color: #087F8C; }
QPushButton:disabled, QToolButton:disabled { color: #768691; background: #F2F5F7; border-color: #DFE5EA; }
QToolButton::menu-indicator { subcontrol-position: right center; }
QPushButton#primary { background: #087B87; color: white; border-color: #087B87; font-weight: 600; }
QPushButton#primary:hover { background: #076B76; border-color: #076B76; }
QPushButton#primary:pressed { background: #075965; border-color: #075965; }
QPushButton#primary:disabled { background: #D9E5E9; border-color: #CCDADF; color: #536E79; }
QPushButton#primary:focus { border: 2px solid #A9DFE5; padding: 6px 9px; }
QPushButton#stop { background: #AD3440; color: white; border-color: #AD3440; font-size: 14px; font-weight: 600; padding: 8px 10px; }
QPushButton#stop:hover { background: #A32C35; border-color: #A32C35; }
QPushButton#stop:pressed { background: #8B232C; border-color: #8B232C; }
QPushButton#stop:disabled { background: #EAD8DC; border-color: #DFC9CE; color: #86505B; }
QPushButton#stop:focus { border: 2px solid #FFCCD2; padding: 7px 9px; }
QPushButton#pause { background: #FFF5DF; color: #715217; border-color: #DFCA9E; }
QPushButton#pause:hover { background: #FFEDC5; border-color: #C7A762; }
QPushButton#pause:focus { border: 2px solid #88651E; padding: 6px 9px; }
QPushButton#pause:disabled { background: #F1F4F4; color: #89979C; border-color: #E1E7E8; }
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox {
    background: #FFFFFF; color: #26363D; padding: 7px 9px;
    border: 1px solid #CBD6D9; border-radius: 6px; min-height: 18px;
    selection-background-color: #CEE7E9; selection-color: #174A52;
}
QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus { border-color: #087F8C; }
QLineEdit:disabled, QDoubleSpinBox:disabled, QSpinBox:disabled, QComboBox:disabled {
    background: #F2F5F5; color: #85949A; border-color: #E1E7E8;
}
QSpinBox::up-button, QSpinBox::down-button, QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {
    width: 0px; height: 0px; border: none;
}
QComboBox { padding-right: 25px; }
QComboBox::drop-down { subcontrol-origin: padding; subcontrol-position: top right; width: 25px; border: none; }
QComboBox::down-arrow { image: url(:/contour/icons/chevron-down.svg); width: 12px; height: 8px; }
QComboBox QAbstractItemView {
    background: #FFFFFF; color: #26363D; border: 1px solid #CBD6D9;
    selection-background-color: #DCEDEF; selection-color: #174A52; padding: 4px;
}
QPlainTextEdit, QTextEdit {
    background: #FFFFFF; border: 1px solid #D8E1E8; border-radius: 6px;
    font-family: "Consolas"; font-size: 13px; selection-background-color: #CEE7E9;
}
QPlainTextEdit#programEditor { border: none; border-radius: 0; padding: 4px 0; }
QTableWidget, QTableView { background: #FFFFFF; alternate-background-color: #F5F8F8; gridline-color: #E2E8EA; border: 1px solid #D9E1E3; }
QHeaderView::section { background: #F0F5F5; color: #52646C; border: none; border-bottom: 1px solid #D9E1E3; padding: 7px; font-weight: 600; }
QProgressBar { background: #DDE5E7; border: none; border-radius: 3px; height: 7px; text-align: center; }
QProgressBar::chunk { background: #087F8C; border-radius: 3px; }
QTabWidget::pane { border: 1px solid #D8E1E8; background: #FFFFFF; border-radius: 6px; }
QTabBar::tab { padding: 7px 16px; background: transparent; color: #576C7B; border-bottom: 2px solid transparent; }
QTabBar::tab:selected { background: #FFFFFF; color: #126875; border-bottom-color: #087F8C; }
QTabBar::tab:hover:!selected { background: #DCE9EB; }
QToolTip { background: #263C44; color: white; padding: 6px 8px; border: none; }
QCheckBox { spacing: 8px; }
QCheckBox:disabled { color: #89979C; }
QScrollArea { background: transparent; border: none; }
QScrollBar:vertical { background: #EDF1F2; width: 10px; margin: 0; }
QScrollBar::handle:vertical { background: #B6C6CB; min-height: 30px; border-radius: 4px; margin: 1px; }
QScrollBar::handle:vertical:hover { background: #8EA7AF; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; border: none; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: none; }
QScrollBar:horizontal { background: #EDF1F2; height: 10px; margin: 0; }
QScrollBar::handle:horizontal { background: #B6C6CB; min-width: 30px; border-radius: 4px; margin: 1px; }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0; border: none; }
QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal { background: none; }
QMenu { background: #FFFFFF; border: 1px solid #D3DDE0; padding: 5px; }
QMenu::item { padding: 7px 24px 7px 12px; border-radius: 4px; }
QMenu::item:selected { background: #DCEDEF; color: #174A52; }
QMenu::item:disabled { color: #89979C; }
QWidget#segmentedChoice { background: #EDF2F3; border-radius: 7px; }
QPushButton#segment { background: transparent; color: #53666F; border: 1px solid transparent; border-radius: 5px; padding: 4px 7px; min-height: 20px; }
QPushButton#segment:hover { background: #E0EAEC; color: #213C45; }
QPushButton#segment:checked { background: #FFFFFF; color: #126875; border-color: #B7CDD1; }
QPushButton#segment:focus { border-color: #087F8C; }
QPushButton#segment:disabled { color: #89979C; background: transparent; border-color: transparent; }
QPushButton#segment:checked:disabled { background: #F8FAFA; border-color: #D8E1E3; }
QLabel#controlLabel { font-size: 12px; font-weight: 600; color: #53666F; }
QLabel#controlUnit, QLabel#controlScale { font-size: 11px; color: #64767E; }
QSpinBox#feedValue { font-family: "Consolas"; font-size: 16px; font-weight: 600; color: #24454E; padding: 4px 7px; }
QSlider#feedSlider::groove:horizontal { background: #DEE7E9; height: 5px; border-radius: 2px; }
QSlider#feedSlider::sub-page:horizontal { background: #0B8190; border-radius: 2px; }
QSlider#feedSlider::handle:horizontal { background: #FFFFFF; border: 2px solid #0B8190; width: 14px; margin: -6px 0; border-radius: 8px; }
QSlider#feedSlider::handle:horizontal:hover { background: #DCEFF1; border-color: #086571; }
QSlider#feedSlider::handle:horizontal:disabled { background: #F1F4F4; border-color: #A9BDC3; }
QSlider#feedSlider::sub-page:horizontal:disabled { background: #A9BDC3; }
'''


def apply_theme(app):
    app.setStyle('Fusion')
    palette = G.QPalette()
    for role, color in (
        (G.QPalette.Window, '#EFF2F5'), (G.QPalette.WindowText, '#243746'),
        (G.QPalette.Base, '#FFFFFF'), (G.QPalette.AlternateBase, '#F5F8F8'),
        (G.QPalette.Text, '#26363D'), (G.QPalette.Button, '#FFFFFF'),
        (G.QPalette.ButtonText, '#26363D'), (G.QPalette.Highlight, '#CEE7E9'),
        (G.QPalette.HighlightedText, '#174A52'), (G.QPalette.Link, '#087B87'),
        (G.QPalette.ToolTipBase, '#263C44'), (G.QPalette.ToolTipText, '#FFFFFF'),
        (G.QPalette.PlaceholderText, '#64767E'),
    ):
        palette.setColor(role, G.QColor(color))
    palette.setColor(G.QPalette.Disabled, G.QPalette.Text, G.QColor('#85949A'))
    palette.setColor(G.QPalette.Disabled, G.QPalette.ButtonText, G.QColor('#89979C'))
    app.setPalette(palette)
    app.setStyleSheet(STYLE)
