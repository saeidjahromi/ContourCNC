from PySide6 import QtWidgets as W
from contourcnc.ui_widgets import ReferenceDialog
from contourcnc.model import MachineConfig
from test_ui import qt,window

def test_reference_dialog_retains_current_position_and_offers_manual_positioning(qt):
    dialog=ReferenceDialog(MachineConfig(),[61.5,29.475,-16.],None)
    assert [v.value() for v in dialog.values]==[61.5,29.475,-16.]
    assert not dialog.checked.isChecked()
    dialog.position_button.click()
    assert dialog.position_requested and dialog.result()==W.QDialog.Rejected
    dialog.close()

def test_manual_positioning_uses_main_continuous_controls_without_reference(window,qt):
    window.coords.referenced=False; window.refresh()
    assert window.manual_position_btn.isEnabled() and not window.start_btn.isEnabled()
    window.manual_position_btn.click();qt.processEvents()
    assert window.jog_mode.currentIndex()==1
    assert not hasattr(window,'reference_jog_window')
    assert window.hardware is None and not window.enabled and not window.coords.referenced
