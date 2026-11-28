from types import SimpleNamespace
from contourcnc.controller_tools import utility_blocker,ControllerToolsDialog,installed_utility
from test_ui import qt,window


def test_vendor_utility_requires_exclusive_ownership():
    w=SimpleNamespace(busy=False,running=False,stopping=False,enabled=False,rpm=0,hardware=None)
    assert not utility_blocker(w)
    w.hardware=SimpleNamespace(connected=True)
    assert 'Disconnect' in utility_blocker(w)
    w.hardware=SimpleNamespace(connected=False,service_failed=True,service_alive=True)
    assert 'still stopping' in utility_blocker(w)
    w.hardware.service_alive=False
    assert not utility_blocker(w)
    w.enabled=True
    assert 'disable' in utility_blocker(w)


def test_dialog_is_local_only_and_refuses_launch_while_connected(window,qt,monkeypatch):
    from contourcnc import controller_tools as module
    monkeypatch.setattr(module,'installed_utility',lambda:None)
    dialog=ControllerToolsDialog(window)
    window.hardware=SimpleNamespace(connected=True)
    dialog.open_utility()
    assert dialog.process is None and 'Disconnect' in dialog.note.text()
    window.hardware=None;dialog.close()


def test_discovery_checks_known_install_paths_only(monkeypatch,tmp_path):
    for key in ('ProgramW6432','ProgramFiles','ProgramFiles(x86)'):monkeypatch.setenv(key,str(tmp_path))
    assert installed_utility() is None
    path=tmp_path/'PoLabs/PoKeys/PoKeys.exe';path.parent.mkdir(parents=True);path.write_bytes(b'offline fixture')
    assert installed_utility()==path
