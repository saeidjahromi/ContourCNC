"""Full interpreter -> pulse plan -> runner -> compiled C bridge -> C mock.
The explicit mock DLL is the only transport in this test. No network traffic.
"""
from pathlib import Path
from dataclasses import replace
import ctypes, threading
import pytest
from contourcnc.model import MachineConfig
from contourcnc.planner import plan
from contourcnc.runner import run_hardware
from contourcnc.pokeys import CtypesTransport, PoKeysBackend, Commissioning

ROOT=Path(__file__).resolve().parents[1]

def test_real_engine_through_native_transport_mock(tmp_path,monkeypatch):
    from contourcnc import planner
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    cfg=MachineConfig(minimum=[-100,-100,-100],maximum=[100,100,100])
    job=plan('G21G90\nM3S8000\nG1X1Y2Z-1F300\nG1X0Y0\nM5\n',cfg,[0,0,0],[0,0,0])
    transport=CtypesTransport(ROOT/'native/bin/ContourPoKeysMock.dll')
    mock=ctypes.CDLL(str(ROOT/'native/bin/PoKeysMock.dll')); mock.pkm_reset()
    backend=PoKeysBackend(transport)
    try:
        backend.connect_ethernet('192.168.1.2',12345) # The C mock allocates RAM; no sockets.
        snapshot=backend.configuration()
        backend.verify_configuration(Commissioning(12345,snapshot['fingerprint'],physical_estop_verified=True,
            direction_and_scale_verified=True,fault_inputs_reviewed=True,pwm_channel=2,pwm_pin_number=20,enable_pin=5,direction_pin=6,
            spindle_verified=True,spindle_max_rpm=24000))
        backend.arm()
        updates=[]
        run_hardware(job,backend,cfg.steps_per_mm,[0,0,0],threading.Event(),lambda *a:updates.append(a))
        assert updates[-1][0]==1. and updates[-1][1]==pytest.approx([0,0,-1])
        assert backend.status()['positions'][:3]==[0,0,-200]
        assert mock.pkm_submits()>1
    finally: backend.close()

def test_preset_engine_to_eight_slots_and_dedicated_relay(tmp_path,monkeypatch):
    from contourcnc import planner
    monkeypatch.setattr(planner,'data_directory',lambda:tmp_path)
    cfg=MachineConfig()
    cfg.apply_preset(ROOT/'presets/pokeys-10001.json')
    job=plan('G21G90\nM3S9000\nG1X0.5Y0.5Z-0.5F300\nM5\n',cfg,[0,0,0],[0,0,0])
    transport=CtypesTransport(ROOT/'native/bin/ContourPoKeysMock.dll')
    mock=ctypes.CDLL(str(ROOT/'native/bin/PoKeysMock.dll')); mock.pkm_reset()
    backend=PoKeysBackend(transport)
    try:
        backend.connect_ethernet('192.168.1.2',12345)  # C mock only: no sockets.
        mock.pkm_axes(8); mock.pkm_prepare_fixture(); mock.pkm_extra_position(456)
        snapshot=backend.configuration()
        expected=Commissioning(12345,snapshot['fingerprint'],axes=8,**cfg.spindle_setup,
                              fault_inputs_reviewed=True,**cfg.fault_input_setup,spindle_start_delay=.01,spindle_stop_delay=.01)
        snapshot=backend.prepare_configuration(expected)
        assert not backend.armed and backend.commissioning is None
        assert mock.pkm_max_enable_mask()==0 and mock.pkm_submits()==0
        # Test evidence belongs to the in-memory fixture, never real hardware.
        expected=replace(expected,fingerprint=snapshot['fingerprint'],physical_estop_verified=True,
                         direction_and_scale_verified=True,spindle_verified=True,pe_output_failsafe_verified=True)
        backend.verify_configuration(expected); backend.arm()
        updates=[]
        run_hardware(job,backend,cfg.steps_per_mm,[0,0,0],threading.Event(),lambda *a:updates.append(a))
        assert updates[-1][1]==pytest.approx([.5,.5,-.5])
        assert backend.status()['positions']==[80,80,-80,0,0,0,0,456]
        assert mock.pkm_max_enable_mask()==7
        backend.disarm()
        assert backend.configuration()['pe_oc_outputs']==0xA0
        assert backend.configuration()['pwm_duty']==[0]*6
    finally: backend.close()
