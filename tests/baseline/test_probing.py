from dataclasses import replace
import threading
import pytest
from contourcnc.model import MachineConfig
from contourcnc.probing import ProbeSettings,ProbeSession,touch_off
from contourcnc.runner import Stopped


def test_simulated_mach3_two_touch_commits_only_after_clearance():
    cfg=MachineConfig(); values=[]; settings=ProbeSettings(plate_thickness=10)
    result=touch_off(cfg,[10,10,-20],[5,5,-30],[0,0,0],settings,threading.Event(),values.append)
    assert result.first_contact==result.second_contact==(10,10,-32)
    assert result.final_position==(10,10,-22) and result.work_offset_z==-42
    assert result.difference==0 and result.simulation
    assert [v.phase for v in values].count('Clearance')>0 and values[-1].phase=='Complete'


def test_probe_requires_height_and_enforces_envelope_before_motion():
    cfg=MachineConfig(); values=[]
    with pytest.raises(ValueError,match='thickness'):
        touch_off(cfg,[0,0,-20],[0,0,0],[0,0,0],ProbeSettings(),threading.Event(),values.append)
    with pytest.raises(ValueError,match='soft limit'):
        touch_off(cfg,[0,0,0],[0,0,0],[0,0,0],ProbeSettings(plate_thickness=10),threading.Event(),values.append)
    assert values==[]


def test_stop_and_missed_contact_do_not_return_a_new_offset():
    cfg=MachineConfig(); stop=threading.Event()
    def update(value):
        if value.phase=='Retract': stop.set()
    with pytest.raises(Stopped):
        touch_off(cfg,[0,0,-20],[0,0,-30],[0,0,0],ProbeSettings(plate_thickness=10),stop,update)
    with pytest.raises(RuntimeError,match='No simulated'):
        touch_off(cfg,[0,0,-20],[0,0,-30],[0,0,0],ProbeSettings(plate_thickness=10),threading.Event(),lambda _:None,simulation_contact=-70)


@pytest.mark.parametrize('final_stop_fails',[False,True])
def test_full_grblhal_native_latched_probe_transaction(final_stop_fails):
    from test_execution import hardware_fixture
    cfg=MachineConfig(steps_per_mm=[160,160,160]); backend,mock=hardware_fixture()
    # All inputs/outputs are in the compiled C fixture. No device/socket access.
    backend.disarm(); mock.pkm_probe_setup(19,1,16,2,10)
    expected=replace(backend.commissioning if backend.commissioning else hardware_expected(backend),fingerprint=backend.configuration()['fingerprint'])
    backend.verify_configuration(expected); backend.arm(); mock.pkm_buffered_mode(128)
    settings=ProbeSettings(pin_number=19,plate_thickness=10)
    owner=ProbeSession(backend.session_generation)
    values=[]
    def update(value):
        values.append(value)
        if value.message.startswith('Touch the plate'): mock.pkm_probe_level(0)
        elif value.message.startswith('Release the plate'): mock.pkm_probe_level(1)
        if value.phase=='Retract': mock.pkm_probe_level(1)
        if value.phase=='Touch 2' and value.message.startswith('Z search'): mock.pkm_probe_setup(19,1,320,2,10)
        if value.phase=='Clearance': mock.pkm_probe_level(1)
        if final_stop_fails and value.phase=='Clearance' and abs(value.position[2]+10.1)<.001: mock.pkm_refuse_stop(1)
    try:
        if final_stop_fails:
            with pytest.raises(RuntimeError): touch_off(cfg,[0,0,-20],[0,0,0],[0,0,20],settings,threading.Event(),update,backend=backend,session=owner)
            assert values[-1].phase=='Aborted' and not any(v.phase=='Complete' for v in values)
        else:
            result=touch_off(cfg,[0,0,-20],[0,0,0],[0,0,20],settings,threading.Event(),update,backend=backend,session=owner)
            assert result.first_contact==result.second_contact==(0,0,-20.1)
            assert result.final_position==pytest.approx((0,0,-10.1),abs=.0001)
            assert result.work_offset_z==pytest.approx(-30.1)
            assert not backend.armed and mock.pkm_probe_leftovers_at_finish()==0
            assert result.session_generation==owner.generation==backend.session_generation
            assert len({v.session_generation for v in values})==4  # initial, two re-arms, final Stop
    finally: mock.pkm_refuse_stop(0); backend.close()


def hardware_expected(backend):
    from contourcnc.pokeys import Commissioning
    return Commissioning(12345,backend.configuration()['fingerprint'],axes=8,physical_estop_verified=True,
        direction_and_scale_verified=True,fault_inputs_reviewed=True,pwm_channel=5,pwm_pin_number=17,
        enable_pe_output=2,spindle_verified=True,pe_output_failsafe_verified=True,spindle_max_rpm=18000,
        spindle_start_delay=0,spindle_stop_delay=0)


def test_unrepresentable_probe_budget_fails_before_input_or_motion():
    class Backend:
        armed=True; commissioning=object(); stops=0; session_generation=1
        def disarm_if_current(self,generation):
            if generation!=self.session_generation: return False
            self.session_generation+=1; self.armed=False; self.stops+=1
            return True
    backend=Backend()
    with pytest.raises(ValueError,match='3200'):
        touch_off(MachineConfig(),[0,0,-30],[0,0,0],[0,0,0],ProbeSettings(pin_number=19,plate_thickness=10),
            threading.Event(),lambda value:None,backend=backend)
    assert backend.stops==1 and not backend.armed


def native_probe_fixture():
    from test_execution import hardware_fixture
    backend,mock=hardware_fixture()
    backend.disarm(); mock.pkm_probe_setup(19,1,16,2,10)
    expected=hardware_expected(backend)
    backend.verify_configuration(expected); backend.arm(); mock.pkm_buffered_mode(128)
    return backend,mock,expected


def test_first_probe_rejects_stale_start_counters_before_input_or_motion(monkeypatch):
    backend,mock,expected=native_probe_fixture()
    calls=[]
    for method in ('spindle','probe_input','probe_z'):
        monkeypatch.setattr(backend,method,lambda *args,_method=method,**kwargs:calls.append(_method))
    owner=ProbeSession(backend.session_generation)
    try:
        with pytest.raises(RuntimeError,match='counters differ'):
            touch_off(MachineConfig(steps_per_mm=[160]*3),[0,0,-20],[0,0,0],[0,0,30],
                      ProbeSettings(pin_number=19,plate_thickness=10),threading.Event(),lambda _:None,
                      backend=backend,session=owner)
        assert calls==[] and mock.pkm_submits()==0
        assert not backend.armed and owner.generation==backend.session_generation
    finally: backend.close()


@pytest.mark.parametrize('callback_fails',[False,True])
def test_old_probe_transaction_cannot_use_or_stop_replacement_session(callback_fails):
    backend,mock,expected=native_probe_fixture()
    owner=ProbeSession(backend.session_generation); replacement=[]; values=[]
    def update(value):
        values.append(value)
        if value.phase=='Check input' and not replacement:
            backend.disarm()
            backend.verify_configuration(expected); armed=backend.arm()
            replacement.append(armed['session_generation'])
            if callback_fails: raise RuntimeError('Old progress callback failed')
    try:
        with pytest.raises(RuntimeError,match='callback failed' if callback_fails else 'session changed'):
            touch_off(MachineConfig(steps_per_mm=[160]*3),[0,0,-20],[0,0,0],[0,0,20],
                      ProbeSettings(pin_number=19,plate_thickness=10),threading.Event(),update,
                      backend=backend,session=owner)
        assert replacement and backend.armed and backend.session_generation==replacement[0]
        assert owner.generation!=replacement[0] and mock.pkm_submits()==0
        assert all(v.session_generation==owner.generation for v in values)
    finally: backend.close()


def test_unused_counter_drift_during_touch_check_aborts_before_approach():
    backend,mock,expected=native_probe_fixture()
    def update(value):
        if value.message.startswith('Touch the plate'):
            mock.pkm_probe_level(0); mock.pkm_extra_position(99)
    try:
        with pytest.raises(RuntimeError,match='Unused controller counters changed'):
            touch_off(MachineConfig(steps_per_mm=[160]*3),[0,0,-20],[0,0,0],[0,0,20],
                      ProbeSettings(pin_number=19,plate_thickness=10),threading.Event(),update,backend=backend)
        assert not backend.armed and mock.pkm_submits()==0
    finally: backend.close()


def test_replacement_after_probe_stop_cannot_be_rearmed_or_retracted_by_old_transaction(monkeypatch):
    backend,mock,expected=native_probe_fixture()
    original=backend.probe_z; replacement=[]
    def replace_after_contact(*args,**kwargs):
        result=original(*args,**kwargs)
        assert result.triggered and not backend.armed
        backend.verify_configuration(expected); status=backend.arm()
        replacement.append((status['session_generation'],mock.pkm_submits()))
        return result
    monkeypatch.setattr(backend,'probe_z',replace_after_contact)
    def update(value):
        if value.message.startswith('Touch the plate'): mock.pkm_probe_level(0)
        elif value.message.startswith('Release the plate'): mock.pkm_probe_level(1)
    try:
        with pytest.raises(Stopped,match='session changed'):
            touch_off(MachineConfig(steps_per_mm=[160]*3),[0,0,-20],[0,0,0],[0,0,20],
                      ProbeSettings(pin_number=19,plate_thickness=10),threading.Event(),update,backend=backend)
        assert replacement and backend.armed and backend.session_generation==replacement[0][0]
        assert mock.pkm_submits()==replacement[0][1]
    finally: backend.close()


def test_probe_abort_does_not_repeat_uncertain_stop():
    class Backend:
        armed=True; commissioning=object(); session_generation=1; stops=0
        def disarm_if_current(self,generation):
            assert generation==self.session_generation
            self.session_generation+=1; self.stops+=1; self.armed=False
            raise RuntimeError('Stop acknowledgement uncertain')
    backend=Backend(); owner=ProbeSession(1)
    with pytest.raises(ValueError,match='3200'):
        touch_off(MachineConfig(),[0,0,-30],[0,0,0],[0,0,0],ProbeSettings(pin_number=19,plate_thickness=10),
                  threading.Event(),lambda value:None,backend=backend,session=owner)
    assert backend.stops==1 and owner.generation==backend.session_generation
