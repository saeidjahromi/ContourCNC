import math
import pytest
from contourcnc.model import MachineConfig, Coordinates, resources
from contourcnc.planner import plan, normalize, PlanError

def conf():
    return MachineConfig(minimum=[-100,-100,-100],maximum=[100,100,100])

def test_linear_endpoint_and_feed_timing():
    p=plan('G21G90\nG1X10F600\n',conf(),[0,0,0],[0,0,0])
    assert p.end == (10,0,0)
    assert 1 <= p.duration < 1.6
    rows=list(p.frames())
    assert sum(r[0] for r in rows)==2000
    assert all(r[1]==r[2]==0 for r in rows)

def test_offset_absolute_incremental_inch():
    p=plan('G21G90\nG1X1Y2Z-1F300\nG91X2\nG20X0.1\n',conf(),[0,0,0],[10,20,0])
    assert p.end==pytest.approx((15.54,22,-1),abs=.006)

def test_arc_endpoint_and_bounds():
    p=plan('G21G90G17\nG0X10\nG3X0Y10I-10J0F300\n',conf(),[0,0,0],[0,0,0])
    assert p.end==pytest.approx((0,10,0),abs=.006)
    assert all(-.01<=q[0]<=10.01 and -.01<=q[1]<=10.01 for q in p.points)

def test_spindle_dwell():
    p=plan('M3S8000\nG4P1\nM5\n',conf(),[0,0,0],[0,0,0])
    rows=list(p.frames())
    assert sum(1 for r in rows if r[4]&1 and r[5]==8000)>=1000
    assert rows[-1][4]==0

def test_reject_limit_and_unsupported():
    with pytest.raises(PlanError,match='soft limit'): plan('G1X101F100',conf(),[0,0,0],[0,0,0])
    for code in ['M6','M8','G38.2Z-1F50','G92X0','G1Xnan','G1X1#2']:
        with pytest.raises(PlanError): normalize(code)

def test_work_zero_does_not_move_machine():
    c=Coordinates(machine=[10,20,-5]); before=c.machine.copy()
    c.zero_work(0); c.zero_work(1); c.zero_work(2)
    assert c.work==[0,0,0] and c.machine==before

def test_feed_override_preserves_endpoint():
    p1=plan('G1X20F600',conf(),[0,0,0],[0,0,0],100)
    p2=plan('G1X20F600',conf(),[0,0,0],[0,0,0],50)
    assert p1.end==p2.end
    assert p2.duration>p1.duration*1.7

def test_invalid_arc_fails():
    with pytest.raises(PlanError): plan('G2X10Y0I0J1F300',conf(),[0,0,0],[0,0,0])

def test_initial_counts_are_quantized_once():
    for start in [.0025,.0075,25.1225,-.0025]:
        p=plan('G91G1X1F300',conf(),[start,0,0],[0,0,0])
        assert p.end[0]==pytest.approx((round(start*200)+200)/200,abs=.00001)

def test_diagonal_and_helix():
    p=plan('G1X10Y10Z10F600\nG3X20Y20Z5I10J0F300',conf(),[0,0,0],[0,0,0])
    assert p.end==pytest.approx((20,20,5),abs=.006)

def test_repeatable_pulse_plan():
    code='G1X10F300\nG1Y10\nG1X0\nG1Y0\n'
    a=plan(code,conf(),[0,0,0],[0,0,0]); b=plan(code,conf(),[0,0,0],[0,0,0])
    assert a.path.read_bytes()==b.path.read_bytes()

def test_all_samples_respect_axis_rate():
    p=plan('G1X20Y10F100000',conf(),[0,0,0],[0,0,0])
    assert p.duration>1.2
    assert p.end==(20,10,0)

def test_recovered_calibration_and_small_test_program():
    cfg=MachineConfig()
    cfg.apply_preset(resources()/'presets/pokeys-10001.json')
    p=plan((resources()/'samples/xyz-1mm-check.nc').read_text(),cfg,[0,0,0],[0,0,0])
    rows=list(p.frames())
    assert not p.spindle_used and p.end==(0,0,0)
    assert p.maximum[:2]==(1,1) and p.minimum[2]==-1
    for axis in range(3):
        assert sum(max(0,r[axis]) for r in rows)==160
        assert sum(min(0,r[axis]) for r in rows)==-160


def test_semicolon_comments_can_contain_unmatched_parentheses():
    code,_=normalize('G1X1F300 ; rough pass (operator note\nM5 ; )')
    assert code=='G1X1F300\nM5\n'
    assert normalize('G1X1 (note; semicolon in comment) F300 ; (')[0]=='G1X1F300\n'


@pytest.mark.parametrize('changes',[{'steps_per_mm':[True,200,200]}, {'minimum':[-20000000,-1,-1]}, {'tool_lengths':[]}, {'device_serial':True}])
def test_invalid_machine_settings_are_rejected(changes):
    cfg=MachineConfig(**changes)
    with pytest.raises(ValueError): cfg.validate()
