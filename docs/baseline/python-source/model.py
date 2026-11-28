from __future__ import annotations
from dataclasses import dataclass, field, asdict
from pathlib import Path
import json, math, os, sys

FIXTURES = tuple(f'G{number}' for number in range(54,60))


def _work_offset(values):
    if not isinstance(values,(list,tuple)) or len(values)!=3 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in values):
        raise ValueError('Work offset: enter three finite millimeter values')
    return list(values)

def resources() -> Path:
    return Path(getattr(sys, '_MEIPASS', Path(__file__).resolve().parents[2]))

def data_directory() -> Path:
    root = Path(sys.executable).parent if getattr(sys, 'frozen', False) else resources()
    p = root / 'data'
    p.mkdir(exist_ok=True)
    return p

@dataclass
class MachineConfig:
    enabled_axes: list[bool] = field(default_factory=lambda: [True, True, True])
    steps_per_mm: list[float] = field(default_factory=lambda: [200., 200., 200.])
    max_feed: list[float] = field(default_factory=lambda: [1000., 1000., 500.])
    acceleration: list[float] = field(default_factory=lambda: [50., 50., 30.])
    minimum: list[float] = field(default_factory=lambda: [0., 0., -170.])
    maximum: list[float] = field(default_factory=lambda: [566., 800., 0.])
    soft_limits_enabled: bool = True
    work_offset: list[float] = field(default_factory=lambda: [0., 0., 0.])
    device_serial: int = 0
    setup_source: str = ''
    spindle_setup: dict = field(default_factory=dict)
    fault_input_setup: dict = field(default_factory=dict)
    probe_setup: dict = field(default_factory=dict)
    tool_lengths: dict = field(default_factory=dict)
    tool_length_mode: str = 'table'
    hardware: dict = field(default_factory=dict)
    work_offsets: dict = field(default_factory=dict)
    active_fixture: str = 'G54'

    def __post_init__(self):
        # Old settings have only work_offset. It remains the G54 alias, while
        # absent fixtures are explicitly initialized to zero, never inherited.
        if isinstance(self.work_offsets,dict):
            supplied=dict(self.work_offsets)
            if 'G54' in supplied:
                g54=_work_offset(supplied['G54'])
                if self.work_offset!=[0.,0.,0.] and g54!=list(self.work_offset):
                    raise ValueError('Conflicting G54 work_offset and work_offsets values')
                self.work_offset=g54
            self.work_offsets={name:[0.,0.,0.] for name in FIXTURES}
            self.work_offsets.update(supplied)
            self.work_offsets['G54']=self.work_offset

    def get_work_offset(self,fixture=None):
        fixture=self.active_fixture if fixture is None else fixture
        if fixture not in FIXTURES: raise ValueError('Choose a fixture from G54 to G59')
        return _work_offset(self.work_offset if fixture=='G54' else self.work_offsets[fixture])

    def effective_tool_lengths(self):
        # A cutter touched off directly to work Z needs no separate length.
        # Keep the reviewed table intact so switching modes is reversible.
        return {str(tool):0. for tool in range(1,33)} if self.tool_length_mode=='touch_off' else dict(self.tool_lengths)

    def get_work_offsets(self):
        return {name:self.get_work_offset(name) for name in FIXTURES}

    def set_work_offset(self,values,fixture=None):
        fixture=self.active_fixture if fixture is None else fixture
        if fixture not in FIXTURES: raise ValueError('Choose a fixture from G54 to G59')
        value=_work_offset(values)
        self.work_offsets[fixture]=value
        if fixture=='G54': self.work_offset=value

    def select_fixture(self,fixture):
        if fixture not in FIXTURES: raise ValueError('Choose a fixture from G54 to G59')
        self.active_fixture=fixture
        return self.get_work_offset()

    def validate(self):
        if type(self.soft_limits_enabled) is not bool:raise ValueError('Soft limits must be enabled or disabled')
        if self.tool_length_mode not in ('table','touch_off'):
            raise ValueError('Choose tool-table lengths or touch off the installed cutter')
        if (not isinstance(self.enabled_axes,(list,tuple)) or len(self.enabled_axes)!=3 or
                any(type(v) is not bool for v in self.enabled_axes) or not any(self.enabled_axes)):
            raise ValueError('Enable at least one XYZ motor; axis selections must be true or false')
        if self.active_fixture not in FIXTURES: raise ValueError('Choose a fixture from G54 to G59')
        if not isinstance(self.work_offsets,dict) or set(self.work_offsets)!=set(FIXTURES):
            raise ValueError('Work offset table must contain exactly G54 to G59')
        for fixture in FIXTURES: self.get_work_offset(fixture)
        # Preserve the legacy field for existing integrations that assign G54.
        self.work_offsets['G54']=self.work_offset
        for name in ('tool_lengths','spindle_setup','fault_input_setup','probe_setup','hardware'):
            if not isinstance(getattr(self,name),dict): raise ValueError(f'{name} must be a settings object')
        if isinstance(self.device_serial,bool) or not isinstance(self.device_serial,int) or not 0<=self.device_serial<=4294967295:
            raise ValueError('Invalid controller serial number')
        for tool,length in self.tool_lengths.items():
            if str(tool)!=str(int(tool)) or not 1<=int(tool)<=32 or isinstance(length,bool) or not isinstance(length,(float,int)) or not math.isfinite(length) or abs(length)>1000:
                raise ValueError('Tool table requires tools 1–32 and finite Z lengths within ±1000 mm')
        for name in ('steps_per_mm', 'max_feed', 'acceleration', 'minimum', 'maximum', 'work_offset'):
            vals = getattr(self, name)
            if not isinstance(vals,(list,tuple)) or len(vals) != 3 or any(isinstance(v,bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in vals):
                raise ValueError(f'{name}: enter three finite values')
        for i in range(3):
            if not 1 <= self.steps_per_mm[i] <= 100000: raise ValueError('Steps/mm must be 1–100000')
            if not 1 <= self.max_feed[i] <= 100000: raise ValueError('Maximum feed must be 1–100000 mm/min')
            if not 0 < self.acceleration[i] <= 10000: raise ValueError('Acceleration must be 0–10000 mm/s²')
            if self.minimum[i] >= self.maximum[i]: raise ValueError('Minimum travel must be less than maximum')
            if any(not -2147483647<=v*self.steps_per_mm[i]<=2147483647 for v in (self.minimum[i],self.maximum[i])):
                raise ValueError('Machine travel exceeds the signed 32-bit pulse counter range')
            if self.max_feed[i] / 60 * self.steps_per_mm[i] > 125000:
                raise ValueError('Requested pulse rate exceeds the conservative 125 kHz limit')

    def save(self):
        self.validate()
        target = data_directory() / 'machine.json'
        temp = target.with_suffix('.tmp')
        temp.write_text(json.dumps(asdict(self), indent=2, allow_nan=False), encoding='utf-8')
        os.replace(temp, target)

    @classmethod
    def load(cls):
        p = data_directory() / 'machine.json'
        if not p.exists(): return cls()
        c = cls(**json.loads(p.read_text(encoding='utf-8')))
        c.validate()
        return c

    def apply_preset(self, path: Path):
        """Load local settings only; commissioning and reference stay separate."""
        preset = json.loads(path.read_text(encoding='utf-8'))
        serial = int(preset['device_serial'])
        if self.device_serial and self.device_serial != serial:
            raise ValueError('This preset belongs to a different controller serial')
        for key in ('steps_per_mm', 'max_feed', 'acceleration', 'minimum', 'maximum'):
            setattr(self, key, list(preset['machine'][key]))
        self.device_serial = serial
        self.setup_source = str(preset['name'])
        self.spindle_setup = dict(preset['spindle'])
        self.fault_input_setup = dict(preset.get('fault_inputs', {}))
        self.hardware = {}
        self.validate()

@dataclass
class Coordinates:
    machine: list[float] = field(default_factory=lambda: [0., 0., 0.])
    offset: list[float] = field(default_factory=lambda: [0., 0., 0.])
    reference: list[float] = field(default_factory=lambda: [0., 0., 0.])
    referenced: bool = False
    homed_axes: list[bool] = field(default_factory=lambda: [False, False, False])

    @property
    def work(self): return [m-o for m,o in zip(self.machine, self.offset)]
    def zero_work(self, axis): self.offset[axis] = self.machine[axis]

