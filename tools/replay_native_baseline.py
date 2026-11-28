"""Run the frozen native bridge test suite against only the rebuilt mock DLLs.

Python here is test tooling. The deployed native app never imports this code.
"""
from pathlib import Path
import sys,types,unittest,json
root=Path(__file__).resolve().parents[1]
pkg=types.ModuleType('contourcnc');pkg.__path__=[str(root/'docs/baseline/python-source')]
sys.modules['contourcnc']=pkg
import contourcnc.model as model
model.resources=lambda:root
model.data_directory=lambda:root/'build/baseline-replay-data'
module=types.ModuleType('frozen_native_tests')
module.__file__=str(root/'tests/frozen_native_tests.py')
text=(root/'tests/baseline/test_pokeys_native.py').read_text(encoding='utf-8')
exec(compile(text,module.__file__,'exec'),module.__dict__)
suite=unittest.defaultTestLoader.loadTestsFromModule(module)
result=unittest.TextTestRunner(verbosity=1).run(suite)
report={'tests':result.testsRun,'failures':len(result.failures),'errors':len(result.errors),'skipped':len(result.skipped),'hardware_contact':False,'scope':'Frozen Python harness, rebuilt native bridge + mock DLLs only'}
(root/'docs/verification/native-baseline-replay.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report))
raise SystemExit(not result.wasSuccessful())
