"""Development-only build of the isolated GNU11 grblHAL worker.

The deployed C++ application does not invoke Python. Vendor files remain pinned;
the exact-match metadata patch is applied only to a private build copy.
"""
from pathlib import Path
import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--gcc', required=True)
parser.add_argument('--output', default=str(ROOT / 'bin/contour-engine.exe'))
parser.add_argument('--build-dir', default=str(ROOT / 'build/engine-source'))
parser.add_argument('--extra-define', action='append', default=[])
args = parser.parse_args()

upstream = ROOT / 'third_party/grblhal'
build_dir = Path(args.build_dir).resolve()
if not build_dir.is_relative_to(ROOT):
    raise RuntimeError('Engine scratch build must remain in the native workspace')
core = build_dir / 'grbl'
shutil.copytree(upstream, core, dirs_exist_ok=True,
                ignore=shutil.ignore_patterns('.git', '__pycache__'))
for filename, old, new in [
    ('stepper.h', 'typedef struct st_block {',
     'typedef struct st_block {\n    uint32_t source_line; // ContourCNC execution metadata'),
    ('stepper.c', 'st_prep_block->direction = pl_block->direction;',
     'st_prep_block->direction = pl_block->direction;\n                st_prep_block->source_line = (uint32_t)pl_block->line_number;')]:
    target = core / filename
    text = target.read_text()
    if text.count(old) != 1:
        raise RuntimeError('Pinned grblHAL line-tracking patch no longer matches ' + filename)
    target.write_text(text.replace(old, new))

output = Path(args.output).resolve()
if not output.is_relative_to(ROOT):
    raise RuntimeError('Engine output must remain in the native workspace')
output.parent.mkdir(parents=True, exist_ok=True)
sources = re.findall(r'\$\{CMAKE_CURRENT_LIST_DIR\}/([^\s)]+\.c)',
                     (core / 'CMakeLists.txt').read_text())
if not sources or any(not (core / source).is_file() for source in sources):
    raise RuntimeError('Pinned grblHAL build source list is invalid')
cmd = [str(Path(args.gcc).resolve()), '-std=gnu11', '-O2', '-fno-strict-aliasing',
       '-DF_CPU=16000000', '-DN_AXIS=3', '-DN_TOOLS=32', '-DPLANNER_ADD_MOTION_MODE=1',
       *['-D' + value for value in args.extra_define],
       '-I' + str(core.parent), str(ROOT / 'native/engine.c'),
       *[str(core / source) for source in sources], '-Wl,--wrap=delay_sec', '-lm', '-o', str(output)]
process = subprocess.run(cmd, capture_output=True, text=True,
                         creationflags=0x08000000 if os.name == 'nt' else 0)
if process.stdout:
    print(process.stdout)
if process.stderr:
    print(process.stderr)
process.check_returncode()
manifest = {'version': 1, 'command': cmd,
            'engine_sha256': hashlib.sha256(output.read_bytes()).hexdigest(),
            'host_adapter_sha256': hashlib.sha256((ROOT / 'native/engine.c').read_bytes()).hexdigest(),
            'gcc_sha256': hashlib.sha256(Path(args.gcc).read_bytes()).hexdigest(),
            'sources': {name: hashlib.sha256((core / name).read_bytes()).hexdigest()
                        for name in sources}}
output.with_suffix('.build.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
print(output)
