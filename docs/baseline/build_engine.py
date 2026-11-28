from pathlib import Path
import re, subprocess, shutil

ROOT = Path(__file__).resolve().parents[1]
upstream = ROOT / 'vendor/grblHAL-Simulator/src/grbl'
core = ROOT / 'build/engine-source/grbl'
shutil.copytree(upstream,core,dirs_exist_ok=True,ignore=shutil.ignore_patterns('.git','__pycache__'))
# Metadata only: retain the source N word in the stepper's copied block.
# The upstream checkout and its planner/stepper algorithms are unchanged.
for filename,old,new in [
    ('stepper.h','typedef struct st_block {','typedef struct st_block {\n    uint32_t source_line; // ContourCNC execution metadata'),
    ('stepper.c','st_prep_block->direction = pl_block->direction;',
     'st_prep_block->direction = pl_block->direction;\n                st_prep_block->source_line = (uint32_t)pl_block->line_number;')]:
    target=core/filename; text=target.read_text()
    if text.count(old)!=1: raise RuntimeError('Pinned grblHAL line-tracking patch no longer matches '+filename)
    target.write_text(text.replace(old,new))
gcc = ROOT / 'tools/w64devkit/bin/gcc.exe'
out = ROOT / 'bin'
out.mkdir(exist_ok=True)
sources = re.findall(r'\$\{CMAKE_CURRENT_LIST_DIR\}/([^\s)]+\.c)', (core / 'CMakeLists.txt').read_text())
cmd = [str(gcc), '-std=gnu11', '-O2', '-fno-strict-aliasing', '-DF_CPU=16000000', '-DN_AXIS=3', '-DN_TOOLS=32', '-DPLANNER_ADD_MOTION_MODE=1',
       '-I' + str(core.parent), str(ROOT / 'native/engine.c'), *[str(core / s) for s in sources], '-lm', '-o', str(out / 'contour-engine.exe')]
p = subprocess.run(cmd, capture_output=True, text=True, creationflags=subprocess.CREATE_NO_WINDOW)
print(p.stdout, p.stderr)
p.check_returncode()
print(out / 'contour-engine.exe')
