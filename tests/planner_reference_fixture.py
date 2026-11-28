"""Freeze pure normalization/preparation results from the copied 0.7.3 source.

Development only. AST-selects pure functions; does not import the old application,
open operator data, start the engine or perform any controller operation.
"""
from pathlib import Path
import ast
import json
import math
import random
import re

ROOT = Path(__file__).resolve().parents[1]
tree = ast.parse((ROOT / 'docs/baseline/python-source/planner.py').read_text(encoding='utf-8'))
selected = []
for node in tree.body:
    if isinstance(node, ast.Assign) and any(isinstance(target, ast.Name) and target.id in
                                           ('WORDS', 'SUPPORTED_G', 'SUPPORTED_M') for target in node.targets):
        selected.append(node)
    elif isinstance(node, (ast.ClassDef, ast.FunctionDef)) and node.name in ('PlanError', 'normalize', 'program_input'):
        selected.append(node)
namespace = {'re': re, 'math': math, 'FIXTURES': ('G54', 'G55', 'G56', 'G57', 'G58', 'G59')}
exec(compile(ast.Module(body=selected, type_ignores=[]), 'frozen-pure-planner-functions', 'exec'), namespace)
fixtures = []
sources = [
    '%\r\n(comment)\n\nN100g21 G90\nG1X1F300 ; rough (\nM5 ; )',
    'T2\nM6\nG43H2\nG1X1Y2Z-3F400\n',
    'G1\u00a0X1\tF300\u2028M5\u0085G21',
    'G18\nG0X10\nG2X0Z10I-10K0F300\n',
]
rng = random.Random(7303)
for n in range(50):
    source = '(frozen source {})\nG21G90\n'.format(n)
    for line in range(1, 10):
        source += 'N{} G1 X{:+.6f} Y{:+.6f} Z{:+.6f} F{} ; line {}\n'.format(
            100 * line, rng.uniform(-10, 10), rng.uniform(-10, 10), rng.uniform(-10, 10), rng.randrange(1, 2000), line)
    sources.append(source)
for source in sources:
    normalized, mapping = namespace['normalize'](source)
    prepared, _ = namespace['program_input'](source, [3., 4., -5.], tool_lengths={'2': 5.})
    fixtures.append({'source': source, 'normalized': normalized, 'mapping': mapping, 'prepared': prepared})
target = ROOT / 'tests/planner_reference_fixture.hpp'
target.write_text('// Generated from frozen pure 0.7.3 functions; do not generate from new code.\n'
                  '#pragma once\ninline constexpr const char* planner_reference_fixtures[] = {\n' +
                  ',\n'.join('R"reference(' + json.dumps(row, ensure_ascii=True, separators=(',', ':')) + ')reference"' for row in fixtures) + '\n};\n',
                  encoding='utf-8')
print('Wrote', len(fixtures), 'pure baseline reference fixtures to', target)
