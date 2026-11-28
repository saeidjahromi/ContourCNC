"""Raw worker regressions: intentionally bypass public source normalization.

No SDK, service, UI or physical controller is loaded by these tests.
"""
import json
import pathlib
import struct
import subprocess
import sys
import threading

engine = pathlib.Path(sys.argv[1]).resolve()
scratch = pathlib.Path(sys.argv[2]).resolve()
scratch.mkdir(parents=True, exist_ok=True)
flags = subprocess.CREATE_NO_WINDOW if sys.platform == 'win32' else 0
row = struct.Struct('<iiiIIf')
header = struct.Struct('<4sIIIiiiIIIfQ')
arguments = ['200', '200', '200', '1000', '1000', '500', '50', '50', '30', '0', '0', '0', '100']


def run(name, code, quota=None):
    source = scratch / (name + '.nc')
    source.write_text(code, encoding='ascii')
    if quota is None:
        output = scratch / (name + '.ctplan')
        result = subprocess.run([str(engine), str(source), str(output), *arguments],
                                capture_output=True, timeout=15, creationflags=flags)
        assert result.returncode == 0, result.stderr.decode(errors='replace')
        data = output.read_bytes()
        assert data[:8] == b'CTPLAN01'
        return list(row.iter_unpack(data[8:]))
    p = subprocess.Popen([str(engine), str(source), '-', *arguments], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, stderr=subprocess.PIPE, creationflags=flags)
    watchdog = threading.Timer(20, p.kill)
    watchdog.start()
    frames = []
    try:
        assert p.stdout.read(8) == b'CTSTRM02'
        for _ in range(30000):
            p.stdin.write(struct.pack('<4sIII', b'CMD2', quota, 0, 100))
            p.stdin.flush()
            reply = header.unpack(p.stdout.read(header.size))
            assert reply[0] == b'RSP2' and reply[2] <= quota
            frames.extend(row.iter_unpack(p.stdout.read(reply[2] * row.size)))
            if reply[3] & 2:
                assert not (reply[9] & 1), 'DONE reply left spindle commanded on'
                assert p.wait(timeout=3) == 0
                return frames
        raise AssertionError('Worker did not complete')
    finally:
        watchdog.cancel()
        if p.poll() is None:
            p.kill()
        p.wait(timeout=3)
        for pipe in (p.stdin, p.stdout, p.stderr):
            pipe.close()


results = []
for end in ('M2', 'M30'):
    for same_block in (False, True):
        code = ('N0G21G90G17G94\nN1M3S8000\nN2G1X1F600' +
                (end if same_block else '\nN3' + end) +
                '\nN4G1X2\nN5M3S15000\nN6G999\n')
        for quota in (None, 1, 64):
            name = f'{end}-same{int(same_block)}-quota{quota}'
            frames = run(name, code, quota)
            position = [sum(f[a] for f in frames) for a in range(3)]
            assert position == [200, 0, 0], (name, position)
            assert {f[3] for f in frames if any(f[:3])} == {2}, name
            assert any(f[4] & 1 for f in frames), 'Missing initial spindle ON'
            assert not frames[-1][4] & 1 and frames[-1][5] == 0, 'Missing terminal OFF'
            results.append({'case': name, 'frames': len(frames), 'end_counts': position, 'final_off': True})

for quota in (None, 1, 64):
    base = None
    for seconds in (0, .05, .25, 1, 10):
        name = f'dwell{seconds}-quota{quota}'
        frames = run(name, f'N0G21G90G17G94\nN1M3S8000\nN2G4P{seconds}\nN3M5\n', quota)
        on = sum(bool(f[4] & 1) for f in frames)
        if base is None:
            base = on
        assert on - base == round(seconds * 1000), (name, on, base)
        assert not any(any(f[:3]) for f in frames)
        results.append({'case': name, 'dwell_ms': on - base})

report = {'passed': len(results), 'hardware_accessed': False, 'cases': results}
(scratch / 'results.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps(report))
