"""Stage the pinned Microsoft x64 ASan component locally, without changing VS."""
from pathlib import Path
import hashlib
import json
import urllib.request
import zipfile

root = Path(__file__).resolve().parents[1] / '.tools' / 'asan'
root.mkdir(parents=True, exist_ok=True)
sha = '9a76a6618ff718e8c93df40a7c760c9d06a27852f0405fc68282bc53c436673e'
url = ('https://download.visualstudio.microsoft.com/download/pr/'
       '91752dac-9947-4dc3-bee9-d1b7120f487e/' + sha +
       '/Microsoft.VC.14.44.17.14.ASAN.X64.base.vsix')
archive = root / 'Microsoft.VC.14.44.17.14.ASAN.X64.base.vsix'
if not archive.exists():
    urllib.request.urlretrieve(url, archive)
if hashlib.sha256(archive.read_bytes()).hexdigest() != sha:
    raise RuntimeError('Microsoft component SHA-256 mismatch')
with zipfile.ZipFile(archive) as z:
    for info in z.infolist():
        target = (root / info.filename).resolve()
        if not target.is_relative_to(root.resolve()):
            raise RuntimeError('Archive entry leaves ASan tool folder')
        z.extract(info, root)
(root / 'package.json').write_text(json.dumps({
    'id': 'Microsoft.VC.14.44.17.14.ASAN.X64.base',
    'version': '14.44.35222', 'url': url, 'sha256': sha,
    'source': 'installed Visual Studio public catalog.json',
    'system_installation_changed': False,
}, indent=2), encoding='utf-8')
for file in root.rglob('*asan*'):
    if file.suffix in ('.lib', '.dll'):
        print(file)
