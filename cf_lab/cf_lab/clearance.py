"""The link between `./cf check` and `./cf arena`: only checked code flies."""

import hashlib
import json
import pathlib

SKIP = {'__pycache__', '.pytest_cache', 'build', 'install', 'log'}


def code_hash(lab):
    """Hash of the students' sources and the configuration the check depends on."""
    lab = pathlib.Path(lab)
    files = [
        p for p in sorted((lab / 'student_ws/src').rglob('*'))
        if p.is_file() and not SKIP & set(p.relative_to(lab).parts) and p.suffix != '.pyc'
    ]
    files += [p for p in sorted((lab / 'config').glob('*.yaml')) if p.name != 'arena.yaml']
    digest = hashlib.sha256()
    for path in files:
        digest.update(str(path.relative_to(lab)).encode() + b'\0')
        digest.update(path.read_bytes() + b'\0')
    return digest.hexdigest()[:12]


def store(lab, command, report):
    path = pathlib.Path(lab) / 'flights' / 'clearance.json'
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps({'hash': code_hash(lab), 'command': command, **report}, indent=2))


def problem(lab, command):
    """Why the current code must not fly in the arena, or None."""
    path = pathlib.Path(lab) / 'flights' / 'clearance.json'
    if not path.exists():
        return 'no `./cf check` result yet'
    clearance = json.loads(path.read_text())
    if not clearance['passed']:
        return 'the last `./cf check` failed'
    if clearance['hash'] != code_hash(lab):
        return 'the code or configuration changed since the last `./cf check`'
    if clearance['command'] != command:
        return f'`./cf check` tested {clearance["command"]}, not {command}'
    return None
