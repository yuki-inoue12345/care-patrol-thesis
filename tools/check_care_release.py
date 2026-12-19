"""Compare a preserved release ZIP without extracting it or importing release code."""
import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = '3645d69f8051f1f0bc6b55aff6620e52868d949e4c72a4fb65dc44abf8b9813b'


def verify(archive):
    def checked(suffix, expected):
        matches = [n for n in archive.namelist() if n.endswith('/' + suffix)]
        if len(matches) != 1:
            raise ValueError(suffix)
        data = archive.read(matches[0])
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError('SHA-256 mismatch: ' + suffix)
        return data

    hashes = json.loads(checked('release.json', MANIFEST))['sha256']
    checked('install/care_patrol/lib/care_patrol/care_patrol_follower', hashes['follower_executable'])
    checked('initial_route.yaml', hashes['route'])
    for name in ('camera', 'thesis_protocol', 'person_stop_guard', 'real_drive_evidence', 'thesis_follower'):
        path = 'tools/camera_terminal.py' if name == 'camera' else f'src/care_patrol/care_patrol/{name}.py'
        old = checked('repo/' + path, hashes[name])
        if name != 'camera':
            checked(f'install/care_patrol/lib/python3.12/site-packages/care_patrol/{name}.py', hashes[name])
        current = (ROOT / path).read_bytes()
        if name == 'thesis_follower':
            gate = b'SUPERVISED_RELEASE_REVIEWED = True\n'
            if old.count(gate) != 1:
                raise ValueError('unexpected historical gate')
            old = old.replace(gate, b'SUPERVISED_RELEASE_REVIEWED = False\n')
        if current != old:
            raise ValueError('Git candidate differs: ' + path)
        print(path, 'gate closed only' if name == 'thesis_follower' else 'identical')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('zip', type=Path)
    with ZipFile(parser.parse_args().zip) as bundle:
        verify(bundle)
