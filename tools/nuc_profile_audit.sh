python3 -I -B - <<'PY'
"""NUC local comparison. No setup sourcing, external filters or ROS calls."""
import hashlib
from pathlib import Path
import subprocess
import yaml

root = Path.home() / 'robotbase_ws_renya'


def git(*args):
    return subprocess.check_output(['git', '--no-optional-locks', '-C', str(root), *args])


def sha(data):
    return hashlib.sha256(data).hexdigest()


def changes(a, b, key=''):
    if isinstance(a, dict) and isinstance(b, dict):
        for name in sorted(a.keys() | b.keys()):
            path = f'{key}.{name}' if key else name
            if name not in a or name not in b:
                print('added' if name in b else 'removed', path)
            else:
                changes(a[name], b[name], path)
    elif type(a) != type(b) or a != b:
        print('changed', key)


print('HEAD', git('rev-parse', 'HEAD').decode().strip())
for name in ('roboteq', 'nav2'):
    rel = f'params/real/{name}.yaml'
    path = root / rel
    print(rel, 'symlink', path.is_symlink())
    print(git('ls-files', '-v', '--eol', '--', rel).decode().strip())
    print(git('check-attr', 'text', 'eol', 'filter', 'working-tree-encoding', '--', rel).decode().strip())
    for key in ('core.autocrlf', 'core.eol'):
        result = subprocess.run(['git', '--no-optional-locks', '-C', str(root), 'config', '--get', key],
                                stdout=subprocess.PIPE, text=True)
        print(key, result.stdout.strip() or 'unset')
    head = git('cat-file', 'blob', 'HEAD:' + rel)
    index = git('cat-file', 'blob', ':' + rel)
    raw = path.read_bytes()
    print('HEAD/index/worktree', sha(head), sha(index), sha(raw))
    print('worktree blob', hashlib.sha1(f'blob {len(raw)}\0'.encode()+raw).hexdigest())
    print('CRLF', raw.count(b'\r\n'), 'same after LF conversion', raw.replace(b'\r\n', b'\n') == head)
    before, after = yaml.safe_load(head), yaml.safe_load(raw)
    print('parsed YAML equal', before == after)
    changes(before, after)
    if name == 'nav2':
        c = after['controller_server']['ros__parameters']
        for check in c['goal_checker_plugins']:
            print(check, c.get(check, {}).get('plugin', c.get(check+'.plugin', 'UNDEFINED')))
        print('alpha5', after['amcl']['ros__parameters'].get('alpha5'))
    else:
        p = after['roboteq_ros2_driver']['ros__parameters']
        print('wheel/queries', p.get('wheel_circumference'), p.get('drive_diagnostics_active_queries'))
        trial = Path.home()/'roboteq-diagnostic-trial.EZSWdo/roboteq-trial.yaml'
        if trial.is_file():
            print('normal to trial (keys only)')
            changes(after, yaml.safe_load(trial.read_bytes()))
    installed = root / f'install/robotbase_bringup/share/robotbase_bringup/launch/{name}.launch.py'
    print('installed launch', sha(installed.read_bytes()) if installed.is_file() else 'missing')
PY
