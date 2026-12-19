python3 -I -B - <<'PY'
from pathlib import Path
from hashlib import sha256
import subprocess
import yaml

home = Path.home()
root = home / 'robotbase_ws_renya'
trial = home / 'roboteq-diagnostic-trial.EZSWdo'
release = home / 'Downloads/care_patrol_camera3_release.lunmq69z'
for repo in (root, home / 'care-patrol-thesis-desktop'):
    if (repo / '.git').exists():
        print(repo.name, subprocess.check_output(['git', '--no-optional-locks', '-C', str(repo),
                                                'rev-parse', 'HEAD'], text=True).strip())


def inspect(label, path):
    if not path.is_file():
        print(label, 'missing')
        return
    data = path.read_bytes()
    print(label, sha256(data).hexdigest())
    if path.name in ('roboteq.yaml', 'roboteq-trial.yaml'):
        p = yaml.safe_load(data).get('roboteq_ros2_driver', {}).get('ros__parameters', {})
        print('wheel, queries:', p.get('wheel_circumference'), p.get('drive_diagnostics_active_queries'))


for name in ('robot.env', 'bash/bash_alias2.sh', 'bash/activate_koko_env.sh',
             'bash/startup_bash/nav2_bringup_real.sh', 'params/real/roboteq.yaml', 'params/real/nav2.yaml',
             'other_programs/sirius_launcher/alias_parser.py', 'other_programs/sirius_launcher/robot_config.py',
             'other_programs/sirius_launcher/sirius_launcher.py', 'src/robotbase_bringup/launch/nav2.launch.py',
             'src/robotbase_bringup/launch/roboteq.launch.py'):
    inspect(name, root / name)
for ws in (root, trial / 'ws'):
    for filename in ('driver_dev.cpp', 'drive_diagnostics.inc', 'roboteq_ros2_driver.hpp'):
        matches = list((ws / 'src').rglob(filename))
        if not matches:
            print(ws.name, filename, 'missing')
        for path in matches:
            inspect(str(path.relative_to(home)), path)
    for path in (ws / 'install').glob('**/lib/roboteq_ros2_driver/roboteq_ros2_driver'):
        inspect(str(path.relative_to(home)), path)
inspect('trial config', trial / 'roboteq-trial.yaml')
inspect('manifest', release / 'release.json')
for name in ('thesis_follower', 'thesis_protocol', 'person_stop_guard', 'real_drive_evidence'):
    inspect(name, release / f'install/care_patrol/lib/python3.12/site-packages/care_patrol/{name}.py')
inspect('camera', release / 'repo/tools/camera_terminal.py')
PY
