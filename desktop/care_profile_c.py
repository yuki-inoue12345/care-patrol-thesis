"""Build an offline Launcher2 add-on for review. Never install or run it."""
import argparse
import copy
import math
import hashlib
import json
from pathlib import Path
import re

import yaml

from care_profile import BASE, candidate, diff, read_aliases, require

LOCK = Path(__file__).resolve().parents[1] / 'integration/care-c.json'
DRIVER = 'koko_care_roboteq'
NAV = 'koko_care_nav2_real'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_goal_checkers(nav):
    require(isinstance(nav, dict), 'Nav2 YAML が不正です')
    section = nav.get('controller_server')
    require(isinstance(section, dict), 'controller_server 未設定')
    controller = section.get('ros__parameters')
    require(isinstance(controller, dict), 'controller_server の設定が不正です')
    names = controller.get('goal_checker_plugins')
    require(isinstance(names, list) and names
            and all(isinstance(name, str) and name for name in names)
            and len(set(names)) == len(names),
            'goal_checker_plugins が空または重複しています')
    for name in names:
        config = controller.get(name, {})
        require(isinstance(config, dict), f'{name} の形式が不正です')
        plugin = config.get('plugin', controller.get(name + '.plugin'))
        require(isinstance(plugin, str) and plugin.strip(), f'{name}.plugin が未定義です')


def semantic_hash(value):
    data = json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':'))
    return hashlib.sha256(data.encode()).hexdigest()


def check_nuc(driver, nav, spec):
    # Remove only the three reported site differences from a verification copy.
    # Keep the actual YAML values, including tolerances, for the profile.
    baseline = spec['base_semantic_sha256']
    require(semantic_hash(driver) == baseline['roboteq'], 'Roboteqの設定値が基準と異なります')
    params = driver['roboteq_ros2_driver']['ros__parameters']
    require(params['wheel_circumference'] == spec['wheel_circumference']
            and 'drive_diagnostics_active_queries' not in params, '未確認の通常ドライバ設定')
    normal = copy.deepcopy(nav)
    alpha = normal['amcl']['ros__parameters'].pop('alpha5', None)
    require(type(alpha) is float and alpha == spec['alpha5'], 'alpha5 不一致')
    ctrl = normal['controller_server']['ros__parameters']
    require(ctrl['goal_checker_plugins'] == spec['goal_checker_plugins'], 'Goal Checker一覧不一致')
    ctrl['goal_checker_plugins'] = ['goal_checker']
    extra = ctrl.pop('elevator_entry_goal_checker', None)
    require(isinstance(extra, dict) and extra.get('plugin') == spec['plugin'],
            'elevator_entry_goal_checker の型不一致')
    tolerances = {'xy_goal_tolerance', 'yaw_goal_tolerance'}
    require(set(extra) <= tolerances | {'plugin', 'stateful'}
            and type(extra.get('stateful', True)) is bool, '未確認のGoal Checker設定')
    for key in tolerances.intersection(extra):
        value = extra[key]
        require(type(value) is float and math.isfinite(value) and value >= 0, f'{key} が不正です')
    require(semantic_hash(normal) == baseline['nav2'], '実機固有の3項目以外に差分があります')
    return extra


def check_inputs(root, lock):
    spec = lock['nuc']
    # Parse the exact bytes we hashed. Never mix the two approved input sets.
    raw = {name: (root/name).read_bytes() for name in spec['files']}
    hashes = {name: hashlib.sha256(data).hexdigest() for name, data in raw.items()}
    driver = yaml.safe_load(raw['params/real/roboteq.yaml'])
    nav = yaml.safe_load(raw['params/real/nav2.yaml'])
    check_goal_checkers(nav)
    site = hashes == spec['files']
    expected = lock['renya_files'] | lock['before']
    if site:
        expected.update(spec['files'])
    for name, value in expected.items():
        actual = hashes[name] if name in hashes else digest(root/name)
        require(actual == value, f'未確認のRenyaファイル: {name}')
    require(digest(LOCK.parent / lock['patch']) == lock['patch_sha256'],
            'Roboteqパッチ不一致')
    details = dict(source='nuc' if site else 'upstream', inputs=hashes, calibration_verified=False)
    details['wheel_circumference'] = driver['roboteq_ros2_driver']['ros__parameters']['wheel_circumference']
    details['legacy_trial_wheel_circumference'] = spec['legacy_trial_wheel_circumference']
    if site:
        details['alpha5'] = nav['amcl']['ros__parameters']['alpha5']
        details['elevator_entry_goal_checker'] = check_nuc(driver, nav, spec)
    return driver, nav, details


def fragment(root, overlay, output, hashes):
    # Launcher2 reads single-quoted alias definitions, then expands koko_src/env.
    for path in (root, overlay, output):
        require(re.fullmatch(r'/[a-zA-Z0-9_./-]+', str(path)), '未対応のパス')
    aliases = read_aliases(root / 'bash/bash_alias2.sh')
    preset = ','.join((DRIVER, *BASE[1:]))

    def verify(name):
        return f'test "$(sha256sum < {output}/{name})" = "{hashes[name]}  -" && '

    driver = aliases[BASE[0]].replace(
        'koko_src && ', 'koko_src && ' + verify('roboteq.yaml')
        + f'source {overlay}/local_setup.bash && '
        + f'test "$(ros2 pkg prefix roboteq_ros2_driver)" = "{overlay}/roboteq_ros2_driver" && ', 1)
    driver += f' params_file:={output}/roboteq.yaml'
    # activate_koko_env.sh sets the normal params root. Override it only for
    # the child bash, after activation. Preserve map selection and map state.
    script = root / 'bash/startup_bash/nav2_bringup_real.sh'
    nav = ('koko_env && ' + verify('params/real/nav2.yaml')
           + f'ROBOTBASE_PARAMS_DIR={output}/params bash {script}')
    return (f'# PRESET: 実機基本（介護）\n# PRESET_ITEMS: {preset}\n'
            f'# GROUP: ココ介護\n# Roboteq（介護）\nalias {DRIVER}=\'{driver}\'\n'
            f'# Nav2（介護低速）\nalias {NAV}=\'{nav}\'\n')


def prepare(root, overlay, output):
    root, overlay, output = (p.resolve() for p in (root, overlay, output))
    require(not output.is_relative_to(root) and not output.is_relative_to(overlay),
            '出力先はRenyaとoverlayの外に指定してください')
    require(not overlay.is_relative_to(root), '通常環境と別のoverlayが必要です')
    lock = json.loads(LOCK.read_text())
    driver, nav, details = check_inputs(root, lock)
    passive, slow = candidate(driver, nav)
    report = dict(launch_enabled=False, motion_authorized=False,
                  renya=lock['renya'], overlay_verified=False, **details,
                  roboteq=diff(driver, passive), nav2=diff(nav, slow))
    files = {'roboteq.yaml': yaml.safe_dump(passive, sort_keys=False),
             'params/real/nav2.yaml': yaml.safe_dump(slow, sort_keys=False)}
    hashes = {name: hashlib.sha256(data.encode()).hexdigest() for name, data in files.items()}
    extra = fragment(root, overlay, output, hashes)
    require(check_inputs(root, lock)[2] == details, '生成中に設定が変更されました')
    output.mkdir(mode=0o700, exist_ok=False)
    (output / 'params/real').mkdir(parents=True)
    for name, data in files.items():
        (output / name).write_text(data)
    (output / 'care.aliases.preview').write_text(extra)
    report['sha256'] = {name: digest(output / name) for name in
                        ('roboteq.yaml', 'params/real/nav2.yaml', 'care.aliases.preview')}
    (output / 'review.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('root', 'overlay', 'output'):
        parser.add_argument('--' + key, type=Path, required=True)
    print(json.dumps(prepare(**vars(parser.parse_args())), indent=2))
