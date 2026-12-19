"""Offline integration with pinned Launcher2 parser and a stubbed ros2 command."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'desktop'))
from care_profile_c import BASE, DRIVER, NAV, LOCK, digest, prepare


@pytest.fixture
def layout(tmp_path):
    root = tmp_path / 'renya'
    lock = json.loads(LOCK.read_text())
    for name in lock['renya_files'] | lock['before']:
        target = root / name
        target.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(Path(os.environ['CARE_RENYA']) / name, target)
    return root, tmp_path / 'overlay', tmp_path / 'candidate'


def test_patch(layout):
    root, _, _ = layout
    lock = json.loads(LOCK.read_text())
    subprocess.run(['git', 'apply', str(LOCK.parent / lock['patch'])], cwd=root, check=True)
    assert all(digest(root / p) == h for p, h in lock['after'].items())


def test_limits(layout):
    root, overlay, output = layout
    r = prepare(*layout)
    assert not r['launch_enabled'] and not r['motion_authorized']
    assert len(r['roboteq']) == 1 and len(r['nav2']) == 4
    driver = yaml.safe_load((output / 'roboteq.yaml').read_text())['roboteq_ros2_driver']['ros__parameters']
    assert driver['drive_diagnostics_active_queries'] is False
    assert driver['wheel_circumference'] == .594
    nav = yaml.safe_load((output / 'params/real/nav2.yaml').read_text())
    c = nav['controller_server']['ros__parameters']['FollowPath']
    s = nav['velocity_smoother']['ros__parameters']
    assert (c['vx_min'], c['vx_max'], c['wz_max']) == (-.15, .15, .9)
    assert s['min_velocity'] == [-.15, 0, -.9] and s['max_velocity'] == [.15, 0, .9]
    with pytest.raises(FileExistsError):
        prepare(*layout)


@pytest.mark.parametrize('path', ['robot.env', 'bash/bash_alias2.sh', 'params/real/nav2.yaml',
                                  'params/real/roboteq.yaml', 'bash/startup_bash/nav2_bringup_real.sh'])
def test_drift(layout, path):
    root, _, output = layout
    (root / path).write_text('changed')
    with pytest.raises(ValueError):
        prepare(*layout)
    assert not output.exists()


def test_launcher(layout, tmp_path, monkeypatch):
    root, overlay, output = layout
    prepare(*layout)
    monkeypatch.syspath_prepend(str(root / 'other_programs/sirius_launcher'))
    from alias_parser import parse_bash_aliases
    orig = root / 'bash/bash_alias2.sh'
    old, presets = parse_bash_aliases(str(orig))
    preview = orig.with_name('preview.sh')
    preview.write_text(orig.read_text() + '\n' + (output / 'care.aliases.preview').read_text())
    groups, extended = parse_bash_aliases(str(preview))
    added = groups.pop('ココ介護')
    assert groups == old and extended[:-1] == presets
    assert tuple(extended[-1][1]) == (DRIVER, *BASE[1:])
    commands = {name: cmd for name, cmd, desc in added}
    assert set(commands) == {DRIVER, NAV}
    assert 'nav2_bringup_real.sh' in commands[NAV] and 'map:=' not in commands[NAV]
    assert 'pub_odom_tf:=false' in commands[DRIVER]
    # No host ROS paths, setup or executable. Only expose the stub and shell utilities.
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    for tool in ('bash', 'dirname', 'find', 'sort', 'basename', 'python3', 'sha256sum'):
        (bin_dir / tool).symlink_to(shutil.which(tool))
    (root / 'install').mkdir()
    (root / 'install/setup.bash').write_text(
        'ros2() {\n'
        '  if [[ $1 = pkg ]]; then echo "$PREFIX"; return; fi\n'
        '  echo "$ROS_DOMAIN_ID $ROBOTBASE_PARAMS_DIR $*" > "$HOME/result"\n'
        '  exit 0\n'
        '}\n')
    maps = root / 'maps_waypoints/maps'
    maps.mkdir(parents=True)
    (maps / 'alternate.yaml').touch()
    overlay.mkdir()
    (overlay / 'local_setup.bash').touch()
    result = tmp_path / 'result'

    def run(name, prefix='wrong'):
        return subprocess.run(['/bin/bash', '-c', commands[name] + ' && true'],
                              env=dict(HOME=str(tmp_path), PATH=str(bin_dir), PREFIX=str(prefix)),
                              input='\n1\n', text=True, capture_output=True, timeout=4)

    assert run(DRIVER).returncode != 0 and not result.exists()
    assert run(DRIVER, overlay / 'roboteq_ros2_driver').returncode == 0
    assert f'params_file:={output}/roboteq.yaml' in result.read_text()
    result.unlink()
    assert run(NAV).returncode == 0
    args = result.read_text()
    assert args.startswith(f'54 {output}/params launch robotbase_bringup nav2.launch.py')
    assert f'map:={maps}/alternate.yaml' in args
    assert 'tf_prefix:=robot odom_topic:=/odom/filtered' in args
    result.unlink()
    (output / 'params/real/nav2.yaml').write_text('changed')
    assert run(NAV).returncode != 0 and not result.exists()


def test_existing_audit_still_blocks_candidate(layout):
    from launcher.start_review import validate_report
    prepare(*layout)
    driver = yaml.safe_load((layout[2] / 'roboteq.yaml').read_text())
    report = dict(checks={'test': True}, release_gate=False,
                  driver=driver['roboteq_ros2_driver']['ros__parameters'])
    with pytest.raises(ValueError, match='gate is closed'):
        validate_report(report)
    with pytest.raises(ValueError, match='wheel calibration'):
        validate_report(dict(report, release_gate=True))


def test_separation(layout):
    root, overlay, output = layout
    with pytest.raises(ValueError):
        prepare(root, overlay, root / 'params/test')
    with pytest.raises(ValueError):
        prepare(root, root / 'install', output)
    with pytest.raises(ValueError):
        prepare(root, overlay, output.with_name("bad'path"))
    assert not output.exists()


def test_nuc_checker_missing(layout):
    from care_profile_c import check_goal_checkers
    root, _, out = layout
    path = root/'params/real/nav2.yaml'
    raw = yaml.safe_load(path.read_text())
    raw['amcl']['ros__parameters']['alpha5'] = 0.
    ctrl = raw['controller_server']['ros__parameters']
    ctrl['goal_checker_plugins'].append('elevator_entry_goal_checker')
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='elevator_entry_goal_checker.plugin'):
        prepare(*layout)
    assert not out.exists()
    ctrl['elevator_entry_goal_checker'] = dict(ctrl['goal_checker'])
    check_goal_checkers(raw)
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='未確認'):
        prepare(*layout)


def test_launcher_integration(layout):
    from launcher2_c import additions, extend, ITEMS, PRESET
    from types import SimpleNamespace
    prepare(*layout)
    commands = additions(*layout)
    assert 'nav2_bringup_real.sh' in commands[NAV]
    assert 'params_file:=' in commands[DRIVER]
    calls = []

    class Base:
        def load_aliases(self):
            self.button_map = dict.fromkeys(BASE)
            self.preset_layout = SimpleNamespace(count=lambda: 1, itemAt=lambda i: SimpleNamespace(widget=lambda: self))

        def add_group(self, title):
            return None, None

        def add_button(self, layout, name, command, label, group):
            self.button_map[name] = self

        def setEnabled(self, enabled):
            assert enabled is False

        def setToolTip(self, reason):
            assert reason

        def add_preset_button(self, name, items):
            assert name == PRESET and items == [DRIVER, *BASE[1:]]

        def launch_preset(self, name, items):
            calls.append(name)

    app = extend(Base, commands, 'review')()
    app.load_aliases()
    app.launch_preset(PRESET, ITEMS)
    app.launch_preset('実機基本', BASE)
    assert calls == ['実機基本']


@pytest.fixture
def site(layout, monkeypatch):
    """Reproduce the reported paths, never substitute test hashes in production."""
    import care_profile_c
    import launcher2_c
    root, _, out = layout
    real = root/'params/real'
    driver = real/'roboteq.yaml'
    nav = real/'nav2.yaml'
    driver.write_bytes(b'# test comment\n' + driver.read_bytes())
    data = yaml.safe_load(nav.read_bytes())
    data['amcl']['ros__parameters']['alpha5'] = 0.
    ctrl = data['controller_server']['ros__parameters']
    ctrl['goal_checker_plugins'].append('elevator_entry_goal_checker')
    ctrl['elevator_entry_goal_checker'] = dict(plugin='nav2_controller::SimpleGoalChecker',
                                              stateful=False, xy_goal_tolerance=.07, yaw_goal_tolerance=.12)
    nav.write_text(yaml.safe_dump(data))
    lock = json.loads(LOCK.read_text())
    for key in lock['nuc']['files']:
        lock['nuc']['files'][key] = digest(root/key)
    simulated = out.parent/'test-lock.json'
    shutil.copyfile(LOCK.parent/lock['patch'], simulated.parent/lock['patch'])
    simulated.write_text(json.dumps(lock))
    for module in (care_profile_c, launcher2_c):
        monkeypatch.setattr(module, 'LOCK', simulated)
    return layout, data, lock


def test_site_roundtrip(site):
    from launcher2_c import additions
    layout, original, lock = site
    root, _, out = layout
    report = prepare(*layout)
    assert report['source'] == 'nuc' and report['inputs'] == lock['nuc']['files']
    assert report['wheel_circumference'] == .594 and report['legacy_trial_wheel_circumference'] == .6283
    assert not any(report[k] for k in ('launch_enabled','motion_authorized','calibration_verified'))
    assert report['roboteq'] == {'roboteq_ros2_driver.ros__parameters.drive_diagnostics_active_queries':[None, False]}
    assert len(report['nav2']) == 4
    assert {k:digest(root/k) for k in report['inputs']} == report['inputs']
    new = yaml.safe_load((out/'params/real/nav2.yaml').read_text())
    assert original['amcl'] == new['amcl']
    ctrl = new['controller_server']['ros__parameters']
    for key in ('goal_checker', 'elevator_entry_goal_checker', 'goal_checker_plugins'):
        assert ctrl[key] == original['controller_server']['ros__parameters'][key]
    assert ctrl['FollowPath']['vx_max'] == .15
    assert 'nav2_bringup_real.sh' in additions(*layout)[NAV]
    report['motion_authorized'] = True
    (out/'review.json').write_text(json.dumps(report))
    with pytest.raises(ValueError):
        additions(*layout)


@pytest.mark.parametrize('name', ['nav2', 'roboteq'])
def test_site_mixed_pair_rejected(site, name):
    layout, _, _ = site
    rel = f'params/real/{name}.yaml'
    shutil.copyfile(Path(os.environ['CARE_RENYA'])/rel, layout[0]/rel)
    with pytest.raises(ValueError, match='未確認'):
        prepare(*layout)
    assert not layout[2].exists()


@pytest.mark.parametrize('case', ['alpha', 'plugin', 'extra', 'order', 'wheel', 'bool', 'tolerance'])
def test_semantic_guard_is_independent_of_raw_hash(site, case):
    from care_profile_c import check_nuc
    layout, nav, lock = site
    driver = yaml.safe_load((layout[0]/'params/real/roboteq.yaml').read_bytes())
    ctrl = nav['controller_server']['ros__parameters']
    checker = ctrl['elevator_entry_goal_checker']
    if case == 'alpha':
        nav['amcl']['ros__parameters']['alpha5'] = False
    elif case == 'plugin':
        checker['plugin'] = 'unknown'
    elif case == 'extra':
        ctrl['FollowPath']['vx_max'] = 1.
    elif case == 'order':
        ctrl['goal_checker_plugins'].reverse()
    elif case == 'wheel':
        driver['roboteq_ros2_driver']['ros__parameters']['wheel_circumference'] = .6283
    elif case == 'bool':
        checker['stateful'] = 0
    else:
        checker['xy_goal_tolerance'] = float('nan')
    with pytest.raises(ValueError):
        check_nuc(driver, nav, lock['nuc'])
