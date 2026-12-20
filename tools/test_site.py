"""Offline only. Never resolve ros2 on the system path."""
import json
import os
from pathlib import Path
import shutil
import sys
from types import SimpleNamespace as NS

import pytest

from test_profile_c import layout, site, prepare, digest
import site_runtime as rt
import site_launcher as launcher
import site_audit
import install_site
import external_patrol as ui


@pytest.fixture
def installed(site, monkeypatch):
    import care_profile_c
    args, _, lock = site
    root, overlay, profile = args
    for key in ['nav2','roboteq']:
        rel = f'robotbase_bringup/launch/{key}.launch.py'
        dst = root/'install/robotbase_bringup/share'/rel
        dst.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(root/'src'/rel,dst)
    binary = overlay/rt.BIN
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b'not executable')
    lock['nuc']['driver_binary'] = digest(binary)
    care_profile_c.LOCK.write_text(json.dumps(lock))
    monkeypatch.setattr(rt, 'LOCK', care_profile_c.LOCK)
    (overlay/'local_setup.bash').write_text('export TEST_OVERLAY=1')
    (root/'install/setup.bash').write_text(':')
    prepare(*args)
    return args


def test_binary_and_installed_launch(installed):
    root, overlay, profile = installed
    assert set(rt.verify_site(*installed)) == {rt.DRIVER,rt.NAV}
    binary = overlay/rt.BIN
    binary.write_bytes(b'other')
    with pytest.raises(ValueError,match='実行物'):
        rt.verify_site(*installed)
    binary.write_bytes(b'not executable')
    (root/'install/robotbase_bringup/share/robotbase_bringup/launch/nav2.launch.py').write_text('other')
    with pytest.raises(ValueError,match='インストール'):
        rt.verify_site(*installed)


@pytest.mark.parametrize('case', ['driver','nav','overwrite','wrong_map','domain','tamper'])
def test_shell_boundary(case,installed,tmp_path):
    root, overlay, profile = installed
    cmds = rt.verify_site(*installed)
    maps = root/'maps_waypoints/maps'
    maps.mkdir(parents=True)
    for name in ['a.yaml','floor 2.yaml','.keepout/mask.yaml']:
        (maps/name).parent.mkdir(exist_ok=True)
        (maps/name).touch()
    paths = rt.map_list(root)
    assert len(paths) == 2
    stub = tmp_path/'ros2'
    stub.write_text("""#!/bin/bash
if [[ "$1" == pkg ]]; then
    if [[ "$3" == roboteq_ros2_driver && "$TEST_OVERLAY" == 1 ]]; then
        echo "$TEST_INSTALL/$3"
    else
        echo "$CARE_ROOT/install/$3"
    fi
else
    echo "$@" > "$HOME/call"
    exit 7
fi
""")
    stub.chmod(0o755)
    driver = case == 'driver'
    key = rt.DRIVER if driver else rt.NAV
    file = profile/('roboteq.yaml' if driver else 'params/real/nav2.yaml')
    env = dict(HOME=str(tmp_path),PATH=str(tmp_path)+':/usr/bin:/bin', ROS_DISTRO='jazzy',
               CARE_ROOT=str(root),TEST_INSTALL=str(overlay),CARE_BINARY=str(overlay/rt.BIN) if driver else '',
               CARE_HASH=digest(overlay/rt.BIN), CARE_PARAMS=str((root if driver else profile)/'params'),
               CARE_FILE=str(file), CARE_FILE_HASH=digest(file),
               CARE_MAP='' if driver else paths[int(case!='wrong_map')])
    if case in ('overwrite','domain','tamper'):
        (root/'install/setup.bash').write_text(dict(overwrite='export ROBOTBASE_PARAMS_DIR=/wrong',
            domain='export ROS_DOMAIN_ID=56',tamper='echo changed >> "$CARE_FILE"')[case])
    jobs = rt.Owned(tmp_path)
    try:
        jobs.start(key,cmds[key],env,None if driver else '\n2\n')
        status = jobs.children[key].wait(timeout=4)
        assert status == dict(overwrite=83,wrong_map=84,domain=81,tamper=86).get(case,7), (tmp_path/(key+'.log')).read_text()
        if case in ('nav','driver'):
            assert ('params_file:='+str(file) if driver else 'map:='+paths[1]) in (tmp_path/'call').read_text()
        else:
            assert not (tmp_path/'call').exists()
    finally:
        jobs.close()


def test_partial_start_cleanup(tmp_path):
    jobs = rt.Owned(tmp_path)
    try:
        jobs.start('first','exec /bin/sleep 30',{})
        with pytest.raises(ValueError):
            jobs.start('first','exit 1',{})
        jobs.start('second','exit 2',{})
        jobs.children['second'].wait(timeout=3)
        with pytest.raises(ValueError,match='second'):
            jobs.check()
    finally:
        jobs.close()
    assert jobs.children['first'].poll() is not None


def test_conflicts():
    nodes = ['/'+n for n in rt.BASE_NODES]
    assert not rt.conflict(nodes,{},True,False)
    assert rt.conflict(nodes,{},False,False)
    for name in ['/care_patrol_follower','/koko_waypoint_follower','/amcl','/roboteq_ros2_driver']:
        assert rt.conflict(nodes+[name],{},True,False)
    for topic in (*rt.STOP_TOPICS, *rt.NAV_OUTPUTS, '/cmd_vel', '/navigate_to_pose/_action/status'):
        assert rt.conflict(nodes,{topic:['/external']},True,True)


def test_speed():
    driver = dict(drive_diagnostics_active_queries=False,wheel_circumference=.594)
    limits = {'FollowPath.vx_max':.15,'FollowPath.vx_min':-.15,'FollowPath.wz_max':.9}
    smooth = dict(max_velocity=[.15,0.,.9],min_velocity=[-.15,0.,-.9])
    assert rt.check_limits(driver,limits,smooth)
    assert not rt.check_limits({},limits,smooth)
    assert not rt.check_limits(driver,{**limits,'FollowPath.vx_max':.9},smooth)
    assert not rt.check_limits(driver,limits,dict(smooth,min_velocity=[-.9,0.,-.9]))


def test_grid(tmp_path):
    mp, image, wp = (tmp_path/k for k in ['m.yaml','m.pgm','w.yaml'])
    image.write_bytes(b'P5\n2 1\n255\n\xff\x00')
    mp.write_text('image: m.pgm\norigin: [1., 2., 0.]\nresolution: 1.')
    wp.write_text('waypoints: [{number: 1, x: 1.5, y: 2.5, angle_radians: 0.}]')
    choice = ui.selection(mp,wp,False)
    grid = NS(header=NS(frame_id='map'),data=[0,100],info=NS(width=2,height=1,resolution=1.,
              origin=NS(position=NS(x=1,y=2),orientation=NS(z=0,w=1))))
    assert site_audit.route_grid(choice,grid) == (True,[])
    grid.data[0] = -1
    assert site_audit.route_grid(choice,grid) == (True,[1])
    grid.info.resolution = .5
    assert site_audit.route_grid(choice,grid) == (False,[])


def test_desktop(tmp_path):
    script = Path(launcher.__file__).with_name('site_start.sh')
    install_site.install(script,[tmp_path])
    assert len(list(tmp_path.glob('*.desktop'))) == 2
    p = tmp_path/'care-c-patrol.desktop'
    assert f'Exec=/bin/bash "{script}" patrol' in p.read_text()
    p.write_text('existing')
    with pytest.raises(ValueError):
        install_site.install(script,[tmp_path])
    assert p.read_text() == 'existing'


def test_launcher_interlocks(monkeypatch):
    pytest.importorskip('PySide6')
    from PySide6.QtWidgets import QApplication
    sys.path.insert(0,str(Path(os.environ['CARE_RENYA'])/'other_programs/sirius_launcher'))
    import sirius_launcher as original
    monkeypatch.setattr(original,'ProcessManager',lambda *a:NS(load_pid=lambda *_:None,is_running=lambda:False))
    app = QApplication.instance() or QApplication([])
    window = launcher.site_class(original.RobotLauncher)()
    try:
        assert window.care.isEnabled() and not window.nav.isEnabled()
        monkeypatch.setattr(window,'isolated',lambda:False)
        window.care.click()
        assert window.job is None
        window.update_site('base','test')
        assert window.nav.isEnabled() and not window.care.isEnabled()
        assert not window.reload_btn.isEnabled()
        window.update_site('nav','test')
        assert window.button_map[rt.RVIZ].isEnabled()
        assert not window.button_map['koko_nav2_real'].isEnabled()
        window.update_site('blocked','test')
        assert not window.care.isEnabled() and not window.nav.isEnabled()
        assert 'rclpy' not in sys.modules
    finally:
        window.close()


def test_session_identity(tmp_path,monkeypatch):
    monkeypatch.setattr(site_audit,'STATE',tmp_path)
    monkeypatch.setattr(site_audit.psutil,'pid_exists',lambda pid:True)
    monkeypatch.setattr(site_audit.psutil,'Process',lambda pid:NS(children=lambda:[NS(pid=3),NS(pid=4)]))
    monkeypatch.setattr(site_audit,'actual_driver',lambda *a:5)
    out = tmp_path/'001'
    out.mkdir()
    choice = dict(map=str(tmp_path/'m.yaml'),map_hash='a',image_hash='b')
    record = dict(map=choice['map'],monitor=2,processes={rt.DRIVER:3,rt.NAV:4},driver_pid=5,files=choice)
    (out/'runtime.json').write_text(json.dumps(record))
    assert site_audit.current_session(choice)
    assert not site_audit.current_session(dict(choice,image_hash='changed'))
    (out/'ended').touch()
    assert not site_audit.current_session(choice)


def test_audit_failure_saved_gate_closed(tmp_path,monkeypatch):
    choice = dict(map='m',plan=dict(waypoints='w',loop=False))
    (tmp_path/'selection.json').write_text(json.dumps(choice))
    monkeypatch.setattr(ui,'selection',lambda *a:choice)
    monkeypatch.setattr(ui,'live_audit',lambda *a:dict(release_gate=False,checks=dict(
        fresh_stationary_diagnostics=True,lifecycle_active=True,map_parameter_matches=True)))
    def fail(*args):
        raise ValueError('TF')
    monkeypatch.setattr(site_audit,'observe',fail)
    with pytest.raises(ValueError,match='承認ゲート'):
        ui.worker('audit',tmp_path)
    report = json.loads((tmp_path/'audit.json').read_text())
    assert not report['checks']['site_observation'] and report['site_error']=='TF'
    assert not ui.APPROVED


def test_qprocess_protocol(tmp_path,monkeypatch):
    pytest.importorskip('PySide6')
    from PySide6.QtWidgets import QApplication, QInputDialog
    from PySide6.QtTest import QTest
    import time
    sys.path.insert(0,str(Path(os.environ['CARE_RENYA'])/'other_programs/sirius_launcher'))
    import sirius_launcher as original
    monkeypatch.setattr(original,'ProcessManager',lambda *a:NS(load_pid=lambda *_:None,is_running=lambda:False))
    monkeypatch.setattr(launcher,'STATE',tmp_path)
    monkeypatch.setattr(launcher,'ROOT',tmp_path)
    monkeypatch.setattr(launcher,'prepare',lambda *_:None)
    monkeypatch.setattr(launcher,'verify_site',lambda *_:None)
    monkeypatch.setattr(launcher,'map_list',lambda *_:[str(tmp_path/'maps_waypoints/maps/floor.yaml')])
    monkeypatch.setattr(QInputDialog,'getItem',lambda *a:('floor.yaml',True))
    monkeypatch.setattr(launcher,'WORKER','''read -r a && [[ "$a" == isolated ]] || exit 1
echo SITE BASE
read -r m && [[ "$m" == *floor.yaml* ]] || exit 2
echo SITE NAV
read -r a && [[ "$a" == stop ]] || exit 3
echo SITE CLOSED''')
    app = QApplication.instance() or QApplication([])
    window = launcher.site_class(original.RobotLauncher)()
    monkeypatch.setattr(window,'isolated',lambda:True)

    def expect(phase):
        deadline = time.monotonic()+3
        while window.phase != phase and time.monotonic() < deadline:
            QTest.qWait(20)
        assert window.phase == phase, window.status.text()

    try:
        window.begin()
        expect('base')
        window.choose()
        expect('nav')
        window.stop_site()
        expect('idle')
        assert not window.failure and window.closed
    finally:
        window.close()


def test_normal_settings_are_read_only(installed, tmp_path):
    import normal_launcher as normal
    root, overlay, _ = installed
    original = (root/'params/real/nav2.yaml').read_bytes()
    path = normal.driver_file(root, overlay, tmp_path/'normal')
    driver, nav = normal.inputs(root, overlay)
    expected = driver['roboteq_ros2_driver']['ros__parameters']
    passive = ui.yaml.safe_load(path.read_text())['roboteq_ros2_driver']['ros__parameters']
    assert passive == dict(expected, drive_diagnostics_active_queries=False)
    assert list(path.parent.iterdir()) == [path]
    assert (root/'params/real/nav2.yaml').read_bytes() == original
    follow = nav['controller_server']['ros__parameters']['FollowPath']
    report = dict(driver=passive,controller={'FollowPath.'+k:v for k,v in follow.items()},
                  smoother=nav['velocity_smoother']['ros__parameters'])
    assert site_audit.matches_normal(report, driver, nav)
    report['controller']['FollowPath.vx_max'] = .15
    assert not site_audit.matches_normal(report, driver, nav)
    assert not ui.NORMAL_SPEED_REVIEWED and not ui.APPROVED


def test_original_launcher_commands(installed, tmp_path, monkeypatch):
    pytest.importorskip("PySide6")
    import normal_launcher as normal
    from PySide6.QtWidgets import QApplication
    root, overlay, _ = installed
    path = normal.driver_file(root,overlay,tmp_path/'normal')
    monkeypatch.setattr(normal,'OVERLAY',overlay)
    sys.path.insert(0,str(Path(os.environ['CARE_RENYA'])/'other_programs/sirius_launcher'))
    import sirius_launcher as original
    monkeypatch.setattr(original,'ProcessManager',lambda *a:NS(load_pid=lambda *_:None,is_running=lambda:False,
                        launch=lambda:pytest.fail('no real launch')))
    app = QApplication.instance() or QApplication([])
    window = normal.adapt(original.RobotLauncher,path)()
    try:
        aliases, _ = original.parse_bash_aliases(str(original.ALIAS_FILE))
        old = {k:c for group in aliases.values() for k,c,_ in group}
        for k in (*normal.BASE[1:], *normal.EXTRA):
            assert window.button_map[k].command == old[k]
        assert rt.NAV not in window.button_map
        assert not window.button_map['koko_waypoint_follow'].isEnabled()
        cmd = window.button_map[normal.BASE[0]].command
        assert str(path) in cmd and 'local_setup.bash' in cmd
        monkeypatch.setattr(window,'confirm',lambda nav:False)
        window.button_map['koko_nav2_real'].launch_btn.click()
        window.launch_preset('実機基本',list(normal.BASE))
        calls = []
        monkeypatch.setattr(window,'confirm',lambda nav:True)
        monkeypatch.setattr(original.RobotLauncher,'launch_preset',lambda self,name,items:calls.append(items))
        window.launch_preset('実機基本',list(normal.BASE))
        assert calls == [list(normal.BASE)]
    finally:
        window.close()


def test_normal_nav_evidence(tmp_path, monkeypatch):
    mp = tmp_path/'map.yaml'
    mp.touch()
    choice = dict(map=str(mp), image=str(mp))
    args = ['map:='+str(mp)]
    proc = NS(pid=2, environ=lambda:dict(ROBOTBASE_PARAMS_DIR=str(rt.ROOT/'params')),
              cmdline=lambda:args,create_time=lambda:mp.stat().st_ctime+1)
    monkeypatch.setattr(site_audit, 'launch_process',lambda _:proc)
    monkeypatch.setattr(site_audit, 'actual_driver',lambda *_:1)
    monkeypatch.setattr(site_audit, 'inputs',lambda *_:({},{}))
    monkeypatch.setattr(site_audit, 'matches_normal',lambda *_:True)
    report = dict(site={},checks={})
    assert site_audit.normal_evidence(report,choice)
    args.append('params_file:=other')
    assert not site_audit.normal_evidence(report,choice)
    args[:] = ['map:=other']
    assert not site_audit.normal_evidence(report,choice)


def test_passive_only_shell(installed,tmp_path,monkeypatch):
    import subprocess
    import normal_launcher as normal
    root,overlay,_ = installed
    monkeypatch.setattr(normal,'ROOT',root)
    sys.path.insert(0,str(Path(os.environ['CARE_RENYA'])/'other_programs/sirius_launcher'))
    from alias_parser import parse_bash_aliases
    aliases,_ = parse_bash_aliases(str(root/'bash/bash_alias2.sh'))
    cmd = next(c for group in aliases.values() for k,c,_ in group if k == normal.BASE[0])
    path = normal.driver_file(root,overlay,tmp_path/'normal')
    shell = normal.passive_command(cmd,overlay,path)
    stub = tmp_path/'ros2'
    stub.write_text("""#!/bin/bash
case "$1 $3" in
  'pkg robotbase_bringup') echo "$PWD/install/$3";;
  'pkg roboteq_ros2_driver') test "$TEST_OVERLAY" = 1 && echo "$TEST_INSTALL/$3";;
  'launch roboteq.launch.py') echo "$@" > "$HOME/call";;
  *) exit 2;;
esac
""")
    stub.chmod(0o755)
    env = dict(HOME=str(tmp_path),PATH=str(tmp_path)+':/usr/bin:/bin',TEST_INSTALL=str(overlay))
    subprocess.run(['bash','-c',shell],env=env,check=True,timeout=4)
    call = tmp_path/'call'
    assert 'params_file:='+str(path) in call.read_text()
    call.unlink()
    path.write_text('changed')
    assert subprocess.run(['bash','-c',shell],env=env,timeout=4).returncode != 0
    assert not call.exists()
