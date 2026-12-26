"""Supervise only the non-driving Launcher2 session. No motion or action clients."""
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

import psutil
import yaml

from care_profile_c import LOCK, digest, require
from launcher2_c import additions, ITEMS, DRIVER, NAV
from launcher.check_autonomy import graph_conflicts, ACTIONS

ROOT = Path.home()/'robotbase_ws_renya'
OVERLAY = Path.home()/'roboteq-diagnostic-trial.EZSWdo/ws/install'
STATE = Path.home()/'.local/state/care_patrol_app/site'
BIN = 'roboteq_ros2_driver/lib/roboteq_ros2_driver/roboteq_ros2_driver'
RVIZ = 'koko_rviz_real'
BASE_NODES = ('roboteq_ros2_driver', 'twist_mux', 'witmotion', 'ekf_node', 'velodyne_driver_node')
NAV_NODES = ('controller_server', 'bt_navigator', 'amcl', 'map_server', 'planner_server', 'velocity_smoother',
             'smoother_server', 'behavior_server', 'waypoint_follower')
NAV_OUTPUTS = {'/cmd_vel_nav': {'/controller_server','/behavior_server'},
               '/cmd_vel_smoothed': {'/velocity_smoother'}}
STOP_TOPICS = ('/stop', '/cmd_vel_direct', '/cmd_vel_teleop', '/elevator_safety_stop', '/cmd_vel_stop','/cmd_vel_idle','/care_patrol/person/input','/care_patrol/person/status')


def verify_site(root, overlay, profile):
    lock = json.loads(LOCK.read_text())
    commands = additions(root, overlay, profile)
    report = json.loads((profile/'review.json').read_text())
    require(report['source'] == 'nuc' and report['calibration_verified'] is False, 'NUC非走行用設定が必要です')
    verify_install(root, overlay, lock)
    return commands


def verify_install(root, overlay, lock):
    for name in ('roboteq', 'nav2'):
        rel = f'robotbase_bringup/launch/{name}.launch.py'
        path = root/'install/robotbase_bringup/share'/rel
        require(digest(path) == lock['renya_files']['src/'+rel], f'インストール済み {name} 不一致')
    require(digest(overlay/BIN) == lock['nuc']['driver_binary'], '介護用Roboteq実行物不一致')
    require((overlay/'local_setup.bash').is_file(), '介護用overlayなし')


def map_list(root):
    # Same find/sort and locale as nav2_bringup_real.sh. Check the path again at exec.
    data = subprocess.check_output(['bash', '-o', 'pipefail', '-c',
        'find "$1" -type d -name .keepout -prune -o -name "*.yaml" -type f -print | sort',
        'maps', str(root/'maps_waypoints/maps')], text=True)
    return data.splitlines()


def map_identity(path):
    path = Path(path)
    meta = yaml.safe_load(path.read_text())
    return dict(map_hash=digest(path), image_hash=digest(path.parent/meta['image']))


def verify_env(env):
    require(env.get('ROS_DISTRO') == 'jazzy' and env.get('ROS_DOMAIN_ID') == '54'
            and env.get('ROBOTBASE_TF_PREFIX') == 'robot', 'Jazzy / Domain 54 / robot 必須')


# Called at the last ros2 launch, after all setup hooks. exec prevents the
# normal interactive bringup script from restarting after failure or shutdown.
GUARD = r'''
ros2() {
  if [[ "$1" != launch ]]; then command ros2 "$@"; return; fi
  [[ "$ROS_DISTRO" == jazzy && "$ROS_DOMAIN_ID" == 54 && "$ROBOTBASE_TF_PREFIX" == robot ]] || exit 81
  [[ "$(command ros2 pkg prefix robotbase_bringup)" == "$CARE_ROOT/install/robotbase_bringup" ]] || exit 82
  [[ "$ROBOTBASE_PARAMS_DIR" == "$CARE_PARAMS" ]] || exit 83
  if [[ -n "$CARE_FILE" ]]; then
    [[ "$(sha256sum < "$CARE_FILE")" == "$CARE_FILE_HASH  -" ]] || exit 86
  fi
  if [[ -n "$CARE_MAP" ]]; then
    [[ "$3" == nav2.launch.py && "$6" == "map:=$CARE_MAP" ]] || exit 84
  fi
  if [[ -n "$CARE_BINARY" ]]; then
    [[ "$3" == roboteq.launch.py && "$6" == "params_file:=$CARE_FILE" && "$(sha256sum < "$CARE_BINARY")" == "$CARE_HASH  -" ]] || exit 85
  fi
  printf 'domain=%s tf=%s params=%s args=' "$ROS_DOMAIN_ID" "$ROBOTBASE_TF_PREFIX" "$ROBOTBASE_PARAMS_DIR"
  printf '%q ' "$@"; echo
  exec ros2 "$@"
}
export -f ros2
'''


class Owned:
    def __init__(self, out):
        self.out = out
        self.children = {}

    def start(self, key, command, env, answers=None):
        require(key not in self.children, '重複起動: '+key)
        with (self.out/(key+'.log')).open('xb') as log:
            child = subprocess.Popen(['bash', '-c', GUARD + command], env=env,
                                     stdin=subprocess.PIPE if answers else subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.children[key] = child
        if answers:
            child.stdin.write(answers.encode())
            child.stdin.flush()

    def check(self):
        for key, child in self.children.items():
            require(child.poll() is None, f'{key} 終了 ({child.returncode})')

    def close(self):
        groups = list(reversed(list(self.children.values())))
        for sig, timeout in [(signal.SIGINT, 8), (signal.SIGTERM, 5)]:
            for child in groups:
                try:
                    os.killpg(child.pid, sig)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic()+timeout
            while groups and time.monotonic() < deadline:
                for child in groups.copy():
                    child.poll()
                    try:
                        os.killpg(child.pid, 0)
                    except ProcessLookupError:
                        groups.remove(child)
                if groups:
                    time.sleep(.1)
        require(not groups, '終了未確認。独立駆動遮断を維持: '+str([p.pid for p in groups]))


def conflict(nodes, pubs, base, nav):
    issues = graph_conflicts(nodes, pubs, {})
    for name in BASE_NODES + NAV_NODES:
        if nodes.count('/'+name) > int(nav if name in NAV_NODES else base):
            issues.append(name)
    if not base and any(pubs.get(t) for t in ('/cmd_vel','/odom','/roboteq/drive_diagnostics')):
        issues.append('外部駆動系')
    if not nav and any(pubs.get('/'+a+'/_action/status') for a in ACTIONS):
        issues.append('外部Nav2')
    for topic, allowed in NAV_OUTPUTS.items():
        sources = pubs.get(topic, [])
        if sources and (not nav or set(sources)-allowed or len(sources) != len(set(sources))):
            issues.append(topic)
    for topic in STOP_TOPICS:
        if pubs.get(topic):
            issues.append(topic)
    return issues


def graph_snapshot(node, base, nav, *, cmd_vel_info=None):
    nodes = [ns.rstrip('/')+'/'+n for n, ns in node.get_node_names_and_namespaces()]
    pubs = {}
    for topic in (*STOP_TOPICS, *NAV_OUTPUTS, '/cmd_vel', '/odom', '/roboteq/drive_diagnostics',
                  *['/'+a+'/_action/status' for a in ACTIONS]):
        endpoints = node.get_publishers_info_by_topic(topic)
        if topic == '/cmd_vel' and cmd_vel_info is not None:
            # Expose the very same endpoints used for conflict detection, without a second graph read.
            cmd_vel_info.extend(endpoints)
        pubs[topic] = [p.node_namespace.rstrip('/')+'/'+p.node_name for p in endpoints]
    return nodes, conflict(nodes, pubs, base, nav)


def local_check(owned=None):
    targets = {'roboteq_ros2_driver','twist_mux','waypoint_follow','care_patrol_follower',
               'robot_launcher.py','sirius_launcher.py','robotbase_keyop_v2',
               'imu.launch.py','velodyne.launch.py','urg_node2_ether.launch.py',
               'sensor_fusion.launch.py','twist_mux.launch.py','bt_navigator','controller_server','nav2.launch.py',
               'roboteq.launch.py','nav2_bringup_real.sh','navigation_slam.launch.py'}
    groups = {p.pid for p in owned.children.values()} if owned else set()
    for proc in psutil.process_iter(['cmdline']):
        if not any(os.path.basename(a) in targets for a in proc.info['cmdline'] or []):
            continue
        try:
            require(os.getpgid(proc.pid) in groups, f'外部プロセス競合 PID {proc.pid}')
        except ProcessLookupError:
            continue


def actual_driver(child, overlay):
    expected = (overlay/BIN).resolve()
    drivers = [p for p in psutil.Process(child.pid).children(recursive=True)
               if p.is_running() and p.status() != psutil.STATUS_ZOMBIE
               and os.path.basename(p.exe()) == 'roboteq_ros2_driver']
    require(len(drivers) == 1 and Path(drivers[0].exe()) == expected, '起動中のドライバ実行元不一致')
    pid = drivers[0].pid
    require(digest(Path(f'/proc/{pid}/exe')) == json.loads(LOCK.read_text())['nuc']['driver_binary'],
            '起動中のRoboteqハッシュ不一致')
    return pid


def check_limits(driver, ctrl, smooth):
    return (driver.get('drive_diagnostics_active_queries') is False
            and driver.get('wheel_circumference') == .594
            and [ctrl.get('FollowPath.'+k) for k in ('vx_min','vx_max','wz_max')] == [-.15,.15,.9]
            and smooth.get('max_velocity') == [.15,0.,.9]
            and smooth.get('min_velocity') == [-.15,0.,-.9])


def query(node, service, path, request, *, response_timeout=3):
    import rclpy
    client = node.create_client(service, path)
    try:
        require(client.wait_for_service(timeout_sec=3), path+' 未接続')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=response_timeout)
        require(future.done(), path+' 応答なし')
        return future.result()
    finally:
        node.destroy_client(client)


def params(node, name, keys, *, response_timeout=3):
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    response = query(node, GetParameters, '/'+name+'/get_parameters', GetParameters.Request(names=keys),
                     response_timeout=response_timeout)
    return dict(zip(keys, (parameter_value_to_python(v) for v in response.values), strict=True))


def notify(text):
    print('SITE '+text, flush=True)


def supervise(node, out, profile, owned):
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import Bool
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    verify_env(os.environ)
    commands = verify_site(ROOT, OVERLAY, profile)
    sys.path.insert(0, str(ROOT/'other_programs/sirius_launcher'))
    from alias_parser import parse_bash_aliases
    groups, _ = parse_bash_aliases(str(ROOT/'bash/bash_alias2.sh'))
    commands.update({k: cmd for group in groups.values() for k, cmd, _ in group if k in ITEMS[1:]})
    blocked, scans = [], {}
    for action in ACTIONS:
        node.create_subscription(GoalStatusArray, '/'+action+'/_action/status',
            lambda m: blocked.append('外部Goal') if any(s.status not in (4,5,6) for s in m.status_list) else None,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    for topic in ('/stop','/elevator_safety_stop'):
        node.create_subscription(Bool, topic, lambda m: blocked.append('停止要求') if m.data else None,
                                 qos_profile_sensor_data)
    for topic in ('/scan3','/hokuyo_scan'):
        node.create_subscription(LaserScan, topic, lambda m, t=topic: scans.update({t:time.monotonic()})
                                 if len(m.ranges) else None, qos_profile_sensor_data)
    base = nav = ready = False
    start = time.monotonic()
    deadline = start+45
    next_check = 0.
    driver_pid = None
    selected = None
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.05)
        if select.select([sys.stdin], [], [], 0)[0]:
            request = sys.stdin.readline()
            if not request or request.strip() == 'stop':
                return
            require(base and ready and not nav, 'Nav2起動条件不成立')
            selected = json.loads(request)
            require(selected in map_list(ROOT), '地図変更あり')
        now = time.monotonic()
        if now < next_check:
            continue
        next_check = now+.4
        owned.check()
        local_check(owned)
        nodes, issues = graph_snapshot(node, base, nav)
        bad = blocked + issues
        require(not bad, 'ROS競合 '+str(bad))
        if not base and now-start < 3:
            continue
        if not base or (selected and not nav):
            keys = [NAV] if base else [*ITEMS[1:], DRIVER]
            commands.update(verify_site(ROOT, OVERLAY, profile))
            for key in keys:
                env = dict(os.environ, CARE_ROOT=str(ROOT), CARE_PARAMS=str(ROOT/'params'),
                           CARE_MAP='', CARE_BINARY='', CARE_HASH='', CARE_FILE='', CARE_FILE_HASH='')
                if key in (NAV, DRIVER):
                    filename = 'params/real/nav2.yaml' if key == NAV else 'roboteq.yaml'
                    env.update(CARE_FILE=str(profile/filename),
                               CARE_FILE_HASH=json.loads((profile/'review.json').read_text())['sha256'][filename])
                answers = None
                if key == DRIVER:
                    env.update(CARE_BINARY=str(OVERLAY/BIN), CARE_HASH=json.loads(LOCK.read_text())['nuc']['driver_binary'])
                if key == NAV:
                    identity = map_identity(selected)
                    env.update(CARE_MAP=selected, CARE_PARAMS=str(profile/'params'))
                    answers = '\n'+str(map_list(ROOT).index(selected)+1)+'\n'
                owned.start(key, commands[key], env, answers)
            nav, base, ready = bool(selected), True, False
            deadline = now + (90 if nav else 45)
            continue
        expected = BASE_NODES + (NAV_NODES if nav else ())
        present = all('/'+n in nodes for n in expected)
        fresh = all(now-scans.get(t, -100.) < 2 for t in ('/scan3','/hokuyo_scan'))
        if not present or not fresh:
            require(not ready and now < deadline, '起動・センサー未確認 '+str((nodes,list(scans))))
            continue
        if not ready:
            driver = params(node, 'roboteq_ros2_driver', ['drive_diagnostics_active_queries','wheel_circumference'])
            require(driver.get('drive_diagnostics_active_queries') is False
                    and driver.get('wheel_circumference') == .594, 'Roboteq実効設定不一致')
            pid = actual_driver(owned.children[DRIVER], OVERLAY)
            require(driver_pid in (None,pid), 'Roboteq再起動')
            driver_pid = pid
            if nav:
                ctrl = params(node, 'controller_server', ['FollowPath.'+k for k in ('vx_min','vx_max','wz_max')])
                smooth = params(node, 'velocity_smoother', ['max_velocity','min_velocity'])
                if any(v is None for v in [*ctrl.values(), *smooth.values()]) and now < deadline:
                    continue
                require(check_limits(driver, ctrl, smooth), '低速設定不一致')
                require(params(node,'map_server',['yaml_filename']).get('yaml_filename') == selected, '地図不一致')
                require(map_identity(selected) == identity, '地図ファイル変更あり')
            evidence = dict(monitor=os.getpid(), files=identity if nav else None, domain=os.environ['ROS_DOMAIN_ID'], tf_prefix=os.environ['ROBOTBASE_TF_PREFIX'],
                            motion_authorized=False, driver=driver, driver_pid=driver_pid, exe=str(OVERLAY/BIN), map=selected,
                            controller=ctrl if nav else None, smoother=smooth if nav else None,
                            profile=str(profile), processes={k:p.pid for k,p in owned.children.items()})
            tmp = out/'runtime.new'
            tmp.write_text(json.dumps(evidence,indent=2))
            tmp.replace(out/'runtime.json')
            ready = True
            notify('NAV' if nav else 'BASE')
        require(psutil.pid_exists(driver_pid), 'Roboteqが再起動しました')
    raise RuntimeError('ROS監視終了')


def main():
    import rclpy
    STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (STATE/'session.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        require(sys.stdin.readline().strip() == 'isolated', '独立駆動遮断の確認なし')
        out = Path(sys.argv[1])
        owned = Owned(out)
        rclpy.init(args=[])
        node = rclpy.create_node('care_base_monitor', enable_rosout=False)
        try:
            supervise(node, out, out/'profile', owned)
        finally:
            owned.close()
            (out/'ended').touch()
            node.destroy_node()
            rclpy.try_shutdown()
            notify('CLOSED')


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        notify('ERROR '+str(exc))
        raise SystemExit(2)
