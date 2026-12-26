"""Use Renya Launcher2 directly, substituting only the passive driver in this process."""
import fcntl
import json
import os
import shlex
import subprocess
import sys
import time

import psutil
import yaml

from care_profile import BASE, EXTRA
import care_profile_c
from care_profile_c import check_inputs, digest, require
from site_runtime import (ROOT, OVERLAY, STATE, BIN, BASE_NODES, actual_driver, graph_snapshot,
                          local_check, params, verify_env, verify_install)


def inputs(root, overlay):
    lock = json.loads(care_profile_c.LOCK.read_text())
    driver, nav, details = check_inputs(root, lock)
    require(details['source'] == 'nuc' and details['calibration_verified'] is False, '未照合の機体設定')
    verify_install(root, overlay, lock)
    return driver, nav


def driver_file(root, overlay, folder):
    driver, _ = inputs(root, overlay)
    driver['roboteq_ros2_driver']['ros__parameters']['drive_diagnostics_active_queries'] = False
    folder.mkdir(mode=0o700)
    path = folder/'roboteq.yaml'
    path.write_text(yaml.safe_dump(driver, sort_keys=False))
    return path


def passive_command(command, overlay, path):
    prefix, sep, args = command.partition('ros2 launch robotbase_bringup roboteq.launch.py')
    require(sep and 'params_file:=' not in args, '通常Roboteqの起動引数が変更されています')
    q = lambda p: shlex.quote(str(p))
    return (prefix + f'source {q(overlay/"local_setup.bash")} && '
            f'test "$(ros2 pkg prefix robotbase_bringup)" = {q(ROOT/"install/robotbase_bringup")} && '
            f'test "$(ros2 pkg prefix roboteq_ros2_driver)" = {q(overlay/"roboteq_ros2_driver")} && '
            f'test "$(sha256sum < {q(overlay/BIN)})" = "{digest(overlay/BIN)}  -" && '
            f'test "$(sha256sum < {q(path)})" = "{digest(path)}  -" && '
            'test "$ROS_DOMAIN_ID" = 54 && test "$ROBOTBASE_TF_PREFIX" = robot && '
            f'flock -n -F {q(path.parent.parent/"driver.lock")} {sep}{args} params_file:={q(path)}')


def launch_process(filename):
    found = [p for p in psutil.process_iter(['cmdline']) if
             any(p.info['cmdline'][i:i+3] == ['launch','robotbase_bringup',filename]
                 for i in range(len(p.info['cmdline'] or [])))]
    require(len(found) == 1, filename+' 起動元を特定できません')
    proc = found[0]
    verify_env(proc.environ())
    return proc


def _mux_sample(endpoints, bad, previous_gid):
    """Only a single unnamed Jazzy endpoint may wait. Never waive another conflict."""
    issue = '起動競合 '+str(bad)
    if not endpoints:
        require(not bad, issue)
        return previous_gid, False
    require(len(endpoints) == 1, '起動競合 /cmd_vel: Publisher重複')
    ep = endpoints[0]
    identity = (ep.node_namespace, ep.node_name)
    unknown = identity == ('_NODE_NAMESPACE_UNKNOWN_', '_NODE_NAME_UNKNOWN_')
    if unknown:
        require(bad == ['publisher:/cmd_vel'], issue)
    else:
        require(not bad and identity == ('/', 'twist_mux'), issue)
    # Jazzy rmw_gid_t has 16 bytes. Never infer continuity from a missing or zero GID.
    gid = bytes(getattr(ep, 'endpoint_gid', ()) or ())
    require(len(gid) == 16 and any(gid), '/cmd_vel: Endpoint GID未確認')
    require(previous_gid is None or previous_gid == gid, '起動競合 /cmd_vel: Endpoint GID変更')
    return gid, not unknown


# Nav only: 3 s discovery + 3 s service discovery + 15 s reply + startup/check overhead.
NAV_REPLY_TIMEOUT = 15
NAV_PREFLIGHT_TIMEOUT = 30


def _check_base(nodes, scans):
    require(all('/'+name in nodes for name in BASE_NODES), '実機基本の接続不足')
    require(len(scans)==2 and time.monotonic()-min(scans.values()) < 2, 'LiDAR未確認')
    return actual_driver(launch_process('roboteq.launch.py'), OVERLAY)


def preflight(nav):
    import rclpy
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from ament_index_python.packages import get_package_prefix
    verify_env(os.environ)
    require(os.environ.get('ROBOTBASE_PARAMS_DIR') == str(ROOT/'params') and
            get_package_prefix('robotbase_bringup') == str(ROOT/'install/robotbase_bringup'),
            '通常設定・bringup の参照先不一致')
    driver, _ = inputs(ROOT, OVERLAY)
    if not nav:
        local_check()
    rclpy.init(args=[])
    node = rclpy.create_node('care_connection_check', start_parameter_services=False)
    try:
        scans = {}
        for topic in ('/scan3','/hokuyo_scan'):
            node.create_subscription(LaserScan, topic, lambda m,t=topic:
                scans.update({t:time.monotonic()}) if len(m.ranges) else None, qos_profile_sensor_data)
        mux_gid, identified = None, False
        end = time.monotonic()+3
        while time.monotonic() < end:
            rclpy.spin_once(node,timeout_sec=.1)
            if not nav:
                nodes, bad = graph_snapshot(node, False, False)
                require(not bad, '起動競合 '+str(bad))
                continue
            endpoints = []
            nodes, bad = graph_snapshot(node, True, False, cmd_vel_info=endpoints)
            mux_gid, resolved = _mux_sample(endpoints, bad, mux_gid)
            if resolved and not identified:
                require(time.monotonic() <= end, '/cmd_vel: 識別時間超過')
            identified = resolved
        if nav:
            require(identified, '/cmd_vel: 期限内に単一の /twist_mux を確認できません')
            driver_pid = _check_base(nodes, scans)
            p = params(node, 'roboteq_ros2_driver',
                       ['drive_diagnostics_active_queries', 'wheel_circumference'],
                       response_timeout=NAV_REPLY_TIMEOUT)
            require(p['drive_diagnostics_active_queries'] is False and p['wheel_circumference'] ==
                    driver['roboteq_ros2_driver']['ros__parameters']['wheel_circumference'], '実効設定不一致')
            # The original graph and scan timestamps may be stale after the service call.
            endpoints = []
            nodes, bad = graph_snapshot(node, True, False, cmd_vel_info=endpoints)
            _, resolved = _mux_sample(endpoints, bad, mux_gid)
            require(resolved, '/cmd_vel: パラメータ取得後に /twist_mux 未確認')
            require(_check_base(nodes, scans) == driver_pid, 'Roboteqのプロセス変更')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def adapt(base, path):
    from PySide6.QtWidgets import QMessageBox

    class Connected(base):
        def load_aliases(self):
            super().load_aliases()
            require(set(BASE+EXTRA) <= self.button_map.keys(), '通常の起動項目が不足しています')
            self.runtime_info_label.setText('受動診断・通常Nav2　独立駆動遮断下専用　校正未確定／走行不可')
            self.save_sim_domain_btn.setEnabled(False)
            self.reload_btn.setEnabled(False)

        def add_preset_button(self, name, items):
            if tuple(items) == BASE:
                super().add_preset_button(name, items)

        def add_button(self, layout, name, command, description, group_widget=None):
            if name == BASE[0]:
                command = passive_command(command, OVERLAY, path)
                description = '受動診断・実機基本から起動'
            super().add_button(layout, name, command, description, group_widget)
            button = self.button_map[name]
            if name in BASE or name == EXTRA[0]:
                button.launch_btn.clicked.disconnect(button.launch)
                if name == EXTRA[0]:
                    button.launch_btn.clicked.connect(lambda: self.start_nav(button))
                else:
                    button.launch_btn.clicked.connect(lambda: QMessageBox.information(
                        self, '実機基本', '実機基本プリセットから起動してください。'))
            elif name not in EXTRA:
                button.setEnabled(False)

        def confirm(self, nav):
            if QMessageBox.question(self, '通常Nav2・走行不可',
                '独立した物理駆動遮断と外部操作禁止を維持しますか？ 通常速度設定です。',
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return False
            try:
                result = subprocess.run(['bash','-ec',
                    'source /opt/ros/jazzy/setup.bash; source "$1/bash/activate_koko_env.sh"; '
                    'source "$1/install/setup.bash"; exec /usr/bin/python3 -B "$2" "$3"',
                    'inspect',str(ROOT),__file__,'--before-nav' if nav else '--before-base'],
                    capture_output=True, text=True, timeout=NAV_PREFLIGHT_TIMEOUT if nav else 20)
                require(result.returncode == 0, result.stderr[-500:] or '起動条件未確認')
                return True
            except Exception as exc:
                QMessageBox.warning(self, '起動保留', str(exc))
                return False

        def launch_preset(self, name, items):
            if any(b.process_manager.is_running() for b in self.buttons):
                QMessageBox.warning(self, '起動保留', '起動中の項目があります。二重起動は禁止です。')
                return
            if tuple(items) == BASE and self.confirm(False):
                super().launch_preset(name, items)

        def start_nav(self, button):
            if button.process_manager.is_running() or self.confirm(True):
                button.launch()

    return Connected


if __name__ == '__main__':
    if sys.argv[1:] in (['--before-base'],['--before-nav']):
        preflight(sys.argv[1] == '--before-nav')
        raise SystemExit(0)
    STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (STATE/'launcher.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        path = driver_file(ROOT, OVERLAY, STATE/str(time.time_ns()))
        if sys.argv[1:] == ['--check']:
            print('通常Nav2・受動診断用設定照合済み。未起動・走行不可', path)
            raise SystemExit(0)
        sys.path.insert(0, str(ROOT/'other_programs/sirius_launcher'))
        import sirius_launcher
        sirius_launcher.RobotLauncher = adapt(sirius_launcher.RobotLauncher, path)
        sirius_launcher.main()
