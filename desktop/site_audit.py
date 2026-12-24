"""Additional read-only observations in the external connection worker."""
import json
import math
import os
from pathlib import Path
import time

import yaml

import psutil
from site_runtime import (STATE, OVERLAY, DRIVER, NAV, NAV_NODES, query, actual_driver, params,
                          verify_env, graph_snapshot, ROOT)
from normal_launcher import inputs, launch_process


def current_session(choice):
    """Legacy isolated low-speed trial evidence only."""
    for path in sorted(STATE.glob('*/runtime.json'),reverse=True):
        if (path.parent/'ended').exists():
            continue
        record = json.loads(path.read_text())
        if not record['map'] or not psutil.pid_exists(record['monitor']):
            continue
        manager = psutil.Process(record['monitor'])
        children = {p.pid:p for p in manager.children()}
        jobs = record['processes']
        if NAV not in jobs or not set(jobs.values()) <= children.keys():
            continue
        if actual_driver(children[jobs[DRIVER]],OVERLAY) != record['driver_pid']:
            continue
        if (Path(record['map']).resolve() == Path(choice['map'])
                and all(record['files'][k] == choice[k] for k in ('map_hash','image_hash'))):
            return str(path)
    return None


def route_grid(choice, grid):
    from PIL import Image
    meta = yaml.safe_load(Path(choice['map']).read_text())
    pts = yaml.safe_load(Path(choice['plan']['waypoints']).read_text())['waypoints']
    with Image.open(choice['image']) as image:
        w, h = image.size
    x, y, a = meta['origin']
    r = meta['resolution']
    info = grid.info
    p, q = info.origin.position, info.origin.orientation
    match = (grid.header.frame_id == 'map' and (w,h) == (info.width,info.height)
             and len(grid.data) == w*h and math.isclose(info.resolution,r,rel_tol=1e-6)
             and math.hypot(p.x-x,p.y-y) < 1e-5
             and abs(math.remainder(2*math.atan2(q.z,q.w)-a,2*math.pi)) < 1e-5)
    bad = []
    if match:
        for pt in pts:
            dx, dy = pt['x']-x, pt['y']-y
            u = math.floor((math.cos(a)*dx+math.sin(a)*dy)/r)
            v = math.floor((-math.sin(a)*dx+math.cos(a)*dy)/r)
            if not (0 <= u < w and 0 <= v < h and grid.data[v*w+u] == 0):
                bad.append(pt['number'])
    return match, bad


def matches_normal(report, driver, nav):
    wheel = driver['roboteq_ros2_driver']['ros__parameters']['wheel_circumference']
    follow = nav['controller_server']['ros__parameters']['FollowPath']
    smoother = nav['velocity_smoother']['ros__parameters']
    return (report['driver'].get('drive_diagnostics_active_queries') is False
            and report['driver'].get('wheel_circumference') == wheel
            and all(report['controller'].get('FollowPath.'+k) == follow[k]
                    for k in ('vx_min','vx_max','wz_max'))
            and all(report['smoother'].get(k) == smoother[k] for k in ('max_velocity','min_velocity')))


def normal_evidence(report, choice):
    driver, nav = inputs(ROOT, OVERLAY)
    report['checks']['matches_renya_settings'] = matches_normal(report, driver, nav)
    pid = actual_driver(launch_process('roboteq.launch.py'), OVERLAY)
    proc = launch_process('nav2.launch.py')
    report['site'].update(driver_pid=pid, nav_pid=proc.pid, params=proc.environ().get('ROBOTBASE_PARAMS_DIR'))
    args = proc.cmdline()
    # Launcher2 owns the map choice. Reject an override and files edited since launch.
    return (report['site']['params'] == str(ROOT/'params')
            and not any('params_file:=' in a for a in args)
            and [a for a in args if a.startswith('map:=')] == ['map:='+choice['map']]
            and all(Path(choice[k]).stat().st_ctime < proc.create_time() for k in ('map','image')))


def observe(report, choice):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from lifecycle_msgs.srv import GetState
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import OccupancyGrid
    from tf2_msgs.msg import TFMessage
    verify_env(os.environ)
    checks = report['checks']
    report['site'] = site = dict(domain=os.environ['ROS_DOMAIN_ID'], prefix=os.environ['ROBOTBASE_TF_PREFIX'])
    stamps, grids = {}, []
    edges = [('map','robot/odom'), ('robot/odom','robot/base_footprint')]

    def record(key, header):
        stamps.setdefault(key, set()).add(header.stamp.sec+header.stamp.nanosec*1e-9)

    def tf(msg):
        for t in msg.transforms:
            if (t.header.frame_id,t.child_frame_id) in edges:
                record(t.header.frame_id+'->'+t.child_frame_id,t.header)

    def scan(msg):
        if len(msg.ranges) and msg.header.frame_id == 'robot/lidar_link':
            record('/scan3', msg.header)

    rclpy.init(args=[])
    try:
        node = rclpy.create_node('care_site_audit', enable_rosout=False, start_parameter_services=False)
        try:
            node.create_subscription(LaserScan,'/scan3',scan,qos_profile_sensor_data)
            node.create_subscription(LaserScan,'/hokuyo_scan',lambda m:
                record('/hokuyo_scan',m.header) if len(m.ranges) else None,qos_profile_sensor_data)
            node.create_subscription(TFMessage,'/tf',tf,qos_profile_sensor_data)
            node.create_subscription(OccupancyGrid,'/map',lambda m: grids.append(m),
                                     QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            for name in NAV_NODES:
                if name not in report['lifecycle']:
                    state = query(node, GetState, '/'+name+'/get_state', GetState.Request())
                    report['lifecycle'][name] = state.current_state.label
            checks['all_nav_active'] = all(report['lifecycle'][n] == 'active' for n in NAV_NODES)
            expected = dict(global_frame_id='map',odom_frame_id='robot/odom',
                            base_frame_id='robot/base_footprint',scan_topic='/scan3')
            site['amcl'] = params(node,'amcl',list(expected))
            checks['amcl_frames'] = site['amcl'] == expected
            end = time.monotonic()+5
            while time.monotonic() < end:
                rclpy.spin_once(node,timeout_sec=.1)
            _, site['conflicts'] = graph_snapshot(node, True, True)
            checks['no_site_conflicts'] = not site['conflicts']
            now = node.get_clock().now().nanoseconds*1e-9
            site['samples'] = {k:dict(count=len(v),age=now-max(v)) for k,v in stamps.items()}
            for k in ['/scan3','/hokuyo_scan', *['->'.join(e) for e in edges]]:
                rows = stamps.get(k,set())
                checks[k] = len(rows) >= 2 and -1.5 <= now-max(rows) <= 1.5
            match, bad = route_grid(choice, grids[-1]) if grids else (False, [])
            site['nonfree_or_outside'] = bad
            checks['map_geometry'] = match and len(node.get_publishers_info_by_topic('/map')) == 1
            checks['waypoint_cells'] = checks['map_parameter_matches'] and checks['map_geometry'] and not bad
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
    checks['active_driver_and_map_files'] = normal_evidence(report, choice)


def live_audit_for_reviewed_parent(plan, expected_map, seconds):
    """Read-only ROS audit matching check_autonomy.live_audit for reviewed parent profiles.

    Legacy d70f22d delegates directly to unmodified launcher.check_autonomy.live_audit.
    NUC current profile d70f22d-nuc-20261224 executes the identical checks, ordering,
    timeouts, pre-subscription passive-driver verification, and ROS cleanup.
    """
    if os.environ.get('ROS_DOMAIN_ID') != '54' or os.environ.get('ROS_DISTRO') != 'jazzy':
        raise ValueError('explicit ROS Jazzy / domain 54 required')
    from care_patrol.thesis_follower import (
        REVIEWED_SUPERVISED_PARENTS,
        SUPERVISED_RELEASE_REVIEWED,
        reviewed_parent,
    )
    from launcher.check_autonomy import (
        ACTIONS,
        finite,
        graph_checks,
        live_audit,
        summarize_samples,
        wait_graph,
    )
    parent = reviewed_parent()
    if parent == 'd70f22d':
        return live_audit(plan, expected_map, seconds)
    if parent != 'd70f22d-nuc-20261224' or parent not in REVIEWED_SUPERVISED_PARENTS:
        raise ValueError('wrong parent version')
    from care_patrol.real_drive_evidence import parse_drive_status
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from diagnostic_msgs.msg import DiagnosticArray
    from action_msgs.msg import GoalStatusArray
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType
    from lifecycle_msgs.srv import GetState
    from std_msgs.msg import Bool
    from uuid import uuid4
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = rclpy.create_node('care_patrol_audit_'+uuid4().hex[:10], use_global_arguments=False,
                                 enable_rosout=False, start_parameter_services=False)
        rows = []
        statuses = {}
        active_seen = set()
        external_stop_seen = []
        malformed = []
        invalid_status = set()

        def drive(msg):
            s = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            matched = [v for v in msg.status if v.name == 'roboteq/drive']
            if len(matched) != 1:
                malformed.append('diagnostic status cardinality')
                return
            v = matched[0]
            rows.append((s, node.get_clock().now().nanoseconds,
                         parse_drive_status(v.level, ((p.key, p.value) for p in v.values))))

        def status(msg, action):
            if any(x.status not in (1, 2, 3, 4, 5, 6) for x in msg.status_list):
                invalid_status.add(action)
            active = [x.status for x in msg.status_list if x.status in (1, 2, 3)]
            statuses[action] = active
            if active:
                active_seen.add(action)

        node.create_subscription(Bool, '/elevator_safety_stop',
                                 lambda m: external_stop_seen.append(m.data), qos_profile_sensor_data)
        for a in ACTIONS:
            node.create_subscription(GoalStatusArray, f'/{a}/_action/status',
                                     lambda m, a=a: status(m, a),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        def spin_until(deadline):
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=min(.1, max(0, deadline - time.monotonic())))

        def call(srv, path, req):
            client = node.create_client(srv, path)
            try:
                if not client.wait_for_service(timeout_sec=2):
                    return None
                f = client.call_async(req)
                until = time.monotonic() + 3
                while not f.done() and time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.1)
                return f.result() if f.done() else None
            finally:
                node.destroy_client(client)

        def get_params(path, names):
            req = GetParameters.Request()
            req.names = names
            result = call(GetParameters, path + '/get_parameters', req)
            if result is None or len(result.values) != len(names):
                return {}
            out = {}
            for name, v in zip(names, result.values):
                key = {
                    ParameterType.PARAMETER_BOOL: 'bool_value',
                    ParameterType.PARAMETER_DOUBLE: 'double_value',
                    ParameterType.PARAMETER_DOUBLE_ARRAY: 'double_array_value',
                    ParameterType.PARAMETER_STRING: 'string_value',
                }.get(v.type)
                if key:
                    val = getattr(v, key)
                    out[name] = list(val) if key == 'double_array_value' else val
            return out

        def full(name, ns):
            return ns.rstrip('/') + '/' + name

        topics = ['/cmd_vel', '/odom', '/roboteq/drive_diagnostics', '/stop', '/cmd_vel_direct',
                  '/cmd_vel_teleop', '/care_patrol/person/input', '/care_patrol/person/status',
                  *[f'/{a}/_action/status' for a in ACTIONS]]

        def snapshot():
            return ([full(n, ns) for n, ns in node.get_node_names_and_namespaces()],
                    {t: [full(e.node_name, e.node_namespace) for e in node.get_publishers_info_by_topic(t)] for t in topics},
                    {t: [full(e.node_name, e.node_namespace) for e in node.get_subscriptions_info_by_topic(t)] for t in topics})

        spin_until(time.monotonic() + 3)
        first, graph_history = wait_graph(snapshot, spin_until)
        # Query the ROS parameter BEFORE subscribing: the unmodified driver
        # would otherwise send FF/FS/FM/A merely because of this observer.
        if first[0].count('/roboteq_ros2_driver') != 1 or first[1]['/roboteq/drive_diagnostics'] != ['/roboteq_ros2_driver']:
            raise ValueError('driver identity is ambiguous; no diagnostic subscription created')
        driver = get_params('/roboteq_ros2_driver', ['drive_diagnostics_active_queries', 'wheel_circumference'])
        if driver.get('drive_diagnostics_active_queries') is not False:
            raise ValueError('passive driver not confirmed; no diagnostic subscription created')
        node.create_subscription(DiagnosticArray, '/roboteq/drive_diagnostics', drive, qos_profile_sensor_data)
        map_params = get_params('/map_server', ['yaml_filename'])
        controller = get_params('/controller_server', ['FollowPath.vx_max', 'FollowPath.vx_min', 'FollowPath.wz_max'])
        smoother = get_params('/velocity_smoother', ['max_velocity', 'min_velocity'])
        lifecycle = {}
        for n in ('map_server', 'amcl', 'controller_server', 'planner_server', 'bt_navigator', 'velocity_smoother'):
            res = call(GetState, '/' + n + '/get_state', GetState.Request())
            lifecycle[n] = res.current_state.label if res is not None else 'unconfirmed'
        # New observation window; retain earlier active/external stop observations.
        rows.clear()
        spin_until(time.monotonic() + seconds)
        last = snapshot()
        checks = graph_checks(*last)
        checks['graph_first_sample'] = all(graph_checks(*first).values())
        checks['queries_disabled'] = driver.get('drive_diagnostics_active_queries') is False
        checks['wheel_circumference_known'] = finite(driver.get('wheel_circumference')) and driver['wheel_circumference'] > 0
        actual = map_params.get('yaml_filename')
        checks['map_parameter_matches'] = bool(actual and Path(actual).resolve() == expected_map.resolve() and expected_map.is_file())
        checks['lifecycle_active'] = all(v == 'active' for v in lifecycle.values())
        checks['both_action_status_observed_idle'] = (set(statuses) == set(ACTIONS) and not active_seen
                                                      and not invalid_status and not any(statuses.values()))
        checks['no_external_stop_observed'] = not any(external_stop_seen)
        diag = summarize_samples(rows, node.get_clock().now().nanoseconds)
        checks['fresh_stationary_diagnostics'] = diag['fresh_stationary'] and not malformed
        # Configured values are reported, NOT modified or interpreted as a measured speed bound.
        return dict(plan=plan, checks=checks, graph_discovery=graph_history, nodes=last[0], publishers=last[1],
                    subscribers=last[2], driver=driver, map=map_params, lifecycle=lifecycle, controller=controller,
                    smoother=smoother, diagnostics=diag, malformed=malformed, action_status=statuses,
                    active_goal_seen=sorted(active_seen), invalid_action_status_seen=sorted(invalid_status),
                    external_stop_samples=len(external_stop_seen), release_gate=SUPERVISED_RELEASE_REVIEWED,
                    motion_authorized=False, notes=['DDS discovery is not a safety interlock.',
                    'Missing action status is unconfirmed, not idle; map parameter is not loaded-map proof.',
                    'Physical stop, mux arbitration, camera, TF/scan stability and approved speed remain onsite checks.'])
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
