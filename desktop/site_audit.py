"""Additional read-only observations in the external connection worker."""
import json
import math
import os
from pathlib import Path
import time

import yaml

import psutil
from site_runtime import (STATE, OVERLAY, DRIVER, NAV, NAV_NODES, query, actual_driver, check_limits, params, verify_env)


def current_session(choice):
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


def observe(report, choice):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from lifecycle_msgs.srv import GetState
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import OccupancyGrid
    from tf2_msgs.msg import TFMessage
    verify_env(os.environ)
    checks = report['checks']
    checks['passive_and_low_speed'] = check_limits(report['driver'],report['controller'],report['smoother'])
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
            now = node.get_clock().now().nanoseconds*1e-9
            site['samples'] = {k:dict(count=len(v),age=now-max(v)) for k,v in stamps.items()}
            for k in ['/scan3', *['->'.join(e) for e in edges]]:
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
    site['runtime'] = current_session(choice)
    checks['active_driver_and_map_files'] = bool(site['runtime'])
