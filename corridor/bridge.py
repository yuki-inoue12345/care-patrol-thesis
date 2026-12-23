"""Read-only ROS adapter for the same camera terminal. No action clients."""
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import time

from .policy import limit

# Each hash requires a new site review including latency, geometry and braking.
REVIEWED = frozenset()


def config(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() not in REVIEWED:
        raise ValueError('廊下用の測定・監査が未承認です')
    cfg = json.loads(raw)
    if not math.isfinite(limit(cfg)) or min(cfg[k] for k in ('latency_s','error_m','brake_m')) <= 0:
        raise ValueError('missing measurement')
    return cfg


def points(msg, tf):
    t, q = tf.translation, tf.rotation
    if (msg.header.frame_id != 'robot/hokuyo_link' or
            (t.x,t.y,t.z,q.x,q.y,q.z,q.w) != (.196,0.,.11,0.,0.,0.,1.)):
        raise ValueError('Hokuyo frame or transform changed')
    result = []
    for i, r in enumerate(msg.ranges):
        a = msg.angle_min+i*msg.angle_increment
        result.append((t.x+r*math.cos(a), r*math.sin(a), t.z)
                      if math.isfinite(r) and msg.range_min < r < msg.range_max else None)
    return result


def connect(node, root, cfg):
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException
    from .runtime import Runtime
    rt = Runtime(root, cfg)
    buf = Buffer()
    rt.listener = TransformListener(buf, node)
    scans = deque(maxlen=12)
    base = 'robot/base_footprint'

    def receive(msg):
        try:
            tf = buf.lookup_transform(base, msg.header.frame_id, Time()).transform
            age = (node.get_clock().now().nanoseconds-Time.from_msg(msg.header.stamp).nanoseconds)*1e-9
            if 0 <= age <= .5:
                scans.append((time.monotonic()-age, points(msg, tf)))
            else:
                scans.clear()
        except (TransformException, ValueError):
            scans.clear()

    def locate():
        try:
            pose = buf.lookup_transform('map', base, Time())
            t = pose.transform.translation
            return dict(x=t.x, y=t.y, ros_ns=Time.from_msg(pose.header.stamp).nanoseconds)
        except TransformException:
            return None

    rt.scan = lambda t: min(scans, key=lambda s: abs(s[0]-t), default=None)
    rt.locate = locate
    rt.subscription = node.create_subscription(LaserScan, '/hokuyo_scan', receive, qos_profile_sensor_data)
    return rt
