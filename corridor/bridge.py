"""Read-only ROS adapter for the same camera terminal. No action clients."""
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import time

from .policy import limit, stop_geometry

# Each hash requires a new site review including latency, geometry and braking.
REVIEWED = frozenset()


def config(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() not in REVIEWED:
        raise ValueError('廊下用の測定・監査が未承認です')
    cfg = json.loads(raw)
    geom = stop_geometry(cfg)
    if (not math.isfinite(geom['camera_request_m'])
            or min(cfg[k] for k in ('latency_s', 'error_m', 'brake_m', 'speed_m_s', 'target_m')) <= 0):
        raise ValueError('missing measurement')
    return cfg


def apply_gui_stop_distance(cfg, selection_dict=None):
    """Propagate GUI stop_target_m into an already SHA256-verified cfg within explicit reviewed bounds.

    Safety policy:
    - Does NOT bypass REVIEWED SHA256 verification (caller must pass config() output).
    - stop_distance_ref CANNOT be changed from the approved config (changing bumper<->camera alters safety margin).
    - Only an explicitly approved range (`reviewed_target_range_m` or both `min_reviewed_target_m` and
      `max_reviewed_target_m` inside the SHA256-verified config) allows runtime target_m adjustment.
    - If no approved range is declared in the verified config, target_m must exactly match the approved target_m.
    - Never assumes an unverified range such as 0.5-3.0m is safety-approved.
    """
    updated = dict(cfg)
    if not selection_dict:
        return updated
    if not isinstance(selection_dict, dict):
        raise ValueError('selection.json の形式が不正です')

    approved_ref = str(updated.get('stop_distance_ref', 'bumper'))
    if approved_ref not in ('bumper', 'camera'):
        raise ValueError(f'承認済み設定の stop_distance_ref が不正です: {approved_ref}')
    if 'stop_distance_ref' in selection_dict and selection_dict['stop_distance_ref'] is not None:
        req_ref = str(selection_dict['stop_distance_ref'])
        if req_ref != approved_ref:
            raise ValueError(
                f'承認済み基準点({approved_ref})から({req_ref})への変更は禁止です（再監査・ハッシュ更新が必要）'
            )

    base_target = float(updated.get('target_m', updated.get('stop_target_m', 1.0)))
    raw_target = selection_dict.get('stop_target_m', base_target)
    try:
        target_m = float(raw_target)
    except (TypeError, ValueError) as exc:
        raise ValueError('stop_target_m が数値ではありません') from exc
    if not math.isfinite(target_m) or target_m <= 0:
        raise ValueError('stop_target_m は正の有限値で指定してください')

    # Determine explicitly approved range from the SHA256-verified config only.
    reviewed_range = updated.get('reviewed_target_range_m')
    if reviewed_range is not None:
        if (not isinstance(reviewed_range, (list, tuple)) or len(reviewed_range) != 2):
            raise ValueError('reviewed_target_range_m の形式が不正です')
        min_reviewed, max_reviewed = float(reviewed_range[0]), float(reviewed_range[1])
    elif 'min_reviewed_target_m' in updated and 'max_reviewed_target_m' in updated:
        min_reviewed = float(updated['min_reviewed_target_m'])
        max_reviewed = float(updated['max_reviewed_target_m'])
    else:
        # No approved change range declared -> only exact approved target_m is permitted.
        min_reviewed = max_reviewed = base_target

    if not (math.isfinite(min_reviewed) and math.isfinite(max_reviewed) and 0 < min_reviewed <= max_reviewed):
        raise ValueError('承認済み停止距離範囲の定義が不正です')
    if target_m < min_reviewed - 1e-9 or target_m > max_reviewed + 1e-9:
        raise ValueError(
            f'GUI停止目標距離 {target_m:.2f}m が承認済み範囲 [{min_reviewed:.2f}, {max_reviewed:.2f}]m 外です（再監査・ハッシュ更新が必要）'
        )

    updated['target_m'] = target_m
    updated['stop_distance_ref'] = approved_ref
    geom = stop_geometry(updated)
    if not math.isfinite(geom['camera_request_m']) or geom['camera_request_m'] <= 0:
        raise ValueError('GUI停止目標距離適用後の停止距離計算が不正です')
    return updated


def config_with_selection(path, selection_path=None):
    """Load SHA256-verified corridor config and optionally propagate GUI selection.json."""
    cfg = config(path)
    if not selection_path:
        return cfg
    sel = json.loads(Path(selection_path).read_text())
    return apply_gui_stop_distance(cfg, sel)


def points(msg, tf):
    t, q = tf.translation, tf.rotation
    if (msg.header.frame_id != 'robot/hokuyo_link' or
            (t.x, t.y, t.z, q.x, q.y, q.z, q.w) != (.196, 0., .11, 0., 0., 0., 1.)):
        raise ValueError('Hokuyo frame or transform changed')
    result = []
    for i, r in enumerate(msg.ranges):
        a = msg.angle_min + i * msg.angle_increment
        result.append((t.x + r * math.cos(a), r * math.sin(a), t.z)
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
            age = (node.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) * 1e-9
            if 0 <= age <= .5:
                scans.append((time.monotonic() - age, points(msg, tf)))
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

    rt.scan = lambda t: min(scans, key=lambda s: abs(s[0] - t), default=None)
    rt.locate = locate
    rt.subscription = node.create_subscription(LaserScan, '/hokuyo_scan', receive, qos_profile_sensor_data)
    return rt
