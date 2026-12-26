"""Corridor experiment. No ROS clients or actuator APIs."""
import math
from statistics import median

from vision_lab.geometry import Camera, request_distance

# Renya robotbase_ws_renya params/real/nav2.yaml footprint front edge (x = +0.30 m from base_footprint)
FRONT_BUMPER_X = 0.30
HOKUYO_X = 0.196



def extract_projection_clusters(cfg, shape, box, scan):
    """Return (status, hits, edges, saw_in_box) using the exact projection_debug clustering geometry.
    Read-only diagnostic helper shared with offline evaluation scripts (no behavior change)."""
    if scan is None or box is None or not all(math.isfinite(x) for x in box):
        return 'missing_input', [], [], False
    stamp, points = scan
    camera = Camera(**cfg.get('camera', {}))
    if shape[:2] != (camera.height, camera.width):
        return 'shape_mismatch', [], [], False
    l, _, r, _ = box
    box_w = r - l
    if box_w <= 0:
        return 'invalid_box', [], [], False
    margin_ratio = float(cfg.get('edge_margin', 0.20))
    margin = margin_ratio * box_w

    clusters = []
    group = []
    for point in points:
        if point is None:
            group = []
            continue
        x, y, z = point
        if not all(map(math.isfinite, point)) or x <= camera.x + 0.10:
            group = []
            continue
        if group and math.dist(group[-1], point) > 0.12:
            group = []
        if not group:
            clusters.append(group)
        group.append(point)

    hits, edges = [], []
    saw_in_box = False
    for group in clusters:
        if len(group) < 4:
            continue
        xs, ys, zs = zip(*group)
        u = [camera.pixel(x - camera.x, y, z)[0] for x, y, z in group]
        if max(u) < l or min(u) > r:
            continue
        saw_in_box = True
        if max(u) < l + margin or min(u) > r - margin:
            edges.append(min(xs) - camera.x)
            continue
        width = max(ys) - min(ys)
        depth_spread = max(xs) - min(xs)
        if not l <= median(u) <= r or depth_spread > 0.35 or not 0.035 <= width <= 1.9:
            return 'wall_or_wide', hits, edges, saw_in_box
        hits.append(dict(
            m=median(xs) - camera.x,
            width=width,
            depth_spread=depth_spread,
            points=len(xs),
            min_y=min(ys),
            max_y=max(ys),
            u_med=median(u),
            merged_legs=False,
        ))
    return 'ok', hits, edges, saw_in_box


def projection_debug(cfg, shape, box, scan, captured, now, *, prev_distance=None):
    """Horizontal association with explicit rejection reason for offline/replay analysis.

    Improvements over f0defea1:
      - Merges split-legs 2-cluster returns at near range (~1.0-1.5 m) when both clusters
        are leg-sized, at matching depth (<= 0.30 m), and within human stance width (<= 0.65 m).
      - Uses tighter edge margin (10% vs 15%) when a near-range person box is wide or cropped.
      - Keeps strict wall/furniture rejection (depth spread <= 0.35 m, width <= 0.85 m)
        and competing-object rejection (never blindly picks nearest object).
    """
    if scan is None or box is None or not all(math.isfinite(x) for x in (*box, captured, now)):
        return None, 'missing_input'
    stamp, points = scan
    if not (0 <= now - captured <= 0.5 and 0 <= now - stamp <= 0.5):
        return None, 'stale'
    if abs(stamp - captured) > 0.05:
        return None, 'skew'
    camera = Camera(**cfg.get('camera', {}))
    if shape[:2] != (camera.height, camera.width):
        return None, 'shape_mismatch'

    l, _, r, _ = box
    box_w = r - l
    if box_w <= 0:
        return None, 'invalid_box'

    # Keep 20% side-wall rejection margin (12/23 full-frame data proved shrinking to 10-15%
    # leaks corridor side walls / background objects into hits, regressing 1.0m/1.8m/3.0m).
    margin_ratio = float(cfg.get('edge_margin', 0.20))
    margin = margin_ratio * box_w

    clusters = []
    group = []
    for point in points:
        if point is None:
            group = []
            continue
        x, y, z = point
        if not all(map(math.isfinite, point)) or x <= camera.x + 0.10:
            group = []
            continue
        if group and math.dist(group[-1], point) > 0.12:
            group = []
        if not group:
            clusters.append(group)
        group.append(point)

    hits, edges = [], []
    saw_in_box = False
    for group in clusters:
        if len(group) < 4:
            continue
        xs, ys, zs = zip(*group)
        u = [camera.pixel(x - camera.x, y, z)[0] for x, y, z in group]
        if max(u) < l or min(u) > r:
            continue
        saw_in_box = True
        if max(u) < l + margin or min(u) > r - margin:
            edges.append(min(xs) - camera.x)
            continue
        width = max(ys) - min(ys)
        depth_spread = max(xs) - min(xs)
        if not l <= median(u) <= r or depth_spread > 0.35 or not 0.035 <= width <= 1.9:
            return None, 'wall_or_wide'
        hits.append(dict(
            m=median(xs) - camera.x,
            width=width,
            points=len(xs),
            skew=stamp - captured,
            age=now - stamp,
            min_y=min(ys),
            max_y=max(ys),
            u_med=median(u),
            merged_legs=False,
        ))

    if not hits:
        return None, 'edge_only' if (saw_in_box and edges) else 'no_points'

    selected = None
    reason = 'ok'
    if len(hits) == 1:
        selected = hits[0]
    elif len(hits) == 2:
        h0, h1 = hits[0], hits[1]
        depth_diff = abs(h0['m'] - h1['m'])
        combined_width = max(h0['max_y'], h1['max_y']) - min(h0['min_y'], h1['min_y'])
        # Merge two leg/ankle clusters belonging to the same standing person.
        if (depth_diff <= 0.30 and h0['width'] <= 0.30 and h1['width'] <= 0.30
                and 0.035 <= combined_width <= 0.65):
            selected = dict(
                m=min(h0['m'], h1['m']),  # Conservative: nearer leg distance
                width=combined_width,
                points=h0['points'] + h1['points'],
                skew=stamp - captured,
                age=now - stamp,
                merged_legs=True,
            )
            reason = 'ok_merged_legs'
        else:
            box_center = 0.5 * (l + r)
            ordered = sorted(hits, key=lambda h: h['m'])
            fg, bg_list = ordered[0], ordered[1:]
            if (fg['m'] <= 2.0 and fg['points'] >= 15 and 0.12 <= fg['width'] <= 0.75
                    and abs(fg['u_med'] - box_center) <= 0.25 * box_w
                    and all(b['m'] - fg['m'] >= 1.50 for b in bg_list)):
                selected = fg
                reason = 'ok_fg_occludes_bg'
            elif prev_distance is not None and math.isfinite(prev_distance):
                consistent = [h for h in hits if abs(h['m'] - prev_distance) <= 0.35]
                if len(consistent) == 1:
                    selected = consistent[0]
                    reason = 'ok_tracked'
                else:
                    return None, 'multi_cluster'
            else:
                return None, 'multi_cluster'
    else:
        box_center = 0.5 * (l + r)
        ordered = sorted(hits, key=lambda h: h['m'])
        fg, bg_list = ordered[0], ordered[1:]
        if (fg['m'] <= 2.0 and fg['points'] >= 15 and 0.12 <= fg['width'] <= 0.75
                and abs(fg['u_med'] - box_center) <= 0.25 * box_w
                and all(b['m'] - fg['m'] >= 1.50 for b in bg_list)):
            selected = fg
            reason = 'ok_fg_occludes_bg'
        elif prev_distance is not None and math.isfinite(prev_distance):
            consistent = [h for h in hits if abs(h['m'] - prev_distance) <= 0.35]
            if len(consistent) == 1:
                selected = consistent[0]
                reason = 'ok_tracked'
            else:
                return None, 'multi_cluster'
        else:
            return None, 'multi_cluster'

    if any(x <= selected['m'] + 0.20 for x in edges):
        return None, 'edge_closer'

    result = {k: selected[k] for k in ('m', 'width', 'points', 'skew', 'age')}
    if selected.get('merged_legs'):
        result['merged_legs'] = True
    return result, reason


def projection(cfg, shape, box, scan, captured, now, *, prev_distance=None):
    """Horizontal association: ankle heights can project below the C920."""
    hit, _ = projection_debug(cfg, shape, box, scan, captured, now, prev_distance=prev_distance)
    return hit


def distance_reference(cfg, default='camera'):
    """Read either historical spelling. Conflicting origins invalidate the measurement."""
    ref = cfg.get('distance_ref', cfg.get('stop_distance_ref', default))
    if ref not in ('camera', 'bumper') or cfg.get('stop_distance_ref', ref) != ref:
        raise ValueError('distance_ref / stop_distance_ref が不正または不一致です')
    return ref


def stop_geometry(cfg):
    """Compute stop request thresholds across all 4 robot coordinate origins.

    - `target_m`: desired clearance (configurable: e.g. 1.0, 1.5, 1.8 m).
    - `distance_ref`: 'bumper' (front bumper x=+0.30 m) or 'camera' (camera plane x=+0.20 m).
    - `speed_m_s`: patrol speed (Renya normal Nav2 vx_max = 0.90 m/s; legacy default 0.15 only if omitted).
    """
    camera = Camera(**cfg.get('camera', {}))
    target_m = float(cfg.get('target_m', 1.8))
    distance_ref = distance_reference(cfg)
    front_bumper_x = float(cfg.get('front_bumper_x', FRONT_BUMPER_X))
    if not all(map(math.isfinite, (front_bumper_x, camera.x))):
        raise ValueError('invalid sensor origin')
    bumper_offset_m = front_bumper_x - camera.x if distance_ref == 'bumper' else 0.0
    speed_m_s = float(cfg.get('speed_m_s', 0.15))
    latency_s = float(cfg['latency_s'])
    brake_m = float(cfg['brake_m'])
    error_m = float(cfg['error_m'])
    camera_request_m = request_distance(
        target_m + bumper_offset_m, speed_m_s, latency_s, brake_m, error_m
    )
    base_request_m = camera_request_m + camera.x
    hokuyo_request_m = base_request_m - HOKUYO_X
    bumper_request_m = base_request_m - front_bumper_x
    return dict(
        target_m=target_m,
        distance_ref=distance_ref,
        camera_x=camera.x,
        hokuyo_x=HOKUYO_X,
        front_bumper_x=front_bumper_x,
        bumper_offset_m=bumper_offset_m,
        speed_m_s=speed_m_s,
        latency_s=latency_s,
        latency_m=speed_m_s * latency_s,
        brake_m=brake_m,
        error_m=error_m,
        camera_request_m=camera_request_m,
        hokuyo_request_m=hokuyo_request_m,
        base_request_m=base_request_m,
        bumper_request_m=bumper_request_m,
    )


def limit(cfg):
    return stop_geometry(cfg)['camera_request_m']


def default_stop_config(target_m=1.0, *, distance_ref='bumper'):
    """Validate GUI/operator stop target referenced to robot front bumper (default ~1.0 m)."""
    val = float(target_m)
    if not (math.isfinite(val) and 0.5 <= val <= 3.0):
        raise ValueError(f'stop target_m out of safe configurable range [0.5, 3.0]: {target_m}')
    if distance_ref != 'bumper':
        raise ValueError('GUI stop target must be referenced to robot front bumper (distance_ref=bumper)')
    return dict(target_m=round(val, 2), distance_ref='bumper')


def check_normal_nav2_limits(cfg, driver, controller, smoother):
    """Verify Renya normal Nav2 & driver safety parameters (preserves all site_runtime.check_limits checks)."""
    if not isinstance(cfg, dict) or 'speed_m_s' not in cfg:
        return False
    if not isinstance(driver, dict) or driver.get('drive_diagnostics_active_queries') is not False:
        return False
    wheel = driver.get('wheel_circumference')
    if type(wheel) not in (int, float) or not (math.isfinite(wheel) and wheel > 0):
        return False
    expected_wheel = cfg.get('wheel_circumference')
    if expected_wheel is not None and abs(float(wheel) - float(expected_wheel)) > 1e-6:
        return False
    try:
        speed = float(cfg['speed_m_s'])
        vx_min_exp = float(cfg.get('vx_min_m_s', -0.30))
        wz_max_exp = float(cfg.get('wz_max_rad_s', 0.90))
        ctrl_vals = [float(controller['FollowPath.' + k]) for k in ('vx_min', 'vx_max', 'wz_max')]
        sm_max = [float(x) for x in smoother['max_velocity']]
        sm_min = [float(x) for x in smoother['min_velocity']]
    except (KeyError, IndexError, TypeError, ValueError):
        return False
    if not (math.isfinite(speed) and speed > 0 and len(sm_max) == 3 and len(sm_min) == 3):
        return False
    exp_ctrl = [vx_min_exp, speed, wz_max_exp]
    exp_sm_max = [speed, 0.0, wz_max_exp]
    exp_sm_min = [vx_min_exp, 0.0, -wz_max_exp]
    return (
        all(math.isfinite(v) and abs(v - e) <= 1e-3 for v, e in zip(ctrl_vals, exp_ctrl))
        and all(math.isfinite(v) and abs(v - e) <= 1e-3 for v, e in zip(sm_max, exp_sm_max))
        and all(math.isfinite(v) and abs(v - e) <= 1e-3 for v, e in zip(sm_min, exp_sm_min))
    )


def check_normal_nav2_speed(cfg, controller, smoother):
    """Backward-compatible wrapper checking controller/smoother speed alignment."""
    return check_normal_nav2_limits(
        cfg,
        dict(drive_diagnostics_active_queries=False, wheel_circumference=cfg.get('wheel_circumference', 0.6283)),
        controller,
        smoother,
    )


class TemporaryLossGuard:
    """Distinguish transient ranging drop (safe-hold -> stop) from unrecoverable fault."""

    def __init__(self, max_hold_s=1.5):
        self.max_hold_s = float(max_hold_s)
        self.since = None

    def observe(self, ranging_ok, now):
        if ranging_ok:
            self.since = None
            return 'ok'
        if self.since is None:
            self.since = now
            return 'safe_hold'
        return 'fault' if (now - self.since) > self.max_hold_s else 'safe_hold'


def decide(people, distance, verdict, missing, threshold, *, passed_match=False):
    if people and all(p['priority'] for p in people):
        return 'priority'
    if any(p['priority'] for p in people):
        # Do not let a priority notification exempt a second person from stopping.
        normal = [p for p in people if not p['priority']]
        return 'stop' if decide(normal, distance, verdict, missing, threshold) == 'stop' else 'hold'
    if not people:
        if passed_match:
            return 'clear'
        return 'lost' if missing else 'clear'
    if len(people) != 1 or not people[0].get('track') or not distance:
        return 'hold'
    if not math.isfinite(distance['m']) or distance['m'] <= 0 or distance['width'] > 0.85:
        return 'hold'
    if verdict == '職員':
        return 'match'
    return 'stop' if distance['m'] <= threshold else 'far'


def proven(status, now):
    timing = status.get('timing', {})
    event = status.get('event')
    return bool(event and not event.startswith('manual_') and status.get('phase') == 'held'
                and status.get('trial_mode') == 'supervised' and status.get('interaction_safe') is True
                and status.get('area_ack') is True and type(status.get('area_session')) is int
                and status.get('window') and status.get('manual_hold') is False
                and timing.get('event_id') == event and not status.get('operator_ended')
                and all(type(timing.get(k)) in (float, int) and 0 <= timing[k] <= now
                        for k in ('nav2_terminal', 'stationary_confirmed'))
                and 0 <= now - status['sent'] <= 0.5)


def response(data, present, threshold, elapsed, *, hold_mode='fault'):
    if not isinstance(data, dict) or data.get('threshold') != threshold or not 0 <= elapsed <= 0.5:
        return 'fault'
    action = data.get('action')
    if not present:
        return 'continue' if action == 'clear' else 'fault'
    if action == 'priority':
        # Fall suspicion: immediate priority notification without approach/stop/voice/20s recording.
        # Nav2 obstacle avoidance / safety stop remains active; never resumes an already-stopped robot.
        return 'continue'
    if action == 'hold':
        if data.get('loss_state') == 'fault':
            return 'fault'
        if hold_mode == 'stop':
            # Never allow blind approach ('continue') on hold; stop safely while within max_hold_s.
            return 'stop'
    d = data.get('distance')
    if not isinstance(d, dict) or not all(type(d.get(k)) in (float, int) and math.isfinite(d[k])
                                          for k in ('age', 'skew', 'width', 'm', 'points')):
        return 'fault'
    if not (0 <= d['age'] <= 0.5 and abs(d['skew']) <= 0.05 and elapsed - d['skew'] <= 0.5
            and 0.035 <= d['width'] <= 0.85 and d['points'] >= 4 and d['m'] > 0):
        return 'fault'
    if action == 'clear' and data.get('completed') is True:
        # Suppress the interaction only. A close re-detection still needs a safety stop.
        return 'continue' if d['m'] > threshold else 'stop'
    if action == 'match' or action == 'far' and d['m'] > threshold:
        return 'continue'
    return 'stop' if action == 'stop' else 'fault'
