"""Corridor experiment. No ROS clients or actuator APIs."""
import math
from statistics import median

from vision_lab.geometry import Camera, request_distance


def projection(cfg, shape, box, scan, captured, now):
    """Horizontal association: ankle heights can project below the C920."""
    if scan is None or box is None or not all(math.isfinite(x) for x in (*box, captured, now)):
        return None
    stamp, points = scan
    if not (0 <= now-captured <= .5 and 0 <= now-stamp <= .5 and abs(stamp-captured) <= .05):
        return None
    camera = Camera(**cfg['camera'])
    if shape[:2] != (camera.height, camera.width):
        return None
    l, _, r, _ = box
    clusters = []
    group = []
    for point in points:
        if point is None:
            group = []
            continue
        x, y, z = point
        if not all(map(math.isfinite, point)) or x <= camera.x+.10:
            group = []
            continue
        if group and math.dist(group[-1], point) > .12:
            group = []
        if not group:
            clusters.append(group)
        group.append(point)
    hits, edges = [], []
    for group in clusters:
        if len(group) < 4:
            continue
        xs, ys, zs = zip(*group)
        u = [camera.pixel(x-camera.x, y, z)[0] for x,y,z in group]
        if max(u) < l or min(u) > r:
            continue
        # Do not pick the nearest of competing objects or accept a wall.
        margin = .20*(r-l)
        if max(u) < l+margin or min(u) > r-margin:
            edges.append(min(xs)-camera.x)
            continue
        width = max(ys)-min(ys)
        if (not l <= median(u) <= r or max(xs)-min(xs) > .35
                or not .035 <= width <= 1.9):
            return None
        hits.append(dict(m=median(xs)-camera.x, width=width, points=len(xs),
                         skew=stamp-captured, age=now-stamp))
    if len(hits) != 1 or any(x <= hits[0]['m']+.20 for x in edges):
        return None
    return hits[0]


def limit(cfg):
    return request_distance(1.8, .15, cfg['latency_s'], cfg['brake_m'], cfg['error_m'])


def decide(people, distance, verdict, missing, threshold):
    if any(p['priority'] for p in people):
        return 'priority'
    if not people:
        return 'lost' if missing else 'clear'
    if len(people) != 1 or not people[0].get('track') or not distance:
        return 'hold'
    if not math.isfinite(distance['m']) or distance['m'] <= 0 or distance['width'] > .85:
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
                and 0 <= now-status['sent'] <= .5)


def response(data, present, threshold, elapsed):
    if not isinstance(data, dict) or data.get('threshold') != threshold or not 0 <= elapsed <= .5:
        return 'fault'
    action = data.get('action')
    if not present:
        return 'continue' if action == 'clear' else 'fault'
    if action == 'priority':
        return 'stop'
    d = data.get('distance')
    if not isinstance(d, dict) or not all(type(d.get(k)) in (float,int) and math.isfinite(d[k])
                                           for k in ('age','skew','width','m','points')):
        return 'fault'
    if not (0 <= d['age'] <= .5 and abs(d['skew']) <= .05 and elapsed-d['skew'] <= .5
            and .035 <= d['width'] <= .85 and d['points'] >= 4 and d['m'] > 0):
        return 'fault'
    if action == 'match' or action == 'far' and d['m'] > threshold:
        return 'continue'
    return 'stop' if action == 'stop' else 'fault'
