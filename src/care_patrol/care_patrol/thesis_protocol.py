"""Local ROS message and endpoint definitions for isolated patrol trials."""

import json
from math import hypot
import os
import re
from time import monotonic

from std_msgs.msg import String


FRAME_AGE = 0.5
GAP = 0.6
RESULT_TIMEOUT = 1.0
RECOVERY_TIMEOUT = 3.0
SAMPLES = 3
STOP_AGE = 0.5
ODOM_AGE = 1.0


def token(value):
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{32}', value) is not None


def require_isolated(namespace):
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if (
        not re.fullmatch('/care_patrol_trial_[0-9a-f]{12}', namespace)
        or not domain.isdecimal() or not 100 <= int(domain) <= 232
        or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
        or os.environ.get('ROS_STATIC_PEERS')
        or os.environ.get('ROS_DISCOVERY_SERVER')
    ):
        raise ValueError('use a private trial namespace, domain 100–232 and LOCALHOST discovery')


def isolated_args(namespace, waypoints, mode, loop):
    require_isolated(namespace)
    return [
        '--ros-args', '-r', f'__ns:={namespace}', '-r', '__node:=care_patrol_follower',
        '-r', f'/stop:={namespace}/stop',
        '-r', f'/person_area_arrived:={namespace}/unused_person_area_arrived',
        '-r', f'/person_search/arrival_received:={namespace}/unused_person_search_ack',
        '-r', f'/person_search_done:={namespace}/unused_person_search_done',
        '-r', f'/person_search_done_detail:={namespace}/unused_person_search_detail',
        '-r', f'/map_server/load_map:={namespace}/unused_load_map',
        '-r', f'/initialpose:={namespace}/unused_initialpose',
        '-r', f'/amcl_pose:={namespace}/unused_amcl_pose',
        '-r', f'/waypoint_markers:={namespace}/route_markers',
        '-r', f'/tf:={namespace}/tf', '-r', f'/tf_static:={namespace}/tf_static',
        '-r', f'/elevator_cycle_start:={namespace}/unused_elevator_cycle_start',
        '-r', f'/elevator_manual_command:={namespace}/unused_elevator_manual_command',
        '-r', f'/elevator_entry_state:={namespace}/unused_elevator_state',
        '-p', f'safety_cmd_vel_topic:={namespace}/unused_zero',
        '-p', 'use_sim_time:=false', '-p', 'stop_on_failure:=true',
        '-p', f'waypoint_file:={waypoints}', '-p', f'navigation_mode:={mode}',
        '-p', f'loop:={str(loop).lower()}',
    ]


def fresh(value, limit, now=None):
    now = monotonic() if now is None else now
    return type(value) in (float, int) and now - limit <= value <= now


def encode(**fields):
    return String(data=json.dumps(fields, separators=(',', ':')))


def decode(message):
    if len(message.data) <= 2048:
        try:
            parsed = json.loads(message.data)
            if isinstance(parsed, dict):
                return parsed
        except (ValueError, RecursionError):
            pass
    return {}


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def norm(vector):
    return hypot(vector.x, vector.y, vector.z)
