"""Local ROS message and endpoint definitions for isolated patrol trials."""

import json
from math import hypot, isfinite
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


def waypoint_options(mode, *, start_index=None, switch_distance=None, base_frame=None):
    """Translate optional launcher choices; omit unset values to preserve parent defaults."""
    if mode not in ('to_pose', 'through_poses'):
        raise ValueError('unsupported navigation mode')
    result = []
    if start_index is not None:
        if type(start_index) is not int or start_index < 1:
            raise ValueError('start index must be a positive integer')
        result += ['-p', f'start_index:={start_index}']
    if switch_distance is not None:
        if type(switch_distance) not in (float, int) or not isfinite(switch_distance) or switch_distance <= 0:
            raise ValueError('switch distance must be finite and positive')
        key = 'default_threshold' if mode == 'to_pose' else 'section_switch_distance'
        result += ['-p', f'{key}:={float(switch_distance)}']
    if base_frame is not None:
        if not re.fullmatch(r'[A-Za-z0-9_-]+(?:/[A-Za-z0-9_-]+)*', base_frame):
            raise ValueError('invalid base frame')
        result += ['-p', f'base_frame:={base_frame}']
    return result


def isolated_args(namespace, waypoints, mode, loop, navigation_only=False, *,
                  start_index=None, switch_distance=None, base_frame=None):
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
        # d70f22d adds guard and Hokuyo endpoints. Keep them private even
        # when the older pinned parent is selected.
        '-r', f'/waypoint_follow/hokuyo_disable:={namespace}/hokuyo_disable',
        '-r', f'/scan3:={namespace}/scan3',
        '-r', f'/map:={namespace}/map',
        '-r', f'/keepout_filter_mask:={namespace}/keepout_filter_mask',
        '-r', f'/global_costmap/static_map_applied:={namespace}/static_map_applied',
        '-r', f'/filter_mask_server/load_map:={namespace}/unused_load_mask',
        *[item for node in ('map_server', 'filter_mask_server', 'amcl',
                            'global_costmap/global_costmap')
          for suffix in ('get_parameters', 'set_parameters', 'set_parameters_atomically',
                         'list_parameters', 'describe_parameters', 'get_parameter_types',
                         'get_state', 'transition_event')
          for item in ('-r', f'/{node}/{suffix}:={namespace}/{node}/{suffix}')],
        '-r', f'/tf:={namespace}/tf', '-r', f'/tf_static:={namespace}/tf_static',
        '-r', f'/elevator_cycle_start:={namespace}/unused_elevator_cycle_start',
        '-r', f'/elevator_manual_command:={namespace}/unused_elevator_manual_command',
        '-r', f'/elevator_entry_state:={namespace}/unused_elevator_state',
        '-p', f'safety_cmd_vel_topic:={namespace}/unused_zero',
        '-p', 'use_sim_time:=false', '-p', 'stop_on_failure:=true',
        '-p', f'waypoint_file:={waypoints}', '-p', f'navigation_mode:={mode}',
        '-p', f'loop:={str(loop).lower()}',
        '-p', f'navigation_only:={str(navigation_only).lower()}',
        *waypoint_options(mode, start_index=start_index, switch_distance=switch_distance, base_frame=base_frame),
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


def require_real_audit(namespace):
    if (not re.fullmatch('/care_patrol_real_audit_[0-9a-f]{12}', namespace)
            or os.environ.get('ROS_DOMAIN_ID') != '54'):
        raise ValueError('real audit requires a private audit namespace and ROS domain 54')


def require_supervised(namespace):
    if namespace != '/care_patrol' or os.environ.get('ROS_DOMAIN_ID') != '54':
        raise ValueError('supervised candidate requires /care_patrol, domain 54')


def supervised_args(namespace, waypoints, mode, loop, navigation_only=False, *,
                    start_index=None, switch_distance=None, base_frame=None):
    require_supervised(namespace)
    # Root namespace is essential for the existing Nav2 action and hardware
    # topics. Only the research messages use /care_patrol; do not remap drive.
    return ['--ros-args', '-r', '__ns:=/', '-r', '__node:=care_patrol_follower',
            '-p', 'use_sim_time:=false', '-p', 'stop_on_failure:=true',
            '-p', f'waypoint_file:={waypoints}', '-p', f'navigation_mode:={mode}',
            '-p', f'loop:={str(loop).lower()}',
            '-p', f'navigation_only:={str(navigation_only).lower()}',
            *waypoint_options(mode, start_index=start_index, switch_distance=switch_distance, base_frame=base_frame)]
