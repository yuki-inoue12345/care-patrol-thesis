#!/usr/bin/env python3
"""Real Nav2 acceptance/result test, only with independent physical drive isolation.
Not a production launch or authorization. Never modifies a release or publishes /cmd_vel.
"""
import json
import hashlib
import subprocess
import math
import os
from pathlib import Path
import sys
import time
from uuid import uuid4

ACTIONS = ('navigate_to_pose', 'navigate_through_poses')
ACTIVE = {1, 2, 3}
TERMINAL = {4, 5, 6}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def validate_preflight(report):
    # Only the dedicated, physically isolated acceptance test may start before
    # the first status message. No change to the actual launcher/audit policy.
    require(report['release_gate'] is False, 'expected unapproved trial, not production')
    checks = report['checks']
    require(all(value is True for key, value in checks.items()
                if key != 'both_action_status_observed_idle'), '起動条件不合格: '+', '.join(key for key,value in checks.items() if key != 'both_action_status_observed_idle' and value is not True))
    require(not report['active_goal_seen'] and not report['invalid_action_status_seen'] and not any(report['action_status'].values()),
            'external active goal observed')
    require(report['driver']['drive_diagnostics_active_queries'] is False,
            'passive driver required')
    c, s = report['controller'], report['smoother']
    hi, lo = s['max_velocity'], s['min_velocity']
    require(0 < c['FollowPath.vx_max'] <= .15 and -.15 <= c['FollowPath.vx_min'] <= 0
            and len(hi) == len(lo) == 3 and 0 < hi[0] <= .15 and -.15 <= lo[0] <= 0
            and hi[1] == lo[1] == 0 and 0 < hi[2] <= .9 and -.9 <= lo[2] <= 0
            and 0 < c['FollowPath.wz_max'] <= .9, 'isolated test speed settings mismatch')


def inspect_status(items, owned):
    """Returns foreign-active or unknown plus owned status. Never treats unknown as terminal."""
    unexpected = False
    state = None
    for uid, status in items:
        if status not in ACTIVE | TERMINAL:
            unexpected = True
        if uid == owned:
            state = status
        elif status in ACTIVE:
            unexpected = True
    return unexpected, state


def main():
    home = Path.home()
    launcher = Path(__file__).resolve().parent / 'launcher'
    require(hashlib.sha256((launcher/'check_autonomy.py').read_bytes()).hexdigest() == '7aad44cb47fb372902130acb146a822732d9671664e6f5205801973558169cab', '最新版監査ファイル不一致')
    sys.path.insert(0, str(launcher))
    from check_autonomy import live_audit, route_plan
    from care_patrol.thesis_follower import SUPERVISED_RELEASE_REVIEWED
    require(SUPERVISED_RELEASE_REVIEWED is False, 'expected existing closed release gate')
    require(os.environ.get('ROS_DOMAIN_ID') == '54', 'domain 54 required')
    require(sys.stdin.isatty(), 'interactive terminal required')
    print('実Nav2の2種類のActionを、現在位置をGoalとして受理・終了確認します。', flush=True)
    print('駆動電源を独立に遮断（USB通信は維持）し、責任者が外部Goalなし・他操作禁止を確認した場合のみ実行。', flush=True)
    print('自律移動開始用ではありません。確認中・終了後も駆動遮断を維持。', flush=True)
    require(input('責任者が上記の独立駆動遮断・試験条件を確認済みなら 1、未確認なら Enter: ').strip() == '1', '駆動遮断の確認なし：中止')
    wp = home / 'robotbase_ws_renya/maps_waypoints/waypoints/15F-0821-rouka.yaml'
    mp = home / 'robotbase_ws_renya/maps_waypoints/maps/15F-0821.yaml'
    plan = route_plan(wp, 'to_pose', 1, 1., True, 'robot/base_footprint', True)
    report = live_audit(plan, mp, 5)
    validate_preflight(report)
    print('PRECHECK_OK (motion_authorized=false)', flush=True)

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.time import Time
    from action_msgs.msg import GoalStatusArray
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
    from unique_identifier_msgs.msg import UUID
    from tf2_ros import Buffer, TransformListener
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('care_patrol_nav2_acceptance_'+uuid4().hex[:8], use_global_arguments=False)
    buf = Buffer()
    listener = TransformListener(buf, node)
    statuses = {a: None for a in ACTIONS}
    owned = {a: None for a in ACTIONS}
    observed_bad = []
    current = None
    completed = []
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

    def observe(msg, action):
        items = [(bytes(v.goal_info.goal_id.uuid), int(v.status)) for v in msg.status_list]
        bad, state = inspect_status(items, owned[action])
        statuses[action] = (time.monotonic(), items, state)
        if bad:
            observed_bad.append(action)

    for a in ACTIONS:
        node.create_subscription(GoalStatusArray, '/'+a+'/_action/status',
                                 lambda m,a=a: observe(m,a), qos)

    def spin(seconds):
        until = time.monotonic()+seconds
        while time.monotonic()<until:
            rclpy.spin_once(node, timeout_sec=.05)

    def future_wait(f, seconds, check=True):
        until = time.monotonic()+seconds
        while not f.done() and time.monotonic()<until:
            rclpy.spin_once(node, timeout_sec=.05)
            if check:
                require(not observed_bad, 'foreign or unknown goal status observed')
        require(f.done(), 'action response timeout')
        return f.result()

    def verify_publishers():
        for a in ACTIONS:
            es = node.get_publishers_info_by_topic('/'+a+'/_action/status')
            require(len(es)==1 and es[0].node_name=='bt_navigator' and es[0].node_namespace=='/',
                    'action status publisher mismatch')
        for topic in ('/stop','/cmd_vel_direct','/cmd_vel_teleop'):
            require(not node.get_publishers_info_by_topic(topic), 'unexpected publisher: '+topic)
        require(not observed_bad, 'foreign or unknown goal status observed')

    def cancel_own(a, uid):
        # Only this test UUID, never cancel-all or an external goal.
        client=node.create_client(CancelGoal, '/'+a+'/_action/cancel_goal')
        try:
            require(client.wait_for_service(timeout_sec=2), 'own cancel service unavailable')
            req=CancelGoal.Request()
            req.goal_info.goal_id.uuid=list(uid)
            res=future_wait(client.call_async(req), 3, check=False)
            print('OWN_CANCEL',a,int(res.return_code),flush=True)
        finally:
            node.destroy_client(client)

    def pose_now():
        until = time.monotonic()+8
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.1)
            if not buf.can_transform('map','robot/base_footprint',Time()):
                continue
            t=buf.lookup_transform('map','robot/base_footprint',Time())
            stamp=t.header.stamp.sec*10**9+t.header.stamp.nanosec
            age=node.get_clock().now().nanoseconds-stamp
            if not -500_000_000 <= age <= 1_000_000_000:
                continue
            p=PoseStamped(); p.header.frame_id='map'; p.header.stamp=node.get_clock().now().to_msg()
            tr=t.transform.translation; q=t.transform.rotation
            require(all(math.isfinite(v) for v in (tr.x,tr.y,q.x,q.y,q.z,q.w)), 'invalid current TF')
            require(abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.01,'invalid rotation')
            p.pose.position.x=tr.x; p.pose.position.y=tr.y
            p.pose.orientation=q
            return p
        raise RuntimeError('fresh map TF unavailable')

    try:
        spin(3); verify_publishers()
        for a, typ in zip(ACTIONS,(NavigateToPose,NavigateThroughPoses)):
            verify_publishers()
            p=pose_now(); goal=typ.Goal()
            if a==ACTIONS[0]: goal.pose=p
            else: goal.poses=[p]
            cli=ActionClient(node,typ,'/'+a)
            require(cli.wait_for_server(timeout_sec=3),'action unavailable: '+a)
            verify_publishers()
            uid=uuid4().bytes; owned[a]=uid; current=(a,uid)
            print('TEST_CURRENT_POSE',a,p.pose.position.x,p.pose.position.y,flush=True)
            h=future_wait(cli.send_goal_async(goal,goal_uuid=UUID(uuid=list(uid))),5)
            require(h.accepted,'goal rejected: '+a)
            result_future=h.get_result_async()
            # Current-pose goal should finish; if not, cancel only our own goal.
            end=time.monotonic()+8
            while not result_future.done() and time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.05); verify_publishers()
            if not result_future.done():
                cancel_own(a,uid)
            result=future_wait(result_future,8)
            require(result.status in TERMINAL,'nonterminal result: '+a)
            spin(1); verify_publishers()
            sample=statuses[a]
            require(sample is not None and sample[2]==result.status,'matching terminal status unavailable: '+a)
            current=None
            row=dict(action=a,uuid=uid.hex(),terminal_status=int(result.status),
                     error_code=int(result.result.error_code))
            completed.append(row); print('ACTION_RESULT='+json.dumps(row),flush=True)
            require(result.status in (4,5) and result.result.error_code==0,
                    'Nav2 goal aborted or reported error; inspect logs')
        print('ISOLATED_ACTION_TEST_OK='+json.dumps(completed),flush=True)
        print('motion_authorized=false; 駆動遮断を維持。実機リリース承認ではありません。',flush=True)
        return 0
    finally:
        if current is not None:
            try: cancel_own(*current)
            except Exception as e: print('OWN_GOAL_CLEANUP_UNCONFIRMED:',e,file=sys.stderr)
            print('試験Goal終了未確認。駆動遮断を維持して現場で確認。',file=sys.stderr)
        node.destroy_node(); rclpy.try_shutdown()

def entry():
    if sys.argv[1:] == ['--ros-env']:
        return main()
    require(not sys.argv[1:], '引数不要')
    shell = r'''set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/robotbase_ws_renya/install/setup.bash"
source "$HOME/roboteq-diagnostic-trial.EZSWdo/ws/install/local_setup.bash"
source "$HOME/Downloads/care_patrol_review_build.EMRxWl/install/local_setup.bash"
export ROS_DOMAIN_ID=54 CARE_PATROL_RENYA_V4=1 ROBOTBASE_TF_PREFIX=robot
exec python3 -B "$1" --ros-env
'''
    return subprocess.call(['bash','-c',shell,'isolated-test',str(Path(__file__).resolve())])

if __name__=='__main__':
    try:
        raise SystemExit(entry())
    except (Exception,KeyboardInterrupt) as exc:
        print('TEST_BLOCKED:',exc,file=sys.stderr)
        raise SystemExit(2)
