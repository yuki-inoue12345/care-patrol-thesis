#!/usr/bin/env python3
"""Care Patrol integration audit. Never starts a driver, sends a goal or publishes a stop."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import time

ACTIONS = ('navigate_to_pose', 'navigate_through_poses')
FORBIDDEN_NODES = {'koko_waypoint_follower', 'care_patrol_follower', 'patrol_camera',
                   'person_stop_guard', 'care_patrol_mock_nav2'}


def finite(v):
    return type(v) in (float, int) and math.isfinite(v)


def route_plan(path, mode, start, distance, loop, base_frame, terminal):
    import yaml
    raw = path.read_bytes()
    data = yaml.safe_load(raw)
    if not isinstance(data, dict) or not isinstance(data.get('waypoints'), list) or not data['waypoints']:
        raise ValueError('empty or invalid waypoint YAML')
    points = data['waypoints']
    for i, p in enumerate(points, 1):
        if not isinstance(p, dict) or type(p.get('number')) is not int or p['number'] != i:
            raise ValueError('expected sequential waypoint numbers (no rewriting)')
        if not all(finite(p.get(k)) for k in ('x','y','angle_radians')):
            raise ValueError(f'WP{i}: invalid pose')
        if any(p.get(k) for k in ('person_area','elevator','hokuyo_disable_for')):
            raise ValueError(f'WP{i}: unsupported legacy task; parent parser must also review route')
        if p.get('change_map') and (i != len(points) or not terminal):
            raise ValueError(f'WP{i}: map switching not allowed')
    if type(start) is not int or not 1 <= start <= len(points):
        raise ValueError('start index out of range')
    if mode not in ('to_pose','through_poses') or not finite(distance) or distance <= 0:
        raise ValueError('invalid navigation mode or switching distance')
    if not re.fullmatch(r'[A-Za-z0-9_-]+(?:/[A-Za-z0-9_-]+)*', base_frame):
        raise ValueError('invalid base frame')
    return dict(waypoints=str(path.resolve()), sha256=hashlib.sha256(raw).hexdigest(),
                count=len(points), start_index=start, mode=mode, switch_distance=float(distance),
                parent_parameter='default_threshold' if mode=='to_pose' else 'section_switch_distance',
                loop=loop, base_frame=base_frame, ignore_terminal_map_change=terminal,
                terminal_marker=points[-1].get('change_map'), motion_authorized=False)


def graph_checks(nodes, pubs, subs):
    # All values are full node names. Duplicate endpoints are not collapsed.
    checks = {}
    checks['no_existing_follower_or_guard'] = not any(n.rsplit('/',1)[-1] in FORBIDDEN_NODES for n in nodes)
    checks['single_driver'] = nodes.count('/roboteq_ros2_driver') == 1
    checks['single_mux'] = nodes.count('/twist_mux') == 1
    checks['single_nav2_navigator'] = nodes.count('/bt_navigator') == 1
    for topic, expected in [('/cmd_vel',['/twist_mux']),('/odom',['/roboteq_ros2_driver']),
                            ('/roboteq/drive_diagnostics',['/roboteq_ros2_driver']),
                            *[(f'/{a}/_action/status',['/bt_navigator']) for a in ACTIONS]]:
        checks[f'publisher:{topic}'] = pubs.get(topic,[]) == expected
    for topic in ('/stop','/cmd_vel_direct','/cmd_vel_teleop','/care_patrol/person/input','/care_patrol/person/status'):
        checks[f'no_existing_publisher:{topic}'] = not pubs.get(topic,[])
    checks['driver_consumes_stop'] = '/roboteq_ros2_driver' in subs.get('/stop',[])
    checks['mux_consumes_stop'] = '/twist_mux' in subs.get('/stop',[])
    checks['mux_consumes_direct'] = '/twist_mux' in subs.get('/cmd_vel_direct',[])
    checks['driver_consumes_mux'] = subs.get('/cmd_vel',[]) == ['/roboteq_ros2_driver'] or (
        subs.get('/cmd_vel',[]).count('/roboteq_ros2_driver') == 1)
    return checks


def graph_conflicts(nodes, pubs, subs):
    """Visible conflicts are not discovery delays; never retry them away."""
    bad = []
    if any(n.rsplit('/',1)[-1] in FORBIDDEN_NODES for n in nodes):
        bad.append('no_existing_follower_or_guard')
    for n in ('/roboteq_ros2_driver','/twist_mux','/bt_navigator'):
        if nodes.count(n)>1: bad.append('duplicate_node:'+n)
    for t,n in [('/cmd_vel','/twist_mux'),('/odom','/roboteq_ros2_driver'),
                ('/roboteq/drive_diagnostics','/roboteq_ros2_driver'),
                *[(f'/{a}/_action/status','/bt_navigator') for a in ACTIONS]]:
        found=pubs.get(t,[])
        if len(found)>1 or any(x!=n for x in found): bad.append('publisher:'+t)
    for t in ('/stop','/cmd_vel_direct','/cmd_vel_teleop','/care_patrol/person/input','/care_patrol/person/status'):
        if pubs.get(t): bad.append('no_existing_publisher:'+t)
    if subs.get('/cmd_vel',[]).count('/roboteq_ros2_driver')>1:
        bad.append('driver_consumes_mux')
    return bad


def wait_graph(snapshot, spin_until, clock=time.monotonic, timeout=20):
    """Allow discovery of missing endpoints only; require 3 full samples."""
    deadline=clock()+timeout
    consecutive=0
    history=[]
    while True:
        snap=snapshot()
        checks=graph_checks(*snap)
        missing=[k for k,v in checks.items() if not v]
        conflicts=graph_conflicts(*snap)
        if not history or history[-1]['missing']!=missing or history[-1]['conflicts']!=conflicts:
            history.append(dict(missing=missing,conflicts=conflicts))
        if conflicts:
            raise ValueError('ROS接続競合: '+', '.join(conflicts)+ '; graph='+json.dumps(snap,ensure_ascii=False))
        consecutive=consecutive+1 if not missing else 0
        if consecutive>=3: return snap,history
        if clock()>=deadline:
            raise ValueError('ROS接続不足: '+', '.join(missing or ['stable_samples'])+'; graph='+json.dumps(snap,ensure_ascii=False))
        spin_until(min(deadline,clock()+.5))


def summarize_samples(rows, now_ns):
    # Each item: (source stamp ns, receive stamp ns, parse_drive_status result)
    distinct = len({s for s,_,_ in rows}) == len(rows)
    increasing = all(a[0] < b[0] for a,b in zip(rows,rows[1:]))
    good = all(r['valid'] and r['near_zero_wheel_sample'] and r['zero_driver_command_sample']
               and r['last_stop_request'] in ('false','unknown')
               and 0 < s <= received and received-s <= 500_000_000 for s,received,r in rows)
    return dict(count=len(rows), fresh_stationary=(len(rows)>=3 and distinct and increasing and good
                and 0 <= now_ns-rows[-1][0] <= 500_000_000),
                max_encoder_age_sec=max((r.get('encoder_age_sec',0) for _,_,r in rows),default=None))


def live_audit(plan, expected_map, seconds):
    if os.environ.get('ROS_DOMAIN_ID') != '54' or os.environ.get('ROS_DISTRO') != 'jazzy':
        raise ValueError('explicit ROS Jazzy / domain 54 required')
    from care_patrol.thesis_follower import reviewed_parent, SUPERVISED_RELEASE_REVIEWED
    from care_patrol.real_drive_evidence import parse_drive_status
    if reviewed_parent() != 'd70f22d':
        raise ValueError('wrong parent version')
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
        rows=[]; statuses={}; active_seen=set(); external_stop_seen=[]; malformed=[]; invalid_status=set()
        def drive(msg):
            s=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            matched=[v for v in msg.status if v.name=='roboteq/drive']
            if len(matched)!=1:
                malformed.append('diagnostic status cardinality'); return
            v=matched[0]
            rows.append((s,node.get_clock().now().nanoseconds,
                         parse_drive_status(v.level,((p.key,p.value) for p in v.values))))
        def status(msg, action):
            if any(x.status not in (1,2,3,4,5,6) for x in msg.status_list):
                invalid_status.add(action)
            active=[x.status for x in msg.status_list if x.status in (1,2,3)]
            statuses[action]=active
            if active: active_seen.add(action)
        node.create_subscription(Bool,'/elevator_safety_stop',lambda m:external_stop_seen.append(m.data),qos_profile_sensor_data)
        for a in ACTIONS:
            node.create_subscription(GoalStatusArray,f'/{a}/_action/status',
                lambda m,a=a:status(m,a),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        def spin_until(deadline):
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=min(.1,max(0,deadline-time.monotonic())))
        def call(srv,path,req):
            client=node.create_client(srv,path)
            try:
                if not client.wait_for_service(timeout_sec=2): return None
                f=client.call_async(req)
                until=time.monotonic()+3
                while not f.done() and time.monotonic()<until:
                    rclpy.spin_once(node,timeout_sec=.1)
                return f.result() if f.done() else None
            finally:
                node.destroy_client(client)
        def params(path,names):
            req=GetParameters.Request(); req.names=names
            result=call(GetParameters,path+'/get_parameters',req)
            if result is None or len(result.values)!=len(names): return {}
            out={}
            for name,v in zip(names,result.values):
                key={ParameterType.PARAMETER_BOOL:'bool_value',ParameterType.PARAMETER_DOUBLE:'double_value',
                     ParameterType.PARAMETER_DOUBLE_ARRAY:'double_array_value',ParameterType.PARAMETER_STRING:'string_value'}.get(v.type)
                if key:
                    val=getattr(v,key); out[name]=list(val) if key=='double_array_value' else val
            return out
        def full(name,ns): return ns.rstrip('/')+'/'+name
        topics=['/cmd_vel','/odom','/roboteq/drive_diagnostics','/stop','/cmd_vel_direct','/cmd_vel_teleop',
                '/care_patrol/person/input','/care_patrol/person/status',*[f'/{a}/_action/status' for a in ACTIONS]]
        def snapshot():
            return ([full(n,ns) for n,ns in node.get_node_names_and_namespaces()],
                    {t:[full(e.node_name,e.node_namespace) for e in node.get_publishers_info_by_topic(t)] for t in topics},
                    {t:[full(e.node_name,e.node_namespace) for e in node.get_subscriptions_info_by_topic(t)] for t in topics})
        spin_until(time.monotonic()+3)
        first,graph_history=wait_graph(snapshot,spin_until)
        # Query the ROS parameter BEFORE subscribing: the unmodified driver
        # would otherwise send FF/FS/FM/A merely because of this observer.
        if first[0].count('/roboteq_ros2_driver') != 1 or first[1]['/roboteq/drive_diagnostics'] != ['/roboteq_ros2_driver']:
            raise ValueError('driver identity is ambiguous; no diagnostic subscription created')
        driver=params('/roboteq_ros2_driver',['drive_diagnostics_active_queries','wheel_circumference'])
        if driver.get('drive_diagnostics_active_queries') is not False:
            raise ValueError('passive driver not confirmed; no diagnostic subscription created')
        node.create_subscription(DiagnosticArray,'/roboteq/drive_diagnostics',drive,qos_profile_sensor_data)
        map_params=params('/map_server',['yaml_filename'])
        controller=params('/controller_server',['FollowPath.vx_max','FollowPath.vx_min','FollowPath.wz_max'])
        smoother=params('/velocity_smoother',['max_velocity','min_velocity'])
        lifecycle={}
        for n in ('map_server','amcl','controller_server','planner_server','bt_navigator','velocity_smoother'):
            res=call(GetState,'/'+n+'/get_state',GetState.Request())
            lifecycle[n]=res.current_state.label if res is not None else 'unconfirmed'
        # New observation window; retain earlier active/external stop observations.
        rows.clear(); spin_until(time.monotonic()+seconds)
        last=snapshot(); checks=graph_checks(*last)
        checks['graph_first_sample'] = all(graph_checks(*first).values())
        checks['queries_disabled'] = driver.get('drive_diagnostics_active_queries') is False
        checks['wheel_circumference_known'] = finite(driver.get('wheel_circumference')) and driver['wheel_circumference']>0
        actual=map_params.get('yaml_filename')
        checks['map_parameter_matches'] = bool(actual and Path(actual).resolve()==expected_map.resolve() and expected_map.is_file())
        checks['lifecycle_active'] = all(v=='active' for v in lifecycle.values())
        checks['both_action_status_observed_idle'] = (set(statuses)==set(ACTIONS) and not active_seen
                                                        and not invalid_status and not any(statuses.values()))
        checks['no_external_stop_observed'] = not any(external_stop_seen)
        diag=summarize_samples(rows,node.get_clock().now().nanoseconds)
        checks['fresh_stationary_diagnostics'] = diag['fresh_stationary'] and not malformed
        # Configured values are reported, NOT modified or interpreted as a measured speed bound.
        return dict(plan=plan,checks=checks,graph_discovery=graph_history,nodes=last[0],publishers=last[1],subscribers=last[2],
                    driver=driver,map=map_params,lifecycle=lifecycle,controller=controller,smoother=smoother,
                    diagnostics=diag,malformed=malformed,action_status=statuses,active_goal_seen=sorted(active_seen),
                    invalid_action_status_seen=sorted(invalid_status),
                    external_stop_samples=len(external_stop_seen),release_gate=SUPERVISED_RELEASE_REVIEWED,
                    motion_authorized=False,notes=['DDS discovery is not a safety interlock.',
                    'Missing action status is unconfirmed, not idle; map parameter is not loaded-map proof.',
                    'Physical stop, mux arbitration, camera, TF/scan stability and approved speed remain onsite checks.'])
    finally:
        if node is not None: node.destroy_node()
        rclpy.try_shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--waypoints',required=True,type=Path)
    p.add_argument('--mode',choices=('to_pose','through_poses'),default='to_pose')
    p.add_argument('--start-index',type=int,default=1)
    p.add_argument('--switch-distance',type=float)
    p.add_argument('--loop',action='store_true')
    p.add_argument('--base-frame',default='robot/base_footprint')
    p.add_argument('--ignore-terminal-map-change',action='store_true')
    p.add_argument('--check-live',action='store_true',help='read-only ROS audit; requires physical isolation and no motion goals')
    p.add_argument('--expected-map',type=Path)
    p.add_argument('--seconds',type=int,default=5)
    p.add_argument('--report',type=Path)
    a=p.parse_args()
    try:
        d=a.switch_distance if a.switch_distance is not None else (1.0 if a.mode=='to_pose' else 6.0)
        plan=route_plan(a.waypoints,a.mode,a.start_index,d,a.loop,a.base_frame,a.ignore_terminal_map_change)
        if not a.check_live:
            print(json.dumps(plan,indent=2,ensure_ascii=False)); return 0
        if a.expected_map is None or not 3<=a.seconds<=30: p.error('--expected-map and 3–30 seconds required for audit')
        print('接続確認のみ（走行・停止解除なし）。駆動遮断を維持してください。',flush=True)
        report=live_audit(plan,a.expected_map,a.seconds)
        if a.report:
            a.report.write_text(json.dumps(report,indent=2,ensure_ascii=False))
            failed=[k for k,v in report['checks'].items() if not v]
            print('監査: '+str(len(report['checks'])-len(failed))+'/'+str(len(report['checks']))+' 合格')
            if failed: print('未合格: '+', '.join(failed))
            print('詳細ログ:',a.report)
        else:
            print(json.dumps(report,indent=2,ensure_ascii=False))
        return 0 if all(report['checks'].values()) else 2
    except (ValueError,OSError,RuntimeError,ImportError) as e:
        print(f'AUDIT BLOCKED: {e}',file=sys.stderr); return 2

if __name__=='__main__': raise SystemExit(main())
