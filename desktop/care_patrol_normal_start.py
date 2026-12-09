#!/usr/bin/env python3
"""Separate thesis startup helper. Default: offline check; no ROS/motion.
Existing Launcher2, packages, configs and patrol release remain unchanged.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HOME = Path.home()
DL = HOME / 'Downloads'
RENYA = HOME / 'robotbase_ws_renya'
DRIVER = HOME / 'roboteq-diagnostic-trial.EZSWdo'
RELEASE = DL / 'care_patrol_camera3_release.lunmq69z'
PATROL = Path(__file__).resolve().parent / 'care_patrol_full_one_confirm.py'
MAP = RENYA / 'maps_waypoints/maps/15F-0821.yaml'
LOW = DL / 'care_patrol_nav2_low_speed.yaml'
ROUTE = RENYA / 'maps_waypoints/waypoints/15F-0821-rouka.yaml'


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def offline():
    import yaml
    for p in [Path('/opt/ros/jazzy/setup.bash'), RENYA/'install/setup.bash',
              DRIVER/'ws/install/local_setup.bash', DRIVER/'roboteq-trial.yaml',
              LOW, MAP, ROUTE, PATROL, RELEASE/'release.json']:
        require(p.is_file(), f'ファイルなし: {p}')
    require(digest(PATROL)=='a3f0edfc346da0dbac50c5cf6c2b2ce701cf03833b9745b2dff7e4d282be06bb', '全経路版のファイル不一致')
    require(digest(ROUTE)=='942fb3103fdce7a341b81cd7714a72db8def02b3ee2436c71fe6dd9c2eed6833', '経路が変更されています')
    require(digest(RELEASE/'release.json')=='3645d69f8051f1f0bc6b55aff6620e52868d949e4c72a4fb65dc44abf8b9813b', '成功版のmanifest不一致')
    manifest=json.loads((RELEASE/'release.json').read_text())
    for name,p in manifest['files'].items():
        require(digest(Path(p))==manifest['sha256'][name], f'成功版のファイル不一致: {name}')
    def parameters(p):
        data=yaml.safe_load(p.read_text())
        def walk(obj):
            if isinstance(obj, dict):
                for k,v in obj.items():
                    if k=='ros__parameters' and isinstance(v,dict):
                        yield v
                    else:
                        yield from walk(v)
        return list(walk(data))
    ds=parameters(DRIVER/'roboteq-trial.yaml')
    drv=[x for x in ds if 'drive_diagnostics_active_queries' in x]
    require(len(drv)==1 and drv[0]['drive_diagnostics_active_queries'] is False
            and drv[0].get('wheel_circumference')==0.6283, 'Roboteq試験設定不一致')
    ns=parameters(LOW)
    ctrl=[x['FollowPath'] for x in ns if isinstance(x.get('FollowPath'),dict) and 'vx_max' in x['FollowPath']]
    sm=[x for x in ns if 'max_velocity' in x and 'min_velocity' in x]
    require(len(ctrl)==1 and 0<ctrl[0]['vx_max']<=.15 and -.15<=ctrl[0]['vx_min']<=0
            and 0<ctrl[0]['wz_max']<=.9, 'Nav2低速設定不一致')
    require(len(sm)==1 and len(sm[0]['max_velocity'])==len(sm[0]['min_velocity'])==3, 'smoother設定不一致')
    hi,lo=sm[0]['max_velocity'],sm[0]['min_velocity']
    require(0<hi[0]<=.15 and -.15<=lo[0]<=0 and hi[1]==lo[1]==0 and 0<hi[2]<=.9 and -.9<=lo[2]<=0, 'smoother速度設定不一致')


def shell_command(kind):
    # Driver overlay is loaded only in the Roboteq child, not in normal Launcher2.
    common='set -eo pipefail; source /opt/ros/jazzy/setup.bash; source "$HOME/robotbase_ws_renya/install/setup.bash"; export ROS_DOMAIN_ID=54 ROBOTBASE_TF_PREFIX=robot; '
    if kind=='driver':
        return common+'source "$HOME/roboteq-diagnostic-trial.EZSWdo/ws/install/local_setup.bash"; exec ros2 launch robotbase_bringup roboteq.launch.py params_file:="$HOME/roboteq-diagnostic-trial.EZSWdo/roboteq-trial.yaml" pub_odom_tf:=false tf_prefix:=robot'
    if kind=='nav2':
        return common+'exec ros2 launch robotbase_bringup nav2.launch.py use_sim_time:=false localization:=amcl map:="$HOME/robotbase_ws_renya/maps_waypoints/maps/15F-0821.yaml" params_file:="$HOME/Downloads/care_patrol_nav2_low_speed.yaml" tf_prefix:=robot odom_topic:=/odom/filtered'
    if kind=='graph':
        return common+'exec ros2 node list --no-daemon --spin-time 4'
    raise ValueError(kind)


def local_conflicts():
    # Supplement ROS discovery with process checks; neither proves exclusivity.
    hits=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdecimal():
            continue
        try:
            args=(p/'cmdline').read_bytes().split(b'\0')
        except (OSError,PermissionError):
            continue
        names=[os.path.basename(os.fsdecode(a)) for a in args if a]
        if any(n in {'roboteq_ros2_driver','roboteq.launch.py','nav2.launch.py','bt_navigator','controller_server','care_patrol_follower','camera_terminal.py','robotbase_keyop_v2','waypoint_follow','waypoint_follow.sh'} for n in names):
            hits.append(p.name)
    return hits


def base():
    require(sys.stdin.isatty(), '対話端末で起動してください')
    print('卒研用のRoboteqとNav2だけを起動します。通常Launcher2ではこの2項目を起動しないでください。')
    print('独立した駆動遮断を維持し、責任者が外部Goal・Keyop・既存Roboteq/Nav2の停止を確認した場合のみ開始。')
    require(input('確認済みなら 1、終了は Enter: ').strip()=='1','起動中止')
    require(not local_conflicts(),'既存Roboteq/Nav2/Follower/Keyopのプロセスあり。二重起動しません')
    graph=subprocess.run(['bash','-c',shell_command('graph')],capture_output=True,text=True,timeout=20)
    require(graph.returncode==0,'ROS接続確認に失敗: '+graph.stderr[-400:])
    nodes={x.strip() for x in graph.stdout.splitlines() if x.startswith('/')}
    require({'/twist_mux','/ekf_node'}<=nodes,'先に通常Launcher2でtwist_muxとsensor fusionを起動してください')
    blocked={'/roboteq_ros2_driver','/bt_navigator','/controller_server','/map_server','/amcl','/planner_server','/velocity_smoother','/waypoint_follower','/koko_waypoint_follower','/care_patrol_follower','/robotbase_keyop_v2'}
    require(not(nodes&blocked),'既存ノードあり: '+', '.join(sorted(nodes&blocked)))
    require(not local_conflicts(),'起動直前に競合プロセスを検出')
    out=DL/('care_patrol_base_'+time.strftime('%Y%m%d_%H%M%S'))
    out.mkdir(mode=0o700)
    procs=[]
    handles=[]
    old={}
    stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    try:
        for sig in (signal.SIGINT,signal.SIGTERM): old[sig]=signal.signal(sig,stop)
        for kind in ('driver','nav2'):
            if stopping: break
            f=(out/(kind+'.log')).open('wb'); handles.append(f)
            p=subprocess.Popen(['bash','-c',shell_command(kind)],stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            procs.append((kind,p))
            print(f'{kind}: 起動要求済み（正常動作は未確認）',flush=True)
            time.sleep(2)
            require(not stopping and p.poll() is None, f'{kind} の起動中断。ログ: {out}')
        print('起動ログ:',out,flush=True)
        print('RVizで地図・自己位置を確認してください。卒研巡回は別の端末から起動します。',flush=True)
        print('終了時は先に巡回終了・独立した駆動遮断を確認し、その後この端末で Ctrl+C。',flush=True)
        while not stopping:
            dead=[kind for kind,p in procs if p.poll() is not None]
            if dead: raise RuntimeError('基盤プロセス終了: '+', '.join(dead)+'。独立停止を確認してください。')
            time.sleep(.3)
    finally:
        # Do not kill arbitrary processes or clear stop requests. Only signal
        # the two launch parents we started, Nav2 first, then Roboteq.
        for kind,p in reversed(procs):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try: p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    print(f'{kind}: 終了未確認 PID={p.pid}。現場で独立停止と終了を確認してください。',file=sys.stderr)
                    # Do not shut down Roboteq underneath an undrained Nav2.
                    break
        for f in handles: f.close()
        for sig,handler in old.items(): signal.signal(sig,handler)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['check','base','patrol'],nargs='?',default='check')
    p.add_argument('--loop',action='store_true')
    a=p.parse_args()
    offline()
    if a.mode=='check':
        print('次回用ファイル照合 OK（ROS起動なし・走行なし）')
        return 0
    if a.mode=='base':
        require(not a.loop,'--loop は patrol のみ')
        base(); return 0
    # Existing full-route launcher keeps its actual review, speed, stop,
    # action-status and graph gates; never relay a new approval here.
    print('通常の自己位置設定と駆動遮断・責任者確認を維持してください。')
    return subprocess.call([sys.executable,str(PATROL),'--run']+(['--loop'] if a.loop else []))

if __name__=='__main__':
    try: raise SystemExit(main())
    except (RuntimeError,OSError,ValueError,KeyError,subprocess.SubprocessError) as e:
        print('中断:',e,file=sys.stderr); raise SystemExit(2)
