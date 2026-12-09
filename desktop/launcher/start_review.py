"""Review candidate: one terminal supervises the reviewed Follower and Camera.
Never changes an approval gate or starts the drive stack.
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time


def require(condition, text):
    if not condition:
        raise ValueError(text)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_file(path, expected):
    require(path.is_file() and isinstance(expected, str) and digest(path) == expected,
            f'unreviewed file: {path}')
    return path


def validate_report(report, max_yaw=.9):
    checks = report['checks']
    require(bool(checks) and all(v is True for v in checks.values()),
            'live audit incomplete: ' + ', '.join(k for k,v in checks.items() if v is not True))
    require(report['release_gate'] is True, 'installed release gate is closed')
    require(report['driver']['drive_diagnostics_active_queries'] is False,
            'passive Roboteq required')
    require(report['driver']['wheel_circumference'] == 0.6283, 'unexpected wheel calibration')
    vx = report['controller']['FollowPath.vx_max']
    reverse = report['controller']['FollowPath.vx_min']
    yaw = report['controller']['FollowPath.wz_max']
    maxv = report['smoother']['max_velocity']
    minv = report['smoother']['min_velocity']
    require(all(type(v) in (int,float) and math.isfinite(v) for v in [vx,reverse,yaw,max_yaw,*maxv,*minv]), 'invalid speed settings')
    require(0 < max_yaw <= .9 and 0 < vx <= .15 and -.15 <= reverse <= 0 and 0 < yaw <= max_yaw and
            len(maxv)==len(minv)==3 and 0 < maxv[0] <= .15 and -.15 <= minv[0] <= 0 and
            maxv[1] == minv[1] == 0 and 0 < maxv[2] <= max_yaw and -max_yaw <= minv[2] <= 0,
            'initial speed settings not confirmed')


def commands(root, cfg, paths, out):
    p = cfg['plan']
    cmd = [str(paths['follower_executable']), '--supervised', '--approve-existing-drive',
           '--namespace', '/care_patrol', '--waypoints', str(paths['route']),
           '--mode', p['mode'], '--start-index', str(p['start_index']),
           '--switch-distance', str(p['switch_distance']), '--base-frame', 'robot/base_footprint']
    if p['loop']:
        cmd.append('--loop')
    if p['ignore_terminal_map_change']:
        cmd.append('--ignore-terminal-map-change')
    cam = [str(Path.home()/'venvs/person_search/bin/python'), '-B', str(paths['camera']),
           '--trial', 'supervised', '--namespace', '/care_patrol', '--terminal',
           '--camera', cfg['camera_device'], '--model', str(paths['model']),
           '--output', str(out/'evidence')]
    return cmd,cam


def supervise(follower, camera, out):
    # Follower consumes its own unmodified local approval prompt. Camera is not
    # allowed to read the same terminal before Follower has loaded the route.
    loaded = threading.Event()
    stopping = threading.Event()
    children = []
    previous = {}
    def stop(_sig, _frame):
        stopping.set()
    def log_stream(proc):
        tail = b''
        with (out/'follower.log').open('wb') as log:
            while True:
                chunk = os.read(proc.stdout.fileno(), 4096)
                if not chunk:
                    break
                log.write(chunk); log.flush()
                sys.stdout.buffer.write(chunk); sys.stdout.buffer.flush()
                tail = (tail + chunk)[-8192:]
                if b'Loaded ' in tail and b'waypoints from' in tail:
                    loaded.set()
    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.signal(sig, stop)
        f = subprocess.Popen(follower, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        children.append(f)
        reader=threading.Thread(target=log_stream,args=(f,),daemon=True); reader.start()
        deadline = time.monotonic()+90
        while not loaded.wait(.1):
            if stopping.is_set() or f.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('Follower startup/approval not completed')
        require(f.poll() is None and not stopping.is_set(), 'Follower stopped before camera startup')
        c = subprocess.Popen(camera)
        children.append(c)
        while not stopping.wait(.1) and f.poll() is None and c.poll() is None:
            pass
    finally:
        # Request orderly Follower drain on ANY exit. No automatic SIGKILL or
        # unlock; a timeout is a fault requiring independent physical stop.
        for proc in children:
            if proc.poll() is None:
                proc.terminate()
        pending = []
        for proc in children:
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                pending.append(proc.pid)
        for sig,handler in previous.items():
            signal.signal(sig,handler)
        if pending:
            raise RuntimeError(f'cleanup unconfirmed; independent stop required; remaining PID {pending}')
    return 0 if len(children)==2 and all(p.returncode==0 for p in children) else 2


def main(root):
    cfg = json.loads((root/'release.json').read_text())
    require(isinstance(cfg.get('review_record'),str) and bool(cfg['review_record'].strip()),
            'separate review record required (not a self-approval)')
    from care_patrol.thesis_follower import SUPERVISED_RELEASE_REVIEWED, reviewed_parent
    # Never change this gate. The currently installed trial stops here.
    require(SUPERVISED_RELEASE_REVIEWED is True, '実機承認ゲートが閉じています。現行候補では走行不可')
    require(reviewed_parent()=='d70f22d', 'unreviewed Renya parent')
    hashes = cfg['sha256']
    paths = {k: Path(cfg['files'][k]).resolve() for k in
             ('camera','route','map','model','follower_executable')}
    for name in ('thesis_follower','thesis_protocol','person_stop_guard','real_drive_evidence'):
        path=Path(importlib.util.find_spec('care_patrol.'+name).origin).resolve()
        require(path.is_relative_to(root/'install'), 'wrong installed release: '+str(path))
        paths[name]=path
    require(paths['follower_executable'].is_relative_to(root/'install') and
            paths['camera'].is_relative_to(root), 'wrong release executable or camera')
    for name,path in paths.items():
        verify_file(path,hashes[name])
    require(os.access(paths['follower_executable'],os.X_OK), 'Follower executable missing')
    p=cfg['plan']
    require(type(p['loop']) is bool and type(p['ignore_terminal_map_change']) is bool,
            'invalid route options')
    # Initial trial is a separately approved short, non-looping route. No
    # implicit selection of the full 30-waypoint route for the first drive.
    require(p['loop'] is False, 'initial trial must not loop')
    require(Path(cfg['camera_device']).is_char_device(), 'C920 not connected')
    from check_autonomy import route_plan, live_audit
    plan=route_plan(paths['route'],p['mode'],p['start_index'],p['switch_distance'],
                    p['loop'],'robot/base_footprint',p['ignore_terminal_map_change'])
    require(sys.stdin.isatty(), 'interactive terminal required')
    require(input('物理隔離・駆動遮断・Goal停止を現場責任者が確認済みなら ISOLATED: ')=='ISOLATED',
            'isolated preflight not confirmed')
    report=live_audit(plan,paths['map'],5)
    # Additional reviewed release requirements (actual velocity, map,
    # physical stop and route) are not proven by this read-only audit.
    out=Path.home()/'Downloads'/('care_patrol_run_'+time.strftime('%Y%m%d_%H%M%S'))
    out.mkdir(mode=0o700,exist_ok=False)
    (out/'audit.json').write_text(json.dumps(report,indent=2))
    print('監査ログ:',out,flush=True)
    validate_report(report,cfg['approved_max_yaw_rad_s'])
    os.environ['PYTHONPATH']=str(root/'repo/tools')+os.pathsep+os.environ.get('PYTHONPATH','')
    f,c=commands(root,cfg,paths,out)
    return supervise(f,c,out)


if __name__=='__main__':
    try:
        parser=argparse.ArgumentParser(description=__doc__)
        parser.add_argument('release',type=Path)
        args=parser.parse_args()
        raise SystemExit(main(args.release.resolve()))
    except (ValueError,RuntimeError,OSError,KeyError,ImportError,TypeError) as exc:
        print('BLOCKED:',exc,file=sys.stderr)
        raise SystemExit(2)
