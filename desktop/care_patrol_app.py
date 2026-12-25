#!/usr/bin/env python3
"""卒研巡回アプリ（起動・操作のみ）。既存実車成功版の制御を変更しない。
現場でレビューしてから使用。GUIを開くだけではROS起動・Goal送信なし。
"""
import argparse
import codecs
import errno
import fcntl
import hashlib
import json
import os
from pathlib import Path
import pty
import queue
import re
import runpy
import signal
import subprocess
import sys
import tempfile
import termios
import threading
import time

HOME = Path.home()
DL = HOME / 'Downloads'
ROOT = DL / 'care_patrol_camera3_release.lunmq69z'
CODE = Path(__file__).resolve().parent
LAUNCHER = CODE / 'launcher'
NORMAL = CODE / 'care_patrol_normal_start.py'
FULL = CODE / 'care_patrol_full_one_confirm.py'
PROBE = CODE / 'care_patrol_nav2_isolated_check.py'
RENYA = HOME / 'robotbase_ws_renya'
STATE = HOME / '.local/state/care_patrol_app'
HASHES = {
    NORMAL: 'c6ebaa5b655b8bcd780ed738ac136f371ee01cc23f6c2220e6f52f3846d4a6e7',
    FULL: 'a3f0edfc346da0dbac50c5cf6c2b2ce701cf03833b9745b2dff7e4d282be06bb',
    PROBE: '8dfc2a4c930f797b62a44a11749c64487c83d18c842336079380fca70229302f',
    LAUNCHER/'check_autonomy.py': '7aad44cb47fb372902130acb146a822732d9671664e6f5205801973558169cab',
    LAUNCHER/'start_review.py': '831da58d39dbb9cb6cb3c3f0870f6d67ea12941768db39baeea6e5e2c3cbe1fb',
    LAUNCHER/'start.sh': 'b4762184503068b11c3a4905a1942a0c397c725c34374667fbdf04b51165df0e',
    ROOT/'release.json': '3645d69f8051f1f0bc6b55aff6620e52868d949e4c72a4fb65dc44abf8b9813b',
}
PROMPTS = {
    'base': '確認済みなら 1、終了は Enter: ',
    'probe': '責任者が上記の独立駆動遮断・試験条件を確認済みなら 1、未確認なら Enter: ',
    'patrol': '承認記録を入力して開始（空欄で中止）: ',
}
LABELS = {
    'waiting': '起動準備中', 'running': '巡回中', 'stopping': '人物検知・停止確認中',
    'held': '停止確認済み', 'resuming': '再開処理中', 'vision_wait': '停止保持中・推論回復待ち',
    'fault': '異常終了',
}
CHECK_NAMES = {
    'fresh_stationary_diagnostics': '停止状態・車輪情報の確認に失敗。前回停止保持の場合は駆動遮断のまま通常のKeyop復旧を実施し、Keyopを終了。',
    'both_action_status_observed_idle': 'Nav2のGoal状態が未確認。接続準備から確認してください。',
    'no_existing_follower_or_guard': '別の巡回プログラムが起動しています。',
    'no_existing_publisher:/cmd_vel_teleop': 'Keyopなどの手動操作が起動しています。',
    'graph_first_sample': 'ROS接続の安定確認に失敗しました。',
    'queries_disabled': '修正版Roboteqが確認できません。',
    'lifecycle_active': 'Nav2の起動が完了していません。',
    'map_parameter_matches': '地図設定が一致しません。',
    'no_external_stop_observed': '外部停止要求を検出しました。',
}

def verify_inputs():
    for path, expected in HASHES.items():
        if not path.is_file():
            raise RuntimeError('必要なファイルがありません: '+str(path))
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise RuntimeError('レビュー済みファイルと不一致: '+str(path))
    # Exact existing startup validation; checks passive driver, low speed,
    # map/model/route and manifest files without ROS actions or writes.
    runpy.run_path(str(NORMAL))['offline']()


def valid_record(s):
    return bool(s.strip()) and len(s) <= 200 and all(c.isprintable() and c not in '\r\n' for c in s)


def classify_audit(r):
    checks = r.get('checks', {})
    if not checks or any(type(v) is not bool for v in checks.values()):
        return 'blocked', ['監査結果が不完全です。']
    failed = [k for k,v in checks.items() if v is not True]
    if r.get('release_gate') is not True:
        return 'blocked', ['承認済みリリースを確認できません。']
    if not failed:
        return 'ready', []
    # Empty/missing statuses are not evidence of idle. A separate, explicitly
    # authorized, physically isolated test may acquire the missing evidence.
    if (failed == ['both_action_status_observed_idle'] and r.get('active_goal_seen') == []
            and r.get('invalid_action_status_seen') == [] and isinstance(r.get('action_status'),dict)
            and not any(r['action_status'].values())
            and set(r['action_status']) < {'navigate_to_pose','navigate_through_poses'}):
        return 'probe', ['Nav2起動直後のGoal状態が未受信です。']
    return 'blocked', [CHECK_NAMES.get(k,k) for k in failed]


def audit_worker(out):
    verify_inputs()
    sys.path.insert(0,str(LAUNCHER))
    from check_autonomy import route_plan, live_audit
    from start_review import validate_report
    route = RENYA/'maps_waypoints/waypoints/15F-0821-rouka.yaml'
    mp = RENYA/'maps_waypoints/maps/15F-0821.yaml'
    plan = route_plan(route,'to_pose',1,1.,False,'robot/base_footprint',True)
    report = live_audit(plan,mp,5)
    Path(out).write_text(json.dumps(report,ensure_ascii=False,indent=2))
    state, messages = classify_audit(report)
    if state == 'ready':
        try: validate_report(report,.9)
        except (ValueError,RuntimeError,KeyError,TypeError) as e:
            state,messages='blocked',[str(e)]
    print('APP_AUDIT='+json.dumps(dict(state=state,messages=messages),ensure_ascii=False),flush=True)
    return 0 if state != 'blocked' else 2


def audit_cmd(path):
    shell = '''set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/robotbase_ws_renya/install/setup.bash"
source "$HOME/roboteq-diagnostic-trial.EZSWdo/ws/install/local_setup.bash"
source "$HOME/Downloads/care_patrol_camera3_release.lunmq69z/install/local_setup.bash"
export ROS_DOMAIN_ID=54 CARE_PATROL_RENYA_V4=1 ROBOTBASE_TF_PREFIX=robot
exec python3 -B "$1" --audit-worker "$2"
'''
    return ['bash','-c',shell,'care-patrol-audit',str(Path(__file__).resolve()),str(path)]


class Session:
    """Own exactly one private tty and child group. UI never reads shared stdin.
    No automatic retry of approval, resume or stop commands.
    """
    def __init__(self, kind, cmd, log, events, answer=None):
        self.kind, self.events, self.log = kind,events,Path(log)
        self.answer = answer
        self.prompt_seen = False
        self.master = None
        self.proc = None
        self.lock = threading.Lock()
        self.cancelled = False
        self.closed = False
        master, slave = pty.openpty()
        try:
            attrs = termios.tcgetattr(slave)
            attrs[3] &= ~(termios.ECHO | termios.ECHONL)
            termios.tcsetattr(slave,termios.TCSANOW,attrs)
            self.proc = subprocess.Popen(cmd,stdin=slave,stdout=slave,stderr=slave,
                                         start_new_session=True,close_fds=True)
            self.master = master
        except BaseException:
            os.close(master)
            raise
        finally: os.close(slave)
        threading.Thread(target=self.read,daemon=True).start()

    def send(self, text):
        if '\n' in text or '\r' in text or not text.isprintable():
            raise ValueError('invalid tty input')
        with self.lock:
            if self.closed or self.cancelled or self.proc.poll() is not None:
                return False
            os.write(self.master,(text+'\n').encode())
            return True

    def abort(self):
        # Explicit operator action only. No force-kill or stop unlock.
        with self.lock:
            self.cancelled = True
            if self.proc.poll() is None:
                try: os.killpg(self.proc.pid,signal.SIGINT)
                except ProcessLookupError: pass

    def read(self):
        decoder=codecs.getincrementaldecoder('utf-8')('replace')
        buf=''; err=None
        try:
            with self.log.open('wb') as f:
                while True:
                    try: data=os.read(self.master,4096)
                    except OSError as e:
                        if e.errno==errno.EIO: break
                        raise
                    if not data: break
                    f.write(data); f.flush()
                    chunk=decoder.decode(data).replace('\r','')
                    buf+=chunk
                    if self.kind == 'run':
                        if not self.prompt_seen and 'GUIによる現場確認を待機: ' in buf:
                            self.prompt_seen = True
                            self.events.put((self, 'isolation', None))
                        elif self.prompt_seen and 'confirmed by supervisor? Type APPROVED: ' in buf:
                            buf = buf.split('confirmed by supervisor? Type APPROVED: ', 1)[1]
                            self.events.put((self, 'approval', None))
                    prompt=PROMPTS.get(self.kind)
                    if prompt and not self.prompt_seen and prompt in buf:
                        self.prompt_seen=True
                        # With tty echo disabled the prompt and the first output
                        # after input may share a line. Strip only the matched
                        # prompt for parsing, keeping the raw bytes in the log.
                        buf=buf.replace(prompt,'',1)
                        if self.answer is not None and self.send(self.answer):
                            self.events.put((self,'notice','現場確認を引き継ぎました。'))
                    while '\n' in buf:
                        line,buf=buf.split('\n',1)
                        self.events.put((self,'line',line))
                buf+=decoder.decode(b'',final=True)
                if buf: self.events.put((self,'line',buf))
        except Exception as e:
            err=str(e); self.events.put((self,'io_error',err))
        finally:
            # An I/O failure is not proof of process termination. Wait without
            # declaring completion; GUI keeps the explicit abort action available.
            rc=self.proc.wait()
            with self.lock:
                self.closed=True
                os.close(self.master)
            # For patrol/probe, a surviving process in the group means cleanup
            # is unconfirmed. Base launch children have their own sessions and
            # are handled by the existing base script.
            remaining=False
            try: os.killpg(self.proc.pid,0); remaining=True
            except ProcessLookupError: pass
            except PermissionError: remaining=True
            self.events.put((self,'exit',dict(code=rc,remaining=remaining,io_error=err)))


class RunState:
    def __init__(self):
        self.phase='waiting'; self.stops=0; self.resumes=0; self.wp='–'
        self.pending=False; self.exiting=False; self.camera_ready=False
        self.feedback=''; self.fault=False; self.drained=False
        self.summary={}

    def line(self,line):
        # Parse the unchanged camera's exact human-readable status lines.
        # These are display hints only; camera/Follower still authorize C.
        m=re.search(r'\[WP:(\d+)\] (\d+)/30 goal=',line)
        if m: self.wp=m.group(1)
        m=re.search(r'停止 (\d+)回 / 再開 (\d+)回 \| Q \+ Enter: 終了',line)
        if m:
            self.camera_ready=True
            self.stops,self.resumes=map(int,m.groups())
            for prefix,phase in [('起動準備中','waiting'),('巡回中','running'),('人物検知・停止確認中','stopping'),('停止確認済み','held'),('停止保持中','vision_wait'),('再開処理中','resuming'),('異常終了','fault')]:
                if line.startswith(prefix):
                    self.phase=phase
                    if phase in ('running','fault'):
                        self.pending=False
                    if phase=='running': self.feedback=''
                    if phase=='fault': self.fault=True
                    break
        if line.startswith('再開不可:'):
            self.pending=False; self.feedback=line
        if line.startswith('再開要求を送信しました'):
            self.feedback='再開要求を送信済み・受付待ち'
        if 'completion result:' in line and 'completion result: accepted' not in line:
            self.pending=False; self.feedback='再開要求が拒否されました。詳細ログを確認してください。'
        if line.startswith('異常終了:') or 'BLOCKED:' in line:
            self.fault=True; self.phase='fault'; self.feedback=line
        if 'all owned goals drained; stop lock retained' in line: self.drained=True
        m=re.match(r'\s*"(end_reason|fault_reason|cleanup_failed|trial_passed|operator_exit_acknowledged)":\s*(.*?)[,]?\s*$',line)
        if m:
            try: self.summary[m[1]]=json.loads(m[2].rstrip(','))
            except ValueError: pass

    @property
    def can_resume(self):
        return self.camera_ready and self.phase=='held' and not (self.pending or self.exiting or self.fault)



def install():
    # Desktop entry follows this Git checkout, not a copied stale script.
    target=Path(__file__).resolve()
    ctl=target.parents[1]/'tools'/'staff_notify_ctl.py'
    apps=HOME/'.local/share/applications'; apps.mkdir(parents=True,exist_ok=True)
    # Standard desktop entry. No global changes, no auto-run at login.
    def quote(s): return '"'+str(s).replace('\\','\\\\').replace('"','\\"').replace('$','\\$').replace('`','\\`').replace('%','%%')+'"'
    desktop=apps/'care-patrol-thesis.desktop'
    desktop.write_text('[Desktop Entry]\nType=Application\nName=ココ介護\nExec='+quote(sys.executable)+' '+quote(ctl)+' run-app -- '+quote(sys.executable)+' '+quote(target)+' --external-base\nIcon=applications-science\nTerminal=false\nCategories=Science;\n')
    print('アプリ登録完了: ココ介護',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install',action='store_true'); p.add_argument('--audit-worker')
    p.add_argument('--external-base',dest='external_base',action='store_true',default=True)
    args=p.parse_args()
    if args.audit_worker: return audit_worker(args.audit_worker)
    if args.install:
        install()
        return 0
    import tkinter as tk
    STATE.mkdir(parents=True,exist_ok=True,mode=0o700)
    with (STATE/'instance.lock').open('a') as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: raise RuntimeError('すでにアプリが起動しています。')
        root=tk.Tk()
        from external_patrol import ExternalApp
        ExternalApp(root)
        root.mainloop()
    return 0

if __name__=='__main__':
    try: raise SystemExit(main())
    except Exception as e:
        print('中断:',e,file=sys.stderr,flush=True); raise SystemExit(2)
