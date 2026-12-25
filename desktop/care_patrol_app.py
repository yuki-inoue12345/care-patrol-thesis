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


class App:
    def __init__(self,root,external_base=False):
        self.external_base=external_base
        import tkinter as tk
        from tkinter import ttk, messagebox
        self.tk,self.ttk,self.mb=tk,ttk,messagebox
        self.root=root; self.events=queue.Queue(); self.base=None; self.job=None
        self.audit_state='unknown'; self.audit_result=None; self.probe_ok=False
        self.base_ready=False; self.unclean=False; self.run=RunState(); self.deadline=None; self.after_probe=False
        self.key_down=set(); self.key_release={}; self.run_dir=None; self._qr_win=None; self._qr_loading=False
        self.logdir=Path(tempfile.mkdtemp(prefix=time.strftime('%Y%m%d_%H%M%S_'),dir=self.state_dir()))
        self.status=tk.StringVar(value='Launcher2で自律移動の準備をしてください。')
        self.phase=tk.StringVar(value='未起動'); self.counters=tk.StringVar(value='WP – / 30　停止 0回　再開 0回')
        self.hint=tk.StringVar(value='起動するだけでは車体は動きません。')
        self.record=tk.StringVar(); self.loop=tk.BooleanVar(value=False)
        root.title('ココ介護'); root.geometry('780x620'); root.minsize(660,540)
        style=ttk.Style(root); style.configure('Big.TButton',font=('Sans',13),padding=10)
        style.configure('Title.TLabel',font=('Sans',22,'bold')); style.configure('Status.TLabel',font=('Sans',19,'bold'))
        f=ttk.Frame(root,padding=20); f.pack(fill='both',expand=True)
        ttk.Label(f,text='ココ介護',style='Title.TLabel').pack(anchor='w')
        ttk.Label(f,text='15F / 全30地点 / 実験用低速 ±0.15 m/s',foreground='#555555').pack(anchor='w',pady=(0,16))
        self.basebtn=ttk.Button(f,text='① 卒研用Roboteq・Nav2起動',command=self.start_base,style='Big.TButton')
        if not self.external_base: self.basebtn.pack(fill='x')
        ttk.Label(f,text=('外部で承認済み低速基盤を起動し、RVizで自己位置を設定してください。通常版のままでは未対応です。' if self.external_base else 'センサー・Sensor Fusion・RVizは通常のLauncher2。すでに卒研用基盤を起動済みなら①は不要。'),wraplength=720).pack(anchor='w',pady=6)
        self.prepbtn=ttk.Button(f,text='接続準備（自動確認）' if self.external_base else '② 接続準備（自動確認）',command=self.prepare,style='Big.TButton'); self.prepbtn.pack(fill='x')
        ttk.Label(f,textvariable=self.status,wraplength=720).pack(anchor='w',pady=8)
        row=ttk.Frame(f); row.pack(fill='x')
        ttk.Label(row,text='承認記録').pack(side='left'); self.entry=ttk.Entry(row,textvariable=self.record,width=20); self.entry.pack(side='left',padx=8)
        self.loopbox=ttk.Checkbutton(row,text='連続周回（未選択は1周）',variable=self.loop); self.loopbox.pack(side='left')
        self.startbtn=ttk.Button(f,text='巡回開始' if self.external_base else '③ 巡回開始',command=self.start_patrol,style='Big.TButton'); self.startbtn.pack(fill='x',pady=(8,12))
        ttk.Separator(f).pack(fill='x')
        ttk.Label(f,textvariable=self.phase,style='Status.TLabel').pack(anchor='w',pady=(12,3))
        ttk.Label(f,textvariable=self.counters,font=('Sans',13)).pack(anchor='w')
        ttk.Label(f,textvariable=self.hint,wraplength=720).pack(anchor='w',pady=8)
        row=ttk.Frame(f); row.pack(fill='x')
        self.resumebtn=ttk.Button(row,text='再開要求 (C)',style='Big.TButton',command=self.resume); self.resumebtn.pack(side='left',fill='x',expand=True,padx=(0,6))
        self.endbtn=ttk.Button(row,text='巡回終了 (Q)',style='Big.TButton',command=self.end); self.endbtn.pack(side='left',fill='x',expand=True,padx=(6,0))
        row=ttk.Frame(f); row.pack(fill='x',pady=10)
        self.abortbtn=ttk.Button(row,text='中止（駆動遮断後）',command=self.abort); self.abortbtn.pack(side='left')
        self.stopbasebtn=ttk.Button(row,text='基盤終了',command=self.stop_base)
        if not self.external_base: self.stopbasebtn.pack(side='left',padx=8)
        ttk.Button(row,text='詳細ログ',command=self.open_log).pack(side='right')
        self.qrbtn=ttk.Button(row,text='職員用QRコード',command=self.open_staff_qr)
        if self.external_base: self.qrbtn.pack(side='right',padx=(0,8))
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.bind('<KeyPress-c>',self.key_resume); root.bind('<KeyPress-C>',self.key_resume)
        root.bind('<KeyPress-q>',self.key_end); root.bind('<KeyPress-Q>',self.key_end)
        for key in ('c','C','q','Q'):
            root.bind('<KeyRelease-'+key+'>',self.release_key)
        self.refresh(); root.after(50,self.tick)

    def state_dir(self):
        STATE.mkdir(parents=True,exist_ok=True,mode=0o700); return STATE

    def launch(self,kind,cmd,answer=None):
        verify_inputs()
        return Session(kind,cmd,self.logdir/(kind+'_'+str(time.time_ns())+'.log'),self.events,answer)

    def ask(self,title,txt): return self.mb.askyesno(title,txt,default='no',parent=self.root)
    def error(self,e): self.status.set('中断: '+str(e)); self.refresh()
    def start_base(self):
        if self.external_base: return
        if self.base or self.job or self.unclean: return
        if not self.ask('基盤起動','Launcher2ではRoboteq・Nav2を起動せず、センサー・twist_mux・Sensor Fusionを起動済みですか？\n責任者が独立駆動遮断・外部Goal停止・Keyop停止・二重起動なしを確認した場合のみ「はい」。'): return
        try:
            self.audit_state='unknown'; self.base_ready=False
            self.base=self.launch('base',[sys.executable,str(NORMAL),'base'],'1')
            self.status.set('卒研用基盤を起動中…')
        except Exception as e: self.error(e)
        self.refresh()

    def prepare(self):
        if self.job or self.unclean: return
        if not self.ask('接続準備','責任者が独立した駆動遮断（USB維持）、外部Goal停止、他操作なしを確認済みですか？\n接続確認では停止解除しません。'): return
        self.after_probe=False; self.run_audit()

    def run_audit(self):
        self.audit_state='unknown'; self.audit_result=None; self.probe_ok=False
        try:
            self.job=self.launch('audit',audit_cmd(self.logdir/('audit_'+str(time.time_ns())+'.json')))
            self.status.set('ROS接続と停止状態を確認中…')
        except Exception as e: self.error(e)
        self.refresh()

    def start_probe(self):
        if self.job or self.unclean: return
        if not self.ask('Nav2の接続準備','Nav2起動直後のため状態通知がありません。\n現在位置への試験Goalを2種類送って終了を確認します。責任者が独立駆動遮断（USB維持）・外部Goal停止・他操作禁止を確認し、試験終了まで駆動遮断を維持する場合のみ「はい」。\n試験終了後も自動で巡回は開始しません。'):
            self.status.set('接続試験を中止しました。'); return
        try:
            self.probe_ok=False
            self.job=self.launch('probe',[sys.executable,str(PROBE)],'1')
            self.status.set('Nav2接続試験中・駆動遮断を維持')
        except Exception as e: self.error(e)
        self.refresh()

    def start_patrol(self):
        if self.job or self.unclean or self.audit_state!='ready': return
        record=self.record.get().strip()
        if not valid_record(record): self.error('実際の承認記録を入力してください。'); return
        loop=bool(self.loop.get()); mode='連続周回' if loop else '1周のみ'
        if not self.ask('巡回開始',f'全30地点・{mode}・低速 ±0.15m/s / ±0.9rad/s。\n責任者が今回の全経路・この起動差分・速度・自己位置・実際の地図・独立停止・外部Goal停止・駆動遮断を確認し、現場の駆動許可手順を承認した場合のみ「はい」。\n接続試験合格は走行許可ではありません。'):
            return
        try:
            self.run=RunState(); self.run_dir=None; self.audit_state='unknown'
            self.job=self.launch('patrol',[sys.executable,str(FULL),'--run']+(['--loop'] if loop else []),record)
            self.status.set('巡回の起動前確認中…'); self.hint.set('起動結果を確認しています。')
        except Exception as e: self.error(e)
        self.refresh()

    def resume(self):
        if not self.job or self.job.kind!='patrol' or not self.run.can_resume: return
        try:
            if self.job.send('c'):
                self.run.pending=True; self.run.feedback='再開要求を送信中（結果を待ちます）'; self.deadline=time.monotonic()+4
        except OSError as e: self.error(e)
        self.refresh()

    def end(self):
        if not self.job or self.job.kind!='patrol' or not self.run.camera_ready or self.run.exiting: return
        try:
            if self.job.send('q'):
                self.run.exiting=True; self.run.feedback='終了処理中・独立停止を確認してください。'; self.deadline=None
        except OSError as e: self.error(e)
        self.refresh()

    def key_command(self,event,action):
        if event.widget==self.entry: return None
        key=event.keysym.lower()
        old=self.key_release.pop(key,None)
        if old is not None: self.root.after_cancel(old)
        if key not in self.key_down:
            self.key_down.add(key); action()
        return 'break'
    def release_key(self,event):
        key=event.keysym.lower()
        old=self.key_release.pop(key,None)
        if old is not None: self.root.after_cancel(old)
        def released():
            self.key_down.discard(key); self.key_release.pop(key,None)
        self.key_release[key]=self.root.after(120,released)
    def key_resume(self,event): return self.key_command(event,self.resume)
    def key_end(self,event): return self.key_command(event,self.end)
    def abort(self):
        if not self.job: return
        if self.ask('中止','独立した駆動遮断を確認済みですか？\n実行中の自分のプロセスに中断を要求します。停止解除はしません。'):
            self.job.abort(); self.run.exiting=True; self.status.set('中断要求済み・終了確認中'); self.refresh()
    def stop_base(self):
        if self.job or not self.base or self.unclean: return
        if self.ask('基盤終了','巡回が終了し、責任者が独立駆動遮断・Goal終了を確認済みですか？\nこのアプリから起動した基盤だけを終了します。'):
            self.base.abort(); self.status.set('基盤終了中…'); self.refresh()

    def open_log(self):
        try: subprocess.Popen(['xdg-open',str(self.run_dir or self.logdir)],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        except OSError: self.mb.showinfo('詳細ログ',str(self.logdir))

    def _load_staff_qr_module(self):
        repo_root = str(CODE.parent)
        if repo_root not in sys.path:
            sys.path.insert(0, repo_root)
        from desktop import staff_qr
        return staff_qr

    def open_staff_qr(self):
        if self._qr_win is not None:
            try:
                if self._qr_win.winfo_exists():
                    self._qr_win.lift()
                    self._qr_win.focus_force()
                    return
            except Exception:
                self._qr_win = None
        if self._qr_loading:
            return
        self._qr_loading = True
        try: self.qrbtn.configure(state='disabled')
        except Exception: pass

        def _worker():
            url = None
            matrix = None
            err = None
            try:
                mod = self._load_staff_qr_module()
                url, matrix = mod.prepare_staff_qr_payload(ctl_path=CODE.parent / 'tools' / 'staff_notify_ctl.py')
            except Exception as exc:
                err = exc
            try:
                self.root.after(0, lambda: self._on_staff_qr_ready(url, matrix, err))
            except Exception:
                pass

        threading.Thread(target=_worker, daemon=True).start()

    def _on_staff_qr_ready(self, invite_url, matrix, err):
        self._qr_loading = False
        try: self.qrbtn.configure(state='normal')
        except Exception: pass
        if err is not None:
            self.mb.showerror('職員用QRコード', str(err), parent=self.root)
            return
        self._show_staff_qr_window(invite_url, matrix)

    def _show_staff_qr_window(self, invite_url, matrix):
        holder = {'url': invite_url}
        win = self.tk.Toplevel(self.root)
        self._qr_win = win
        win.title('職員用QRコード')
        win.resizable(False, False)
        box = self.ttk.Frame(win, padding=18)
        box.pack(fill='both', expand=True)

        n = len(matrix)
        quiet = 4
        mod_px = max(4, min(8, 360 // (n + 2 * quiet)))
        canvas_px = (n + 2 * quiet) * mod_px
        cv = self.tk.Canvas(box, width=canvas_px, height=canvas_px, bg='#FFFFFF', highlightthickness=1, highlightbackground='#CCCCCC')
        cv.pack(pady=(0, 12))
        for r, row_bits in enumerate(matrix):
            y0 = (r + quiet) * mod_px
            y1 = y0 + mod_px
            for c, dark in enumerate(row_bits):
                if dark:
                    x0 = (c + quiet) * mod_px
                    cv.create_rectangle(x0, y0, x0 + mod_px, y1, fill='#000000', outline='')

        self.ttk.Label(box, text='スマートフォンのカメラで読み取ってください', font=('Sans', 12, 'bold')).pack(pady=(0, 4))
        copy_msg = self.tk.StringVar(value='※ 職員専用の秘密リンクです（外部共有禁止）')
        self.ttk.Label(box, textvariable=copy_msg, foreground='#555555').pack(pady=(0, 12))

        def _copy_invite():
            u = holder.get('url')
            if not u:
                return
            win.clipboard_clear()
            win.clipboard_append(u)
            try: win.update()
            except Exception: pass
            copy_msg.set('招待リンクをクリップボードにコピーしました')

        def _close_qr():
            holder['url'] = None
            if self._qr_win is win:
                self._qr_win = None
            try: win.destroy()
            except Exception: pass

        btn_row = self.ttk.Frame(box)
        btn_row.pack(fill='x')
        self.ttk.Button(btn_row, text='招待リンクをコピー', command=_copy_invite).pack(side='left', fill='x', expand=True, padx=(0, 6))
        self.ttk.Button(btn_row, text='閉じる', command=_close_qr).pack(side='left', fill='x', expand=True, padx=(6, 0))
        win.protocol('WM_DELETE_WINDOW', _close_qr)
    def close(self):
        if self.job or self.base or self.unclean:
            self.mb.showinfo('終了','巡回・基盤の終了を確認してから閉じてください。終了未確認の場合は独立停止を維持し、責任者が確認してください。',parent=self.root)
            return
        self.root.destroy()

    def tick(self):
        try:
            for _ in range(250):
                try: s,kind,value=self.events.get_nowait()
                except queue.Empty: break
                if s is not self.job and s is not self.base: continue
                self.event(s,kind,value)
            if self.deadline and time.monotonic()>self.deadline:
                self.deadline=None
                if self.run.pending:
                    self.run.feedback='再開の応答未確認。自動再送はしません。終了または詳細ログを確認してください。'
            self.refresh()
        finally: self.root.after(50,self.tick)

    def event(self,s,kind,value):
        if kind=='io_error':
            self.status.set('入出力異常・独立停止を確認: '+value); self.unclean=True; return
        if kind=='notice': return
        if kind=='line':
            if s.kind=='audit' and value.startswith('APP_AUDIT='):
                try: self.audit_result=json.loads(value.split('=',1)[1])
                except ValueError: self.audit_result=None
            if s.kind=='probe' and value.startswith('ISOLATED_ACTION_TEST_OK='): self.probe_ok=True
            if s.kind=='base' and value.startswith('起動ログ:'):
                self.base_ready=True; self.status.set('基盤起動要求済み。RVizで自己位置を設定し、②へ。')
            if s.kind=='patrol':
                if '監査ログ: ' in value:
                    path=Path(value.rsplit('監査ログ: ',1)[1].strip())
                    if path.parent==DL and path.name.startswith('care_patrol_run_') and path.is_dir():
                        self.run_dir=path
                        (self.logdir/'run_path.txt').write_text(str(path)+'\n')
                self.run.line(value)
                if self.run.camera_ready: self.status.set('巡回プログラム実行中')
            if any(x in value for x in ('BLOCKED:','TEST_BLOCKED:','中断:','起動中断:','終了未確認')):
                message=value[:400]
                if 'live audit incomplete:' in value:
                    keys=value.split('live audit incomplete:',1)[1].strip().split(', ')
                    message='起動中断: '+' / '.join(CHECK_NAMES.get(k,k) for k in keys)
                    if s.kind=='patrol': self.run.feedback=message
                self.status.set(message)
                if '終了未確認' in value or 'cleanup unconfirmed' in value: self.unclean=True
            return
        if kind!='exit': return
        if value['remaining'] or value['io_error']: self.unclean=True
        if s.kind=='base':
            self.base=None; self.base_ready=False; self.audit_state='unknown'
            self.status.set('基盤終了。'+('終了未確認・独立停止を確認。' if self.unclean or value['code'] else ''))
            if self.job: self.unclean=True; self.status.set('巡回中に基盤が終了しました。独立停止を確認してください。')
            return
        self.job=None
        if s.kind=='audit':
            r=self.audit_result or {}
            self.audit_state=r.get('state','blocked') if not self.unclean else 'blocked'
            if self.audit_state=='ready' and value['code']==0: self.status.set('接続確認合格。巡回開始ボタンで開始できます。')
            elif self.audit_state=='probe' and value['code']==0:
                self.status.set('Nav2起動直後の接続準備が必要です。')
                if not self.after_probe: self.start_probe()
                else: self.audit_state='blocked'; self.status.set('試験後もGoal状態が未確認です。駆動遮断を維持し、詳細ログを確認してください。')
            else:
                self.audit_state='blocked'; self.status.set('接続確認不合格: '+' / '.join(r.get('messages',[]) or [self.status.get()]))
        elif s.kind=='probe':
            if value['code']==0 and self.probe_ok and not self.unclean:
                self.after_probe=True; self.status.set('接続試験成功。最終接続確認を実施中。'); self.run_audit()
            else: self.audit_state='blocked'; self.status.set('接続試験中断。駆動遮断を維持。詳細ログを確認してください。')
        elif s.kind=='patrol':
            self.audit_state='unknown'; self.deadline=None
            if self.run.camera_ready and (not self.run.drained or self.run.summary.get('cleanup_failed') is not False): self.unclean=True
            if self.unclean: self.status.set('終了未確認。独立停止を維持し、責任者が確認してください。')
            elif self.run.drained:
                self.status.set('巡回終了・停止保持中。次回は駆動遮断状態で通常のKeyop復旧後、②へ。')
            else: self.status.set('巡回起動中断。'+(self.run.feedback or self.status.get())+'。詳細ログを確認してください。')
            self.run.exiting=True

    def refresh(self):
        busy=self.job is not None
        patrol=busy and self.job.kind=='patrol'
        def enable(btn,v): btn.configure(state='normal' if v else 'disabled')
        enable(self.basebtn,not busy and not self.base and not self.unclean)
        enable(self.prepbtn,not busy and not self.unclean and (not self.base or self.base_ready))
        enable(self.startbtn,not busy and self.audit_state=='ready' and not self.unclean)
        enable(self.resumebtn,patrol and self.run.can_resume and not self.unclean)
        enable(self.endbtn,patrol and self.run.camera_ready and not self.run.exiting)
        enable(self.abortbtn,busy)
        enable(self.stopbasebtn,not busy and self.base is not None and not self.unclean)
        enable(self.entry,not busy); enable(self.loopbox,not busy)
        self.phase.set('終了確認中' if patrol and self.run.exiting else LABELS.get(self.run.phase,'状態確認中') if patrol else ('終了' if self.run.exiting else '未起動'))
        self.counters.set(f'WP {self.run.wp} / 30　停止 {self.run.stops}回　再開 {self.run.resumes}回')
        if patrol:
            self.hint.set(self.run.feedback or ('人物がいなくなってから再開要求を押してください。再開条件は実際のプログラムが判定します。' if self.run.phase=='held' else '巡回状態を確認中。独立停止手段を確保してください。'))
        elif self.run.exiting: self.hint.set('終了ログを保存しました。停止保持は自動解除しません。')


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
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--external-base',dest='external_base',action='store_true',default=True)
    mode.add_argument('--legacy-trial',dest='external_base',action='store_false')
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
        if args.external_base:
            from external_patrol import ExternalApp
            ExternalApp(root)
        else:
            App(root)
        root.mainloop()
    return 0

if __name__=='__main__':
    try: raise SystemExit(main())
    except Exception as e:
        print('中断:',e,file=sys.stderr,flush=True); raise SystemExit(2)
