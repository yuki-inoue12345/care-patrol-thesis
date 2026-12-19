#!/usr/bin/env python3
"""Isolated base test only. No motion approval, Goal, or patrol startup."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import tkinter as tk
from tkinter import ttk, messagebox

from care_launcher import build, BASE, EXTRA

HOME = Path.home()
ROOT = HOME/'robotbase_ws_renya'
TRIAL = HOME/'roboteq-diagnostic-trial.EZSWdo'
STATE = HOME/'.local/state/care_patrol_app'

NAMES = (
    'Roboteq','Velodyne','Hokuyo','IMU',
    'Sensor Fusion','Twist Mux','Nav2','RViz'
)
KEYS = BASE+EXTRA

def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)

def command(cmd):
    require(
        cmd.count(' && ros2 launch ')==1,
        'launch形式不一致'
    )
    return cmd.replace(
        ' && ros2 launch ',
        ' && exec ros2 launch ',1
    )

def group_alive(pid):
    try:
        os.killpg(pid,0)
    except ProcessLookupError:
        return False
    return True

def start_child(cmd,log):
    cmd=command(cmd)
    subprocess.run(['bash','-n','-c',cmd],check=True)
    with log.open('ab') as f:
        return subprocess.Popen(
            ['bash','-c',cmd],
            stdin=subprocess.DEVNULL,
            stdout=f,stderr=subprocess.STDOUT,
            start_new_session=True
        )

def empty_graph():
    import shlex
    q=shlex.quote

    shell=(
        'source /opt/ros/jazzy/setup.bash && source '
        +q(str(ROOT/'bash/activate_koko_env.sh'))
        +' && source '
        +q(str(ROOT/'install/setup.bash'))
        +' && test "$ROS_DOMAIN_ID" = 54'
        +' && exec ros2 node list --no-daemon --spin-time 5'
    )

    p=subprocess.run(
        ['bash','-c',shell],
        capture_output=True,text=True,
        timeout=25,check=True
    )

    require(
        not p.stdout.strip() and not p.stderr.strip(),
        'ROS domain 54が空でないか確認不能: '
        +(p.stdout+p.stderr)[-1500:]
    )

class App:
    def __init__(self,root,profile,isolated):
        self.root=root
        self.profile=profile
        self.isolated=isolated
        self.procs={}
        self.index=0
        self.phase='idle'
        self.deadline=0

        self.logdir=Path(tempfile.mkdtemp(
            prefix='basis_',dir=STATE
        ))

        self.commands=build(ROOT,TRIAL,profile)

        require(
            tuple(self.commands)==KEYS,
            '起動項目順序不一致'
        )

        for c in self.commands.values():
            subprocess.run(
                ['bash','-n','-c',command(c)],
                check=True
            )

        root.title('Launcher2（介護用・隔離検証）')
        root.geometry('640x530')

        f=ttk.Frame(root,padding=20)
        f.pack(fill='both',expand=True)

        ttk.Label(
            f,text='Launcher2（介護用）',
            font=('Sans',20,'bold')
        ).pack(anchor='w')

        ttk.Label(
            f,text='駆動遮断下の基盤検証専用／巡回・走行は禁止',
            wraplength=580
        ).pack(anchor='w',pady=8)

        self.status=tk.StringVar(
            value='起動経路確認済み（ROS未起動）'
        )

        self.rows={}

        for k,n in zip(KEYS,NAMES):
            row=ttk.Frame(f)
            row.pack(fill='x',pady=2)
            ttk.Label(row,text=n,width=24).pack(side='left')

            v=tk.StringVar(value='未起動')
            self.rows[k]=v

            ttk.Label(
                row,textvariable=v
            ).pack(side='left')

        self.btn=ttk.Button(
            f,text='実機基本＋Nav2＋RViz 隔離起動',
            command=self.begin
        )
        self.btn.pack(fill='x',pady=(12,4))

        self.stopbtn=ttk.Button(
            f,text='基盤終了（駆動遮断を維持）',
            command=self.stop
        )
        self.stopbtn.pack(fill='x',pady=4)

        ttk.Label(
            f,textvariable=self.status,wraplength=580
        ).pack(anchor='w',pady=8)

        ttk.Label(
            f,text=str(self.logdir),wraplength=580
        ).pack(anchor='w')

        root.protocol('WM_DELETE_WINDOW',self.close)

        self.refresh()
        root.after(250,self.tick)

    def refresh(self):
        self.btn.configure(
            state='normal'
            if self.isolated and self.phase=='idle'
            and not self.procs else 'disabled'
        )
        self.stopbtn.configure(
            state='normal'
            if self.procs and self.phase!='stopping'
            else 'disabled'
        )

    def begin(self):
        if not self.isolated or self.phase!='idle' or self.procs:
            return

        if not messagebox.askyesno(
            '駆動遮断の確認',
            '責任者が独立した駆動遮断（USB維持）を確認し、'
            '終了まで維持しますか？\n'
            '通常Launcher2、Keyop、Follower、他のROS実機ノード'
            'を起動しないでください。走行は禁止です。',
            default='no',parent=self.root
        ):
            return

        try:
            self.commands=build(ROOT,TRIAL,self.profile)
            empty_graph()
            self.phase='starting'
            self.index=0
            self.deadline=time.monotonic()
            self.status.set(
                '隔離起動中。駆動遮断を維持してください。'
            )
        except Exception as e:
            self.status.set('起動拒否: '+str(e))

        self.refresh()

    def tick(self):
        try:
            if self.phase in ('starting','running'):
                dead=[
                    k for k,p in self.procs.items()
                    if p.poll() is not None
                ]
                if dead:
                    raise RuntimeError(
                        '終了を検出: '+', '.join(dead)
                    )

            if (
                self.phase=='starting'
                and time.monotonic()>=self.deadline
            ):
                if self.index==len(KEYS):
                    self.phase='running'
                    self.status.set(
                        '8起動要求完了。正常性・走行許可は未確認。'
                    )
                else:
                    k=KEYS[self.index]

                    require(
                        build(ROOT,TRIAL,self.profile)
                        ==self.commands,
                        '設定変更を検出'
                    )

                    self.procs[k]=start_child(
                        self.commands[k],
                        self.logdir/(k+'.log')
                    )
                    self.rows[k].set('起動要求済み')
                    self.index+=1
                    self.deadline=time.monotonic()+2

            if self.phase=='stopping':
                self.drain()

        except Exception as e:
            self.phase='fault'
            self.status.set(
                '異常: '+str(e)
                +'。駆動遮断を維持して終了してください。'
            )

        self.refresh()
        self.root.after(250,self.tick)

    def stop(self):
        if not self.procs or self.phase=='stopping':
            return

        if not messagebox.askyesno(
            '基盤終了',
            '駆動遮断を維持し、巡回・Goal・Keyopが'
            'ないことを責任者が確認しましたか？',
            default='no',parent=self.root
        ):
            return

        self.phase='stopping'
        self.current=None
        self.drain()
        self.refresh()

    def drain(self):
        if self.current is not None:
            k,p=self.current

            if p.poll() is None or group_alive(p.pid):
                if time.monotonic()>self.deadline:
                    self.phase='fault'
                    self.status.set(
                        k+' 終了未確認。駆動遮断を維持。'
                        '自動強制終了しません。'
                    )
                return

            del self.procs[k]
            self.rows[k].set('終了')
            self.current=None

        if not self.procs:
            self.phase='idle'
            self.status.set(
                '自分が起動したプロセスの終了確認済み。'
                '駆動遮断は自動解除しません。'
            )
            return

        k=next(reversed(self.procs))
        p=self.procs[k]

        self.current=(k,p)
        self.deadline=time.monotonic()+25

        if p.poll() is None:
            p.send_signal(signal.SIGINT)

        self.rows[k].set('終了確認中')

    def close(self):
        if self.procs:
            self.status.set(
                '先に基盤を終了してください。駆動遮断を維持。'
            )
            return

        self.root.destroy()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--profile',required=True,type=Path)
    p.add_argument('--isolated',action='store_true')
    a=p.parse_args()

    STATE.mkdir(parents=True,exist_ok=True,mode=0o700)

    with (STATE/'basis_gui.lock').open('a') as lock:
        fcntl.flock(
            lock,fcntl.LOCK_EX|fcntl.LOCK_NB
        )
        root=tk.Tk()
        App(root,a.profile,a.isolated)
        root.mainloop()

if __name__=='__main__':
    main()
