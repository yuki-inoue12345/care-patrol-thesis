"""External base only. No launch of sensors/Nav2 and no test goals."""
import importlib.util
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import yaml

from care_patrol_app import Session, RunState, LABELS, STATE, RENYA, HASHES, LAUNCHER
from launcher.check_autonomy import route_plan
from launcher.start_review import commands, digest, require, supervise, verify_file

# Only a separate site review may pin a release manifest. No GUI self-enrolment.
APPROVED = frozenset()
# A trial release, even if registered later, cannot authorize normal-speed motion.
NORMAL_SPEED_REVIEWED = False
RELEASE = Path.home()/'.local/share/care_patrol/release'
SOURCE = Path(__file__).resolve().parents[1]
# Desktop entries and the audit subprocess can start in any working directory.
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))


def live_audit(plan, expected_map, seconds):
    from site_audit import live_audit_for_reviewed_parent
    return live_audit_for_reviewed_parent(plan, expected_map, seconds)


def selection(mp, route, loop, stop_target_m=1.0):
    from corridor.policy import default_stop_config
    mp, route = Path(mp).resolve(strict=True), Path(route).resolve(strict=True)
    meta = yaml.safe_load(mp.read_text())
    require(isinstance(meta, dict) and isinstance(meta.get('image'), str), '地図YAMLを選択してください')
    image = (mp.parent/meta['image']).resolve(strict=True)
    require(image.is_file() and mp != image, '地図画像が不正です')
    origin, scale = meta['origin'], meta['resolution']
    require(len(origin) == 3 and all(type(n) in (int, float) and math.isfinite(n)
                                    for n in [*origin, scale]) and scale > 0, '地図座標が不正です')
    stop_cfg = default_stop_config(stop_target_m, distance_ref='bumper')
    plan = route_plan(route, 'to_pose', 1, 1., loop, 'robot/base_footprint', True)
    return dict(map=str(mp), image=str(image), map_hash=digest(mp), image_hash=digest(image),
                plan=plan, stop_target_m=stop_cfg['target_m'], stop_distance_ref=stop_cfg['distance_ref'])


def release_files(choice, root):
    manifest = root/'release.json'
    require(manifest.is_file() and digest(manifest) in APPROVED, '構成Cの現場承認済みリリースがありません')
    cfg = json.loads(manifest.read_text())
    require(isinstance(cfg['review_record'], str) and cfg['review_record'].strip(), '承認記録がありません')
    plan = choice['plan']
    require(cfg.get('scope') == ('renya_normal_loop' if plan['loop'] else 'renya_normal_single'),
            '初期試験や旧リリースの承認は流用できません')
    require(cfg.get('normal_speed_stop_verified') is True and cfg.get('calibration_verified') is True,
            '通常設定での停止性能・車輪校正の承認記録がありません')
    for key in ('roboteq', 'nav2'):
        verify_file(RENYA/'params/real'/(key+'.yaml'), cfg['sha256'][key])
    p = cfg['plan']
    require(type(p['loop']) is bool and p['loop'] is plan['loop'] and
            p['mode'] == 'to_pose' and p['start_index'] == 1 and p['switch_distance'] == 1.
            and type(p['ignore_terminal_map_change']) is bool
            and (not plan['terminal_marker'] or p['ignore_terminal_map_change']),
            '承認された巡回条件が異なります')
    paths = {key: (root/cfg['files'][key]).resolve() for key in
             ('map', 'route', 'camera', 'model', 'follower_executable')}
    require(paths['map'] == Path(choice['map']) and paths['route'] == Path(plan['waypoints'])
            and cfg['sha256']['route'] == plan['sha256'] and cfg['sha256']['map'] == choice['map_hash']
            and cfg['sha256']['image'] == choice['image_hash'], '承認済み地図・画像・経路と不一致')
    require(paths['camera'].is_relative_to(root) and paths['follower_executable'].is_relative_to(root/'install')
            and os.access(paths['follower_executable'], os.X_OK), '実行ファイルの配置が不正です')
    for key, path in paths.items():
        verify_file(path, cfg['sha256'][key])
    return cfg, paths


def worker(mode, out):
    for file in ('start_review.py', 'check_autonomy.py'):
        verify_file(LAUNCHER/file, HASHES[LAUNCHER/file])
    choice = json.loads((out/'selection.json').read_text())
    plan = choice['plan']
    mp = Path(choice['map'])
    require(selection(mp, plan['waypoints'], plan['loop'], stop_target_m=choice.get('stop_target_m', 1.0)) == choice, '選択後にファイル変更あり')
    report = live_audit(plan, mp, 5)
    if mode == 'audit' or report['release_gate'] is True:
        from site_audit import observe
        try:
            observe(report, choice)
            report['checks']['files_unchanged'] = selection(mp, plan['waypoints'], plan['loop'], stop_target_m=choice.get('stop_target_m', 1.0)) == choice
        except Exception as exc:
            report['checks']['site_observation'] = False
            report['site_error'] = str(exc)
    (out/'audit.json').write_text(json.dumps(report, indent=2))
    print('CONNECTION=' + json.dumps(dict(robot=report['checks']['fresh_stationary_diagnostics'],
                                          nav=report['checks'].get('all_nav_active', False),
                                          map=all(report['checks'].get(k) for k in ('map_parameter_matches','waypoint_cells',
                                                                                   'files_unchanged','active_driver_and_map_files')),
                                          failed=[k for k,v in report['checks'].items() if not v])), flush=True)
    require(report['release_gate'] is True, '実機承認ゲートが閉じています。監査結果はログに保存しました。')
    require(NORMAL_SPEED_REVIEWED is True, '通常設定での停止性能・校正が未承認です')
    require(report['checks'].get('matches_renya_settings') is True and
            report['checks'].get('active_driver_and_map_files') is True and
            all(value is True for value in report['checks'].values()), '通常設定の接続監査未完了')
    root = RELEASE.resolve()
    cfg, paths = release_files(choice, root)
    from care_patrol.thesis_follower import (
        REVIEWED_SUPERVISED_PARENTS, SUPERVISED_RELEASE_REVIEWED, reviewed_parent,
    )
    require(
        SUPERVISED_RELEASE_REVIEWED is True and reviewed_parent() in REVIEWED_SUPERVISED_PARENTS,
        '実機承認ゲートが閉じています',
    )
    for key in ('thesis_follower', 'thesis_protocol', 'person_stop_guard', 'real_drive_evidence'):
        path = Path(importlib.util.find_spec('care_patrol.' + key).origin).resolve()
        require(path.is_relative_to(root/'install'), 'インストール元不一致')
        verify_file(path, cfg['sha256'][key])
    require(Path(cfg['camera_device']).is_char_device(), 'カメラ未接続')
    require(selection(mp, plan['waypoints'], plan['loop'], stop_target_m=choice.get('stop_target_m', 1.0)) == choice, '監査中に地図または経路が変更されました')
    corridor_path = cfg.get('corridor_config')
    if corridor_path:
        from corridor.bridge import apply_gui_stop_distance, config
        from corridor.policy import check_normal_nav2_limits
        corridor_cfg = apply_gui_stop_distance(config(corridor_path), choice)
        require(check_normal_nav2_limits(corridor_cfg, report['driver'], report['controller'], report['smoother']),
                '通常Nav2・ドライバ安全設定とcorridor_configが不一致')
    if mode == 'audit':
        print('AUDIT_OK', flush=True)
        return 0
    require(mode == 'run' and sys.stdin.isatty(), '現場確認が必要です')
    require(input('GUIによる現場確認を待機: ') == 'ISOLATED', '現場確認なし')
    f, c = commands(root, cfg, paths, out)
    os.environ['PYTHONPATH'] = str(paths['camera'].parent) + os.pathsep + os.environ.get('PYTHONPATH', '')
    if corridor_path:
        os.environ['PYTHONPATH'] = str(SOURCE) + os.pathsep + os.environ['PYTHONPATH']
        sel_arg = str(out/'selection.json')
        f = [*f, '--corridor-config', corridor_path, '--selection-json', sel_arg]
        c = [*c, '--corridor-config', corridor_path, '--selection-json', sel_arg]
    return supervise(f, c, out)


def worker_cmd(mode, out):
    # Unapproved installs never get sourced. A source audit can still show diagnostics.
    manifest = RELEASE/'release.json'
    reviewed = NORMAL_SPEED_REVIEWED and manifest.is_file() and digest(manifest) in APPROVED
    require(mode == 'audit' or reviewed, '未承認リリース')
    shell = '''set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$1/bash/activate_koko_env.sh"
source "$1/install/setup.bash"
[[ "$ROS_DOMAIN_ID" == 54 && "$ROBOTBASE_TF_PREFIX" == robot ]]
export CARE_PATROL_RENYA_V4=1
if [[ -n "$2" ]]; then
  source "$2/install/local_setup.bash"
else
  export PYTHONPATH="$3/src/care_patrol:${PYTHONPATH:-}"
fi
exec python3 -B "$4" "$5" "$6"'''
    return ['bash', '-c', shell, 'care-c', str(RENYA), str(RELEASE) if reviewed else '',
            str(SOURCE), str(Path(__file__).resolve()), mode, str(out)]


def controls(status, now):
    if not status or not 0 <= now - status['sent'] <= .5 or status.get('pending') is not False:
        return set()
    if status['phase'] == 'running':
        return {'p'}
    if status['phase'] == 'held' and status.get('present') is False:
        if status.get('manual') is True:
            return {'r'}
        if status.get('manual') is False and status.get('ready') is True:
            return {'c'}
    return set()


class ExternalApp:
    def __init__(self, root):
        self.root = root
        root.title('ココ介護  |  外部基盤')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.events = queue.Queue()
        self.job = self.choice = self.status = None
        self.blocked = self.audit_ok = self.exiting = False
        self._qr_win = None
        self._qr_loading = False
        self.fields = [tk.StringVar(), tk.StringVar()]
        self.names = [tk.StringVar(), tk.StringVar()]
        for field, name in zip(self.fields, self.names):
            field.trace_add('write', lambda *_, f=field, n=name: n.set(Path(f.get()).name))
        self.loop = tk.BooleanVar()
        self.stop_target_m = tk.DoubleVar(value=1.0)
        self.connection = tk.StringVar(value='ロボット・Nav2・地図　未確認')
        self.motion = tk.StringVar(value='人物検知　未接続')
        self.note = tk.StringVar(value='Launcher2の受動診断・通常Nav2を使用。走行未承認。RVizで自己位置を確認してください。')
        box = ttk.Frame(root, padding=20)
        box.pack(fill='both', expand=True)
        box.columnconfigure(1, weight=1)
        ttk.Label(box, textvariable=self.connection, font=('', 13)).grid(row=0, columnspan=3, sticky='w')
        self.options = []
        for i, title in enumerate(('地図', 'Waypoint')):
            ttk.Label(box, text=title).grid(row=i+1, column=0, sticky='w')
            ttk.Entry(box, textvariable=self.names[i], state='readonly', width=46).grid(row=i+1, column=1, sticky='ew')
            btn = ttk.Button(box, text='選択', command=lambda i=i: self.pick(i))
            btn.grid(row=i+1, column=2, pady=6)
            self.options.append(btn)
        for i, label in enumerate(('1周', '連続巡回')):
            btn = ttk.Radiobutton(box, text=label, variable=self.loop, value=bool(i), command=self.invalidate)
            btn.grid(row=3, column=i, sticky='w')
            self.options.append(btn)
        stop_frame = ttk.Frame(box)
        stop_frame.grid(row=3, column=2, sticky='e')
        ttk.Label(stop_frame, text='停止距離(前端m)').pack(side='left')
        stop_spin = ttk.Spinbox(stop_frame, from_=0.5, to=3.0, increment=0.1, width=5,
                                textvariable=self.stop_target_m, command=self.invalidate)
        stop_spin.pack(side='left', padx=(4, 0))
        self.options.append(stop_spin)
        ttk.Label(box, textvariable=self.motion).grid(row=4, columnspan=3, sticky='w', pady=12)
        self.buttons = {}
        for i, (key, label, fn) in enumerate([
                ('audit','接続確認',lambda: self.begin('audit')), ('run','巡回開始',lambda: self.begin('run')),
                ('logs','ログを開く',lambda: subprocess.Popen(['xdg-open', str(STATE)])),
                ('p','一時停止',lambda: self.send('p')), ('resume','再開',self.resume), ('q','終了',self.end)]):
            button = ttk.Button(box, text=label, command=fn)
            button.grid(row=5+i//3, column=i%3, padx=3, pady=4, sticky='ew')
            self.buttons[key] = button
        ttk.Label(box, textvariable=self.note, wraplength=550).grid(row=7, columnspan=3, sticky='w', pady=12)
        self.detail = tk.StringVar()
        self.corridor = tk.StringVar()
        ttk.Label(box, textvariable=self.corridor, wraplength=550).grid(row=9, columnspan=3, sticky='w')
        ttk.Label(box, textvariable=self.detail, wraplength=550).grid(row=8, columnspan=3, sticky='w')
        qr_row = ttk.Frame(box)
        qr_row.grid(row=10, columnspan=3, sticky='ew', pady=(10, 0))
        self.qrbtn = ttk.Button(qr_row, text='職員用QRコード', command=self.open_staff_qr)
        self.qrbtn.pack(side='right')
        self.tick()

    def invalidate(self):
        self.detail.set('')
        self.choice = None
        self.connection.set('ロボット・Nav2・地図　再確認が必要です')
        self.note.set('地図と経路を選んで接続確認を行ってください。')

    def pick(self, i):
        path = filedialog.askopenfilename(initialdir=RENYA/'maps_waypoints'/('maps','waypoints')[i],
                                          filetypes=[('YAML','*.yaml *.yml')])
        if path:
            self.fields[i].set(path)
            self.invalidate()

    def begin(self, mode):
        if self.job or self.blocked:
            return
        try:
            require(all(f.get() for f in self.fields), '地図と経路を選択してください')
            choice = selection(*(f.get() for f in self.fields), self.loop.get(), stop_target_m=self.stop_target_m.get())
            if mode == 'run':
                require(choice == self.choice, '選択内容が変わりました。接続を再確認してください')
            self.choice = None
            text = ('独立駆動遮断・外部Goal停止・他操作禁止を確認しましたか？'
                    if mode == 'audit' else
                    '責任者が経路・地図・自己位置・通常設定での停止性能・独立停止と現場の走行許可を確認し、'
                    '監査中の駆動遮断・外部Goal停止を維持しますか？')
            if not messagebox.askyesno('接続確認' if mode == 'audit' else '巡回開始',
                    f"{choice['plan']['count']}地点　" + ('連続巡回' if self.loop.get() else '1周') + '\n' + text,
                    default='no'):
                return
            out = STATE/('external_' + str(time.time_ns()))
            out.mkdir(mode=0o700)
            (out/'selection.json').write_text(json.dumps(choice, ensure_ascii=False))
            self.candidate = choice
            self.run = RunState()
            self.status = None
            self.audit_ok = self.exiting = False
            self.detail.set('')
            self.connection.set('ロボット・Nav2　監査中')
            self.note.set('監査実行中。独立停止手段を維持してください。')
            self.job = Session(mode, worker_cmd(mode, out), out/'session.log', self.events)
        except Exception as exc:
            self.invalidate()
            self.note.set(str(exc))

    def send(self, key):
        if self.job and not self.exiting and key in controls(self.status, time.monotonic()):
            if self.job.send(key):
                self.status = None
                self.note.set('応答待ち。停止状態を確認してください。')

    def resume(self):
        if 'r' in controls(self.status, time.monotonic()):
            self.send('r')
            self.note.set('手動保留の解除を要求しました。停止を保持し、再開条件を再確認します。')
        else:
            self.send('c')

    def end(self):
        if self.job and not self.exiting:
            self.exiting = True
            if self.job.kind == 'run' and self.run.camera_ready:
                self.job.send('q')
            else:
                self.job.abort()
            self.note.set('終了確認中。独立停止を維持してください。')

    def _load_staff_qr_module(self):
        repo_root = str(SOURCE)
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
        try:
            self.qrbtn.configure(state='disabled')
        except Exception:
            pass

        def _worker():
            url = None
            matrix = None
            err = None
            try:
                mod = self._load_staff_qr_module()
                url, matrix = mod.prepare_staff_qr_payload(ctl_path=SOURCE / 'tools' / 'staff_notify_ctl.py')
            except Exception as exc:
                err = exc
            try:
                self.root.after(0, lambda: self._on_staff_qr_ready(url, matrix, err))
            except Exception:
                pass

        threading.Thread(target=_worker, daemon=True).start()

    def _on_staff_qr_ready(self, invite_url, matrix, err):
        self._qr_loading = False
        try:
            self.qrbtn.configure(state='normal')
        except Exception:
            pass
        if err is not None:
            messagebox.showerror('職員用QRコード', str(err), parent=self.root)
            return
        self._show_staff_qr_window(invite_url, matrix)

    def _show_staff_qr_window(self, invite_url, matrix):
        holder = {'url': invite_url}
        win = tk.Toplevel(self.root)
        self._qr_win = win
        win.title('職員用QRコード')
        win.resizable(False, False)
        box = ttk.Frame(win, padding=18)
        box.pack(fill='both', expand=True)

        n = len(matrix)
        quiet = 4
        mod_px = max(4, min(8, 360 // (n + 2 * quiet)))
        canvas_px = (n + 2 * quiet) * mod_px
        cv = tk.Canvas(box, width=canvas_px, height=canvas_px, bg='#FFFFFF', highlightthickness=1, highlightbackground='#CCCCCC')
        cv.pack(pady=(0, 12))
        for r, row_bits in enumerate(matrix):
            y0 = (r + quiet) * mod_px
            y1 = y0 + mod_px
            for c, dark in enumerate(row_bits):
                if dark:
                    x0 = (c + quiet) * mod_px
                    cv.create_rectangle(x0, y0, x0 + mod_px, y1, fill='#000000', outline='')

        ttk.Label(box, text='スマートフォンのカメラで読み取ってください', font=('Sans', 12, 'bold')).pack(pady=(0, 4))
        copy_msg = tk.StringVar(value='※ 職員専用の秘密リンクです（外部共有禁止）')
        ttk.Label(box, textvariable=copy_msg, foreground='#555555').pack(pady=(0, 12))

        def _copy_invite():
            u = holder.get('url')
            if not u:
                return
            win.clipboard_clear()
            win.clipboard_append(u)
            try:
                win.update()
            except Exception:
                pass
            copy_msg.set('招待リンクをクリップボードにコピーしました')

        def _close_qr():
            holder['url'] = None
            if self._qr_win is win:
                self._qr_win = None
            try:
                win.destroy()
            except Exception:
                pass

        btn_row = ttk.Frame(box)
        btn_row.pack(fill='x')
        ttk.Button(btn_row, text='招待リンクをコピー', command=_copy_invite).pack(side='left', fill='x', expand=True, padx=(0, 6))
        ttk.Button(btn_row, text='閉じる', command=_close_qr).pack(side='left', fill='x', expand=True, padx=(6, 0))
        win.protocol('WM_DELETE_WINDOW', _close_qr)

    def close(self):
        if self.job:
            self.end()
        else:
            self.root.destroy()

    def event(self, job, kind, line):
        if job != self.job:
            return
        if kind == 'isolation' and not self.exiting:
            job.send('ISOLATED')  # explicit physical isolation confirmation in begin()
        elif kind == 'approval' and not self.exiting:
            if messagebox.askyesno('最終確認', '独立停止・承認済み速度と経路・他の操作なしを現場責任者が確認し、巡回を許可しますか？',
                                   default='no'):
                job.send('APPROVED')
            else:
                self.end()
        elif kind == 'exit':
            self.job = self.status = None
            self.blocked = bool(line['remaining'] or line['io_error'])
            if job.kind == 'run':
                self.blocked |= (not self.run.drained or bool(line['code'])
                                 or self.run.summary.get('cleanup_failed') is not False)
                self.note.set('巡回終了。停止保持・ログ保存済み。接続を再確認してください。')
            elif not self.blocked and not self.exiting and self.audit_ok and line['code'] == 0:
                self.choice = self.candidate
                self.note.set('接続監査完了。巡回開始時に再監査します。')
            elif self.connection.get().endswith('監査中'):
                self.connection.set('接続状態を確認できません。ログを確認してください。')
            if self.blocked:
                self.note.set('終了・停止未確認。独立停止を維持し、現場で確認してください。')
        elif kind == 'line':
            self.run.line(line)
            if line.startswith('CONNECTION='):
                data = json.loads(line.split('=',1)[1])
                self.detail.set('未確認・不一致　'+' / '.join(data['failed']) if data.get('failed')
                                else '非走行接続の観測項目一致。走行許可は別途必要です。')
                self.connection.set('監査時　' + '　'.join(label + (' 正常' if data[k] else ' 未確認')
                                    for k,label in [('robot','駆動診断'),('nav','Nav2'),('map','地図')]))
            elif line == 'AUDIT_OK':
                self.audit_ok = True
            elif line.startswith('CARE_STATE='):
                self.status = json.loads(line.split('=',1)[1])
                self.corridor.set(self.status.get('corridor', ''))
            elif line.startswith(('BLOCKED:', '手動操作', '再開不可:', '異常終了:')):
                self.note.set(line)
        elif kind == 'io_error':
            self.blocked = True
            self.end()

    def tick(self):
        try:
            while not self.events.empty():
                self.event(*self.events.get_nowait())
            now = time.monotonic()
            active = controls(self.status, now)
            if self.status and 0 <= now - self.status['sent'] <= .5:
                s = self.status
                label = {True:'人物あり', False:'人物なし', None:'検知不明'}[s['present']]
                self.motion.set(f"{LABELS.get(s['phase'], '確認中')}　WP {s['index']}/{self.candidate['plan']['count']}　{label}")
            else:
                self.motion.set('人物検知　未接続または更新待ち')
            idle = not self.job and not self.blocked
            for option in self.options:
                option.configure(state='normal' if idle else 'disabled')
            states = dict(audit=idle, run=idle and self.choice, q=self.job and not self.exiting,
                          p='p' in active and not self.exiting, resume=bool(active & {'r','c'}) and not self.exiting)
            self.buttons['resume'].configure(text='手動保留を解除' if 'r' in active else '再開')
            for key, enabled in states.items():
                self.buttons[key].configure(state='normal' if enabled else 'disabled')
        except Exception as exc:
            self.note.set(str(exc))
            self.end()
        self.root.after(100, self.tick)


if __name__ == '__main__':
    try:
        raise SystemExit(worker(sys.argv[1], Path(sys.argv[2])))
    except Exception as error:
        print('BLOCKED:', error, flush=True)
        raise SystemExit(2)
