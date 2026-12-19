"""Read-only robot configuration review. No ROS setup, hardware or process manager."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import yaml

from care_profile_c import LOCK, digest, prepare, require
from launcher2_c import additions, extend

HOME = Path.home()
STATE = HOME/'.local/state/care_patrol_app/previews'
OVERLAY = HOME/'roboteq-diagnostic-trial.EZSWdo/ws/install'


def generate(root, overlay, state):
    state.mkdir(mode=0o700, parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(dir=state, prefix='review-'))/'profile'
    report = prepare(root, overlay, out)
    additions(root, overlay, out)
    label = 'NUC固有設定' if report['source'] == 'nuc' else 'Renya原本'
    print(out, flush=True)
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    return f"{label}　車輪周長 {report['wheel_circumference']} m　校正未確定・走行不可", out


def launcher_window(root, summary):
    # Load only presentation and alias parsing. No LaunchButton, PID files or ROS.
    directory = root/'other_programs/sirius_launcher'
    lock = json.loads(LOCK.read_text())
    files = lock['renya_files'] | {'other_programs/sirius_launcher/ui_components.py': lock['preview_ui_sha256']}
    for path in (directory/'ui_components.py', directory/'robot_config.py',
                 directory/'alias_parser.py', root/'bash/bash_alias2.sh', root/'robot.env'):
        require(digest(path) == files[str(path.relative_to(root))], f'未確認のLauncher2ファイル: {path.name}')
    sys.path.insert(0, str(directory))
    from PySide6.QtWidgets import QGridLayout, QMainWindow, QPushButton
    from ui_components import MainWindowUI, LaunchButtonUI
    from alias_parser import parse_bash_aliases
    from robot_config import DISPLAY_NAME
    groups, presets = parse_bash_aliases(str(root/'bash/bash_alias2.sh'))

    class View(QMainWindow):
        def __init__(self):
            super().__init__()
            self.button_map = {}
            (self.preset_layout, self.layouts, self.tabs, _) = MainWindowUI.setup_ui(
                self, DISPLAY_NAME, ['ココ介護', *groups])
            self.setWindowTitle('Launcher2　表示確認専用')
            self.runtime_info_label.setText('プレビュー　全起動・停止操作は無効　｜　' + summary)
            self.sim_domain_spin.setDisabled(True)
            self.load_aliases()
            # Keep long preset names visible even on the robot's small display.
            grid = QGridLayout()
            for i in range(self.preset_layout.count()):
                button = self.preset_layout.takeAt(0).widget()
                button.setMinimumWidth(button.sizeHint().width())
                grid.addWidget(button, i // 3, i % 3)
            self.preset_layout.addLayout(grid)
            self.adjustSize()
            for button in self.findChildren(QPushButton):
                button.setDisabled(True)
            for layout in self.layouts.values():
                layout.addStretch()

        def load_aliases(self):
            for name, items in presets:
                self.add_preset_button(name, items)
            for name, aliases in groups.items():
                layout, group = self.add_group(name)
                for key, _, description in aliases:
                    self.add_button(layout, key, None, description, group)

        def add_group(self, name):
            group, layout = MainWindowUI.create_group(name)
            self.layouts[name].addWidget(group)
            return layout, group

        def add_button(self, layout, name, command, description, group):
            button = LaunchButtonUI(name, description)
            layout.addWidget(button)
            self.button_map[name] = button

        def add_preset_button(self, name, items):
            button = MainWindowUI.create_preset_button(name)
            button.setToolTip('\n'.join(items))
            self.preset_layout.addWidget(button)

    return extend(View, {}, summary)()


def app_window(window, root, summary, out):
    from tkinter import ttk, StringVar, filedialog, messagebox
    from external_patrol import ExternalApp, selection

    class Preview(ExternalApp):
        def __init__(self):
            self.example = StringVar(value='未接続')
            self.count = None
            super().__init__(window)
            window.title('ココ介護　｜　表示確認専用')
            self.connection.set('プレビュー　ROS未接続・操作無効')
            self.note.set('地図とWaypointを選択し、ファイルの内容を確認できます。')
            box = self.buttons['audit'].master
            ttk.Label(box, text=summary, wraplength=560).grid(row=8, columnspan=3, sticky='w')
            ttk.Button(box, text='Launcher2の表示確認', command=self.launcher).grid(row=9, column=0)
            ttk.Label(box, text='状態の表示例').grid(row=9, column=1, sticky='e')
            ttk.Combobox(box, state='readonly', width=16, textvariable=self.example,
                         values=('未接続','巡回中','人物検知・停止中','手動保留','再開待ち','異常停止')
                         ).grid(row=9, column=2)
            self.buttons['audit'].configure(text='選択内容を確認')
            self.buttons['logs'].configure(text='設定記録', command=self.record)
            self.buttons['q'].configure(command=window.destroy)

        def record(self):
            messagebox.showinfo('設定記録', f'{summary}\n{out or "生成を保留しています"}', parent=window)

        def launcher(self):
            child = subprocess.Popen([sys.executable, '-B', str(Path(__file__).resolve()),
                                      '--launcher', '--root', str(root)])
            def check():
                code = child.poll()
                if code is None:
                    window.after(300, check)
                elif code:
                    self.note.set('Launcher2を表示できません。PySide6と端末のエラーを確認してください。')
            check()

        def invalidate(self):
            self.count = None
            self.note.set('地図と経路を選び、選択内容を確認してください。')

        def pick(self, i):
            folder = root/'maps_waypoints'/('maps','waypoints')[i]
            path = filedialog.askopenfilename(initialdir=folder if folder.is_dir() else HOME,
                                              filetypes=[('YAML','*.yaml *.yml')])
            if path:
                self.fields[i].set(path)
                self.invalidate()

        def send(self, key):
            return

        def end(self):
            window.destroy()

        def begin(self, mode):
            if mode != 'audit':
                return
            try:
                require(all(f.get() for f in self.fields), '地図・経路を両方選択してください')
                choice = selection(*(f.get() for f in self.fields), self.loop.get())
                self.count = choice['plan']['count']
                mode = '連続巡回' if self.loop.get() else '1周'
                self.note.set(f'{self.count}地点・{mode}　ファイル読取済み。実地図との一致は未確認です。')
            except Exception as exc:
                self.count = None
                self.note.set(str(exc))

        def tick(self):
            # Never run the live event loop or construct a Session.
            for key in ('run','p','resume'):
                self.buttons[key].configure(state='disabled')
            example = self.example.get()
            person = {'巡回中':'人物なし', '人物検知・停止中':'人物あり', '再開待ち':'人物なし'}.get(example,'検知未確認')
            self.motion.set(f'表示例　{example}　WP – / {self.count or "–"}　{person}')
            self.root.after(150, self.tick)

    return Preview()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=HOME/'robotbase_ws_renya')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true')
    mode.add_argument('--launcher', action='store_true')
    args = parser.parse_args()
    root = args.root.resolve()
    os.umask(0o077)
    try:
        summary, out = generate(root, OVERLAY, STATE)
    except (ValueError, OSError, KeyError, TypeError, yaml.YAMLError) as error:
        summary, out = f'生成保留　{error}', None
        print(summary, file=sys.stderr)
    if args.check:
        return 0 if out else 2
    if args.launcher:
        from PySide6.QtWidgets import QApplication
        app = QApplication([])
        window = launcher_window(root, summary)
        window.show()
        return app.exec()
    import tkinter as tk
    window = tk.Tk()
    app_window(window, root, summary, out)
    window.mainloop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
