"""Launcher2 extension for physically isolated connection checks only."""
import fcntl
import json
from pathlib import Path
import sys
import time

from care_profile_c import LOCK, digest, prepare, require
from launcher2_c import PRESET, LABELS, NAV, DRIVER
from site_runtime import ROOT, OVERLAY, STATE, RVIZ, map_list, verify_site

WORKER = '''set -e
source /opt/ros/jazzy/setup.bash
source "$1/bash/activate_koko_env.sh"
source "$1/install/setup.bash"
exec /usr/bin/python3 -B "$2" "$3"'''


def site_class(base):
    from PySide6.QtCore import QProcess
    from PySide6.QtWidgets import QPushButton, QLabel, QInputDialog, QMessageBox, QWidget, QVBoxLayout

    class Site(base):
        job = None
        phase = 'idle'

        def setup_ui(self):
            super().setup_ui()
            self.panel = QWidget()
            self.tab_layouts['ココ介護'] = QVBoxLayout(self.panel)
            self.tab_widget.addTab(self.panel, 'ココ介護')

        def load_aliases(self):
            super().load_aliases()
            require(RVIZ in self.button_map, '通常RViz未登録')
            self.normal = [self.preset_layout.itemAt(i).widget() for i in range(self.preset_layout.count())]
            self.care = QPushButton(PRESET)
            self.preset_layout.addWidget(self.care)
            layout, group = self.add_group('独立駆動遮断下専用・走行不可', 'ココ介護')
            self.tab_layouts['ココ介護'].insertWidget(0, group)
            self.status = QLabel()
            self.status.setWordWrap(True)
            self.nav = QPushButton(LABELS[NAV])
            self.finish = QPushButton('介護基盤を終了')
            for w in (self.status, self.nav, self.finish):
                layout.addWidget(w)
            self.care.clicked.connect(self.begin)
            self.nav.clicked.connect(self.choose)
            self.finish.clicked.connect(self.stop_site)
            self.update_site('idle', LABELS[DRIVER]+' を含む6項目　未起動・周長未校正')

        def update_site(self, phase, text):
            self.phase = phase
            self.status.setText(text)
            idle = phase == 'idle'
            self.care.setEnabled(idle)
            self.nav.setEnabled(phase == 'base')
            self.finish.setEnabled(phase in ('starting','base','loading','nav'))
            for w in [self.reload_btn, self.save_sim_domain_btn, self.stop_simulation_btn, *self.normal, *self.buttons]:
                if w is not None and w != self.button_map[RVIZ]:
                    w.setEnabled(idle)
            self.button_map[RVIZ].setEnabled(idle or phase == 'nav' or self.button_map[RVIZ].process_manager.is_running())

        def launch_preset(self, name, items):
            if self.phase == 'idle':
                super().launch_preset(name, items)

        def isolated(self):
            return QMessageBox.question(self, '非走行接続検証',
                '実機ドライバが機器と通信します。独立した物理的な駆動遮断を確認し、'
                '外部Goal・他の起動操作を禁止したまま維持しますか？',
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes

        def begin(self):
            if self.phase != 'idle' or not self.isolated():
                return
            try:
                require(not any(b.process_manager.is_running() for b in self.buttons), '通常項目を先に終了してください')
                self.tab_widget.setCurrentWidget(self.panel)
                self.out = STATE/str(time.time_ns())
                self.out.mkdir(mode=0o700)
                prepare(ROOT, OVERLAY, self.out/'profile')
                verify_site(ROOT, OVERLAY, self.out/'profile')
                self.closed = False
                self.failure = ''
                self.update_site('starting', '実機基本の接続を確認中')
                self.job = job = QProcess(self)
                job.setProcessChannelMode(QProcess.MergedChannels)
                job.started.connect(self.confirm)
                job.readyReadStandardOutput.connect(self.read_site)
                job.finished.connect(self.done)
                job.errorOccurred.connect(self.failed)
                job.start('/bin/bash', ['-c', WORKER, 'care', str(ROOT),
                           str(Path(__file__).with_name('site_runtime.py')), str(self.out)])
            except Exception as exc:
                QMessageBox.warning(self, '起動不可', str(exc))

        def confirm(self):
            self.job.write(b'isolated\n' if self.phase == 'starting' else b'stop\n')

        def choose(self):
            if self.phase != 'base':
                return
            try:
                paths = map_list(ROOT)
                require(paths, '地図がありません')
                names = [str(Path(p).relative_to(ROOT/'maps_waypoints/maps')) for p in paths]
                name, ok = QInputDialog.getItem(self, '通常Nav2', '地図', names, 0, False)
                if ok and self.isolated() and self.phase == 'base':
                    self.update_site('loading', '低速設定を確認中　'+name)
                    self.job.write((json.dumps(paths[names.index(name)])+'\n').encode())
            except Exception as exc:
                QMessageBox.warning(self, '選択不可', str(exc))

        def read_site(self):
            while self.job.canReadLine():
                line = bytes(self.job.readLine()).decode(errors='replace').strip()
                try:
                    with (self.out/'monitor.log').open('a') as log:
                        print(line, file=log)
                except OSError:
                    self.stop_site()
                if line == 'SITE CLOSED':
                    self.closed = True
                elif line.startswith('SITE ERROR '):
                    self.failure = line[11:]
                elif self.phase == 'starting' and line == 'SITE BASE':
                    self.update_site('base', LABELS[DRIVER]+' 接続済み　診断照会なし・0.594 m 未校正')
                elif self.phase == 'loading' and line == 'SITE NAV':
                    self.update_site('nav', '低速パラメータ確認済み　通常RVizで自己位置を設定してください')

        def failed(self, error):
            if error == QProcess.FailedToStart:
                self.job = None
                self.update_site('idle', '監視プロセスを開始できません')

        def done(self, code, status):
            self.read_site()
            self.job.deleteLater()
            self.job = None
            text = self.failure or ('異常終了' if code else '介護基盤終了')
            if not self.closed:
                text += '　終了未確認。独立駆動遮断を維持'
            self.update_site('idle' if self.closed else 'blocked', text+'　'+str(self.out))

        def stop_site(self):
            if self.job and self.phase != 'stopping':
                self.update_site('stopping', '終了確認中。独立駆動遮断を維持してください')
                self.job.write(b'stop\n')
                self.job.closeWriteChannel()

        def closeEvent(self, event):
            if self.job:
                event.ignore()
                self.stop_site()
            else:
                super().closeEvent(event)

    return Site


if __name__ == '__main__':
    STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
    if sys.argv[1:] == ['--check']:
        profile = STATE/('check-'+str(time.time_ns()))
        prepare(ROOT, OVERLAY, profile)
        verify_site(ROOT, OVERLAY, profile)
        print('NUC設定・launch・Roboteq実行物照合済み。未起動・走行不可', profile)
        raise SystemExit(0)
    with (STATE/'launcher.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        for path, sha in json.loads(LOCK.read_text())['renya_files'].items():
            if not path.startswith('params/'):
                require(digest(ROOT/path) == sha, path+' 不一致')
        sys.path.insert(0, str(ROOT/'other_programs/sirius_launcher'))
        import sirius_launcher
        sirius_launcher.RobotLauncher = site_class(sirius_launcher.RobotLauncher)
        sirius_launcher.main()
