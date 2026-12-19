"""Display tests use real widgets without ROS or Launcher2 process management."""
import os
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'desktop'))
import preview_c


def test_no_display_check(tmp_path):
    env = dict(os.environ, HOME=str(tmp_path), DISPLAY='')
    result = subprocess.run([sys.executable, '-B', preview_c.__file__, '--root',
                             os.environ['CARE_RENYA'], '--check'], env=env,
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert '"motion_authorized": false' in result.stdout
    assert '"source": "upstream"' in result.stdout


def test_qt_preview_only(monkeypatch):
    pytest.importorskip('PySide6')
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PySide6.QtWidgets import QApplication, QPushButton
    app = QApplication.instance() or QApplication([])
    window = preview_c.launcher_window(Path(os.environ['CARE_RENYA']), '確認用')
    try:
        window.show()
        app.processEvents()
        assert {'koko_care_roboteq','koko_care_nav2_real','koko_nav2_real','koko_rviz_real'} <= window.button_map.keys()
        buttons = window.findChildren(QPushButton)
        assert any('実機基本（介護）' in b.text() for b in buttons)
        assert all(not b.isEnabled() for b in buttons)
        assert all(not hasattr(b, 'process_manager') for b in window.button_map.values())
        assert 'rclpy' not in sys.modules
    finally:
        window.close()


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='Tk display required')
def test_tk_preview_no_session(tmp_path, monkeypatch):
    import tkinter as tk
    from tkinter import filedialog
    import external_patrol as ui
    monkeypatch.setattr(ui, 'Session', lambda *a: pytest.fail('live session'))
    monkeypatch.setattr(ui, 'worker_cmd', lambda *a: pytest.fail('live audit'))
    mp, route = tmp_path/'floor.yaml', tmp_path/'route.yaml'
    (tmp_path/'floor.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    mp.write_text('image: floor.pgm\nresolution: 0.05\norigin: [0,0,0]\n')
    route.write_text('waypoints: [{number: 1, x: 0., y: 0., angle_radians: 0.}]')
    files = iter([str(mp), str(route)])
    monkeypatch.setattr(filedialog, 'askopenfilename', lambda **kw: next(files))
    window = tk.Tk()
    window.withdraw()
    try:
        app = preview_c.app_window(window, tmp_path, '生成保留', None)
        for option in app.options[:2]:
            option.invoke()
        app.options[-1].invoke()
        app.buttons['audit'].invoke()
        assert app.count == 1 and '連続巡回' in app.note.get()
        app.example.set('人物検知・停止中')
        app.tick()
        assert '人物あり' in app.motion.get()
        for key in ('run', 'p', 'resume'):
            assert app.buttons[key].instate(['disabled'])
            app.buttons[key].invoke()
        app.begin('run')
        assert app.job is None and app.choice is None
    finally:
        window.destroy()
