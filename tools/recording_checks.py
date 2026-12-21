from types import SimpleNamespace
import threading
import time
import numpy as np
import pytest
import rclpy.clock
from vision_lab import recording as rec, record_sensors as rs
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage


def mock_sensors():
    s = rs.Sensors.__new__(rs.Sensors)
    s.lock = threading.Lock()
    s.failure = ""
    s.writer = s.file = None
    s.static = {}
    s.frames = {}
    s.invalid = set()
    s.recent = {k: [] for k in rs.TYPES}
    clock = rclpy.clock.Clock()
    s.node = SimpleNamespace(get_clock=lambda: clock, get_publishers_info_by_topic=lambda k: [])
    tf = TFMessage()
    for child in rs.PRIMARY.values():
        t = TransformStamped()
        t.header.frame_id = rs.BASE
        t.child_frame_id = child
        t.transform.rotation.w = 1.0
        tf.transforms.append(t)
    s.callback("/tf_static")(tf)
    return s


def emit(s):
    for k, frame in rs.PRIMARY.items():
        m = rs.TYPES[k]()
        if isinstance(m, LaserScan):
            m.ranges = [1.8]
        else:
            m.data = bytes(16)
        m.header.stamp = s.node.get_clock().now().to_msg()
        m.header.frame_id = frame
        s.callback(k)(m)


def test_real_bag(tmp_path):
    s = mock_sensors()
    s.begin(tmp_path)
    emit(s)
    middle = time.time_ns()
    emit(s)
    s.end()
    result = rec.audit_bag(tmp_path, [middle])
    assert result["complete"] and result["counts"]["/tf_static"] == 1
    assert not rec.audit_bag(tmp_path, [1])["complete"]


def test_missing_sensor(tmp_path):
    s = mock_sensors()
    s.begin(tmp_path)
    s.callback("/scan")(LaserScan())
    s.end()
    assert not rec.audit_bag(tmp_path, [1])["complete"]


class Camera:
    sequence = 0
    fps = 15
    config = {}

    def next(self, seq):
        if not seq:
            self.start = time.monotonic_ns()
        stamp = self.start + round(seq * 1e9 / self.fps)
        return np.full((480, 640, 3), seq % 255, dtype=np.uint8), stamp, stamp, stamp, 1, seq + 1


def test_video_and_review(tmp_path):
    rows = rec.plan("00_test", 0, 0)
    result = rec.record(tmp_path, rows, Camera(), None, threading.Event(), lambda *x: None, True)
    assert not result["complete"] and result["video"]["decoded"] == 151
    assert rec.read(tmp_path / "segments.csv")[0]["confirmed"] == "no"
    rec.confirm(tmp_path, 0, 2, 12, "", "test")
    assert rec.read(tmp_path / "segments.csv")[0]["confirmed"] == "yes"


def test_interrupt(tmp_path):
    stop = threading.Event()

    def update(_, sec):
        if sec > 1:
            stop.set()

    result = rec.record(
        tmp_path, rec.plan("01_standing", 15, 10), Camera(), None, stop, update, True
    )
    assert result["interrupted"] and 10 < result["video"]["decoded"] < 30
    assert not result["complete"]


def test_retake(tmp_path, monkeypatch):
    monkeypatch.setattr(rec.shutil, "disk_usage", lambda p: SimpleNamespace(free=10**11))
    a, b = [rec.allocate(tmp_path, "01_standing", 75) for i in range(2)]
    assert a != b and a.exists()
    with pytest.raises(OSError):
        rec.allocate(tmp_path, "01_standing", 10000)


def test_plan():
    rows = rec.plan("05_lying", 15, 10)
    assert [r["planned_start_s"] for r in rows] == [15, 40, 65]
    assert rows[-1]["planned_end_s"] == 75
    assert rec.sync_stats([0, 1000000000], [60000000])["over50"] == 1
    with pytest.raises(ValueError):
        rec.plan("01_standing", 0, 10)


def test_combined(tmp_path):
    s = mock_sensors()
    running = threading.Event()

    def send():
        while not running.is_set():
            emit(s)
            time.sleep(0.05)

    thread = threading.Thread(target=send)
    thread.start()

    class RealTime(Camera):
        def next(self, seq):
            time.sleep(1 / 15)
            now = time.time_ns()
            return np.zeros((480, 640, 3), np.uint8), time.monotonic_ns(), now, now, 60, seq + 1

    try:
        res = rec.record(
            tmp_path, rec.plan("00_test", 0, 0), RealTime(), s, threading.Event(), lambda *x: None
        )
        print(res)
        assert res["complete"] and res["bag"]["tf_ok"]
        assert res["bag"]["/hokuyo_scan"]["covered"]
    finally:
        running.set()
        thread.join()


def test_gui(tmp_path, monkeypatch):
    import os

    if not os.getenv("DISPLAY"):
        pytest.skip("Tk needs display")
    from vision_lab import recorder as gui

    monkeypatch.setattr(gui, "devices", lambda: [])
    monkeypatch.setattr(rec, "ROOT", tmp_path)
    root = gui.tk.Tk()
    root.withdraw()
    app = gui.App(root, mock_sensors(), tmp_path)
    assert "C920" in app.state.get()
    assert gui.phase(rec.plan("03_sitting", 40, 10), 44)[0] == (0, True)
    gui.image(np.zeros((480, 640, 3), np.uint8))
    app.close()
    root.mainloop()


def test_disconnect(tmp_path):
    class Broken(Camera):
        def next(self, seq):
            if seq >= 5:
                raise OSError("disconnected")
            return super().next(seq)

    result = rec.record(
        tmp_path,
        rec.plan("00_test", 0, 0),
        Broken(),
        None,
        threading.Event(),
        lambda *x: None,
        True,
    )
    assert (
        not result["complete"]
        and result["video"]["failed"] == 1
        and result["video"]["decoded"] == 5
    )


def test_empty_scan():
    s = mock_sensors()
    s.callback("/hokuyo_scan")(LaserScan())
    assert not s.status()["/hokuyo_scan"]["fresh"]
