import fcntl
import math
from pathlib import Path
import subprocess
import threading
import time
from collections import deque
import cv2


def devices():
    found = []
    for entry in sorted(Path("/sys/class/video4linux").glob("video*")):
        if (
            "920" in (entry / "name").read_text().lower()
            and (entry / "index").read_text().strip() == "0"
        ):
            found.append("/dev/" + entry.name)
    return found


class Camera:
    def __init__(self, device, clock, size=(640, 480), fps=15, configure=None):
        if device not in devices():
            raise ValueError("C920未接続。接続後に再起動してください")
        self.guard = open("/tmp/care_patrol_c920.lock", "a")
        try:
            fcntl.flock(self.guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("カメラ使用中")
        if subprocess.run(["fuser", device], capture_output=True).returncode != 1:
            raise RuntimeError(device + " 使用中。V8やナビのプレビューを確認してください")
        self.clock = clock
        self.error = ""
        self.sequence = 0
        self.latest = None
        self.cv = threading.Condition()
        self.stop = threading.Event()
        self.samples = deque(maxlen=45)
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        try:
            if not self.cap.isOpened():
                raise RuntimeError("C920を開けません。使用中または権限不足")
            self.shape = size[::-1]
            if configure:
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            for k, x in [("FRAME_WIDTH", size[0]), ("FRAME_HEIGHT", size[1]), ("FPS", fps)]:
                self.cap.set(getattr(cv2, "CAP_PROP_" + k), x)
            if configure:
                configure()
            for _ in range(10):
                ok, img = self.cap.read()
                if not ok:
                    raise RuntimeError("C920受信失敗。使用中または切断")
            if img.shape[:2] != self.shape:
                raise RuntimeError("指定の解像度を取得できません")
            props = {}
            for k in (
                "FRAME_WIDTH",
                "FRAME_HEIGHT",
                "FPS",
                "AUTO_EXPOSURE",
                "EXPOSURE",
                "GAIN",
                "AUTOFOCUS",
                "FOCUS",
                "AUTO_WB",
                "WB_TEMPERATURE",
                "FOURCC",
            ):
                value = self.cap.get(getattr(cv2, "CAP_PROP_" + k))
                props[k] = value if math.isfinite(value) else None
            self.fps = props["FPS"] or 15.0
            self.config = dict(
                device=device,
                backend="V4L2",
                requested=[*size, fps],
                readback=props,
                timestamp="software after read; read_ms is blocking time, not exposure latency",
                controls="OpenCV reported, zero may mean unsupported",
                codec="MJPG",
                fps=self.fps,
            )
        except Exception:
            self.cap.release()
            self.guard.close()
            raise
        self.thread = threading.Thread(target=self.capture, daemon=True)
        self.thread.start()

    def capture(self):
        try:
            while not self.stop.is_set():
                start = time.monotonic_ns()
                ok, img = self.cap.read()
                mono = time.monotonic_ns()
                wall = time.time_ns()
                ros = self.clock.now().nanoseconds
                if not ok or img.shape[:2] != self.shape:
                    raise OSError("C920切断または解像度変更")
                with self.cv:
                    self.sequence += 1
                    self.samples.append(mono)
                    self.latest = img, mono, wall, ros, (mono - start) / 1e6, self.sequence
                    self.cv.notify_all()
        except Exception as exc:
            with self.cv:
                self.error = str(exc)
                self.cv.notify_all()
        finally:
            self.cap.release()

    def next(self, seq):
        with self.cv:
            if not self.cv.wait_for(lambda: self.sequence > seq or self.error, timeout=2):
                raise TimeoutError("カメラ受信タイムアウト")
            if self.error:
                raise OSError(self.error)
            return self.latest

    def preview(self):
        with self.cv:
            s = self.samples
            hz = (len(s) - 1) * 1e9 / (s[-1] - s[0]) if len(s) > 1 else 0
            return self.latest, hz

    def close(self):
        self.stop.set()
        self.thread.join(3)
        if not self.thread.is_alive():
            self.guard.close()
