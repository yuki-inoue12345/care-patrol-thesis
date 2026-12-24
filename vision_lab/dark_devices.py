"""Hardware adapters used only by the dark room recorder."""

import json, queue, re, subprocess, threading, shutil, time, os, wave, select
import numpy as np
from .record_sensors import Sensors, TYPES, PRIMARY
from . import recording as rec


class BufferedSensors(Sensors):
    def begin(self, folder):
        self.pending = queue.Queue(32)
        self.overflow = []
        self.queued = True
        self.accepted = self.written = 0
        self.drained = False

        def drain():
            while True:
                item = self.pending.get()
                if item is None:
                    return
                try:
                    super(BufferedSensors, self).write(*item)
                    self.written += 1
                except Exception as e:
                    self.failure = str(e)

        self.thread = threading.Thread(target=drain, daemon=True)
        self.thread.start()
        super().begin(folder)

    def write(self, topic, msg, now):
        if self.queued:
            try:
                self.pending.put_nowait((topic, msg, now))
                self.accepted += 1
            except queue.Full:
                self.overflow.append([topic, now])

    def end(self):
        with self.lock:
            if getattr(self, "queued", False):
                self.queued = False
                self.pending.put(None)
                self.thread.join()
        super().end()
        if hasattr(self, "pending"):
            self.drained = (
                self.pending.empty()
                and not self.thread.is_alive()
                and self.accepted == self.written
            )
            if not self.drained and not self.failure:
                self.failure = "書込件数不一致"


def gaps(folder):
    rows = rec.read(folder / "sensors.csv")
    ts = {topic: [int(r["header_ns"]) for r in rows if r["topic"] == topic] for topic in TYPES}
    # Exact stamp comparison is only meaningful for a scan derived from this cloud.
    missing = sorted(set(ts["/scan3"]) - set(ts["/velodyne_points"]))
    out = dict(no_messages=[k for k, v in ts.items() if not v], scan3_without_cloud_ns=missing)
    for k, t in ts.items():
        if len(t) < 3 or k.startswith("/tf"):
            continue
        period = float(np.median(np.diff(t)))
        if period > 0:
            out[k] = [
                dict(start_ns=a, end_ns=b, estimated=max(1, round((b - a) / period) - 1))
                for a, b in zip(t, t[1:])
                if b - a > period * 1.7
            ]
    out["loss"] = {}
    for topic in PRIMARY:
        n = len(ts[topic])
        missing = sum(g["estimated"] for g in out.get(topic, []))
        valid = n >= 3 and all(a < b for a, b in zip(ts[topic], ts[topic][1:]))
        out["loss"][topic] = dict(
            count=n,
            estimated_missing=missing if valid else None,
            estimated_loss_pct=round(100 * missing / (n + missing), 3) if valid else None,
        )
    return out


def output(*args):
    p = subprocess.run(
        args, capture_output=True, text=True, timeout=6, env=dict(os.environ, LC_ALL="C")
    )
    if p.returncode:
        raise RuntimeError(p.stderr or " ".join(args) + " 失敗")
    return p.stdout


def sources():
    data = json.loads(output("pactl", "-f", "json", "list", "sources"))

    def usable(s):
        name = s["name"].lower()
        return name.startswith("alsa_input.") and not any(
            x in name for x in ["monitor", "0c76", "usb_pnp_audio_device"]
        )

    return {
        s["name"]: {
            k: s.get(k) for k in ["name", "description", "volume", "sample_specification", "mute"]
        }
        for s in sorted(data, key=lambda s: "920" not in s["name"].lower())
        if usable(s)
    }


def audio(folder, cfg, rows, stop, update, *, on_pcm=None):
    name = cfg["mic"]
    info = sources().get(name)
    if not info or info["mute"]:
        raise ValueError("選択マイクが未接続または消音です")
    spec = info.get("sample_specification") or ""
    match = re.search(r"(\d+)ch\s+(\d+)Hz", spec, re.I)
    if match:
        channels, rate = map(int, match.groups())
    elif "c920" in name.lower() and not spec:
        channels, rate = 2, 32000
    else:
        raise ValueError("入力形式不明。機器一覧でサンプリング周波数とチャンネルを確認")
    if channels not in (1, 2) or not 8000 <= rate <= 192000:
        raise ValueError("対応外の入力形式 " + spec)
    stride = channels * 2
    info.update(
        rate=rate,
        channels=channels,
        pcm="s16le",
        clock="first pipe read, not ADC",
        system_ns=time.time_ns(),
    )
    rec.dump(folder / "audio_config.json", info)
    total = rows[-1]["planned_end_s"] * rate
    n = 0
    started = time.monotonic()
    with wave.open(str(folder / "audio.wav"), "wb") as w:
        w.setparams((channels, 2, rate, 0, "NONE", "NONE"))
        with subprocess.Popen(
            [
                "parec",
                "--device=" + name,
                "--raw",
                "--format=s16le",
                f"--rate={rate}",
                f"--channels={channels}",
                "--latency-msec=50",
            ],
            stdout=subprocess.PIPE,
        ) as proc:
            try:
                tail = b""
                while n < total and not stop.is_set():
                    if not select.select([proc.stdout], [], [], 2)[0]:
                        raise TimeoutError("音声受信停止")
                    block = os.read(
                        proc.stdout.fileno(), min(12800, (total - n) * stride - len(tail))
                    )
                    if not block:
                        raise RuntimeError("マイク切断")
                    if n == 0:
                        info["first_read_ns"] = time.time_ns()
                    block = tail + block
                    size = len(block) // stride * stride
                    tail = block[size:]
                    chunk = block[:size]
                    w.writeframesraw(chunk)
                    if on_pcm is not None:
                        on_pcm(chunk)
                    n += size // stride
                    update("録音", n / rate)
                    if shutil.disk_usage(folder).free < rec.GB:
                        raise OSError("残容量1GB未満")
            finally:
                if proc.poll() is None:
                    proc.terminate()
                try:
                    proc.wait(2)
                except subprocess.TimeoutExpired:
                    proc.kill()
    info.update(wall_seconds=time.monotonic() - started, end_ns=time.time_ns())
    rec.dump(folder / "audio_config.json", info)
    return audit_audio(folder, total, rate, channels)


def audit_audio(folder, total, rate=32000, channels=2):
    with wave.open(str(folder / "audio.wav"), "rb") as w:
        data = np.frombuffer(w.readframes(w.getnframes()), "<i2")
        if w.getparams()[:3] != (channels, 2, rate) or not len(data):
            raise ValueError("WAV形式または長さが不正")
    z = data.astype(float) / 32768
    clip = int(np.count_nonzero((data == 32767) | (data == -32768)))
    return dict(
        rate=rate,
        channels=channels,
        seconds=len(data) / (rate * channels),
        rms_dbfs=float(10 * np.log10(max(1e-15, np.mean(z * z)))),
        peak_dbfs=float(20 * np.log10(max(1e-9, np.max(abs(z))))),
        clips=clip,
        ok=len(data) == channels * total and clip == 0 and bool(np.any(data)),
    )


def vctl(device, *args):
    return output("v4l2-ctl", "-d", device, *args)


def snapshot(device):
    raw = vctl(device, "--list-ctrls-menus")
    values = {}
    for line in raw.splitlines():
        m = re.match(r"\s*(\w+)\s+0x.*?value=(-?\d+)", line)
        if m:
            values[m[1]] = int(m[2])
    return dict(
        device=device,
        controls=values,
        raw=raw,
        formats=vctl(device, "--list-formats-ext"),
        current=vctl(device, "--get-fmt-video", "--get-parm"),
    )


def changes(profile, values, cfg):
    out = {}

    def put(keys, value):
        name = next((k for k in keys.split() if k in values), None)
        if not name:
            raise ValueError("制御非対応 " + keys)
        out[name] = value

    if profile in ("全自動", "手動露出", "手動露出＋ゲイン"):
        put("auto_exposure exposure_auto", 3 if profile == "全自動" else 1)
    if profile in ("固定焦点", "全自動"):
        put("focus_automatic_continuous focus_auto", int(profile == "全自動"))
    if profile in ("固定WB", "全自動"):
        put("white_balance_automatic white_balance_temperature_auto", int(profile == "全自動"))
    if profile == "固定焦点":
        put("focus_absolute", cfg["focus"])
    if profile == "固定WB":
        put("white_balance_temperature", cfg["wb"])
    if profile.startswith("手動"):
        put("exposure_time_absolute exposure_absolute", cfg["exposure"])
    if profile == "手動露出＋ゲイン":
        put("gain", cfg["gain"])
    return out


def already_auto(values):
    requested = changes("全自動", values, {})
    return all(values[k] == v for k, v in requested.items())


def format_values(current):
    size = re.search(r"Width/Height\s*:\s*(\d+)/(\d+)", current)
    codec = re.search(r"Pixel Format\s*:\s*'(.{4})'", current)
    fps = re.search(r"Frames per second\s*:\s*([0-9.]+)", current)
    if not size or not codec or not fps:
        raise ValueError("変更前の形式・FPSを確認できません")
    return (*size.groups(), codec[1], float(fps[1]))


class Control:
    def __init__(self, device, profile, cfg, folder):
        self.device = device
        self.folder = folder
        self.touched = []
        self.before = snapshot(device)
        self.original = format_values(self.before["current"])
        self.opened = False
        self.request = changes(profile, self.before["controls"], cfg)
        self.report = dict(before=self.before, requested=self.request, restored=None)
        self.save()

    def save(self):
        rec.dump(self.folder / "controls.json", self.report)

    def apply(self):
        self.opened = True
        for key, v in self.request.items():
            self.touched.append(key)
            vctl(self.device, "--set-ctrl", f"{key}={v}")
        self.verify()

    def verify(self):
        current = snapshot(self.device)
        self.report["actual"] = current
        tolerated = {}
        mismatches = []
        for key, requested in self.request.items():
            actual = current["controls"].get(key)
            if actual == requested:
                continue
            if key == "gain" and type(actual) is int and abs(actual - requested) <= 1:
                tolerated[key] = dict(requested=requested, actual=actual, delta=actual - requested)
            else:
                mismatches.append(key)
        self.report.setdefault("verifications", []).append(
            dict(tolerated=tolerated, mismatches=mismatches)
        )
        self.save()
        if mismatches:
            raise RuntimeError("カメラ設定不一致")

    def restore(self):
        old = self.before["controls"]
        errors = []
        if not self.opened:
            self.report["status"] = "未適用"
            self.save()
            return
        if self.touched:
            for key in reversed(self.touched):
                try:
                    vctl(self.device, "--set-ctrl", f"{key}={old[key]}")
                except Exception as e:
                    errors.append(str(e))
        if format_values(snapshot(self.device)["current"]) != self.original:
            width, height, fmt, fps = self.original
            vctl(
                self.device,
                f"--set-fmt-video=width={width},height={height},pixelformat={fmt}",
                "--set-parm",
                str(fps),
            )
        after = snapshot(self.device)
        self.report["after"] = after
        # Auto-controlled values can move immediately once automatic mode resumes.
        dynamic = set()
        for keys, dependent in [
            ("auto_exposure exposure_auto", "exposure_time_absolute exposure_absolute gain"),
            ("focus_automatic_continuous focus_auto", "focus_absolute"),
            ("white_balance_automatic white_balance_temperature_auto", "white_balance_temperature"),
        ]:
            auto = 3 if keys.startswith("auto_exposure") else 1
            if any(old.get(k) == auto and after["controls"].get(k) == auto for k in keys.split()):
                dynamic.update(dependent.split())
        diff = [k for k in self.request if after["controls"].get(k) != old[k] and k not in dynamic]
        self.report["auto_varying"] = sorted(dynamic.intersection(self.request))
        if format_values(after["current"]) != self.original:
            diff.append("format/fps")
        self.report.update(errors=errors, different=diff, restored=not errors and not diff)
        self.save()
        if errors or diff:
            raise RuntimeError("設定復元を確認できません " + str(errors + diff))
