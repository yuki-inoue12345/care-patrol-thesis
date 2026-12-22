"""Synthetic devices only. No ROS graph, motion, real audio playback or recording."""

import json, time, threading, os, copy, sys, subprocess
from types import SimpleNamespace
import pytest
from vision_lab import (
    dark_plan as p,
    dark_gui as g,
    dark_capture as c,
    dark_devices as dev,
    recording as rec,
)
from recording_checks import mock_sensors, emit, Camera


@pytest.fixture
def cfg():
    d = copy.deepcopy(p.DEFAULT)
    d.update(
        clothes={x: {"match": x == "A"} for x in "ABCD"}, device="/dev/mock", equipment="NUCのみ"
    )
    return d


def test_matrix(cfg):
    ts = p.plan(cfg)
    for mode, n in enumerate([3, 21, 36, 36, 3, 24, 11, 3]):
        assert sum(t["mode"] == p.MODES[mode] for t in ts) == n
    assert len(set(t["id"] for t in ts)) == len(ts)
    assert all(t["light"] == "A" for t in ts if t["mode"] == "登録画像")
    assert sum(len(t["rows"]) for t in ts if t["mode"] == "指定服装") == 108
    assert sum(len(t["rows"]) for t in ts if t["mode"] == "姿勢・距離") == 63
    cfg.update(side=True, turn=True, single=True, series=False, dist="4.1 2.7")
    ts = p.plan(cfg)
    assert sum(t["mode"] == "移動・追跡" for t in ts) == 33
    assert all(len(t["rows"]) == 1 for t in ts if t["mode"] == "姿勢・距離")
    assert all(len(t["rows"]) == 4 for t in ts if t["mode"] == "指定服装")
    for bad in ["nan", "0", "", "3 3", "1 4"]:
        with pytest.raises(ValueError):
            p.plan(dict(cfg, dist=bad))


def test_book(tmp_path):
    b = p.Book(tmp_path)
    t = b.tasks[0]
    a = p.allocate(tmp_path, t)
    b.mark(t, "録画中", a)
    b2 = p.Book(tmp_path)
    assert b2.state[t["id"]]["status"] == "要確認"
    other = p.allocate(tmp_path, t)
    assert other != a
    b2.mark(t, "取得済み", other)
    assert p.Book(tmp_path).state[t["id"]]["take"] == str(other.relative_to(tmp_path))
    assert rec.read(tmp_path / "conditions.csv")[0]["pose"] == "無人"


def test_capacity(tmp_path, cfg, monkeypatch):
    monkeypatch.setattr(p.shutil, "disk_usage", lambda _: SimpleNamespace(free=10))
    with pytest.raises(OSError):
        p.allocate(tmp_path, p.plan(cfg)[0])
    res = rec.record(
        tmp_path,
        rec.plan("00_test", 0, 0),
        Camera(),
        None,
        threading.Event(),
        lambda *_: None,
        True,
    )
    assert res["errors"] and res["video"]["decoded"] == 15


def test_async(tmp_path):
    s = mock_sensors()
    s.__class__ = dev.BufferedSensors
    s.begin(tmp_path)
    emit(s)
    middle = time.time_ns()
    emit(s)
    s.end()
    assert rec.audit_bag(tmp_path, [middle])["complete"]
    assert "/scan3" in dev.gaps(tmp_path)["no_messages"] and not s.thread.is_alive()


def test_gap(tmp_path):
    rec.table(
        tmp_path / "sensors.csv",
        [
            dict(topic=t, header_ns=n)
            for t, ns in [("/scan3", [1, 2, 3, 4, 5, 6]), ("/velodyne_points", [1, 2, 5, 6])]
            for n in ns
        ],
    )
    z = dev.gaps(tmp_path)
    assert z["scan3_without_cloud_ns"] == [3, 4]
    assert z["/velodyne_points"][0]["estimated"] == 2
    assert z["loss"]["/velodyne_points"]["estimated_loss_pct"] == 33.333


@pytest.mark.parametrize("mode", ["登録画像", "指定服装", "手動録画"])
def test_capture(mode, tmp_path, cfg, monkeypatch):
    t = next(t for t in p.plan(cfg) if t["mode"] == mode)
    monkeypatch.setattr(
        c,
        "Camera",
        lambda *args: SimpleNamespace(
            **dict(sequence=0, fps=15, config={}, next=Camera().next, close=lambda: None)
        ),
    )
    monkeypatch.setattr(c, "wait", lambda *_: None)
    stop = threading.Event()

    def update(text, n):
        if mode == "手動録画" and text.startswith("開始"):
            stop.set()

    res = c.capture(tmp_path, t, cfg, mock_sensors(), stop, update, lambda *_: None)
    assert not res["errors"], res["errors"]
    assert res["complete"] == (mode != "手動録画")
    if mode == "手動録画":
        assert res["interrupted"] and res["state"] == "再撮影必要" and res["video"]["decoded"] == 1
    assert (tmp_path / "registration.png").exists() == (mode == "登録画像")
    assert (tmp_path / "quality_check.json").is_file()
    if mode == "指定服装":
        assert len(res["cues"]) == 7
        rec.confirm(tmp_path, 0, 230, 300, "", "ok")
        assert rec.read(tmp_path / "segments.csv")[0]["confirmed"] == "yes"


def test_mic(tmp_path, monkeypatch, cfg):
    m = "alsa_input.usb_C920"
    cfg["mic"] = m
    monkeypatch.setattr(
        dev,
        "output",
        lambda *args: json.dumps(
            [
                dict(name=n, mute=False, volume={})
                for n in [m, "alsa_input.usb-0c76_USB_PnP_Audio_Device", "foo.monitor"]
            ]
        ),
    )
    assert list(dev.sources()) == [m]
    real = subprocess.Popen
    monkeypatch.setattr(
        dev.subprocess,
        "Popen",
        lambda *a, **kw: real(
            [sys.executable, "-c", "import sys;sys.stdout.buffer.write(bytes([60,1,20,2])*32000)"],
            **kw,
        ),
    )
    result = dev.audio(tmp_path, cfg, [dict(planned_end_s=1)], threading.Event(), lambda *_: None)
    assert result["ok"] and result["clips"] == 0 and result["seconds"] == 1
    assert not dev.audit_audio(tmp_path, 64000)["ok"]


def test_control(tmp_path, monkeypatch, cfg):
    old = {"focus_automatic_continuous": 1, "focus_absolute": 130}
    values = old.copy()

    def mock(device, *args):
        if args[0] == "--set-ctrl":
            k, v = args[1].split("=")
            values[k] = int(v)
        elif args[0] == "--list-ctrls-menus":
            return "\n".join(f"{k} 0x1 (int) : value={v}" for k, v in values.items())
        return "Width/Height : 640/480\nPixel Format : 'MJPG'\nFrames per second: 15.000"

    monkeypatch.setattr(dev, "vctl", mock)
    ctl = dev.Control("mock", "固定焦点", cfg, tmp_path)
    ctl.apply()
    assert values["focus_absolute"] == 30
    ctl.restore()
    assert values == old and ctl.report["restored"]
    with pytest.raises(ValueError):
        dev.changes("手動露出", {}, cfg)


def test_ui(tmp_path, monkeypatch):
    monkeypatch.setattr(g, "devices", lambda: [])
    monkeypatch.setattr(g, "sources", lambda: {})
    root = g.tk.Tk()
    root.withdraw()
    a = g.App(root, mock_sensors(), p.Book(tmp_path))
    a.mode.set("姿勢・距離")
    a.light.set("B")
    a.refresh()
    assert len(a.visible) == 7
    a.configure({"single": True})
    assert len(a.visible) == 21
    a.mark("スキップ")
    assert p.Book(tmp_path).state
    root.update()
    a.close()
    root.mainloop()


def test_combined_recording(tmp_path, monkeypatch, cfg):
    s = mock_sensors()
    s.__class__ = dev.BufferedSensors
    t = next(t for t in p.plan(dict(cfg, duration=2)) if t["mode"] == "人物不在")

    class Live(Camera):
        def close(self):
            pass

        def next(self, seq):
            time.sleep(1 / 15)
            wall = time.time_ns()
            return (
                dev.np.zeros((480, 640, 3), dev.np.uint8),
                time.monotonic_ns(),
                wall,
                wall,
                60,
                seq + 1,
            )

    monkeypatch.setattr(c, "Camera", lambda *args: Live())
    monkeypatch.setattr(c, "wait", lambda *_: None)
    done = threading.Event()

    def feed():
        while not done.wait(0.04):
            emit(s)

    emit(s)
    thread = threading.Thread(target=feed)
    thread.start()
    try:
        a = c.capture(tmp_path, t, cfg, s, threading.Event(), lambda *_: None, lambda _: None)
        assert a["complete"] and a["video"]["decoded"] > 25 and a["bag"]["tf_ok"], a["errors"]
        assert "/scan3" in a["gaps"]["no_messages"] and a["state"] == "要確認"
    finally:
        done.set()
        thread.join()


def test_audio_schedule(cfg):
    t = next(t for t in p.plan(cfg) if t["label"] == "小声")
    assert t["rows"][0]["action"] == t["rows"][-1]["action"] == "無言"
    assert all(r["distance_m"] == 1.8 for r in t["rows"])
    assert c.phase(t["rows"], 5)[0] == (1, False)
    assert c.phase(t["rows"], 7)[0] == (1, True)


def test_isolation_and_settings(cfg):
    assert all(t["source"] != "B" for t in p.plan(dict(cfg, camera_only=True)))
    cfg["lights"]["D"] = {"room": False, "led": True, "明るさ": "low"}
    ts = p.plan(cfg)
    assert sum(t["light"] == "D" and t["mode"] == "人物不在" for t in ts) == 1
    assert all(t["light"] != "D" for t in ts if t["mode"] == "登録画像")
    assert len({t["id"] for t in ts}) == len(ts)


def test_failure_restores(tmp_path, monkeypatch, cfg):
    calls = []

    class Control:
        def __init__(self, *args):
            pass

        def apply(self):
            calls.append("apply")
            raise RuntimeError("設定反映失敗")

        def restore(self):
            calls.append("restore")

    monkeypatch.setattr(c, "Control", Control)
    monkeypatch.setattr(c, "Camera", lambda *args: args[-1]())
    t = next(t for t in p.plan(cfg) if t["profile"] == "全自動")
    a = c.capture(
        tmp_path, t, cfg, mock_sensors(), threading.Event(), lambda *_: None, lambda _: None
    )
    assert calls == ["apply", "restore"] and a["errors"] and not a["complete"]


def test_ui_start_and_finish(tmp_path, monkeypatch):
    monkeypatch.setattr(g, "devices", lambda: ["/dev/mock"])
    monkeypatch.setattr(g, "sources", lambda: {})
    monkeypatch.setattr(g, "beep", lambda *_: None)
    monkeypatch.setattr(g.messagebox, "askyesno", lambda *a, **k: True)
    monkeypatch.setattr(
        c,
        "Camera",
        lambda *args: SimpleNamespace(
            sequence=0,
            fps=15,
            config={},
            next=Camera().next,
            close=lambda: None,
            preview=lambda: (None, 0),
        ),
    )
    monkeypatch.setattr(c, "wait", lambda *_: None)
    root = g.tk.Tk()
    root.withdraw()
    a = g.App(root, mock_sensors(), p.Book(tmp_path))
    a.mode.set("手動録画")
    a.configure({"duration": 2})
    first = a.selected()["id"]
    a.start()
    deadline = time.monotonic() + 8
    while a.busy and time.monotonic() < deadline:
        root.update()
        time.sleep(0.02)
    assert not a.busy and a.book.state[first]["status"] == "取得済み"
    assert a.last.is_dir() and rec.read(tmp_path / "results.csv")[0]["id"] == first
    assert a.selected()["id"] != first
    a.close()
    root.mainloop()


@pytest.mark.parametrize("channels", [1, 2])
def test_external_48k(tmp_path, cfg, monkeypatch, channels):
    cfg["mic"] = "alsa_input.external"
    monkeypatch.setattr(
        dev,
        "sources",
        lambda: {cfg["mic"]: dict(mute=False, sample_specification=f"s16le {channels}ch 48000Hz")},
    )
    real = subprocess.Popen

    def pipe(args, **kw):
        assert "--rate=48000" in args and f"--channels={channels}" in args
        return real(
            [
                sys.executable,
                "-c",
                f"import sys;sys.stdout.buffer.write(bytes([1,2])*{48000*channels})",
            ],
            **kw,
        )

    monkeypatch.setattr(dev.subprocess, "Popen", pipe)
    times = []
    a = dev.audio(
        tmp_path, cfg, [dict(planned_end_s=1)], threading.Event(), lambda _, t: times.append(t)
    )
    assert a["ok"] and a["rate"] == 48000 and a["channels"] == channels and times[-1] == 1


def test_silent_visual_and_priority(cfg):
    tasks = p.plan(dict(cfg, prep=10))
    poses = [t for t in tasks if t["mode"] == "姿勢・距離"]
    assert all(
        r["planned_start_s"] - r["move_start_s"] == (35 if "仰向け" in t["label"] else 10)
        for t in poses
        for r in t["rows"]
    )
    assert [t["profile"] for t in tasks if t["profile"]][:3] == [
        "基準",
        "手動露出",
        "手動露出＋ゲイン",
    ]
    values = dict(auto_exposure=3, focus_automatic_continuous=1, white_balance_automatic=1)
    assert dev.already_auto(values) and not dev.already_auto(dict(values, auto_exposure=1))
    rows = next(t["rows"] for t in tasks if t["label"] == "普通")
    assert c.phase(rows, 5)[1].startswith("■")
    assert c.phase(rows, 7)[1].startswith("● 発話中")
    assert c.phase(rows, 11)[1].startswith("■")
    assert c.phase(rows, 41)[1].startswith("■ 無言")


def test_queue_full_drain(tmp_path, monkeypatch):
    s = mock_sensors()
    s.__class__ = dev.BufferedSensors
    release = threading.Event()
    entered = threading.Event()
    write = dev.Sensors.write

    def delayed(self, *args):
        entered.set()
        assert release.wait(5)
        write(self, *args)

    monkeypatch.setattr(dev.Sensors, "write", delayed)
    s.begin(tmp_path)
    assert entered.wait(2)
    for _ in range(20):
        emit(s)
    assert len(s.overflow) == 8
    t = threading.Thread(target=s.end)
    t.start()
    release.set()
    t.join(5)
    assert not t.is_alive() and s.drained and s.written == s.accepted == 33
    assert sum(rec.audit_bag(tmp_path, [time.time_ns()])["counts"].values()) == 33


def test_partial_control_failure(tmp_path, monkeypatch, cfg):
    old = dict(auto_exposure=3, exposure_time_absolute=40, gain=10)
    values = old.copy()

    def vctl(device, *args):
        if args[0] == "--set-ctrl":
            key, v = args[1].split("=")
            values[key] = int(v)
            if key == "gain" and int(v) == cfg["gain"]:
                raise RuntimeError("gain failed")
        elif args[0] == "--list-ctrls-menus":
            return "\n".join(f"{k} 0x1 (int) : value={v}" for k, v in values.items())
        return "Width/Height : 640/480\nPixel Format : 'MJPG'\nFrames per second: 15.000"

    monkeypatch.setattr(dev, "vctl", vctl)
    ctl = dev.Control("mock", "手動露出＋ゲイン", cfg, tmp_path)
    assert json.loads((tmp_path / "controls.json").read_text())["before"]["controls"] == old
    with pytest.raises(RuntimeError):
        ctl.apply()
    ctl.restore()
    assert values == old and ctl.report["restored"]


def test_report(tmp_path, capsys):
    b = p.Book(tmp_path / "session_mock_dark")
    t = next(t for t in p.plan(dict(b.cfg, duration=60)) if t["source"] == "B")
    dest = b.path / "manual" / "take_1"
    dest.mkdir(parents=True)
    rec.dump(
        dest / "quality_check.json",
        dict(
            task=t,
            state="取得済み",
            complete=True,
            errors=[],
            warnings=[],
            files={},
            queue=dict(drained=True, overflow=0),
        ),
    )
    g.report(tmp_path)
    assert "134本" in capsys.readouterr().out


def test_speech_test_and_real_gui_timing(tmp_path, monkeypatch):
    monkeypatch.setattr(g, "devices", lambda: [])
    monkeypatch.setattr(g, "sources", lambda: {})
    root = g.tk.Tk()
    root.withdraw()
    a = g.App(root, mock_sensors(), p.Book(tmp_path))
    try:
        a.timing()
        window = next(w for w in root.winfo_children() if isinstance(w, g.tk.Toplevel))
        entry = window.grid_slaves(row=3, column=1)[0]
        entry.delete(0, "end")
        entry.insert(0, "10")
        next(w for w in window.winfo_children() if isinstance(w, g.ttk.Button)).invoke()
        assert a.book.cfg["prep"] == 10 and p.Book(tmp_path).cfg["lying"] == 35
        t = next(t for t in a.book.tasks if t["label"] == "普通")
        rows = g.speech_test(t)["rows"]
        assert rows[-1]["planned_end_s"] == 20
        assert [c.phase(rows, x)[1][0] for x in (0, 3, 5, 9, 11, 15)] == list("■■●■●■")
    finally:
        a.close()
        root.mainloop()


def test_queue_write_failure(tmp_path, monkeypatch):
    s = mock_sensors()
    s.__class__ = dev.BufferedSensors

    def fail(*args):
        raise OSError("simulated disk error")

    monkeypatch.setattr(dev.Sensors, "write", fail)
    s.begin(tmp_path)
    s.end()
    assert s.failure and not s.drained and s.written == 0 and not s.thread.is_alive()
