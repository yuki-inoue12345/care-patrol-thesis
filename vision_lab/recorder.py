"""Japanese single-operator capture UI. No inference, motion or audio input."""

import datetime
import json
import math
import os
import queue
import shutil
import signal
import struct
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
import cv2
import rclpy
from rclpy.signals import SignalHandlerOptions
from . import recording as rec
from .record_camera import Camera, devices
from .record_sensors import Sensors, PRIMARY


def image(frame):
    thumb = cv2.resize(frame, (480, 360), interpolation=cv2.INTER_AREA)
    return tk.PhotoImage(data=cv2.imencode(".png", thumb)[1].tobytes())


def beep(root, n):
    if not shutil.which("paplay"):
        for i in range(n):
            root.after(i * 360, root.bell)
        return

    def play():
        pulse = b"".join(
            struct.pack("<h", int(9500 * math.sin(2 * math.pi * 880 * i / 16000)))
            for i in range(4000)
        ) + bytes(4800)
        try:
            subprocess.run(
                ["paplay", "--raw", "--format=s16le", "--rate=16000", "--channels=1"],
                input=pulse * n,
                timeout=5,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            pass

    threading.Thread(target=play, daemon=True).start()


def review(root, folder):
    frames = rec.read(folder / "frames.csv")
    cap = cv2.VideoCapture(str(folder / "video.avi"))
    if (
        not cap.isOpened()
        or len(frames) != int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        or any(f["saved"] != "1" for f in frames)
    ):
        cap.release()
        messagebox.showerror("要確認", "動画とフレーム記録を照合できません")
        return
    panel = tk.Toplevel(root)
    panel.title("実際の保持区間を確認　" + folder.parent.name)
    pic = ttk.Label(panel)
    pic.pack()
    info = tk.StringVar()
    ttk.Label(panel, textvariable=info).pack()

    def show(val):
        idx = int(float(val))
        cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
        ok, img = cap.read()
        if ok:
            pic.photo = image(img)
            pic.configure(image=pic.photo)
            info.set(f"フレーム {idx}　実経過 {float(frames[idx]['offset_s']):.2f} 秒")

    slider = tk.Scale(
        panel, from_=0, to=len(frames) - 1, length=540, orient="horizontal", command=show
    )
    slider.pack()
    bar = ttk.Frame(panel)
    bar.pack()
    rows = rec.read(folder / "segments.csv")
    box = ttk.Combobox(
        bar, state="readonly", values=[r["distance_m"] + " m" for r in rows], width=8
    )
    box.pack(side="left")
    box.current(0)
    begin, end, near, note = [tk.StringVar() for _ in range(4)]
    for title, var in [("開始", begin), ("終了", end)]:
        ttk.Button(bar, text=title, command=lambda v=var: v.set(slider.get())).pack(side="left")
        ttk.Label(bar, textvariable=var, width=6).pack(side="left")
    details = tk.StringVar()
    ttk.Label(panel, textvariable=details).pack()
    for title, var in [("最近点 m（任意）", near), ("向き・備考", note)]:
        ttk.Label(panel, text=title).pack()
        ttk.Entry(panel, textvariable=var, width=52).pack()

    def select(*_):
        row = rec.read(folder / "segments.csv")[box.current()]
        a, b = row["actual_start_s"], row["actual_end_s"]
        details.set(
            f"予定 {row['planned_start_s']}〜{row['planned_end_s']}秒　確認済 {a or '未'}〜{b or '未'}　{row['reference']}"
        )
        near.set(row["nearest_m"])
        note.set(row["notes"])
        begin.set("")
        end.set("")
        slider.set(
            min(
                range(len(frames)),
                key=lambda i: abs(float(frames[i]["offset_s"]) - float(row["planned_start_s"])),
            )
        )

    def save():
        try:
            rec.confirm(
                folder, box.current(), int(begin.get()), int(end.get()), near.get(), note.get()
            )
            select()
        except Exception as exc:
            messagebox.showerror("開始と終了を指定してください", str(exc), parent=panel)

    box.bind("<<ComboboxSelected>>", select)
    ttk.Button(panel, text="この距離の実区間を保存", command=save).pack()
    panel.protocol("WM_DELETE_WINDOW", lambda: (cap.release(), panel.destroy()))
    show(0)
    select()
    panel.grab_set()


def phase(rows, t):
    for i, row in enumerate(rows):
        if t < row["planned_end_s"]:
            hold = t >= row["planned_start_s"]
            limit = row["planned_end_s"] if hold else row["planned_start_s"]
            nxt = rows[i + 1]["distance_m"] + "m" if i + 1 < len(rows) else "終了"
            target = row["distance_m"] + "m" if row["distance_m"] else "試験"
            return (
                i,
                hold,
            ), f"{target} {'姿勢保持' if hold else '移動・準備'}　あと{math.ceil(limit-t)}秒　次 {nxt}"
    return ("end", True), "撮影終了"


class App:
    def __init__(self, root, sensors, session):
        self.root, self.s, self.session = root, sensors, session
        self.camera = None
        self.busy = self.tested = self.closing = False
        self.events = queue.Queue()
        self.stop = threading.Event()
        root.title("ココ介護 ｜ 静止撮影・センサ記録")
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.guide = tk.StringVar(value="駆動遮断を維持し、最初に10秒試験を実施")
        self.state = tk.StringVar()
        self.sensor = tk.StringVar()
        self.elapsed = tk.StringVar()
        tk.Label(
            root, textvariable=self.guide, bg="#14394b", fg="white", font=("", 20, "bold"), pady=9
        ).pack(fill="x")
        ttk.Label(root, textvariable=self.sensor).pack()
        main = ttk.Frame(root, padding=6)
        main.pack(fill="both", expand=True)
        self.pic = ttk.Label(main)
        self.pic.grid(row=0, column=0)
        right = ttk.Frame(main, padding=6)
        right.grid(row=0, column=1, sticky="nsew")
        self.pose = ttk.Combobox(right, state="readonly", values=list(rec.POSES.values()))
        self.pose.current(0)
        self.pose.pack(fill="x")
        self.prep, self.hold = tk.StringVar(value="15"), tk.StringVar(value="10")
        for label, var in [("各移動・準備 秒", self.prep), ("保持 秒", self.hold)]:
            line = ttk.Frame(right)
            line.pack(fill="x")
            ttk.Label(line, text=label).pack(side="left")
            ttk.Spinbox(line, from_=1, to=300, textvariable=var, width=6).pack(side="right")
        ttk.Label(
            right, text="椅子・臥位は準備30〜60秒を推奨\n1音 準備 ／ 2音 保持 ／ 3音 終了"
        ).pack()
        buttons = [
            ("音を確認", lambda: beep(root, 2)),
            ("10秒試験", lambda: self.start(True)),
            ("録画開始（撮り直しは別保存）", lambda: self.start(False)),
            ("録画停止・途中保存", self.stop.set),
            ("選択した動画の実区間を編集", self.edit),
            ("終了", self.close),
        ]
        for label, cmd in buttons:
            ttk.Button(right, text=label, command=cmd).pack(fill="x", pady=2)
        ttk.Label(root, textvariable=self.elapsed).pack()
        ttk.Label(root, textvariable=self.state, foreground="#993300").pack()
        self.list = tk.Listbox(root, height=5, width=94, exportselection=False)
        self.list.pack(fill="x", padx=8)
        ttk.Label(root, text="保存先　" + str(session)).pack()
        self.refresh()
        try:
            choices = devices()
            if len(choices) != 1:
                raise ValueError(f"C920候補 {choices}。1台だけ接続して再起動してください")
            self.camera = Camera(choices[0], sensors.node.get_clock())
            rec.dump(session / "camera_config.json", self.camera.config)
        except Exception as exc:
            self.state.set(str(exc))
        self.tick()

    def refresh(self):
        self.paths = sorted(rec.ROOT.glob("session_*/*/take_*/metadata.json"), reverse=True)
        self.list.delete(0, "end")
        for p in self.paths:
            try:
                label = json.loads(p.read_text())["state"]
            except Exception:
                label = "未確認"
            self.list.insert("end", str(p.parent.relative_to(rec.ROOT)) + "　" + label)

    def edit(self):
        if not self.busy and self.list.curselection():
            p = self.paths[self.list.curselection()[0]].parent
            try:
                review(self.root, p)
            except Exception as exc:
                messagebox.showerror("再生失敗", str(exc))

    def start(self, test):
        if self.busy:
            return
        try:
            if not self.camera or self.camera.error:
                raise ValueError("C920未接続・使用中。接続後に再起動")
            pose = "00_test" if test else list(rec.POSES)[self.pose.current()]
            rows = rec.plan(pose, int(self.prep.get()), int(self.hold.get()))
            status = self.s.status(True)
            missing = [
                k for k in PRIMARY if not status[k]["fresh"] or status[k]["frame_id"] != PRIMARY[k]
            ]
            only = bool(status["error"] or not any(status[k]["fresh"] for k in PRIMARY))
            if only:
                if not messagebox.askyesno(
                    "同時記録不可",
                    str(missing) + status["error"] + "\n今回だけ動画のみで撮影しますか？",
                    default="no",
                ):
                    return
            elif missing:
                if not messagebox.askyesno(
                    "受信不足またはフレーム不一致",
                    str(missing) + "\n取得できるデータだけで続けますか？",
                    default="no",
                ):
                    return
            elif not status["tf_ok"] or (not test and not self.tested):
                if not messagebox.askyesno(
                    "要確認",
                    "静的TF不足または10秒試験未合格です。未確認のまま記録しますか？",
                    default="no",
                ):
                    return
            folder = rec.allocate(self.session, pose, rows[-1]["planned_end_s"])
            rec.dump(self.session / "sensor_config.json", status)
        except Exception as exc:
            messagebox.showerror("開始できません", str(exc))
            return
        self.rows = rows
        self.last = None
        self.busy = True
        self.stop.clear()
        self.pose.configure(state="disabled")
        self.state.set(("動画のみ　" if only else "") + pose)

        def run():
            try:
                result = rec.record(
                    folder,
                    rows,
                    self.camera,
                    self.s,
                    self.stop,
                    lambda mode, t: self.events.put((mode, t)),
                    only,
                )
                self.events.put(("result", result))
            except Exception as exc:
                self.events.put(
                    ("result", dict(state="記録失敗", complete=False, errors=[str(exc)]))
                )

        threading.Thread(target=run).start()

    def finish(self, res):
        self.busy = False
        self.pose.configure(state="readonly")
        v = res.get("video", {})
        b = res.get("bag", {})
        self.tested = (
            res["complete"]
            and not v.get("estimated_missing")
            and all(b[k]["p95_ms"] <= 50 for k in PRIMARY)
            and (self.tested or self.rows[0]["pose"] == "00_test")
        )
        self.refresh()
        self.guide.set(res["state"])
        self.state.set("　".join(res["errors"]))
        text = f"{res['state']}　中断 {res.get('interrupted',False)}\n動画 {v.get('video_s',0):.1f}秒　実測 {v.get('real_fps',0)} fps\n再生 {v.get('decoded',0)}枚 ／ 時刻 {v.get('rows',0)}件　推定欠落 {v.get('estimated_missing',0)}枚\n容量 {res.get('bytes',0)/1e6:.1f} MB　静的TF {b.get('tf_ok',False)}\nbag {b.get('bag_duration_s',0):.1f}秒"
        for k in PRIMARY:
            d = b.get(k, {})
            text += f"\n{k} {b.get('counts',{}).get(k,0)}件　全区間被覆 {d.get('covered',False)}　時差p95 {d.get('p95_ms',0):.1f}ms　50ms超 {d.get('over50',0)}件"
        if not self.tested:
            text += "\n本番前に接続と試験結果を再確認してください。"
        if not self.closing:
            fn = messagebox.showinfo if self.tested else messagebox.showwarning
            fn("保存結果", text + "\n" + " ".join(res["errors"]))

    def tick(self):
        status = self.s.status()
        msg = [] if self.camera else ["C920 未接続・使用中"]
        if self.camera:
            frame, hz = self.camera.preview()
            if frame:
                self.pic.photo = image(frame[0])
                self.pic.configure(image=self.pic.photo)
                msg.append(
                    f"C920 640×480 {hz:.1f}fps"
                    if time.monotonic_ns() - frame[1] < 1e9
                    else "C920停止"
                )
            if self.camera.error:
                self.state.set(self.camera.error)
        for k, title in zip(PRIMARY, ["北陽", "Velodyne"]):
            v = status[k]
            msg.append(title + (" " + str(v["hz"]) + " Hz" if v["fresh"] else " 未受信"))
        msg += ["TF " + ("取得" if status["tf_ok"] else "不足"), status["error"]]
        self.sensor.set("　".join(msg))
        while not self.events.empty():
            mode, t = self.events.get()
            if mode == "result":
                self.finish(t)
            elif mode == "録画":
                key, label = phase(self.rows, t)
                if key != self.last:
                    beep(self.root, 3 if key[0] == "end" else 2 if key[1] else 1)
                    self.last = key
                self.elapsed.set(f"録画 {t:.1f} 秒")
                self.guide.set(label)
            else:
                self.guide.set(mode)
        if self.closing and not self.busy:
            self.root.destroy()
        else:
            self.root.after(100, self.tick)

    def close(self):
        self.closing = True
        self.stop.set()


def main():
    if os.getenv("ROS_DOMAIN_ID") != "54":
        raise SystemExit("ROS_DOMAIN_ID=54 が必要です")
    os.umask(0o077)
    folder = rec.ROOT / datetime.datetime.now().strftime("session_%Y%m%d_%H%M%S_%f")
    folder.mkdir(parents=True)
    rec.dump(
        folder / "session.json",
        dict(
            domain=54,
            tf_prefix="robot",
            lighting="通常照明",
            distance="レンズから基準点までの水平距離",
            ros_clock="system",
            created=time.time_ns(),
        ),
    )
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    sensors = Sensors()
    app = None
    try:
        root = tk.Tk()
        app = App(root, sensors, folder)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: app.close())
        root.mainloop()
    finally:
        if app and app.camera:
            app.camera.close()
        sensors.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
