"""Independent dark-room recorder. Only ROS subscriptions, no robot control."""

import copy, csv, datetime, fcntl, json, os, queue, shutil, signal, subprocess, sys, threading, time
import tkinter as tk
from tkinter import ttk, messagebox
import rclpy
from rclpy.signals import SignalHandlerOptions
from . import recording as rec
from .recorder import beep, image, review
from .record_camera import devices
from .dark_devices import BufferedSensors, sources, snapshot, TYPES, already_auto
from .dark_plan import Book, DEFAULT, MODES, LIGHT, FIELDS, plan, allocate, estimate, speech_test
from .dark_capture import capture


def session(new=False):
    rec.ROOT.mkdir(parents=True, exist_ok=True)
    old = sorted(p.parent for p in rec.ROOT.glob("session_*_dark/experiment_plan.json"))
    if old and not new:
        return Book(old[-1])
    return Book(rec.ROOT / datetime.datetime.now().strftime("session_%Y%m%d_%H%M%S_%f_dark"))


def form(parent, title, fields, initial, save):
    win = tk.Toplevel(parent)
    win.title(title)
    win.transient(parent)
    win.grab_set()
    data = {}
    for i, (k, label) in enumerate(fields.items()):
        v = initial.get(k, "")
        ttk.Label(win, text=label).grid(row=i, column=0, sticky="w", padx=8, pady=3)
        if isinstance(v, bool):
            var = tk.BooleanVar(value=v)
            item = ttk.Checkbutton(win, variable=var)
        else:
            var = tk.StringVar(value=v)
            item = ttk.Entry(win, textvariable=var, width=36)
        data[k] = var
        item.grid(row=i, column=1, sticky="w", padx=6)

    def commit():
        try:
            save(
                {
                    k: int(v.get()) if type(initial.get(k)) is int else v.get()
                    for k, v in data.items()
                }
            )
            win.destroy()
        except Exception as e:
            messagebox.showerror("入力を確認", str(e), parent=win)

    ttk.Button(win, text="保存", command=commit).grid(row=len(fields), column=1, pady=7)


class App:
    def __init__(self, root, sensors, book):
        self.root = root
        self.s = sensors
        self.book = book
        self.busy = False
        self.closing = False
        self.events = queue.Queue()
        self.stop = threading.Event()
        self.camera = None
        self.restore_error = False
        self.last = None
        root.title("ココ介護　暗所実験　｜　静止・駆動隔離専用")
        self.note = tk.StringVar()
        self.state = tk.StringVar(value="実測距離、照明、駆動隔離を確認してください")
        self.info = tk.StringVar()
        self.stats = tk.StringVar()
        self.mode = tk.StringVar(value="すべて")
        self.light = tk.StringVar(value="すべて")
        self.dev = tk.StringVar()
        self.mic = tk.StringVar()
        self.locked = []

        def bar():
            b = ttk.Frame(root)
            b.pack(fill="x", padx=6, pady=3)
            return b

        def button(b, name, cmd):
            v = ttk.Button(b, text=name, command=lambda: self.guard(cmd))
            v.pack(side="left", padx=2)
            self.locked.append(v)
            return v

        def box(b, var, width):
            w = ttk.Combobox(b, width=width, textvariable=var, state="readonly")
            w.pack(side="left", padx=4)
            self.locked.append(w)
            return w

        top = bar()
        self.modes = box(top, self.mode, 14)
        self.modes["values"] = ["すべて"] + MODES
        self.lights = box(top, self.light, 10)
        for b in (self.modes, self.lights):
            b.bind("<<ComboboxSelected>>", lambda e: self.refresh())
        for title, cmd in [
            ("距離・秒数", self.timing),
            ("照明", self.lighting),
            ("服装登録", self.clothing),
            ("撮り方", self.options),
            ("設定比較", self.profile),
            ("新規セッション", self.new),
        ]:
            button(top, title, cmd)
        row = bar()
        ttk.Label(row, text="C920").pack(side="left")
        self.cameras = box(row, self.dev, 14)
        ttk.Label(row, text="マイク").pack(side="left")
        self.mics = box(row, self.mic, 38)
        button(row, "再検索", self.scan)
        button(row, "音確認", lambda: beep(root, 2))
        button(row, "機器一覧", self.inspect)
        button(row, "20秒音声試験", lambda: self.start("speech"))
        self.equip = tk.StringVar(value=book.cfg["equipment"])
        row = bar()
        for text, var, width in [
            ("実際の起動機器", self.equip, 28),
            ("今回のメモ・方向・前端距離など", self.note, 36),
        ]:
            ttk.Label(row, text=text).pack(side="left")
            e = ttk.Entry(row, textvariable=var, width=width)
            e.pack(side="left")
            self.locked.append(e)
        self.banner = ttk.Label(
            root,
            textvariable=self.state,
            font=("", 16, "bold"),
            foreground="#075567",
            wraplength=940,
        )
        self.banner.pack(anchor="w", padx=8)
        ttk.Label(root, textvariable=self.info, wraplength=990).pack(anchor="w", padx=8)
        row = bar()
        for title, cmd in [
            ("10秒テスト", lambda: self.start(True)),
            ("選択を開始", self.start),
            ("スキップ", lambda: self.mark("スキップ")),
            ("再撮影指定", lambda: self.mark("再撮影必要")),
            ("結果", self.result),
            ("実区間編集", self.edit),
            ("保存先を開く", self.open),
        ]:
            button(row, title, cmd)
        ttk.Button(row, text="中断・保存", command=self.stop.set).pack(side="right")
        ttk.Label(root, textvariable=self.stats, wraplength=980).pack(anchor="w", padx=8)
        middle = ttk.Frame(root)
        middle.pack(fill="both", expand=True)
        self.pic = ttk.Label(middle)
        self.pic.pack(side="right")
        self.tree = ttk.Treeview(
            middle,
            columns=("優先", "照明", "実験", "服装", "内容", "距離 m", "記録", "秒", "進捗"),
            show="headings",
            height=11,
            selectmode="browse",
        )
        for col, w in zip(self.tree["columns"], [42, 50, 100, 60, 155, 125, 45, 44, 105]):
            self.tree.heading(col, text=col)
            self.tree.column(col, width=w, minwidth=36)
        scroll = ttk.Scrollbar(middle, command=self.tree.yview)
        scroll.pack(side="right", fill="y")
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.pack(fill="both", expand=True)
        self.tree.tag_configure("取得済み", foreground="#197257")
        self.tree.tag_configure("要確認", foreground="#a34e00")
        self.tree.tag_configure("再撮影必要", foreground="#aa1626")
        self.tree.bind(
            "<Double-1>",
            lambda e: self.guard(lambda: self.show(self.folder()) if self.folder() else None),
        )
        self.tree.bind("<<TreeviewSelect>>", lambda e: self.summary())
        self.path = tk.StringVar()
        ttk.Label(root, textvariable=self.path).pack(anchor="w")
        self.scan()
        self.refresh()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.tick()

    def guard(self, cmd):
        if self.busy:
            return
        try:
            cmd()
        except Exception as e:
            messagebox.showerror("確認", str(e))

    def new(self):
        if messagebox.askyesno(
            "新規", "既存データを残し、初期条件で新しいセッションを作りますか？"
        ):
            self.book = session(True)
            self.last = None
            self.equip.set("")
            self.mode.set("すべて")
            self.light.set("すべて")
            self.refresh()

    def configure(self, changes):
        cfg = dict(self.book.cfg, **changes)
        tasks = plan(cfg)
        self.book.cfg = cfg
        self.book.tasks = tasks
        self.book.save()
        self.refresh()

    def timing(self):
        form(
            self.root,
            "レンズからの水平実測値・秒数",
            dict(
                dist="映像 実測m 遠→近 空白区切り",
                audio_dist="音声 実測m 空白区切り",
                hold="静止・動作 秒",
                prep="毎区間の準備 秒",
                lying="臥位準備・横になる動作 秒",
                count="開始前 秒",
                settle="映像安定待ち 秒",
                duration="無人・手動・機器音 秒",
                phrase="1発話 秒",
            ),
            self.book.cfg,
            self.configure,
        )

    def options(self):
        form(
            self.root,
            "撮り方（チェックで有効）",
            dict(
                camera_only="全映像をカメラのみ（LiDARなし）",
                single="姿勢・服装は距離別に分割",
                turn="服装は同じ距離で向き連続",
                side="左右の横向きを区別",
                series="移動11動作を連続撮影",
                cloth_lidar="服装もLiDARあり",
                manual_lidar="手動もLiDARあり",
                manual="手動条件名",
                voice_cues="音声は発話2秒前に1音（通常は無音）",
            ),
            self.book.cfg,
            self.configure,
        )

    def profile(self):
        form(
            self.root,
            "比較モードのみ。範囲は機器一覧を参照",
            dict(
                focus="固定焦点",
                wb="固定WB K",
                exposure="手動露出（機器単位）",
                gain="ゲイン",
                fps="別FPS",
            ),
            self.book.cfg,
            self.configure,
        )

    def lighting(self):
        key = (
            self.light.get()
            if self.light.get() != "すべて"
            else ((self.selected()["light"] if self.tree.selection() else "") or "A")
        )
        lights = self.book.cfg["lights"]

        def save(v):
            name = v.pop("id").strip()
            if not name or name == "すべて":
                raise ValueError("照明IDが必要です")
            if (
                name in "ABC"
                and len(name) == 1
                and (v["room"], v["led"]) != (name == "A", name == "C")
            ):
                raise ValueError("基本照明の組合せは固定。別IDで追加できます")
            if v["照度lx"] and not (0 <= float(v["照度lx"]) < 1e7):
                raise ValueError("照度不正")
            self.light.set(name)
            self.configure(dict(lights={**lights, name: v}))

        form(
            self.root,
            "照明条件　ID変更で追加",
            dict(id="照明ID", room="室内照明ON", led="LED ON", **{k: k for k in LIGHT}),
            dict(lights[key], id=key),
            save,
        )

    def clothing(self):
        c = self.book.cfg["clothes"]
        key = self.selected()["cloth"] if self.tree.selection() else ""

        def save(v):
            name = v.pop("id").strip()
            if not name:
                raise ValueError("服装IDを指定")
            self.mode.set("指定服装")
            self.configure(dict(clothes={**c, name: v}))

        form(
            self.root,
            "服装ID変更で追加・同IDで更新",
            dict(id="服装ID", **{k: k for k in FIELDS}, match="指定服装と一致"),
            dict({"match": False}, **c.get(key, {}), id=key),
            save,
        )

    def scan(self):
        devs = devices()
        self.cameras["values"] = devs
        self.dev.set(devs[0] if devs else "")
        try:
            mics = list(sources())
        except Exception:
            mics = []
        self.mics["values"] = mics
        self.mic.set(next((s for s in mics if "920" in s.lower()), ""))

    def inspect(self):
        panel = tk.Toplevel(self.root)
        panel.title("受信・設定確認")
        t = tk.Text(panel, width=90, height=28, wrap="word")
        t.pack(fill="both", expand=True)
        for fn in [lambda: self.s.status(True), lambda: snapshot(self.dev.get()), sources]:
            try:
                t.insert(
                    "end",
                    json.dumps(fn(), ensure_ascii=False, indent=2).replace("\\n", "\n") + "\n",
                )
            except Exception as e:
                t.insert("end", str(e) + "\n")

    def selected(self):
        if not self.tree.selection():
            raise ValueError("条件を選択。服装は先に登録してください")
        return self.visible[self.tree.selection()[0]]

    def refresh(self, prefer=None):
        self.path.set(str(self.book.path))
        self.lights["values"] = ["すべて", *self.book.cfg["lights"]]
        self.tree.delete(*self.tree.get_children())
        self.visible = {}
        pending = []
        for t in self.book.tasks:
            if self.mode.get() not in ("すべて", t["mode"]) or self.light.get() not in (
                "すべて",
                t["light"],
            ):
                continue
            key = t["id"]
            self.visible[key] = t
            state = self.book.state.get(key, {}).get("status", "未実施")
            if state in ("未実施", "再撮影必要"):
                pending.append(key)
            ds = "→".join(dict.fromkeys(str(r["distance_m"]) for r in t["rows"]))
            self.tree.insert(
                "",
                "end",
                iid=key,
                tags=(state,),
                values=(
                    t["priority"],
                    t["light"],
                    t["mode"],
                    t["cloth"],
                    t["label"],
                    ds,
                    t["source"],
                    t["rows"][-1]["planned_end_s"],
                    state,
                ),
            )
        if self.visible:
            key = prefer if prefer in self.visible else (pending or list(self.visible))[0]
            self.tree.selection_set(key)
            self.tree.see(key)
        self.summary()

    def summary(self):
        if self.busy:
            return
        if not self.tree.selection():
            self.stats.set("該当条件なし。服装登録または絞り込みを確認")
            return
        t = self.selected()
        self.stats.set(
            "選択　"
            + " → ".join(str(r["distance_m"]) + " " + r["action"] for r in t["rows"])
            + f"　概算上限 {estimate(t)/1e9:.2f} GB　一覧 {len(self.visible)}本"
        )

    def mark(self, state):
        t = self.selected()
        self.book.mark(t, state)
        self.refresh(t["id"] if state == "再撮影必要" else None)

    def folder(self):
        key = self.selected()["id"]
        rel = self.book.state.get(key, {}).get("take")
        return self.book.path / rel if rel else None

    def result(self):
        folder = self.last or self.folder()
        if not folder:
            raise ValueError("結果なし")
        self.show(folder)

    def show(self, folder):
        p = folder / "quality_check.json"
        if not p.exists():
            raise ValueError("検査未完了 " + str(folder))
        a = json.loads(p.read_text())
        panel = tk.Toplevel(self.root)
        panel.title(str(folder))
        t = tk.Text(panel, width=90, height=22, wrap="word")
        t.pack()
        for k in [
            "state",
            "errors",
            "warnings",
            "restored",
            "controls",
            "video",
            "audio",
            "queue",
            "bag",
            "files",
            "task",
            "settings",
            "gaps",
        ]:
            if k in a:
                t.insert("end", k + " " + json.dumps(a[k], ensure_ascii=False, indent=1) + "\n")
        if (folder / "audio.wav").exists():
            ttk.Button(
                panel,
                text="音声を開く",
                command=lambda: subprocess.Popen(["xdg-open", str(folder / "audio.wav")]),
            ).pack()

    def edit(self):
        folder = self.folder()
        if not folder or not (folder / "frames.csv").exists():
            raise ValueError("動画の行を選択してください")
        review(self.root, folder)

    def open(self):
        subprocess.Popen(["xdg-open", str(self.book.path)])

    def start(self, test=False):
        if self.restore_error:
            raise RuntimeError("カメラ復元未確認。設定を確認してから再起動")
        task = copy.deepcopy(self.selected())
        cfg = dict(
            self.book.cfg,
            device=self.dev.get(),
            mic=self.mic.get(),
            equipment=self.equip.get(),
            note=self.note.get(),
        )
        if test == "speech":
            task = speech_test(task)
        if task["source"] == "C":
            if not cfg["equipment"].strip():
                raise ValueError("実際の起動機器を入力してください")
            if not shutil.which("parec") or cfg["mic"] not in sources():
                raise ValueError("parecと選択したマイクを確認")
        elif cfg["device"] not in devices():
            raise ValueError("C920を選択してください")
        if (
            task["profile"] == "全自動"
            and not test
            and already_auto(snapshot(cfg["device"])["controls"])
        ):
            if messagebox.askyesno(
                "全自動と同じ制御値",
                "現在の露出・焦点・WBはすべて自動です。同じ照明で基準を取得済みなら全自動をスキップしますか？",
                default="no",
            ):
                self.mark("スキップ")
                return
        if test is True:
            task.update(mode="10秒テスト", label="試験", rows=rec.plan("00_test", 0, 0))
            task["rows"][0]["action"] = "テスト"
        light = cfg["lights"].get(task["light"], {})
        text = f"記録 {task['source']}　{task['mode']}　{task['label']}　服装 {task['cloth']}　照明 {task['light']}\n"
        if light:
            text += f"室内灯 {light['room']}　LED {light['led']}　照度 {light.get('照度lx') or '未測定'}\n"
        text += " → ".join(str(r["distance_m"]) + " " + r["action"] for r in task["rows"])
        if not messagebox.askyesno(
            "記録前確認",
            text
            + "\n実測距離・機器・駆動隔離・足元の安全を確認しましたか？\n危険な場合は中止し、距離別の固定撮影を選択。",
            default="no",
        ):
            return
        self.book.cfg["equipment"] = cfg["equipment"]
        rec.dump(self.book.path / "session.json", self.book.cfg)
        folder = allocate(self.book.path, task, test)
        if not test:
            self.book.mark(task, "録画中", folder)
        self.busy = True
        self.stop.clear()
        self.tree.set(task["id"], "進捗", "録画中")
        self.tree.configure(selectmode="none")
        for w in self.locked:
            w.configure(state="disabled")
        self.stats.set(text.replace("\n", "　"))

        def worker():
            try:
                result = capture(
                    folder,
                    task,
                    cfg,
                    self.s,
                    self.stop,
                    lambda msg, n: self.events.put(("progress", msg, n)),
                    lambda c: setattr(self, "camera", c),
                )
            except Exception as e:
                result = dict(
                    state="再撮影必要",
                    errors=[str(e)],
                    warnings=[],
                    restore_failed=bool(task["profile"]),
                )
            self.events.put(("end", result, (task, folder, test)))

        threading.Thread(target=worker).start()

    def finish(self, result, params):
        task, folder, test = params
        self.busy = False
        self.banner.configure(font=("", 16, "bold"), foreground="#075567")
        self.last = folder
        self.camera = None
        self.pic.configure(image="")
        self.pic.photo = None
        for w in self.locked:
            w.configure(state="readonly" if isinstance(w, ttk.Combobox) else "normal")
        self.tree.configure(selectmode="browse")
        self.restore_error = result.get("restore_failed", False)
        if not self.closing:
            beep(self.root, 3)
        msg = result["state"] + "　" + " ".join(result["errors"] + result["warnings"])
        if result.get("restored"):
            msg += "　設定復元確認済み"
        self.state.set(msg)
        if not test:
            self.book.mark(task, result["state"], folder)
        for name in ("camera_config.json", "sensor_config.json", "audio_config.json"):
            if (folder / name).is_file() and not (self.book.path / name).exists():
                rec.dump(self.book.path / name, json.loads((folder / name).read_text()))
        with (self.book.path / "results.csv").open("a", newline="") as f:
            w = csv.writer(f)
            if f.tell() == 0:
                w.writerow(["take", "id", "mode", "light", "cloth", "label", "state"])
            w.writerow(
                [
                    folder.relative_to(self.book.path),
                    task["id"],
                    task["mode"],
                    task["light"],
                    task["cloth"],
                    task["label"],
                    result["state"],
                ]
            )
        self.refresh(task["id"] if test or result["errors"] else None)
        if self.tree.selection():
            nxt = self.selected()
            self.stats.set(
                "次の選択　"
                + nxt["light"]
                + " "
                + nxt["mode"]
                + " "
                + nxt["cloth"]
                + " "
                + nxt["label"]
                + "　直前の記録 "
                + folder.name
            )
        if not self.closing:
            if result["errors"]:
                messagebox.showwarning("要確認", msg)
            elif test:
                self.show(folder)

    def tick(self):
        while not self.events.empty():
            kind, a, b = self.events.get()
            if kind == "progress":
                speaking = a.startswith("●")
                voice = speaking or a.startswith("■")
                self.banner.configure(
                    font=("", 24 if voice else 16, "bold"),
                    foreground="#007335" if speaking else "#aa3100" if voice else "#075567",
                )
                self.state.set(a)
                if b and not self.stop.is_set():
                    beep(self.root, b)
            else:
                try:
                    self.finish(a, b)
                except Exception as e:
                    self.state.set("進捗保存要確認 " + str(e))
        if self.closing and not self.busy:
            self.root.destroy()
            return
        cam = self.camera
        if cam:
            packet, hz = cam.preview()
            if packet:
                try:
                    self.pic.photo = image(packet[0])
                    self.pic.configure(image=self.pic.photo)
                except Exception:
                    self.state.set("プレビュー表示失敗。記録結果を確認してください")
        status = self.s.status()
        self.info.set(
            f"空き {shutil.disk_usage(self.book.path).free/1e9:.1f} GB　固定TF {'○' if status['tf_ok'] else '不足'}　"
            + " ".join(
                k[1:] + ":" + (str(status[k]["hz"]) if status[k]["fresh"] else "未受信")
                for k in TYPES
                if k != "/tf_static"
            )
        )
        self.root.after(100, self.tick)

    def close(self):
        self.closing = True
        self.stop.set()


def report(root):
    """Read final take records without starting ROS or changing the session."""
    sessions = sorted(root.glob("session_*_dark/experiment_plan.json"))
    if not sessions:
        raise ValueError("暗所セッションなし")
    path = sessions[-1].parent
    print(path)
    samples = []
    for file in sorted(path.glob("*/take_*/quality_check.json"), key=lambda p: p.parent.name):
        a = json.loads(file.read_text())
        task = a["task"]
        seconds = task["rows"][-1]["planned_end_s"]
        total = sum(f.stat().st_size for f in file.parent.rglob("*") if f.is_file())
        print(
            file.parent.name,
            task["mode"],
            task["source"],
            seconds,
            "秒",
            a["state"],
            round(total / 1e6, 2),
            "MB",
            a["errors"],
            a["warnings"],
        )
        if task["source"] != "B":
            continue
        q = a.get("queue", {})
        print("キュー", q)
        for topic, loss in a.get("gaps", {}).get("loss", {}).items():
            print(
                topic,
                "bag件数",
                a.get("bag", {}).get("counts", {}).get(topic, 0),
                "推定欠損件数",
                loss["estimated_missing"],
                "推定欠損率(%)",
                loss["estimated_loss_pct"],
            )
        if (
            not a["complete"]
            or seconds < 60
            or not q.get("drained")
            or q["overflow"]
            or task["profile"]
        ):
            continue
        bag = sum(v for k, v in a["files"].items() if k.startswith("rosbag/") or k == "sensors.csv")
        samples.append(((total - bag) / seconds, bag / (seconds + 4)))
    if not samples:
        print("再推定には正常終了した記録Bが60秒以上必要です")
        return
    video, bag = samples[-1]
    print("直近の標準映像・センサ MB/s", round(video / 1e6, 3), round(bag / 1e6, 3))
    tasks = plan(dict(DEFAULT, clothes=dict.fromkeys("1234", {})))
    size = 0
    for t in tasks:
        seconds = t["rows"][-1]["planned_end_s"]
        if t["mode"] == "手動録画":
            continue
        if t["source"] == "C" or t["profile"] in ("720p", "別FPS"):
            size += estimate(t)
        else:
            size += video * seconds
            if t["source"] == "B":
                size += bag * (seconds + 4)
    print(
        "標準134本の再推定 GB（音声・720p・別FPSは保守値）",
        round(size / 1e9, 2),
        "現在空き GB",
        round(shutil.disk_usage(path).free / 1e9, 2),
    )


def main():
    if "--report" in sys.argv:
        report(rec.ROOT)
        return
    if "--check" in sys.argv:
        print(
            "C920",
            devices(),
            "追加機能",
            {p: shutil.which(p) for p in ("paplay", "parec", "pactl", "v4l2-ctl")},
        )
        return
    rec.ROOT.mkdir(parents=True, exist_ok=True)
    with (rec.ROOT / ".dark.lock").open("a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        sensors = BufferedSensors()
        try:
            root = tk.Tk()
            app = App(root, sensors, session())
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, lambda *_: app.close())
            root.mainloop()
        finally:
            sensors.close()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
