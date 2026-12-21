"""Local research desktop. Does not import ROS or launch the robot."""

import fcntl
import os
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from tkinter.scrolledtext import ScrolledText
import cv2
from PIL import Image, ImageTk
from . import assessment as rules, local_vlm
from .evaluate import Analyzer, MARGINS, draw, batch

IMAGES = [("画像", "*.jpg *.jpeg *.png *.webp *.JPG *.PNG")]


class Lab:
    def __init__(self, root):
        self.root = root
        root.title("ココ介護 ｜ 人物画像の予備評価")
        root.geometry("980x710")
        self.files = ()
        self.events = queue.Queue()
        self.stop = threading.Event()
        self.running = False
        self.previewing = False
        self.patterns = []
        self.selected = None
        head = ttk.Frame(root, padding=10)
        head.pack(fill="x")
        self.weights = tk.StringVar(value=os.getenv("CARE_YOLO", ""))
        self.model = tk.StringVar(value=os.getenv("CARE_GEMMA", ""))
        ttk.Button(head, text="YOLOモデル選択", command=self.pick_model).pack(side="left")
        ttk.Entry(head, textvariable=self.weights, width=36).pack(side="left", padx=6)
        ttk.Label(head, text="ローカルGemma ID").pack(side="left")
        ttk.Entry(head, textvariable=self.model, width=26).pack(side="left", padx=6)
        tabs = ttk.Notebook(root)
        tabs.pack(fill="both", expand=True, padx=10)
        main = ttk.Frame(tabs, padding=10)
        staff = ttk.Frame(tabs, padding=10)
        tabs.add(main, text="画像評価")
        tabs.add(staff, text="職員の制服登録")
        self.status = tk.StringVar(
            value="走行系から独立した研究用です。Gemma IDが空欄ならYOLOのみ実行します。"
        )
        ttk.Label(root, textvariable=self.status, padding=8).pack(fill="x")
        top = ttk.Frame(main)
        top.pack(fill="x")
        ttk.Button(top, text="画像を選択（複数可）", command=self.choose).pack(side="left")
        self.selection = tk.StringVar()
        ttk.Label(top, textvariable=self.selection, width=35).pack(side="left", padx=5)
        ttk.Button(top, text="一括評価・保存", command=self.run).pack(side="left")
        ttk.Label(top, text="カメラ番号").pack(side="left", padx=5)
        self.camera = ttk.Entry(top, width=3)
        self.camera.insert(0, "0")
        self.camera.pack(side="left")
        ttk.Button(top, text="プレビュー／停止", command=self.preview).pack(side="left")
        bar = ttk.Frame(main, padding=(0, 12))
        bar.pack(fill="x")
        self.options = {}
        for k, label, values in [
            ("distance", "実測 m", ("", "5", "3", "1.8", "1.5")),
            ("pose", "姿勢", ("未指定", "直立", "前傾", "座位", "しゃがみ", "横たわり")),
            ("lighting", "照明", ("未指定", "明所", "暗所")),
            ("margin", "余白", tuple(MARGINS)),
            ("side", "長辺 px", ("480", "320", "640", "原寸")),
        ]:
            ttk.Label(bar, text=label).pack(side="left")
            box = ttk.Combobox(
                bar,
                values=values,
                width=9,
                state="readonly" if k in ("margin", "side") else "normal",
            )
            box.current(2 if k == "margin" else 0)
            box.pack(side="left", padx=5)
            self.options[k] = box
        self.picture = ttk.Label(main, anchor="center")
        self.picture.pack(fill="both", expand=True)
        self.log = ScrolledText(main, wrap="word", height=10)
        self.log.pack(fill="x")
        self.names = tk.Listbox(staff, width=24, exportselection=False)
        self.names.grid(row=0, column=0, rowspan=len(rules.FIELDS), sticky="nsew", padx=8)
        self.names.bind("<<ListboxSelect>>", self.select)
        staff.columnconfigure(2, weight=1)
        self.fields = {}
        for i, (k, title) in enumerate(rules.FIELDS.items()):
            ttk.Label(staff, text=title).grid(row=i, column=1, sticky="w")
            self.fields[k] = tk.StringVar()
            ttk.Entry(staff, textvariable=self.fields[k]).grid(row=i, column=2, sticky="ew", pady=3)
        actions = ttk.Frame(staff)
        actions.grid(row=len(rules.FIELDS), columnspan=3, pady=8)
        for label, fn in [
            ("新規", self.clear),
            ("追加・更新して保存", self.store),
            ("削除", self.remove),
            ("再読み込み", self.reload),
            ("参考画像を選択", self.reference),
            ("画像から提案", self.extract),
            ("文章から提案", self.suggest),
        ]:
            ttk.Button(actions, text=label, command=fn).pack(side="left", padx=3)
        ttk.Label(
            staff,
            text="各項目は任意。複数の特徴はカンマ区切り。画像からの案は確認後に保存してください。\n"
            "目印は固有のロゴ等を英語の語句で入力。自由記述・その他がある場合は自動確定せず、人が照合します。"
            "\n画像は参照先のみ保存。単一画像・不鮮明・一部一致は判定不能です。",
        ).grid(row=len(rules.FIELDS) + 1, columnspan=3, sticky="w")
        self.reload()
        self.root.after(80, self.tick)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def pick_model(self):
        path = filedialog.askopenfilename(filetypes=[("YOLO", "*.pt")])
        if path:
            self.weights.set(path)

    def show(self, image):
        pic = Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        pic.thumbnail((820, 350))
        self.photo = ImageTk.PhotoImage(pic)
        self.picture.configure(image=self.photo)

    def choose(self):
        files = filedialog.askopenfilenames(filetypes=IMAGES)
        if files:
            self.files = files
            self.selection.set(f"{len(files)}枚　{Path(files[0]).name}")
            frame = cv2.imread(files[0])
            if frame is not None:
                self.show(frame)

    def launch(self, fn):
        if self.running:
            self.status.set("処理が終わるかプレビューを停止するまでお待ちください")
            return
        self.stop.clear()
        self.running = True
        self.status.set("処理中…")

        def task():
            try:
                fn()
                self.events.put(("end", "完了"))
            except Exception as exc:
                self.events.put(("end", "エラー　" + str(exc)))

        threading.Thread(target=task, daemon=True).start()

    def run(self):
        if not self.files:
            return self.choose()
        files, weights, model = self.files, self.weights.get(), self.model.get().strip()
        settings = {k: v.get() for k, v in self.options.items()}
        side = settings["side"]

        def work():
            dest = batch(
                files,
                weights,
                model,
                MARGINS[settings["margin"]],
                0 if side == "原寸" else int(side),
                settings,
                lambda msg: self.events.put(("log", msg)),
            )
            last = next(
                (
                    dest / f"{i}.jpg"
                    for i in range(len(files), 0, -1)
                    if (dest / f"{i}.jpg").exists()
                ),
                None,
            )
            if last:
                self.events.put(("frame", cv2.imread(str(last))))

        self.launch(work)

    def preview(self):
        if self.previewing:
            self.stop.set()
            return
        if self.running:
            return
        source, weights = self.camera.get(), self.weights.get()
        self.previewing = True

        def live():
            detector = Analyzer(weights) if weights else None
            with open("/tmp/care_patrol_c920.lock", "a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                camera = cv2.VideoCapture(int(source))
                try:
                    while not self.stop.is_set():
                        ok, frame = camera.read()
                        if not ok:
                            raise ValueError("カメラ取得失敗")
                        if detector:
                            people = detector.detect(frame, time.monotonic())["people"]
                            summary = detector.tracks.report(people, time.monotonic())
                            frame = draw(frame, people)
                            if summary["urgent"]:
                                self.events.put(("risk", "横たわり疑い・優先確認"))
                        if self.events.qsize() < 2:
                            self.events.put(("frame", frame))
                        self.stop.wait(0.06)
                finally:
                    camera.release()

        self.launch(live)

    def tick(self):
        while not self.events.empty():
            kind, val = self.events.get_nowait()
            if kind == "end":
                self.running = self.previewing = False
                self.status.set(val)
            elif kind == "frame":
                self.show(val)
            elif kind == "risk":
                self.status.set(val)
            elif kind == "proposal":
                if val[0] == {k: v.get() for k, v in self.fields.items()}:
                    for k in rules.KEYS:
                        v = val[1][k]
                        if v and v != "unknown" and not self.fields[k].get():
                            self.fields[k].set(", ".join(v) if isinstance(v, list) else v)
                else:
                    messagebox.showwarning("照合保留", "入力変更のため提案を破棄しました")
            else:
                self.log.insert("end", val + "\n")
                self.log.see("end")
        self.root.after(80, self.tick)

    def clear(self):
        self.selected = None
        self.names.selection_clear(0, "end")
        for v in self.fields.values():
            v.set("")

    def select(self, event):
        if self.names.curselection():
            self.selected = self.names.curselection()[0]
            for k, v in self.fields.items():
                v.set(self.patterns[self.selected][k])

    def reload(self):
        try:
            self.patterns = rules.load()
        except Exception as exc:
            messagebox.showerror("読み込み失敗", str(exc))
            return
        self.clear()
        self.names.delete(0, "end")
        for i, p in enumerate(self.patterns):
            self.names.insert("end", p["name"] or f"制服 {i+1}")

    def store(self):
        try:
            row = rules.pattern({k: v.get() for k, v in self.fields.items()})
            rows = self.patterns.copy()
            if self.selected is None:
                rows.append(row)
            else:
                rows[self.selected] = row
            rules.save(rows)
            self.reload()
        except Exception as exc:
            messagebox.showerror("保存失敗", str(exc))

    def remove(self):
        if self.selected is not None and messagebox.askyesno(
            "削除", "選択した登録を削除しますか？", default="no"
        ):
            rules.save([r for i, r in enumerate(self.patterns) if i != self.selected])
            self.reload()

    def reference(self):
        path = filedialog.askopenfilename(filetypes=IMAGES)
        if path:
            self.fields["image"].set(path)

    def suggest(self):
        suggestions = rules.suggest(self.fields["note"].get())
        conflicts = []
        for k, v in suggestions.items():
            current = self.fields[k].get()
            if current and rules.norm(current) != v:
                conflicts.append(rules.FIELDS[k])
            elif not current:
                self.fields[k].set(v)
        self.status.set(
            "要確認　"
            + ("、".join(conflicts) if conflicts else "文章と特徴を照合して保存してください")
        )

    def extract(self):
        fields = {k: v.get() for k, v in self.fields.items()}
        model = self.model.get().strip()

        def work():
            image = cv2.imread(fields["image"])
            if image is None or not model:
                raise ValueError("単独の制服参考画像とGemma IDを指定してください")
            result = local_vlm.infer(local_vlm.prepare(image, None, None, 480), model)
            if not result["schema_ok"]:
                raise ValueError("特徴抽出失敗。登録内容は維持しました")
            self.events.put(("proposal", (fields, result["features"])))

        self.launch(work)

    def close(self):
        if self.running:
            self.stop.set()
            self.status.set("処理終了後に閉じてください")
        else:
            self.root.destroy()


if __name__ == "__main__":
    os.umask(0o077)
    root = tk.Tk()
    Lab(root)
    root.mainloop()
