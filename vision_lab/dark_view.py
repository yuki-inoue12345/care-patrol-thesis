"""Japanese operator views for the stationary recorder. No ROS publishers."""

import re
import tkinter as tk
from tkinter import ttk
import cv2
from .dark_plan import MODES, estimate
from .record_camera import Camera
from .recorder import beep

INK = "#173247"
SOFT = "#52697c"
BG = "#eef3f6"
TEAL = "#00756b"
WHITE = "#ffffff"
NAVY = "#102c40"
LIGHTS = {
    "A": "通常照明",
    "B": "消灯・LEDなし",
    "C": "消灯・LEDあり",
    "": "照明指定なし",
    "すべて": "全照明",
}
SOURCES = {"A": "カメラのみ", "B": "カメラ＋LiDAR", "C": "音声"}
DISPLAY = ("通常表示", "低輝度", "画面暗転")
MODES_HELP = [
    "背景と機器の記録",
    "姿勢ごとに距離を変更",
    "服装・向きの比較",
    "服装の登録用写真",
    "接近・横切りなど",
    "露出・焦点などの比較",
    "発話と機器の音",
    "時間を指定して撮影",
]


def font(px=14, bold=False):
    return ("Noto Sans CJK JP", -px, "bold" if bold else "normal")


def label(parent, text="", size=14, fg=INK, bold=False, **kw):
    return tk.Label(
        parent, text=text, font=font(size, bold), bg=parent["bg"], fg=fg, anchor="w", bd=0, **kw
    )


def button(parent, text, cmd, bg="#e5eef3", fg=INK, size=14, **kw):
    return tk.Button(
        parent,
        text=text,
        command=cmd,
        bg=bg,
        fg=fg,
        activebackground="#c6e3e5",
        activeforeground=INK,
        relief="flat",
        bd=0,
        highlightthickness=0,
        cursor="hand2",
        font=font(size, True),
        padx=11,
        pady=5,
        **kw,
    )


def light_name(k):
    return LIGHTS.get(k, "追加照明 " + k)


def guide(text, mode):
    """Translate the existing recorder's progress messages without changing cue timing."""
    match = re.search(r"(?:残り)?(\d+)\s*秒", text)
    seconds = match[1] if match else ""
    action = re.sub(r"(?:残り)?\d+\s*秒", "", text).strip()
    if action.startswith(("●", "■")):
        return (
            "発話中" if action.startswith("●") else "無言・準備",
            action[1:].strip().replace("発話中", "").strip(),
            seconds,
        )
    if action.startswith(("準備 ", "開始 ")):
        prep = action.startswith("準備")
        name = action[3:].strip()
        distance, sep, pose = name.partition("m ")
        if not sep:
            pose = name
        if prep:
            return (
                "準備中",
                (distance + "m地点へ移動してください" if sep else pose + " の準備"),
                seconds,
            )
        if mode == "姿勢・距離":
            pose = pose + "姿勢で静止してください"
        elif pose == "無人":
            pose = "画角の外でお待ちください"
        elif mode in ("指定服装", "登録画像"):
            pose = pose + "で静止してください"
        else:
            pose = name
        return "撮影中", pose, seconds
    return ("保存中" if "保存" in text or "終了" in text else "準備中", action, seconds)


class OperatorView:
    def build(self):
        root = self.root
        root.geometry(
            f"{min(1060,max(880,root.winfo_screenwidth()-24))}x{min(640,max(480,root.winfo_screenheight()-75))}"
        )
        root.minsize(880, 480)
        root.configure(bg=BG)
        self.live = None
        self.resume_preview = False
        self.page = None
        self.overlay = None
        self.display = tk.StringVar(value=DISPLAY[0])
        self.light_label = tk.StringVar()
        self.equip = tk.StringVar(value=self.book.cfg["equipment"])
        self.path = tk.StringVar()
        self.mode.set("姿勢・距離")
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure(
            "Trial.Treeview",
            font=font(),
            rowheight=33,
            background=WHITE,
            fieldbackground=WHITE,
            borderwidth=0,
        )
        style.map(
            "Trial.Treeview",
            background=[("selected", "#c4ede7")],
            foreground=[("selected", "#054942")],
        )
        style.configure(
            "Trial.Treeview.Heading",
            font=font(13, True),
            background=BG,
            foreground=SOFT,
            relief="flat",
            padding=4,
        )
        top = tk.Frame(root, bg=NAVY)
        top.pack(fill="x")
        label(top, "ココ介護   /   実験レコーダー", 18, WHITE, True).pack(
            side="left", padx=16, pady=9
        )
        for title, cmd in [("詳細設定", self.details), ("実験を選ぶ", self.choose)]:
            button(top, title, cmd, "#245067", WHITE).pack(side="right", padx=5, pady=5)
        label(top, textvariable=self.info, fg="#c1d9e7").pack(side="right", padx=12)
        sensors = tk.Frame(root, bg=WHITE)
        sensors.pack(fill="x")
        self.badges = {}
        for key in ["カメラ", "北陽", "Velodyne", "固定TF", "マイク"]:
            badge = label(sensors, size=13, bold=True)
            badge.pack(side="left", expand=True, pady=6)
            self.badges[key] = badge
        self.banner = label(root, textvariable=self.state, fg=SOFT, size=13)
        self.banner.pack(side="bottom", fill="x", padx=14, pady=4)
        main = tk.Frame(root, bg=BG)
        main.pack(fill="both", expand=True, padx=12, pady=(10, 0))
        main.columnconfigure(0, weight=57, uniform="wide")
        main.columnconfigure(1, weight=43, uniform="wide")
        main.rowconfigure(0, weight=1)
        left = tk.Frame(main, bg=WHITE, padx=12, pady=10)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        right = tk.Frame(main, bg=WHITE, padx=12, pady=10)
        right.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        h = tk.Frame(left, bg=WHITE)
        h.pack(fill="x")
        self.mode_btn = button(h, "", self.choose, NAVY, WHITE, 16)
        self.mode_btn.pack(side="left")
        self.lights = ttk.Combobox(
            h, textvariable=self.light_label, state="readonly", width=16, font=font()
        )
        self.lights.pack(side="right")
        self.lights.bind("<<ComboboxSelected>>", self.filter_light)
        self.progress = label(left, size=13, fg=SOFT)
        self.progress.pack(fill="x", pady=6)
        actions = tk.Frame(left, bg=WHITE)
        actions.pack(side="bottom", fill="x", pady=(8, 0))
        for text, cmd in [
            ("スキップ", lambda: self.mark("スキップ")),
            ("再撮影指定", lambda: self.mark("再撮影必要")),
            ("直前の結果", self.result),
            ("実区間編集", self.edit),
        ]:
            button(actions, text, lambda c=cmd: self.guard(c), size=13).pack(
                side="left", expand=True, fill="x", padx=2
            )
        self.tree = ttk.Treeview(
            left,
            columns=("照明", "内容", "秒", "進捗"),
            style="Trial.Treeview",
            show="headings",
            height=4,
            selectmode="browse",
        )
        for col, width in zip(self.tree["columns"], [116, 146, 48, 94]):
            self.tree.heading(col, text=col)
            self.tree.column(col, width=width, minwidth=40, anchor="center", stretch=col != "秒")
        scroll = ttk.Scrollbar(left, command=self.tree.yview)
        scroll.pack(side="right", fill="y")
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.pack(fill="both", expand=True)
        for k, fg, bg in [
            ("未実施", SOFT, WHITE),
            ("取得済み", "#006348", "#e2f7ee"),
            ("要確認", "#964400", "#fff0d4"),
            ("再撮影必要", "#a31831", "#ffe5e8"),
            ("スキップ", "#6e7580", "#eef1f5"),
        ]:
            self.tree.tag_configure(k, foreground=fg, background=bg)
        self.tree.bind(
            "<Double-1>",
            lambda e: self.guard(lambda: self.show(self.folder()) if self.folder() else None),
        )
        self.tree.bind("<<TreeviewSelect>>", lambda e: self.summary())
        self.title = label(right, size=22, bold=True)
        self.title.pack(fill="x")
        self.subtitle = label(right, fg=TEAL, bold=True)
        self.subtitle.pack(fill="x")
        label(right, textvariable=self.stats, fg=SOFT, size=13).pack(fill="x", pady=(2, 6))
        self.start_btn = button(right, "撮影開始", lambda: self.guard(self.start), TEAL, WHITE, 22)
        self.start_btn.pack(side="bottom", fill="x", ipady=2, pady=(7, 0))
        row = tk.Frame(right, bg=WHITE)
        row.pack(side="bottom", fill="x", pady=(7, 0))
        button(row, "10秒テスト", lambda: self.guard(lambda: self.start(True)), size=13).pack(
            side="left"
        )
        self.preview_btn = button(
            row, "プレビュー", lambda: self.guard(self.toggle_preview), size=13
        )
        self.preview_btn.pack(side="left", padx=4)
        ttk.Combobox(
            row, state="readonly", values=DISPLAY, textvariable=self.display, width=8, font=font(13)
        ).pack(side="right")
        self.pic = tk.Label(
            right,
            bg="#142937",
            fg="#bed2dc",
            text="カメラプレビュー",
            font=font(15),
            bd=0,
            width=1,
            height=1,
        )
        self.pic.pack(fill="both", expand=True)
        root.bind("<Escape>", self.escape)
        root.bind("<space>", self.space)
        root.bind("<Configure>", self.resized, add="+")
        self.scan()
        self.refresh()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.tick()

    def filter_light(self, event):
        self.light.set(self.light_keys[self.lights.current()])
        self.refresh()

    def counts(self, mode):
        tasks = [t for t in self.book.tasks if t["mode"] == mode]
        states = [self.book.state.get(t["id"], {}).get("status") for t in tasks]
        return f"撮影済み {states.count('取得済み')} / {len(tasks)}    要確認 {states.count('要確認')+states.count('再撮影必要')}"

    def back(self):
        if self.page:
            self.page.destroy()
            self.page = None

    def subpage(self, title):
        self.back()
        frame = self.page = tk.Frame(self.root, bg=BG, padx=20, pady=14)
        frame.place(relwidth=1, relheight=1)
        bar = tk.Frame(frame, bg=BG)
        bar.pack(fill="x", pady=(0, 12))
        button(bar, "‹  戻る", self.back, NAVY, WHITE).pack(side="left")
        label(bar, title, 21, bold=True).pack(side="left", padx=18)
        return frame

    def choose(self):
        if self.busy or self.overlay:
            return
        page = self.subpage("実験を選ぶ")
        grid = tk.Frame(page, bg=BG)
        grid.pack(fill="both", expand=True)
        for i, (name, help_text) in enumerate(zip(MODES, MODES_HELP)):
            grid.columnconfigure(i % 2, weight=1, uniform="col")
            grid.rowconfigure(i // 2, weight=1, uniform="row")
            cell = tk.Frame(
                grid, bg=TEAL if name == self.mode.get() else WHITE, padx=14, pady=4, cursor="hand2"
            )
            cell.grid(row=i // 2, column=i % 2, sticky="nsew", padx=5, pady=4)
            selected = name == self.mode.get()
            label(cell, self.counts(name), 13, WHITE if selected else TEAL, True).pack(side="right")
            label(cell, name, 18, WHITE if selected else INK, True).pack(anchor="w", pady=(6, 0))
            label(cell, help_text, 13, WHITE if selected else SOFT).pack(anchor="w")
            for w in (cell, *cell.winfo_children()):
                w.bind("<Button-1>", lambda e, m=name: self.switch(m))

    def switch(self, name):
        self.guard(self.end_preview)
        if self.live:
            return
        self.mode.set(name)
        self.light.set("すべて")
        self.back()
        self.refresh()

    def details(self):
        if self.busy or self.overlay:
            return
        self.guard(self.end_preview)
        if self.live:
            return
        page = self.subpage("詳細設定")
        bottom = tk.Frame(page, bg=BG)
        bottom.pack(side="bottom", fill="x")
        label(bottom, textvariable=self.path, fg=SOFT, size=13).pack(
            side="left", fill="x", expand=True
        )
        button(bottom, "保存先を開く", lambda: self.guard(self.open)).pack(side="right")
        content = tk.Frame(page, bg=BG)
        content.pack(fill="both", expand=True, pady=(0, 10))
        for col, title in enumerate(("撮影条件", "機器とメモ")):
            content.columnconfigure(col, weight=1, uniform="d")
            content.rowconfigure(0, weight=1)
            card = tk.Frame(content, bg=WHITE, padx=16, pady=10)
            card.grid(row=0, column=col, sticky="nsew", padx=5)
            label(card, title, 18, TEAL, True).pack(fill="x", pady=(0, 6))
            if col == 0:
                grid = tk.Frame(card, bg=WHITE)
                grid.pack(fill="both", expand=True)
                for i, (name, cmd) in enumerate(
                    [
                        ("距離・秒数", self.timing),
                        ("撮り方", self.options),
                        ("照明", self.lighting),
                        ("服装登録", self.clothing),
                        ("設定比較", self.profile),
                        ("新規セッション", self.new),
                    ]
                ):
                    grid.columnconfigure(i % 2, weight=1, uniform="opt")
                    grid.rowconfigure(i // 2, weight=1)
                    button(grid, name, lambda c=cmd: self.guard(c)).grid(
                        row=i // 2, column=i % 2, sticky="nsew", padx=4, pady=4
                    )
                label(card, "撮影時の表示", 13, SOFT).pack(anchor="w", pady=(6, 0))
                bar = tk.Frame(card, bg=WHITE)
                bar.pack(fill="x")
                for text in DISPLAY:
                    tk.Radiobutton(
                        bar, text=text, value=text, variable=self.display, bg=WHITE, font=font()
                    ).pack(side="left")
            else:
                for text, var in [
                    ("カメラ", self.dev),
                    ("マイク", self.mic),
                    ("実際の起動機器", self.equip),
                    ("今回のメモ・方向・前端距離など", self.note),
                ]:
                    label(card, text, 13, SOFT).pack(fill="x")
                    if var in (self.dev, self.mic):
                        w = ttk.Combobox(
                            card,
                            textvariable=var,
                            values=self.devs if var == self.dev else self.inputs,
                            state="readonly",
                            font=font(),
                        )
                    else:
                        w = ttk.Entry(card, textvariable=var, font=font())
                    w.pack(fill="x", pady=(0, 5), ipady=2)
                bar = tk.Frame(card, bg=WHITE)
                bar.pack(fill="x", pady=5)
                for title, cmd in [
                    ("再検索", self.rescan),
                    ("音確認", lambda: beep(self.root, 2)),
                    ("機器一覧", self.inspect),
                ]:
                    button(bar, title, lambda c=cmd: self.guard(c)).pack(side="left", padx=3)

    def rescan(self):
        self.scan()
        self.details()

    def summary(self):
        if self.busy:
            return
        selected = bool(self.tree.selection())
        self.start_btn.configure(state="normal" if selected else "disabled")
        self.preview_btn.configure(
            text=(
                "20秒音声試験"
                if self.mode.get() == "音声"
                else "閉じる" if self.live else "プレビュー"
            )
        )
        if not selected:
            self.title.configure(text="条件がありません")
            self.subtitle.configure(
                text=(
                    "詳細設定で服装を登録してください"
                    if self.mode.get() in ("指定服装", "登録画像")
                    else "照明を選び直してください"
                )
            )
            self.stats.set("")
            return
        t = self.selected()
        ds = " → ".join(
            dict.fromkeys(f"{r['distance_m']}m" for r in t["rows"] if r["distance_m"] != "")
        )
        self.title.configure(text="  ".join(filter(None, (t["cloth"], t["label"]))))
        self.progress.configure(
            text=self.counts(self.mode.get()) + "    選択中の優先度 " + t["priority"]
        )
        self.subtitle.configure(text=light_name(t["light"]) + "   /   " + SOURCES[t["source"]])
        self.stats.set(f"{ds}   {t['rows'][-1]['planned_end_s']}秒   約{estimate(t)/1e9:.2f} GB")
        self.start_btn.configure(text="録音開始" if t["source"] == "C" else "撮影開始")
        if not self.live:
            self.pic.configure(
                text=(
                    "詳細設定でマイクと起動機器を確認"
                    if t["source"] == "C"
                    else "プレビューで画角を確認"
                )
            )

    def toggle_preview(self):
        if self.mode.get() == "音声":
            self.start("speech")
        elif self.live:
            self.end_preview()
        else:
            if self.restore_error:
                raise RuntimeError("カメラ復元未確認。設定を確認してから再起動")
            self.live = Camera(self.dev.get(), self.s.node.get_clock())
            self.preview_btn.configure(text="閉じる")

    def end_preview(self):
        if self.live:
            self.live.close()
            if self.live.thread.is_alive():
                raise RuntimeError("カメラの解放待ちです。再度閉じてください")
            self.live = None
            self.pic.configure(image="", text="プレビューで画角を確認")
            self.pic.photo = None
            self.preview_btn.configure(text="プレビュー")

    def preview_frame(self, cam, dest):
        packet, _ = cam.preview()
        if packet:
            w, h = dest.winfo_width(), dest.winfo_height()
            if w < 10 or h < 10:
                return
            img = packet[0]
            ratio = min(w / img.shape[1], h / img.shape[0], 640 / img.shape[1])
            thumb = cv2.resize(
                img,
                (max(1, int(img.shape[1] * ratio)), max(1, int(img.shape[0] * ratio))),
                interpolation=cv2.INTER_AREA,
            )
            dest.photo = tk.PhotoImage(data=cv2.imencode(".png", thumb)[1].tobytes())
            dest.configure(image=dest.photo)

    def show_stage(self, task):
        self.stage_mode = task["mode"]
        self.stage_audio = task["source"] == "C"
        self.stage_display = self.display.get()
        self.was_full = self.root.attributes("-fullscreen")
        self.overlay = tk.Frame(self.root, bg=NAVY, takefocus=True)
        self.overlay.place(relwidth=1, relheight=1)
        self.overlay.focus_set()
        self.overlay.bind(
            "<Map>", lambda event: event.widget.grab_set() if event.widget is self.overlay else None
        )
        self.overlay.bind("<Tab>", lambda e: "break")
        self.phase_title = label(self.overlay, size=25, bold=True)
        self.action = label(self.overlay, size=46, bold=True, justify="center")
        self.time_left = label(self.overlay, size=64, bold=True)
        self.thumb = tk.Label(self.overlay, bd=0, bg=NAVY)
        self.abort = button(self.overlay, "中断・保存", self.interrupt, "#b72137", WHITE, 19)
        self.overlay.bind("<Button-1>", self.reveal)
        if self.stage_display != DISPLAY[0]:
            self.root.attributes("-fullscreen", True)
        self.draw("準備中", "機器を確認しています", "")

    def interrupt(self):
        self.stop.set()
        self.abort.configure(text="保存中…")

    def space(self, event):
        if self.busy:
            self.interrupt()
            return "break"

    def escape(self, event):
        if self.overlay:
            self.reveal()
        elif self.page:
            self.back()

    def reveal(self, event=None):
        if self.stage_display == DISPLAY[2]:
            self.stage_display = DISPLAY[1]
            self.draw(*self.last_guide)
        elif not self.busy:
            self.dismiss()

    def resized(self, event):
        if event.widget == self.root and self.overlay and hasattr(self, "last_guide"):
            self.draw(*self.last_guide)

    def draw(self, title, action, seconds):
        if self.stage_audio and title == "撮影中":
            title = "録音中"
        self.last_guide = title, action, seconds
        dark = self.stage_display != DISPLAY[0]
        if dark:
            self.thumb.place_forget()
        if self.stage_display == DISPLAY[2]:
            self.overlay.configure(bg="black", cursor="none")
            return
        color = {
            "準備中": "#154c78",
            "無言・準備": "#714315",
            "撮影中": "#00695d",
            "発話中": "#00695d",
            "撮影完了": "#164663",
            "エラー": "#942139",
            "要確認": "#92490f",
            "中断": "#714315",
        }.get(title, NAVY)
        bg, fg = (
            ("#040404", "#357559" if title in ("発話中", "撮影中", "録音中") else "#95543d")
            if dark
            else (color, WHITE)
        )
        self.overlay.configure(bg=bg, cursor="")
        w, h = self.root.winfo_width(), self.root.winfo_height()
        px = max(24, min(76, int(h * 0.105), int(w * 0.91 / max(1, len(action)))))
        for item, text, sz, y in [
            (self.phase_title, title, 26, 0.10),
            (self.action, action, px, 0.34),
            (
                self.time_left,
                "残り " + seconds + " 秒" if seconds else "",
                min(100, max(44, int(h * 0.14))),
                0.60,
            ),
        ]:
            item.configure(
                text=text, font=font(sz, True), fg=fg, bg=bg, wraplength=max(400, w - 44)
            )
            item.place(relx=0.5, rely=y, anchor="center")
        self.abort.configure(
            activebackground="#301918" if dark else "#e1eff4",
            activeforeground=fg if dark else INK,
            bg="#2e1010" if dark else "#b72137" if self.busy else WHITE,
            fg=fg if self.busy or dark else INK,
        )
        self.abort.place(relx=0.5, rely=0.88, relwidth=0.39, height=54, anchor="center")
        if not dark and self.busy and not self.stage_audio and self.camera:
            self.thumb.configure(bg=bg)
            self.thumb.place(relx=0.98, rely=0.98, relwidth=0.21, relheight=0.24, anchor="se")

    def completed(self, result):
        self.thumb.place_forget()
        self.abort.configure(text="一覧に戻る", command=self.dismiss)
        if result["errors"]:
            title = "エラー"
        elif result.get("interrupted"):
            title = "中断"
        elif result["warnings"]:
            title = "要確認"
        else:
            title = "録音完了" if self.stage_audio else "撮影完了"
        self.draw(
            title,
            {
                "エラー": "記録内容を確認してください",
                "中断": "中断しました",
                "要確認": "保存結果を確認してください",
            }.get(title, "録音完了" if self.stage_audio else "撮影完了"),
            "",
        )
        self.banner.configure(
            bg="#ffebdf" if title not in ("撮影完了", "録音完了") else "#d6f3e9", fg=INK
        )

    def dismiss(self):
        if self.busy or not self.overlay:
            return
        self.root.attributes("-fullscreen", self.was_full)
        self.overlay.grab_release()
        self.overlay.destroy()
        self.overlay = None
        self.root.focus_set()
        if self.resume_preview and not self.closing and not self.restore_error:
            self.resume_preview = False
            self.guard(self.toggle_preview)
        callback = self.after_stage
        self.after_stage = None
        if callback:
            self.guard(callback)

    def indicators(self, status):
        for k, on, yes, no in [
            ("カメラ", self.dev.get() in self.devs, "検出済", "未検出"),
            ("北陽", status["/hokuyo_scan"]["fresh"], "受信中", "未受信"),
            ("Velodyne", status["/velodyne_points"]["fresh"], "受信中", "未受信"),
            ("固定TF", status["tf_ok"], "取得済", "不足"),
            ("マイク", self.mic.get() in self.inputs, "選択済", "未選択"),
        ]:
            if k == "カメラ" and (self.live or self.camera):
                on = not getattr(self.live or self.camera, "error", None)
                yes, no = "使用中", "受信停止"
            self.badges[k].configure(
                text=f"● {k}  {yes if on else no}", fg=TEAL if on else "#ac4a18"
            )
