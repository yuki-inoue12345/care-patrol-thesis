"""Offline trial design. Distance lists contain measured floor marks, in metres."""

import hashlib
import json
import time
import shutil
from . import recording as rec

POSES = list(rec.POSES.values())[:4] + ["仰向け横", "仰向け縦", "仰向け斜め"]
MOVES = "接近 遠ざかる 横切る 接近中に背を向ける 画角外へ出る 再出現 部分遮蔽 直立から前傾 直立からしゃがむ 直立から座る 静かに横たわる".split()
WORDS = "トイレに行きたいです 今、何時ですか ここはどこですか 部屋に戻りたいです 大丈夫です 少し気分が悪いです".split()
MODES = [
    "人物不在",
    "姿勢・距離",
    "指定服装",
    "登録画像",
    "移動・追跡",
    "カメラ設定",
    "音声",
    "手動録画",
]
PROFILES = ["基準", "手動露出", "手動露出＋ゲイン", "全自動", "固定焦点", "固定WB", "720p", "別FPS"]
FIELDS = ["上種類", "上色", "上柄", "インナー", "下種類", "下色", "下柄", "持ち物", "その他特徴"]
LIGHT = ["LED種類", "設置位置", "向き", "明るさ", "照度lx", "測定位置", "他の光源", "照明メモ"]
DEFAULT = dict(
    dist="5 3 1.8",
    audio_dist="1.8 1 3",
    hold=8,
    prep=15,
    lying=35,
    settle=5,
    count=10,
    duration=30,
    phrase=4,
    side=False,
    turn=False,
    single=False,
    series=True,
    cloth_lidar=False,
    camera_only=False,
    manual_lidar=False,
    voice_cues=False,
    focus=30,
    wb=4500,
    exposure=250,
    gain=60,
    fps=30,
    manual="任意",
    equipment="",
    mic="",
    note="",
    front="",
    device="",
    clothes={},
    lights={
        "A": {"room": True, "led": False},
        "B": {"room": False, "led": False},
        "C": {"room": False, "led": True},
    },
)


def distances(text):
    ds = [float(t) for t in text.replace(",", " ").split()]
    if not ds or len(ds) > 8 or len(set(ds)) != len(ds) or not all(0.1 <= v <= 30 for v in ds):
        raise ValueError("実測距離を重複なく空白区切りで入力（0.1〜30m）")
    return ds


def plan(cfg):
    ds = distances(cfg["dist"])
    ads = distances(cfg["audio_dist"])
    if cfg["fps"] not in range(1, 61):
        raise ValueError("FPSは1〜60")
    if ds != sorted(ds, reverse=True):
        raise ValueError("映像の距離は遠い順")
    for key in ("hold", "prep", "lying", "settle", "count", "duration", "phrase"):
        if not 1 <= cfg[key] <= 600:
            raise ValueError("各秒数は1〜600")
    tasks = []

    def add(
        mode,
        label,
        parts,
        priority="A",
        profile="",
        cloth="",
        ref="両足首中点",
        light="",
        source="A",
    ):
        rows = []
        now = 0
        for action, d, wait, hold in parts:
            rows.append(
                dict(
                    pose=label,
                    distance_m=d,
                    move_start_s=now,
                    planned_start_s=now + wait,
                    planned_end_s=now + wait + hold,
                    reference=ref,
                    actual_start_s="",
                    actual_end_s="",
                    confirmed="no",
                    nearest_m="",
                    notes="",
                    action=action,
                )
            )
            now += wait + hold
        task = dict(
            mode=MODES[mode],
            label=label,
            light=light,
            cloth=cloth,
            profile=profile,
            source=source,
            rows=rows,
            priority=priority,
        )
        tasks.append(task)

    for light, flags in cfg["lights"].items():
        dark = not flags["room"]
        pri = "S" if dark else "A"

        def video(i, name, parts, pr=pri, **kw):
            add(
                i,
                name,
                parts,
                priority=pr,
                light=light,
                source="B" if i in (0, 1, 4) or (i == 2 and cfg["cloth_lidar"]) else "A",
                **kw,
            )

        video(0, "無人", [("無人", "", 0, cfg["duration"])], ref="画角外")
        for i, p in enumerate(POSES):
            for group in ([[d] for d in ds] if cfg["single"] else [ds]):
                video(
                    1,
                    p,
                    [(p, d, cfg["lying"] if i >= 4 else cfg["prep"], cfg["hold"]) for d in group],
                    ref=rec.REFS[min(i, 4)],
                )
        views = ["正面", "左側面", "右側面", "背面"] if cfg["side"] else ["正面", "横向き", "背面"]
        for c in cfg["clothes"]:
            if light == "A":
                for part in ["全身", "上半身", "下半身"]:
                    for v in views:
                        video(
                            3,
                            part + " " + v,
                            [(part + " " + v, "", cfg["prep"], 3)],
                            "A" if part != "下半身" else "B",
                            cloth=c,
                            ref="画角に合わせる",
                        )
            cp = "S" if dark and flags["led"] else "A"
            if cfg["turn"]:
                for d in ds:
                    video(
                        2,
                        "向き連続",
                        [(v, d, cfg["prep"], cfg["hold"]) for v in views],
                        cp,
                        cloth=c,
                    )
            else:
                for v in views:
                    for group in ([[d] for d in ds] if cfg["single"] else [ds]):
                        video(2, v, [(v, d, cfg["prep"], cfg["hold"]) for d in group], cp, cloth=c)
        for group in ([MOVES] if cfg["series"] else [[a] for a in MOVES]):
            video(
                4,
                "動作連続" if len(group) > 1 else group[0],
                [
                    (
                        a,
                        "",
                        cfg["prep"],
                        max(cfg["hold"], cfg["lying"]) if a == MOVES[-1] else cfg["hold"],
                    )
                    for a in group
                ],
                "A" if dark else "B",
                ref=f"移動範囲 {ds[0]}→{ds[-1]}m（予定）",
            )
        for p in PROFILES:
            video(
                5,
                p,
                [
                    (a, ds[-1] if a == "直立" else "", cfg["prep"], cfg["hold"])
                    for a in ["直立", "接近", "横切る"]
                ],
                pri if dark else "B",
                profile=p,
            )
        video(7, cfg["manual"], [(cfg["manual"], "", 0, cfg["duration"])], "B", ref="メモ参照")
        tasks[-1]["source"] = "B" if cfg["manual_lidar"] else "A"
    for d in ads:
        for level in ["普通", "小声"]:
            add(
                6,
                level,
                [("無言", d, 0, 5)]
                + [(a, d, 2, cfg["phrase"]) for a in WORDS]
                + [("無言", d, 0, 5)],
                "A" if d == 1.8 else "B",
                ref="マイクからの距離",
                source="C",
            )
    for label in ["NUCのみ", "NUC＋北陽", "NUC＋Velodyne", "実機基本＋Nav2", "その他"]:
        add(6, label, [("無言", "", 0, cfg["duration"])], source="C", ref="機器音のみ")
    for task in tasks:
        if cfg["camera_only"] and task["source"] == "B":
            task["source"] = "A"
        details = [task, cfg["lights"].get(task["light"]), cfg["clothes"].get(task["cloth"])]
        params = {
            "固定焦点": ["focus"],
            "固定WB": ["wb"],
            "手動露出": ["exposure"],
            "手動露出＋ゲイン": ["exposure", "gain"],
            "別FPS": ["fps"],
        }
        details.append([cfg[k] for k in params.get(task["profile"], [])])
        task["id"] = hashlib.sha256(json.dumps(details, sort_keys=True).encode()).hexdigest()[:16]
    return sorted(tasks, key=lambda t: (dict(S=0, A=1, B=2)[t["priority"]], t["light"] or "Z"))


def speech_test(task):
    if task["mode"] != "音声" or task["label"] not in ("普通", "小声"):
        raise ValueError("音声モードで普通または小声の距離を選択してください")
    rows = [
        dict(task["rows"][i], move_start_s=start, planned_start_s=start + prep, planned_end_s=end)
        for i, start, prep, end in [(0, 0, 0, 3), (1, 3, 2, 9), (2, 9, 2, 15), (-1, 15, 0, 20)]
    ]
    return dict(task, mode="20秒音声テスト", rows=rows)


def estimate(task):
    rate = {"A": 6, "B": 28, "C": 0.8}[task["source"]]
    if task["profile"] in ["720p", "別FPS"]:
        rate = 20
    return int((task["rows"][-1]["planned_end_s"] + 6) * rate * 1e6)


def allocate(session, task, test=False):
    if shutil.disk_usage(session).free < 2 * rec.GB + estimate(task):
        raise OSError("空き容量不足。記録を開始できません")
    folder = session / ("00_test" if test else task["mode"]) / ("take_" + str(time.time_ns()))
    folder.mkdir(parents=True)
    return folder


class Book:
    def __init__(self, path):
        self.path = path
        path.mkdir(parents=True, exist_ok=True)

        def load(name, default):
            p = path / name
            return json.loads(p.read_text()) if p.exists() else default

        self.cfg = load("session.json", dict(DEFAULT, domain=54, tf_prefix="robot", version=1))
        self.state = load("progress.json", {})
        for r in self.state.values():
            if r["status"] == "録画中":
                r["status"] = "要確認"
        self.tasks = plan(self.cfg)
        self.save()

    def save(self):
        rec.dump(self.path / "session.json", self.cfg)
        rec.dump(self.path / "experiment_plan.json", self.tasks)
        rec.dump(self.path / "progress.json", self.state)
        rec.table(
            self.path / "conditions.csv",
            [
                dict(
                    id=t["id"],
                    mode=t["mode"],
                    light=t["light"],
                    cloth=t["cloth"],
                    label=t["label"],
                    **r,
                )
                for t in self.tasks
                for r in t["rows"]
            ],
        )

    def mark(self, task, status, folder=None):
        row = self.state.setdefault(task["id"], {})
        if folder:
            row["take"] = str(folder.relative_to(self.path))
        row["status"] = status
        rec.dump(self.path / "progress.json", self.state)
