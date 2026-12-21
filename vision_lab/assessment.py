"""Advisory results only. No ROS interfaces or authority to suppress a stop."""

import json
import os
from pathlib import Path
import tempfile
import re
import unicodedata
import cv2

from .local_vlm import valid, SCALARS, LISTS

FIELDS = dict(
    name="登録名",
    upper_color="上着の色",
    upper_type="上着の種類",
    upper_features="特徴・ロゴ",
    inner_color="インナー",
    lower_color="下衣の色",
    lower_type="下衣の種類",
    accessories="装着品",
    carried_items="所持品",
    distinct="施設固有の目印",
    other="その他",
    note="自由記述",
    image="参考画像",
)
KEYS = tuple(k for k in FIELDS if k in SCALARS + LISTS)
STORE = Path.home() / ".local/share/care-vision/uniforms.json"
WORDS = {
    "紺": "navy",
    "紺色": "navy",
    "濃紺": "navy",
    "白": "white",
    "白色": "white",
    "黒": "black",
    "黒色": "black",
    "シャツ": "shirt",
    "パンツ": "pants",
    "ピンク": "pink",
    "青": "blue",
    "青色": "blue",
    "グレー": "gray",
    "grey": "gray",
    "ポロシャツ": "polo shirt",
    "スクラブ": "scrubs",
    "ジャケット": "jacket",
    "デニムパンツ": "jeans",
    "ズボン": "pants",
    "スカート": "skirt",
    "消毒液": "sanitizer",
    "名札": "name tag",
}


def norm(s):
    v = unicodedata.normalize("NFKC", s).casefold().strip().replace("_", " ")
    return WORDS.get(v, v)


def suggest(text):
    """Proposals only, using colour near garment words as in V7."""
    result = {}
    if re.search("以外|ではない|除く|でない", text):
        return result
    colors = "濃紺|紺色?|白色?|黒色?|ピンク色?|青色?|グレー"
    for part, items in [
        ("upper", "ポロシャツ|スクラブ|ジャケット|上着|シャツ"),
        ("lower", "デニムパンツ|ズボン|スカート|パンツ"),
    ]:
        matches = re.findall("(" + colors + ")?(?:の)?(" + items + ")", text)
        if len(matches) == 1:
            color, kind = matches[0]
            if color:
                result[part + "_color"] = norm(color.removesuffix("色"))
            if kind != "上着":
                result[part + "_type"] = norm(kind)
    if "消毒液" in text:
        result["carried_items"] = "sanitizer"
    return result


def pattern(row):
    result = {k: row.get(k, "").strip() for k in FIELDS}
    if not any(result[k] for k in (*KEYS, "distinct", "other", "note", "image")):
        raise ValueError("特徴・説明・参考画像のいずれかを指定してください")
    return result


def load(path=STORE):
    return [pattern(r) for r in json.loads(path.read_text())] if path.exists() else []


def save(rows, path=STORE):
    text = json.dumps([pattern(r) for r in rows], ensure_ascii=False, indent=2)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        f.write(text)
    os.replace(f.name, path)


def compare(row, data):
    specified = [k for k in KEYS if row.get(k)]
    matched, missing, different = [], [], []
    for k in specified:
        raw = data.get(k)
        observed = {norm(v) for v in (raw if isinstance(raw, list) else [raw or ""])}
        expected = {norm(v) for v in row[k].replace("、", ",").split(",") if v.strip()}
        if not expected or observed & {"", "unknown", "不明"} or not observed:
            missing.append(k)
        elif expected <= observed:
            matched.append(k)
        else:
            different.append(k)
    n = len(specified)
    # Descriptions are for review. Do not silently ignore a possible contradiction.
    marker = norm(row.get("distinct", ""))
    visible = {
        norm(v)
        for k in ("upper_features", "accessories", "carried_items")
        for v in data.get(k, [])
        if isinstance(v, str)
    }
    specific = (
        marker in visible
        and len(marker) >= 3
        and not set(marker.split()) & {"unknown", "none", "unidentified", "object"}
        and marker
        not in {
            "unknown",
            "none",
            "collared",
            "buttoned",
            "logo",
            "name tag",
            "pockets",
            "pocket",
            "solid",
            "plain",
        }
        and len(set(marker.split())) >= 2
    )
    if marker:
        n += 1
        (matched if specific else missing).append("distinct")
    complete = (
        (n >= 3 and {"upper_color", "upper_type"} <= set(matched) and len(matched) == n)
        and specific
        and not row.get("other")
        and not row.get("note")
    )
    return dict(
        name=row.get("name"),
        specified=n,
        coverage=(n - len(missing)) / n if n else 0,
        matched=matched,
        missing=missing,
        different=different,
        complete=complete,
    )


def classify(rows, observations):
    # Caller supplies consecutive, distinct frames from one uninterrupted track.
    if not rows or len(observations) < 2:
        return "判定不能"
    a, b = observations[-2:]
    if (
        not a.get("track")
        or a["track"] != b.get("track")
        or not a.get("frame")
        or not b.get("frame")
        or a["frame"] == b["frame"]
    ):
        return "判定不能"
    for x in (a, b):
        if (
            not x.get("clear")
            or not valid(x.get("features"))
            or x["features"]["uncertain_features"]
            or "torso" not in x["features"]["visible_body_parts"]
            or x["features"]["posture"] == "unknown"
            or suspect(x, x["features"])
        ):
            return "判定不能"
    verdicts = []
    for r in rows:
        ca, cb = [compare(r, x["features"]) for x in (a, b)]
        if ca != cb or any(a["features"][k] != b["features"][k] for k in KEYS if r.get(k)):
            return "判定不能"
        if ca["complete"]:
            verdicts.append("職員")
        elif (
            not r.get("note")
            and not r.get("other")
            and ca["coverage"] == 1
            and len(ca["different"]) >= 3
            and not ca["matched"]
        ):
            verdicts.append("非職員")
        else:
            verdicts.append("判定不能")
    if verdicts.count("職員") == 1 and "判定不能" not in verdicts:
        return "職員"
    return "非職員" if set(verdicts) == {"非職員"} else "判定不能"


def metrics(frame, box):
    h, w = frame.shape[:2]
    a, b, c, d = map(float, box[:4])
    roi = frame[max(0, int(b)) : int(d), max(0, int(a)) : int(c)]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    wr, hr = (c - a) / w, (d - b) / h
    return dict(
        width=w,
        height=h,
        xyxy=[a, b, c, d],
        box_w=c - a,
        box_h=d - b,
        wr=wr,
        hr=hr,
        area=wr * hr,
        cx=(a + c) / (2 * w),
        bottom=d / h,
        aspect=(c - a) / (d - b),
        top_touch=b <= 1,
        bottom_touch=d >= h - 1,
        edge=min(a / w, b / h, 1 - c / w, 1 - d / h) < 0.02,
        sharp=float(cv2.Laplacian(gray, cv2.CV_64F).var()),
        light=float(gray.mean()),
    )


def suspect(m, features):
    # Provisional wide silhouette queue, never a diagnosis. No minimum height.
    return (features or {}).get("posture") == "lying" or m["aspect"] >= 1.3


def overlap(a, b):
    x, y, w, h = a
    l, t, r, d = b
    inter = max(0, min(w, r) - max(x, l)) * max(0, min(h, d) - max(y, t))
    return inter / max(1, (w - x) * (h - y) + (r - l) * (d - t) - inter)


class Tracks:
    """Short-lived segments. Drop continuity on gaps, jumps and overlaps."""

    def __init__(self):
        self.last = {}
        self.serial = 0
        self.sent = {}

    def update(self, frame, people, now):
        active = {}
        for i, p in enumerate(people):
            key = p["id"]
            box = p["xyxy"]
            mixed = any(
                i != j and (overlap(box, q["xyxy"]) > 0.05 or key == q["id"])
                for j, q in enumerate(people)
            )
            prev = self.last.get(key)
            if mixed or key is None or (key in self.last and now <= self.last[key]["time"]):
                p.update(track=None, clear=False)
                continue
            if not prev or now - prev["time"] > 1 or overlap(box, prev["box"]) < 0.35:
                self.serial += 1
                prev = dict(track=self.serial, best={}, observations=[])
            prev.update(time=now, box=box)
            p.update(
                track=prev["track"],
                clear=not p["edge"]
                and p["hr"] >= 0.25
                and p["wr"] >= 0.10
                and 55 < p["light"] < 220
                and p["sharp"] > 30,
            )
            score = min(p["sharp"] / 200, 1) + min(p["light"], 255 - p["light"]) / 128 + p["area"]
            p["quality"] = score
            kind = "detail" if p["edge"] else "overview"
            if score > prev["best"].get(kind, (-1,))[0]:
                prev["best"][kind] = (score, frame.copy(), dict(p))
            active[key] = prev
        self.last = active
        self.sent = {
            i: s for i, s in self.sent.items() if i in {v["track"] for v in active.values()}
        }

    def report(self, people, now):
        urgent, targets, notices = [], [], []
        for p in people:
            risk = suspect(p, p.get("features"))
            status = p.get("staff", "判定不能")
            if risk:
                urgent.append(p)
            if risk or status != "職員":
                targets.append(p)
                key = p.get("track")
                state = (risk, status, (p.get("features") or {}).get("posture"))
                old, when = self.sent.get(key, (None, 0))
                if risk or key is None or state != old or now - when >= 30:
                    notices.append(key)
                    if key is not None:
                        self.sent[key] = (state, now)
        return dict(
            count=len(targets),
            urgent=bool(urgent),
            notices=notices,
            representative=(
                max(urgent or targets, key=lambda p: p["area"]).get("track") if targets else None
            ),
            motion_authorized=False,
        )
