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
    "水色": "light blue",
    "グレー": "gray",
    "灰色": "gray",
    "grey": "gray",
    "ベージュ": "beige",
    "茶": "brown",
    "茶色": "brown",
    "緑": "green",
    "緑色": "green",
    "赤": "red",
    "赤色": "red",
    "黄": "yellow",
    "黄色": "yellow",
    "紫": "purple",
    "紫色": "purple",
    "オレンジ": "orange",
    "ポロシャツ": "polo shirt",
    "polo": "polo shirt",
    "tシャツ": "t-shirt",
    "tshirt": "t-shirt",
    "スクラブ": "scrubs",
    "scrub": "scrubs",
    "ジャケット": "jacket",
    "ブルゾン": "jacket",
    "カーディガン": "cardigan",
    "パーカー": "hoodie",
    "ベスト": "vest",
    "エプロン": "apron",
    "コート": "coat",
    "セーター": "sweater",
    "デニムパンツ": "jeans",
    "ジーンズ": "jeans",
    "ズボン": "pants",
    "スラックス": "pants",
    "trousers": "pants",
    "slacks": "pants",
    "スカート": "skirt",
    "消毒液": "sanitizer",
    "名札": "name tag",
    "ネームプレート": "name tag",
    "ストラップ": "lanyard",
}

# V8-inspired field weights (normalized dynamically over user-specified fields only).
FIELD_WEIGHTS = {
    "upper_color": 0.30,
    "upper_type": 0.22,
    "upper_features": 0.14,
    "inner_color": 0.08,
    "lower_color": 0.14,
    "lower_type": 0.08,
    "accessories": 0.08,
    "carried_items": 0.08,
    "distinct": 0.18,
}

# V8-inspired pairwise similarity tables (symmetric).
COLOR_SIM = {
    frozenset(("navy", "blue")): 0.78,
    frozenset(("navy", "dark blue")): 0.90,
    frozenset(("blue", "dark blue")): 0.85,
    frozenset(("blue", "light blue")): 0.75,
    frozenset(("black", "navy")): 0.45,
    frozenset(("black", "gray")): 0.45,
    frozenset(("gray", "white")): 0.45,
    frozenset(("beige", "white")): 0.55,
    frozenset(("beige", "brown")): 0.65,
    frozenset(("pink", "red")): 0.55,
}

GARMENT_SIM = {
    frozenset(("polo shirt", "shirt")): 0.75,
    frozenset(("t-shirt", "shirt")): 0.70,
    frozenset(("t-shirt", "polo shirt")): 0.65,
    frozenset(("scrubs", "shirt")): 0.60,
    frozenset(("scrubs", "t-shirt")): 0.60,
    frozenset(("jacket", "cardigan")): 0.60,
    frozenset(("jacket", "coat")): 0.70,
    frozenset(("jacket", "hoodie")): 0.55,
    frozenset(("pants", "jeans")): 0.85,
}

UNKNOWN_TOKENS = {"", "unknown", "不明", "none", "n/a", "unidentified"}


def norm(s):
    v = unicodedata.normalize("NFKC", str(s)).casefold().strip().replace("_", " ")
    return WORDS.get(v, v)


def color_similarity(expected, observed):
    if expected == observed:
        return 1.0
    if expected in observed or observed in expected:
        return 0.85
    return COLOR_SIM.get(frozenset((expected, observed)), 0.0)


def garment_similarity(expected, observed):
    if expected == observed:
        return 1.0
    if expected in observed or observed in expected:
        return 0.85
    return GARMENT_SIM.get(frozenset((expected, observed)), 0.0)


def token_similarity(field, expected, observed):
    if field in ("upper_color", "inner_color", "lower_color"):
        return color_similarity(expected, observed)
    if field in ("upper_type", "lower_type"):
        return garment_similarity(expected, observed)
    if expected == observed:
        return 1.0
    if expected in observed or observed in expected:
        return 0.90
    exp_words = set(expected.split())
    obs_words = set(observed.split())
    if exp_words and obs_words:
        overlap_ratio = len(exp_words & obs_words) / len(exp_words)
        if overlap_ratio >= 0.5:
            return 0.75 * overlap_ratio + 0.15
    return 0.0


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


def _legacy_compare(row, data):
    """Original f0defea1 strict comparison kept for ablation/regression comparison."""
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


def compare(row, data):
    """V8-inspired weighted uniform comparison.

    - Only evaluates user-specified attributes; unspecified fields are never required.
    - `distinct` is optional and evaluated only when specified (no English 2-word trap).
    - `other` / `note` are memo fields and never block matching or non-match verdicts.
    """
    specified = [k for k in KEYS if str(row.get(k, "")).strip()]
    matched, partial, missing, different = [], [], [], []
    weight_sum = 0.0
    score_sum = 0.0
    observed_weight = 0.0
    field_scores = {}

    for k in specified:
        raw = data.get(k)
        obs_list = raw if isinstance(raw, list) else [raw or ""]
        observed = {norm(v) for v in obs_list if norm(v) not in UNKNOWN_TOKENS}
        expected = {
            norm(v)
            for v in str(row[k]).replace("、", ",").split(",")
            if v.strip() and norm(v) not in UNKNOWN_TOKENS
        }
        if not expected:
            continue
        w = FIELD_WEIGHTS.get(k, 0.08)
        weight_sum += w
        if not observed:
            missing.append(k)
            field_scores[k] = None
            continue
        observed_weight += w
        # Best match per expected token; require all expected tokens to be supported.
        sims = [max(token_similarity(k, e, o) for o in observed) for e in expected]
        fscore = min(sims)
        field_scores[k] = round(fscore, 3)
        score_sum += w * fscore
        if fscore >= 0.85:
            matched.append(k)
        elif fscore >= 0.55:
            partial.append(k)
        else:
            different.append(k)

    # Optional facility-specific marker: evaluated ONLY if the user specified it.
    marker = norm(row.get("distinct", ""))
    if marker and marker not in UNKNOWN_TOKENS:
        w = FIELD_WEIGHTS["distinct"]
        weight_sum += w
        visible = {
            norm(v)
            for k in ("upper_features", "accessories", "carried_items")
            for v in (data.get(k, []) or [])
            if isinstance(v, str) and norm(v) not in UNKNOWN_TOKENS
        }
        if not visible:
            missing.append("distinct")
            field_scores["distinct"] = None
        else:
            observed_weight += w
            fscore = max(token_similarity("distinct", marker, v) for v in visible)
            field_scores["distinct"] = round(fscore, 3)
            score_sum += w * fscore
            if fscore >= 0.80:
                matched.append("distinct")
            elif fscore >= 0.55:
                partial.append("distinct")
            else:
                different.append("distinct")

    n = len(matched) + len(partial) + len(missing) + len(different)
    coverage = (n - len(missing)) / n if n else 0.0
    score = (score_sum / weight_sum) if weight_sum > 0 else 0.0
    observed_score = (score_sum / observed_weight) if observed_weight > 0 else 0.0

    # Contradiction guard: prevent false-positive staff pass-through.
    strong_contradiction = bool(different)
    # Require sufficient evidence on specified fields with zero contradictions.
    core_present = True
    if "upper_color" in field_scores and "upper_color" not in matched and "upper_color" not in partial:
        core_present = False
    if "distinct" in field_scores and "distinct" not in matched:
        core_present = False

    complete = bool(
        n >= 1
        and not strong_contradiction
        and core_present
        and coverage >= 0.75
        and score >= 0.80
        and len(matched) >= 1
    )
    # High-confidence 1-image confirmation requires full coverage, strong score,
    # and at least 2 supporting signals (or 1 distinct marker + upper match, or exact single-field match only if distinct).
    uncertain = set(norm(u) for u in (data.get("uncertain_features") or []) if str(u).strip())
    specified_set = set(field_scores.keys())
    uncertain_conflict = bool(uncertain & specified_set)
    high_confidence = bool(
        complete
        and coverage == 1.0
        and score >= 0.90
        and not uncertain_conflict
        and (len(matched) >= 2 or "distinct" in matched)
    )
    non_staff = bool(
        n >= 1
        and (
            ("upper_color" in different and observed_score < 0.55)
            or (len(different) >= 2 and observed_score < 0.50)
            or (coverage == 1.0 and len(different) >= 1 and observed_score < 0.45)
        )
    )

    return dict(
        name=row.get("name"),
        specified=n,
        coverage=round(coverage, 3),
        score=round(score, 3),
        observed_score=round(observed_score, 3),
        matched=matched,
        partial=partial,
        missing=missing,
        different=different,
        complete=complete,
        high_confidence=high_confidence,
        non_staff=non_staff,
    )


def _valid_observation(obs):
    features = obs.get("features")
    return bool(
        obs.get("clear")
        and valid(features)
        and "torso" in features["visible_body_parts"]
        and features["posture"] != "unknown"
        and not suspect(obs, features)
    )


def _legacy_classify(rows, observations):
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
        if not _valid_observation(x) or x["features"]["uncertain_features"]:
            return "判定不能"
    verdicts = []
    for r in rows:
        ca, cb = [_legacy_compare(r, x["features"]) for x in (a, b)]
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


def classify(rows, observations, *, mode="adaptive_v8"):
    """Classify a tracked person against registered uniform patterns.

    Modes:
      - 'adaptive_v8' (default): High-confidence 1-image confirmation or clear non-staff;
        requests a 2nd image on the same track only when uncertain. Multi-uniform OR-match:
        sufficient evidence matching ANY registered pattern confirms '職員'.
      - 'single': Always decides from the latest valid observation.
      - 'two_frame': Always requires 2 distinct frames on the same track with V8 scoring.
      - 'legacy': Original f0defea1 strict 2-frame exact-match logic (for comparison).
    """
    if not rows or not observations:
        return "判定不能"
    if mode == "legacy":
        return _legacy_classify(rows, observations)

    latest = observations[-1]
    if not _valid_observation(latest):
        return "判定不能"

    latest_scores = [compare(r, latest["features"]) for r in rows]

    if mode == "single":
        if any(c["complete"] for c in latest_scores):
            return "職員"
        if all(c["non_staff"] for c in latest_scores):
            return "非職員"
        return "判定不能"

    if mode == "adaptive_v8":
        # 1-image fast confirmation when evidence is unambiguous and high-confidence.
        if any(c["high_confidence"] for c in latest_scores):
            return "職員"
        if all(c["non_staff"] for c in latest_scores) and not latest["features"].get("uncertain_features"):
            return "非職員"
        if len(observations) < 2:
            return "判定不能"

    # Two-frame confirmation (used by 'two_frame' and uncertain cases of 'adaptive_v8').
    if len(observations) < 2:
        return "判定不能"
    a, b = observations[-2:]
    if (
        not a.get("track")
        or a["track"] != b.get("track")
        or not a.get("frame")
        or not b.get("frame")
        or a["frame"] == b["frame"]
        or not _valid_observation(a)
        or not _valid_observation(b)
    ):
        return "判定不能"

    any_staff = False
    all_non_staff = True
    for r in rows:
        ca, cb = compare(r, a["features"]), compare(r, b["features"])
        mean_score = 0.5 * (ca["score"] + cb["score"])
        if (
            (ca["complete"] and cb["complete"])
            or (
                not ca["different"]
                and not cb["different"]
                and mean_score >= 0.82
                and min(ca["coverage"], cb["coverage"]) >= 0.75
            )
        ):
            any_staff = True
        if not (ca["non_staff"] and cb["non_staff"]):
            all_non_staff = False

    if any_staff:
        return "職員"
    if all_non_staff:
        return "非職員"
    return "判定不能"


def needs_second_inference(rows, observations, *, mode="adaptive_v8"):
    """Return True only when an additional VLM inference can resolve uncertainty."""
    if not rows or len(observations) >= 2:
        return False
    if not observations:
        return True
    if mode == "single":
        return False
    if mode in ("two_frame", "legacy"):
        return True
    # adaptive_v8: only run a 2nd inference if 1st observation remained undecided.
    return classify(rows, observations, mode=mode) == "判定不能"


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
