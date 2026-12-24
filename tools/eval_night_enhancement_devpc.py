"""Read-only night-time software image enhancement evaluator for dev PC (inoue-yuki).

Evaluates software image enhancement methods on real 12/23 (and optional 12/21) data across:
  Target A: YOLO person detection (reusing existing processing.csv + adding missing methods & pose breakdown)
  Target B: Gemma clothing & posture recognition via LM Link (with color-shift & false-match checks)
  Target C: Staff notification visual comparison (side-by-side HTML report + quantitative metrics)
  Target D: Processing load (per-frame ms, CPU%, concurrent YOLO & LM Link Gemma overhead)

Never modifies raw experiment data, never unloads existing LM Studio models,
and never silently falls back to local CPU inference.
"""

import argparse
import base64
from collections import defaultdict
import concurrent.futures
import csv
import html
import json
from pathlib import Path
import statistics
import sys
import time

import cv2
import numpy as np
import psutil


# ---------------------------------------------------------------------------
# Enhancement pipeline (pure OpenCV + NumPy, BGR uint8 -> BGR uint8)
# ---------------------------------------------------------------------------

def _gamma_lut(gamma: float) -> np.ndarray:
    inv = np.array([((i / 255.0) ** gamma) * 255.0 for i in range(256)], dtype=np.float32)
    return np.clip(inv, 0, 255).astype(np.uint8)


_LUT_060 = _gamma_lut(0.60)
_LUT_050 = _gamma_lut(0.50)
_LUT_070 = _gamma_lut(0.70)


def enhance_raw(bgr: np.ndarray) -> np.ndarray:
    return bgr.copy()


def enhance_gamma_060(bgr: np.ndarray) -> np.ndarray:
    return cv2.LUT(bgr, _LUT_060)


def enhance_gamma_050(bgr: np.ndarray) -> np.ndarray:
    return cv2.LUT(bgr, _LUT_050)


def enhance_clahe(bgr: np.ndarray, clip: float = 2.0) -> np.ndarray:
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=clip, tileGridSize=(8, 8))
    merged = cv2.merge((clahe.apply(l), a, b))
    return cv2.cvtColor(merged, cv2.COLOR_LAB2BGR)


def enhance_brightness_contrast(bgr: np.ndarray, alpha: float = 1.40, beta: float = 18.0) -> np.ndarray:
    return cv2.convertScaleAbs(bgr, alpha=alpha, beta=beta)


def enhance_wb(bgr: np.ndarray, min_gain: float = 0.70, max_gain: float = 1.50) -> np.ndarray:
    f = bgr.astype(np.float32)
    means = f.mean(axis=(0, 1)) + 1e-6
    gray = float(means.mean())
    gains = np.clip(gray / means, min_gain, max_gain)
    return np.clip(f * gains.reshape(1, 1, 3), 0, 255).astype(np.uint8)


def enhance_denoise(bgr: np.ndarray) -> np.ndarray:
    return cv2.bilateralFilter(bgr, d=5, sigmaColor=35, sigmaSpace=35)


def enhance_sharpen(bgr: np.ndarray, amount: float = 0.45) -> np.ndarray:
    blur = cv2.GaussianBlur(bgr, (0, 0), sigmaX=1.2)
    return cv2.addWeighted(bgr, 1.0 + amount, blur, -amount, 0)


def enhance_combo_gamma_clahe(bgr: np.ndarray) -> np.ndarray:
    return enhance_clahe(cv2.LUT(bgr, _LUT_070), clip=2.0)


def enhance_combo_denoise_clahe_sharpen(bgr: np.ndarray) -> np.ndarray:
    d = enhance_denoise(bgr)
    c = enhance_clahe(d, clip=2.0)
    return enhance_sharpen(c, amount=0.35)


def enhance_combo_wb_gamma_clahe(bgr: np.ndarray) -> np.ndarray:
    w = enhance_wb(bgr)
    g = cv2.LUT(w, _LUT_070)
    return enhance_clahe(g, clip=2.0)


ENHANCERS = {
    "raw": ("補正なし (原画像)", enhance_raw),
    "gamma_060": ("ガンマ補正 (γ=0.60, 弱LED向け)", enhance_gamma_060),
    "gamma_050": ("ガンマ補正 (γ=0.50, 既存比較)", enhance_gamma_050),
    "clahe": ("CLAHE (Lab L, clip=2.0, 8×8)", enhance_clahe),
    "brightness_contrast": ("明るさ・コントラスト (α=1.4, β=18)", enhance_brightness_contrast),
    "wb": ("ホワイトバランス (Gray World 0.7〜1.5)", enhance_wb),
    "denoise": ("ノイズ除去 (Bilateral d=5)", enhance_denoise),
    "sharpen": ("シャープネス (Unsharp Mask)", enhance_sharpen),
    "combo_gamma_clahe": ("併用: ガンマ(0.70) + CLAHE", enhance_combo_gamma_clahe),
    "combo_denoise_clahe_sharpen": ("併用: ノイズ除去 + CLAHE + シャープネス", enhance_combo_denoise_clahe_sharpen),
    "combo_wb_gamma_clahe": ("併用: WB + ガンマ(0.70) + CLAHE", enhance_combo_wb_gamma_clahe),
}


def apply_enhancement(bgr: np.ndarray, method: str) -> np.ndarray:
    if method not in ENHANCERS:
        raise ValueError(f"Unknown enhancement method: {method}")
    return ENHANCERS[method][1](bgr)


# ---------------------------------------------------------------------------
# Quantitative image quality & color-shift metrics (reference only)
# ---------------------------------------------------------------------------

def image_metrics(enhanced: np.ndarray, raw_ref: np.ndarray) -> dict:
    lab_e = cv2.cvtColor(enhanced, cv2.COLOR_BGR2LAB).astype(np.float32)
    lab_r = cv2.cvtColor(raw_ref, cv2.COLOR_BGR2LAB).astype(np.float32)
    gray = cv2.cvtColor(enhanced, cv2.COLOR_BGR2GRAY)

    l_ch = lab_e[:, :, 0]
    shadow_crush = float(np.mean(gray < 15) * 100.0)
    highlight_clip = float(np.mean(gray > 245) * 100.0)
    lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    # High-frequency residual MAD as a lightweight noise proxy
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    noise_proxy = float(np.mean(np.abs(gray.astype(np.float32) - blur.astype(np.float32))))

    # Mean CIE76 Lab Delta-E vs raw (a/b chroma shift + full Lab shift)
    dlab = lab_e - lab_r
    delta_e_full = float(np.mean(np.sqrt(np.sum(dlab ** 2, axis=2))))
    delta_chroma = float(np.mean(np.sqrt(dlab[:, :, 1] ** 2 + dlab[:, :, 2] ** 2)))
    rgb_mean = [round(float(x), 1) for x in enhanced.mean(axis=(0, 1))[::-1]]

    return dict(
        l_mean=round(float(l_ch.mean()), 2),
        l_std=round(float(l_ch.std()), 2),
        shadow_crush_pct=round(shadow_crush, 2),
        highlight_clip_pct=round(highlight_clip, 2),
        laplacian_var=round(lap_var, 2),
        noise_proxy=round(noise_proxy, 2),
        delta_e_vs_raw=round(delta_e_full, 2),
        delta_chroma_vs_raw=round(delta_chroma, 2),
        rgb_mean=rgb_mean,
    )


# ---------------------------------------------------------------------------
# Sample extraction from 12/23 session & existing analysis reuse
# ---------------------------------------------------------------------------

def load_existing_processing_csv(analysis_dir: Path) -> list:
    if not analysis_dir or not (analysis_dir / "processing.csv").is_file():
        return []
    with (analysis_dir / "processing.csv").open(encoding="utf-8", errors="replace") as f:
        return list(csv.DictReader(f))


# Verified 12/23 recording ID mapping from care_experiment_analysis_20261223/REPORT.md
_KNOWN_1223_MAP = {
    "0": ("無", "standing"),
    "1": ("無", "sitting"),
    "2": ("無", "lying"),
    "3": ("弱", "standing"),
    "4": ("弱", "sitting"),
    "5": ("弱", "lying"),
    "6": ("強", "standing"),
}


def _infer_condition_from_meta(video_id: str, take_name: str, runs_meta: dict) -> dict:
    meta = runs_meta.get(str(video_id)) or runs_meta.get(take_name) or {}
    text = " ".join(str(v) for v in meta.values()) + " " + take_name
    light = "弱" if ("弱" in text or "weak" in text.lower() or "low" in text.lower()) else (
        "強" if ("強" in text or "strong" in text.lower() or "high" in text.lower()) else (
            "無" if ("無" in text or "off" in text.lower() or "dark" in text.lower()) else "不明"
        )
    )
    pose = "lying" if ("仰" in text or "臥" in text or "lying" in text.lower()) else (
        "sitting" if ("座" in text or "sit" in text.lower()) else (
            "standing" if ("立" in text or "stand" in text.lower()) else "unknown"
        )
    )
    if (light == "不明" or pose == "unknown") and str(video_id) in _KNOWN_1223_MAP:
        fb_light, fb_pose = _KNOWN_1223_MAP[str(video_id)]
        if light == "不明":
            light = fb_light
        if pose == "unknown":
            pose = fb_pose
    return dict(light=light, pose=pose, meta=meta)


def extract_1223_samples(
    session_dir: Path,
    detections_csv: Path,
    analysis_dir: Path = None,
    frames_per_bucket: int = 3,
) -> list:
    """Extract representative frames (raw BGR) & reference YOLO boxes from 12/23 recordings."""
    runs_meta = {}
    if analysis_dir and (analysis_dir / "runs.csv").is_file():
        with (analysis_dir / "runs.csv").open(encoding="utf-8", errors="replace") as f:
            for r in csv.DictReader(f):
                k = r.get("video") or r.get("id") or r.get("idx")
                if k is not None:
                    runs_meta[str(k)] = r
                t = r.get("take") or r.get("dir") or r.get("name")
                if t:
                    runs_meta[str(t)] = r

    with detections_csv.open(encoding="utf-8", errors="replace") as f:
        rows = [r for r in csv.DictReader(f) if r.get("method", "raw") == "raw"]

    videos = sorted(session_dir.rglob("video.avi"))
    vid_by_id = {}
    for idx, v in enumerate(videos):
        vid_by_id[str(idx)] = v
        vid_by_id[v.parent.name] = v

    # Group rows by (video, distance)
    grouped = defaultdict(list)
    for r in rows:
        vk = str(r.get("video", "0"))
        d = round(float(r.get("d", 0.0)), 1)
        grouped[(vk, d)].append(r)

    samples = []
    for (vk, d), rlist in sorted(grouped.items()):
        vpath = vid_by_id.get(vk)
        if not vpath or not vpath.is_file():
            continue
        cond = _infer_condition_from_meta(vk, vpath.parent.name, runs_meta)
        # Pick evenly spaced frames across the interval
        n = len(rlist)
        if n == 0:
            continue
        step = max(1, n // max(1, frames_per_bucket))
        chosen = [rlist[min(n - 1, i * step + step // 2)] for i in range(min(frames_per_bucket, n))]
        cap = cv2.VideoCapture(str(vpath))
        try:
            for r in chosen:
                fidx = int(r["frame"])
                cap.set(cv2.CAP_PROP_POS_FRAMES, fidx)
                ok, frame = cap.read()
                if not ok or frame is None:
                    continue
                boxes = [b for b in json.loads(r.get("boxes", "[]")) if b[5] == 0]
                best_box = max(boxes, key=lambda b: b[4])[:4] if boxes else None
                samples.append(dict(
                    sample_id=f"v{vk}_d{d:.1f}_f{fidx}",
                    video_key=vk,
                    take=vpath.parent.name,
                    light=cond["light"],
                    pose=cond["pose"],
                    distance_m=d,
                    frame=fidx,
                    ref_box=best_box,
                    image=frame,
                ))
        finally:
            cap.release()
    return samples


# ---------------------------------------------------------------------------
# Target A: YOLO person detection evaluation
# ---------------------------------------------------------------------------

def eval_target_a_yolo(samples: list, yolo_model_path: str = None, methods=None) -> dict:
    methods = list(methods or ENHANCERS.keys())
    if not yolo_model_path:
        return dict(skipped=True, reason="--yolo-model not provided")
    try:
        from ultralytics import YOLO
    except Exception as exc:
        return dict(skipped=True, reason=f"ultralytics unavailable in current python: {exc}")

    model = YOLO(yolo_model_path)
    out = {}
    for m in methods:
        by_group = defaultdict(lambda: dict(
            n=0, detected_025=0, detected_050=0, confs=[], multi_box=0,
            off_center=0, enhance_ms=[], yolo_ms=[],
        ))
        for s in samples:
            img = s["image"]
            t0 = time.perf_counter()
            enh = apply_enhancement(img, m)
            t1 = time.perf_counter()
            res = model.predict(enh, classes=[0], conf=0.25, imgsz=640, verbose=False)[0]
            t2 = time.perf_counter()

            boxes = []
            if res.boxes is not None and len(res.boxes):
                xyxy = res.boxes.xyxy.cpu().numpy()
                confs = res.boxes.conf.cpu().numpy()
                for b, c in zip(xyxy, confs):
                    boxes.append((float(b[0]), float(b[1]), float(b[2]), float(b[3]), float(c)))
            boxes.sort(key=lambda x: x[4], reverse=True)

            w = enh.shape[1]
            for gkey in ("ALL", f"light={s['light']}", f"light={s['light']}|pose={s['pose']}"):
                st = by_group[gkey]
                st["n"] += 1
                st["enhance_ms"].append((t1 - t0) * 1000.0)
                st["yolo_ms"].append((t2 - t1) * 1000.0)
                if boxes:
                    st["detected_025"] += 1
                    top = boxes[0]
                    st["confs"].append(top[4])
                    if top[4] >= 0.50:
                        st["detected_050"] += 1
                    if len(boxes) > 1:
                        st["multi_box"] += 1
                    cx = 0.5 * (top[0] + top[2])
                    if abs(cx - w * 0.5) > w * 0.25:
                        st["off_center"] += 1

        summarized = {}
        for gkey, st in sorted(by_group.items()):
            n = max(1, st["n"])
            summarized[gkey] = dict(
                frames=st["n"],
                det_rate_025=round(st["detected_025"] / n, 4),
                det_rate_050=round(st["detected_050"] / n, 4),
                conf_mean=round(statistics.mean(st["confs"]), 4) if st["confs"] else 0.0,
                conf_median=round(statistics.median(st["confs"]), 4) if st["confs"] else 0.0,
                multi_box_rate=round(st["multi_box"] / n, 4),
                off_center_rate=round(st["off_center"] / n, 4),
                enhance_ms_mean=round(statistics.mean(st["enhance_ms"]), 2),
                yolo_ms_mean=round(statistics.mean(st["yolo_ms"]), 2),
            )
        out[m] = summarized
    return dict(skipped=False, yolo_model=str(yolo_model_path), by_method=out)


# ---------------------------------------------------------------------------
# Target B: Gemma clothing recognition & color-shift evaluation via LM Link
# ---------------------------------------------------------------------------

def eval_target_b_gemma(
    samples: list,
    gemma_model: str,
    base_url: str = "http://127.0.0.1:1234",
    sides=(320, 384, 480),
    methods=("raw", "gamma_060", "clahe", "wb", "combo_gamma_clahe", "combo_wb_gamma_clahe"),
    uniforms_path: Path = None,
    max_samples: int = 4,
    expected_device: str = None,
    require_remote: bool = True,
) -> dict:
    if not gemma_model:
        return dict(skipped=True, reason="--gemma-model not provided")
    from vision_lab import assessment as a, local_vlm

    meta = local_vlm.resolve_model(gemma_model, allow_remote=True)
    dev_id = meta.get("deviceIdentifier")
    if require_remote and dev_id is None:
        raise RuntimeError(
            f"ローカルCPUモデル ({meta.get('identifier')}) は禁止されています。LM Linkリモート端末を指定してください。"
        )
    if expected_device and dev_id != expected_device:
        raise RuntimeError(
            f"端末不一致: expected deviceIdentifier={expected_device}, got={dev_id}"
        )
    pos_rows = a.load(uniforms_path) if (uniforms_path and uniforms_path.is_file()) else [
        dict(name="夜間黒上着", upper_color="黒", upper_type="シャツ", lower_color="黒"),
        dict(name="夜間紺ポロ", upper_color="紺", upper_type="ポロシャツ", lower_color="黒"),
    ]
    # Negative control uniforms that should NEVER match dark clothing
    neg_rows = [
        dict(name="対照_ピンクスクラブ", upper_color="ピンク", upper_type="スクラブ", lower_color="白"),
        dict(name="対照_黄ベスト", upper_color="黄", upper_type="ベスト", lower_color="ベージュ"),
    ]

    # Prioritize weak-LED 1.8m samples across standing/sitting/lying + strong-LED 1.8m reference
    weak_18 = [s for s in samples if s["light"] == "弱" and abs(s["distance_m"] - 1.8) < 0.2]
    weak_any = [s for s in samples if s["light"] == "弱"]
    strong_18 = [s for s in samples if s["light"] == "強" and abs(s["distance_m"] - 1.8) < 0.2]
    chosen = []
    seen_vp = set()
    for s in weak_18 + weak_any + strong_18 + samples:
        key = (s["light"], s["pose"])
        if key not in seen_vp:
            chosen.append(s)
            seen_vp.add(key)
        if len(chosen) >= max_samples:
            break
    chosen = chosen[:max_samples]

    quant = meta.get("quantization")
    quant_name = quant.get("name") if isinstance(quant, dict) else str(quant or "unknown")
    results = dict(
        skipped=False,
        resolved_identifier=meta.get("identifier"),
        model_key=meta.get("modelKey"),
        quantization=quant_name,
        device_identifier=meta.get("deviceIdentifier"),
        is_remote_lm_link=meta.get("deviceIdentifier") is not None,
        base_url=base_url,
        by_side={},
    )

    for side in sides:
        side_out = {}
        raw_baseline = {}
        for m in methods:
            runs = []
            color_shifts = 0
            false_pos_neg_ctrl = 0
            posture_hits = 0
            posture_known = 0
            for idx, s in enumerate(chosen, 1):
                enh = apply_enhancement(s["image"], m)
                q = image_metrics(enh, s["image"])
                crop = local_vlm.prepare(enh, s["ref_box"], 0.15 if s["ref_box"] else None, side)
                res = local_vlm.infer(
                    crop, gemma_model, prompt=local_vlm.PROMPT, structured=True,
                    max_tokens=384, base_url=base_url, allow_remote=True,
                )
                feats = res.get("features") if res.get("schema_ok") and res.get("json_ok") else None
                obs = [dict(track=idx, frame=f"f{idx}", clear=True, aspect=0.45, features=feats)] if feats else []
                pos_verdict = a.classify(pos_rows, obs, mode="adaptive_v8") if obs else "推論失敗"
                neg_verdict = a.classify(neg_rows, obs, mode="adaptive_v8") if obs else "推論失敗"
                if neg_verdict == "職員":
                    false_pos_neg_ctrl += 1
                u_col = (feats or {}).get("upper_color", "unknown")
                l_col = (feats or {}).get("lower_color", "unknown")
                posture = (feats or {}).get("posture", "unknown")
                if m == "raw":
                    raw_baseline[s["sample_id"]] = (u_col, l_col)
                else:
                    base_u, base_l = raw_baseline.get(s["sample_id"], (None, None))
                    if base_u and (u_col != base_u or l_col != base_l):
                        color_shifts += 1
                if s["pose"] != "unknown":
                    posture_known += 1
                    if posture == s["pose"]:
                        posture_hits += 1
                runs.append(dict(
                    sample_id=s["sample_id"],
                    light=s["light"],
                    gt_pose=s["pose"],
                    distance_m=s["distance_m"],
                    total_e2e_s=round(float(res["seconds"]), 3),
                    http_rtt_s=round(float(res["http_rtt_s"]), 3),
                    encode_ms=res["encode_ms"],
                    schema_ok=bool(res["schema_ok"]),
                    upper_color=u_col,
                    upper_type=(feats or {}).get("upper_type"),
                    lower_color=l_col,
                    lower_type=(feats or {}).get("lower_type"),
                    upper_features=(feats or {}).get("upper_features"),
                    posture=posture,
                    pos_verdict=pos_verdict,
                    neg_ctrl_verdict=neg_verdict,
                    delta_chroma_vs_raw=q["delta_chroma_vs_raw"],
                ))
            side_out[m] = dict(
                runs=runs,
                median_e2e_s=round(statistics.median([r["total_e2e_s"] for r in runs]), 3) if runs else None,
                schema_ok_rate=round(sum(1 for r in runs if r["schema_ok"]) / max(1, len(runs)), 3),
                color_shift_count_vs_raw=color_shifts,
                false_match_on_neg_ctrl=false_pos_neg_ctrl,
                posture_exact_rate=round(posture_hits / max(1, posture_known), 3) if posture_known else None,
            )
        results["by_side"][str(side)] = side_out
    return results


# ---------------------------------------------------------------------------
# Target C: Staff notification visual comparison HTML report
# ---------------------------------------------------------------------------

def _bgr_to_data_uri(bgr: np.ndarray, max_w: int = 380, quality: int = 85) -> str:
    h, w = bgr.shape[:2]
    if w > max_w:
        scale = max_w / float(w)
        bgr = cv2.resize(bgr, (max_w, max(1, int(h * scale))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        return ""
    return "data:image/jpeg;base64," + base64.b64encode(buf).decode("ascii")


def build_staff_visual_html(samples: list, html_out: Path, methods=None, max_scenes: int = 8) -> dict:
    methods = list(methods or ENHANCERS.keys())
    # Pick diverse scenes prioritizing weak LED across poses/distances
    # Prioritize weak LED (standing/sitting/lying at 1.8m & 3.0m), then strong LED, then no LED
    weak_18 = [s for s in samples if s["light"] == "弱" and abs(s["distance_m"] - 1.8) < 0.2]
    weak_other = [s for s in samples if s["light"] == "弱" and s not in weak_18]
    strong = [s for s in samples if s["light"] == "強"]
    dark = [s for s in samples if s["light"] not in ("弱", "強")]
    selected = []
    seen = set()
    for s in weak_18 + weak_other + strong + dark:
        key = (s.get("video_key", s.get("sample_id", s.get("pose"))), s.get("distance_m"))
        if key not in seen:
            selected.append(s)
            seen.add(key)
        if len(selected) >= max_scenes:
            break

    metrics_summary = defaultdict(list)
    scene_blocks = []
    for s in selected:
        cards = []
        raw_img = s["image"]
        for m in methods:
            t0 = time.perf_counter()
            enh = apply_enhancement(raw_img, m)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            qm = image_metrics(enh, raw_img)
            qm["ms"] = round(dt_ms, 2)
            metrics_summary[m].append(qm)
            uri = _bgr_to_data_uri(enh)
            label = html.escape(ENHANCERS[m][0])
            cards.append(
                f'<div class="card">'
                f'<div class="title">{label} <code>({m})</code></div>'
                f'<img src="{uri}" alt="{m}"/>'
                f'<div class="meta">'
                f'L平均:{qm["l_mean"]} / L標準偏差:{qm["l_std"]} / 処理:{qm["ms"]}ms<br>'
                f'黒つぶれ(&lt;15):{qm["shadow_crush_pct"]}% / 白飛び(&gt;245):{qm["highlight_clip_pct"]}%<br>'
                f'鮮明度:{qm["laplacian_var"]} / ノイズ指標:{qm["noise_proxy"]} / 色差ΔC:{qm["delta_chroma_vs_raw"]}'
                f'</div></div>'
            )
        scene_title = html.escape(
            f"{s['sample_id']} | 照明:{s['light']} | 姿勢:{s['pose']} | 距離:{s['distance_m']}m | {s['take']}"
        )
        scene_blocks.append(f'<section><h2>{scene_title}</h2><div class="grid">{"".join(cards)}</div></section>')

    doc = f"""<!doctype html>
<html lang="ja">
<head>
<meta charset="utf-8"/>
<title>夜間ソフトウェア画像補正 目視比較レポート (職員向け通知画像)</title>
<style>
  body {{ font-family: system-ui, -apple-system, sans-serif; margin: 20px; background: #11161c; color: #e8eef5; }}
  h1 {{ font-size: 20px; margin-bottom: 8px; }}
  .warn {{ background: #2d220d; border-left: 4px solid #f0b429; padding: 12px 14px; margin-bottom: 18px; font-size: 14px; }}
  .rubric {{ background: #19222c; padding: 10px 14px; border-radius: 6px; margin-bottom: 20px; font-size: 13px; }}
  section {{ margin-bottom: 28px; }}
  h2 {{ font-size: 16px; border-bottom: 1px solid #2b3847; padding-bottom: 6px; }}
  .grid {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(300px, 1fr)); gap: 12px; }}
  .card {{ background: #1a212b; border: 1px solid #2a3441; border-radius: 6px; padding: 8px; }}
  .title {{ font-size: 13px; font-weight: 600; margin-bottom: 6px; }}
  .card img {{ width: 100%; height: auto; border-radius: 4px; display: block; }}
  .meta {{ font-size: 11px; color: #b5c2d1; margin-top: 6px; line-height: 1.45; }}
</style>
</head>
<body>
<h1>夜間ソフトウェア画像補正 並置目視比較レポート (開発PC実データ)</h1>
<div class="warn">
  <strong>注意:</strong> 輝度 (L平均)・コントラスト (L標準偏差)・鮮明度・色差ΔCなどの数値は参考指標であり、
  <strong>数値だけで「人間にとって見やすい」と断定してはいけません。</strong>
  必ず同一条件で並置された下の実画像を目視比較してください。
</div>
<div class="rubric">
  <strong>目視確認の観点:</strong>
  ①人物の視認性 / ②姿勢の分かりやすさ / ③服装の分かりやすさ / ④周囲状況の分かりやすさ / ⑤白飛び・黒つぶれ / ⑥ノイズや不自然な色変化
</div>
{"".join(scene_blocks)}
</body>
</html>
"""
    html_out.parent.mkdir(parents=True, exist_ok=True)
    html_out.write_text(doc, encoding="utf-8")

    agg = {}
    for m, rows in metrics_summary.items():
        agg[m] = {
            k: round(statistics.mean([r[k] for r in rows]), 2)
            for k in ("l_mean", "l_std", "shadow_crush_pct", "highlight_clip_pct",
                      "laplacian_var", "noise_proxy", "delta_e_vs_raw", "delta_chroma_vs_raw", "ms")
        }
    return dict(html_path=str(html_out), scenes_rendered=len(selected), quantitative_means=agg)


# ---------------------------------------------------------------------------
# Target D: Processing load & concurrency benchmark
# ---------------------------------------------------------------------------

def eval_target_c_metrics(samples: list, methods=None, max_scenes: int = 8) -> dict:
    """Task 6: Quantitative before/after comparison for staff notification images (without requiring HTML)."""
    methods = list(methods or ENHANCERS.keys())
    # Prioritize weak LED (standing/sitting/lying at 1.8m & 3.0m), then strong LED, then no LED
    weak_18 = [s for s in samples if s["light"] == "弱" and abs(s["distance_m"] - 1.8) < 0.2]
    weak_other = [s for s in samples if s["light"] == "弱" and s not in weak_18]
    strong = [s for s in samples if s["light"] == "強"]
    dark = [s for s in samples if s["light"] not in ("弱", "強")]
    selected = []
    seen = set()
    for s in weak_18 + weak_other + strong + dark:
        key = (s.get("video_key", s.get("sample_id", s.get("pose"))), s.get("distance_m"))
        if key not in seen:
            selected.append(s)
            seen.add(key)
        if len(selected) >= max_scenes:
            break
    per_method = defaultdict(list)
    scenes = []
    for s in selected:
        row = dict(sample_id=s["sample_id"], light=s["light"], pose=s["pose"], distance_m=s["distance_m"], methods={})
        for m in methods:
            t0 = time.perf_counter()
            enh = apply_enhancement(s["image"], m)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            qm = image_metrics(enh, s["image"])
            qm["ms"] = round(dt_ms, 2)
            per_method[m].append(qm)
            row["methods"][m] = qm
        scenes.append(row)
    agg = {}
    for m, rows in per_method.items():
        agg[m] = {
            k: round(statistics.mean([r[k] for r in rows]), 2)
            for k in ("l_mean", "l_std", "shadow_crush_pct", "highlight_clip_pct",
                      "laplacian_var", "noise_proxy", "delta_e_vs_raw", "delta_chroma_vs_raw", "ms")
        }
    return dict(
        caution="輝度・コントラスト等の数値は参考指標であり、数値だけで人間にとって見やすいとは断定できない。必ずHTML並置画像を目視確認すること。",
        scenes_evaluated=len(selected),
        quantitative_means=agg,
        scenes=scenes,
    )


def eval_target_d_load(
    sample_image: np.ndarray,
    methods=None,
    iters: int = 30,
    gemma_model: str = None,
    base_url: str = "http://127.0.0.1:1234",
    expected_device: str = None,
    require_remote: bool = True,
) -> dict:
    methods = list(methods or ENHANCERS.keys())
    per_method = {}
    for m in methods:
        psutil.cpu_percent(interval=None)
        times_ms = []
        for _ in range(iters):
            t0 = time.perf_counter()
            _ = apply_enhancement(sample_image, m)
            times_ms.append((time.perf_counter() - t0) * 1000.0)
        cpu_pct = psutil.cpu_percent(interval=None)
        times_ms.sort()
        p95 = times_ms[min(len(times_ms) - 1, int(len(times_ms) * 0.95))]
        per_method[m] = dict(
            mean_ms=round(statistics.mean(times_ms), 2),
            p95_ms=round(p95, 2),
            cpu_pct_sample=round(float(cpu_pct), 1),
        )

    concurrency = dict(tested=False)
    if gemma_model:
        try:
            from vision_lab import local_vlm
            meta = local_vlm.resolve_model(gemma_model, allow_remote=True)
            dev_id = meta.get("deviceIdentifier")
            if require_remote and dev_id is None:
                raise RuntimeError("ローカルCPUモデルは禁止されています")
            if expected_device and dev_id != expected_device:
                raise RuntimeError(f"端末不一致: expected={expected_device}, got={dev_id}")
            crop = local_vlm.prepare(sample_image, None, None, 320)
            loop_times = []
            stop_flag = False

            def _enh_loop():
                while not stop_flag:
                    t0 = time.perf_counter()
                    _ = enhance_combo_gamma_clahe(sample_image)
                    loop_times.append((time.perf_counter() - t0) * 1000.0)

            with concurrent.futures.ThreadPoolExecutor(max_workers=2) as ex:
                psutil.cpu_percent(interval=None)
                f_enh = ex.submit(_enh_loop)
                t_g0 = time.perf_counter()
                g_res = local_vlm.infer(
                    crop, gemma_model, prompt=local_vlm.PROMPT, structured=True,
                    max_tokens=384, base_url=base_url, allow_remote=True,
                )
                g_dt = time.perf_counter() - t_g0
                stop_flag = True
                f_enh.result(timeout=5)
                cpu_conc = psutil.cpu_percent(interval=None)
            concurrency = dict(
                tested=True,
                gemma_e2e_s=round(g_dt, 3),
                is_remote_lm_link=bool(g_res.get("is_remote_lm_link")),
                device_identifier=dev_id,
                concurrent_enh_frames=len(loop_times),
                concurrent_enh_mean_ms=round(statistics.mean(loop_times), 2) if loop_times else None,
                cpu_pct_during_parallel=round(float(cpu_conc), 1),
            )
        except Exception as exc:
            concurrency = dict(tested=False, error=repr(exc))
    return dict(frame_shape=list(sample_image.shape), per_method=per_method, lm_link_parallel=concurrency)


def _save_task(results_dir: Path, filename: str, payload: dict):
    if results_dir is None:
        return
    results_dir.mkdir(parents=True, exist_ok=True)
    (results_dir / filename).write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, required=True, help="Isolated worktree root")
    parser.add_argument(
        "--tasks", default="all",
        help="Comma-separated tasks: all or subset of enh_yolo,enh_gemma,enh_staff_compare,enh_load,enh_html",
    )
    parser.add_argument("--results-dir", type=Path, help="Save each task JSON independently to preserve partial results")
    parser.add_argument("--session-1223", type=Path, required=True, help="Extracted 12/23 session dir")
    parser.add_argument("--detections-1223", type=Path, required=True, help="12/23 n.csv")
    parser.add_argument("--analysis-1223", type=Path, help="12/23 analysis dir (runs.csv, processing.csv)")
    parser.add_argument("--yolo-model", help="Optional path to yolo11n.pt / yolo11s.pt for enh_yolo")
    parser.add_argument("--gemma-model", help="Optional loaded LM Link Gemma model identifier for enh_gemma / enh_load")
    parser.add_argument("--expected-device", help="Expected LM Link deviceIdentifier (guards against wrong host)")
    parser.add_argument("--allow-local-cpu", action="store_true", help="Explicitly allow local CPU Gemma (disabled by default)")
    parser.add_argument("--gemma-base-url", default="http://127.0.0.1:1234")
    parser.add_argument("--uniforms", type=Path, help="Optional uniforms.json")
    parser.add_argument("--html-out", type=Path, default=Path("/tmp/night_enhancement_report.html"))
    parser.add_argument("--out", type=Path, default=Path("/tmp/night_enhancement_eval.json"))
    parser.add_argument("--strict-exit", action="store_true", help="Exit non-zero if any task fails")
    args = parser.parse_args(argv)

    sys.path.insert(0, str(args.repo.resolve()))
    all_tasks = {"enh_yolo", "enh_gemma", "enh_staff_compare", "enh_load", "enh_html"}
    wanted = all_tasks if args.tasks.strip() == "all" else {t.strip() for t in args.tasks.split(",") if t.strip()}

    samples = extract_1223_samples(args.session_1223, args.detections_1223, args.analysis_1223)
    if not samples:
        raise RuntimeError("No frames extracted from 12/23 session")

    report = dict(
        timestamp=time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        samples_extracted=len(samples),
        existing_processing_csv_rows=len(load_existing_processing_csv(args.analysis_1223)),
        task_status={},
    )
    any_error = False

    if "enh_yolo" in wanted:
        try:
            res = eval_target_a_yolo(samples, args.yolo_model)
            report["target_a_yolo"] = res
            report["task_status"]["enh_yolo"] = "skipped" if res.get("skipped") else "ok"
            _save_task(args.results_dir, "enh_yolo.json", res)
        except Exception as exc:
            any_error = True
            report["task_status"]["enh_yolo"] = f"error: {exc!r}"

    if "enh_gemma" in wanted:
        try:
            res = eval_target_b_gemma(
                samples,
                args.gemma_model,
                base_url=args.gemma_base_url,
                uniforms_path=args.uniforms,
                expected_device=args.expected_device,
                require_remote=not args.allow_local_cpu,
            )
            report["target_b_gemma"] = res
            report["task_status"]["enh_gemma"] = "skipped" if res.get("skipped") else "ok"
            _save_task(args.results_dir, "enh_gemma.json", res)
        except Exception as exc:
            any_error = True
            report["task_status"]["enh_gemma"] = f"error: {exc!r}"

    if "enh_staff_compare" in wanted:
        try:
            res = eval_target_c_metrics(samples)
            report["target_c_staff_compare"] = res
            report["task_status"]["enh_staff_compare"] = "ok"
            _save_task(args.results_dir, "enh_staff_compare.json", res)
        except Exception as exc:
            any_error = True
            report["task_status"]["enh_staff_compare"] = f"error: {exc!r}"

    if "enh_load" in wanted:
        try:
            res = eval_target_d_load(
                samples[0]["image"],
                gemma_model=args.gemma_model,
                base_url=args.gemma_base_url,
                expected_device=args.expected_device,
                require_remote=not args.allow_local_cpu,
            )
            report["target_d_load"] = res
            report["task_status"]["enh_load"] = "ok"
            _save_task(args.results_dir, "enh_load.json", res)
        except Exception as exc:
            any_error = True
            report["task_status"]["enh_load"] = f"error: {exc!r}"

    if "enh_html" in wanted:
        try:
            res = build_staff_visual_html(samples, args.html_out)
            report["target_c_html"] = res
            report["task_status"]["enh_html"] = f"ok ({args.html_out})"
            _save_task(args.results_dir, "enh_html_summary.json", res)
        except Exception as exc:
            any_error = True
            report["task_status"]["enh_html"] = f"error: {exc!r}"

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report["task_status"], ensure_ascii=False, indent=2))
    print(f"Saved JSON report: {args.out}")
    if args.results_dir:
        print(f"Saved per-task results under: {args.results_dir}")
    if any_error and args.strict_exit:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
