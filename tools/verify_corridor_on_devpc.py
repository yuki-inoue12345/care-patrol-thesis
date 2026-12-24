#!/usr/bin/env python3
"""Read-only offline evaluation & benchmark script for dev PC (inoue-yuki).

Implements all 4 evaluation tracks:
  1. 12/23 full-frame Hokuyo LiDAR <-> YOLO association (YOLO conf 0.25/0.35/0.50;
     take-ID / metadata matching; undetected vs multi-person vs ranging-rejected vs
     >45cm error vs likely false association separated; recording-level tune/eval split).
  2. 12/21 LiDAR pose dataset (01_standing..05_lying) immutable rosbag inspection.
  3. Uniform matching comparison: legacy vs single vs two_frame vs adaptive_v8
     (built-in care-facility bench + any 12/23 Gemma/VLM JSON outputs if found).
  4. Optional real LM Studio Gemma inference latency benchmark (480px structured vs
     V8-style 384px unstructured) compared to normal Nav2 (0.90 m/s) approach budget.

Read-only: never modifies, moves, or deletes any existing recording or repository data.
"""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import sqlite3
import statistics
import sys
import time


def legacy_projection(cfg, shape, box, scan, captured, now):
    """Exact f0defea1 projection logic for direct before/after comparison."""
    from vision_lab.geometry import Camera
    if scan is None or box is None or not all(math.isfinite(x) for x in (*box, captured, now)):
        return None, 'missing_input'
    stamp, points = scan
    if not (0 <= now - captured <= .5 and 0 <= now - stamp <= .5):
        return None, 'stale'
    if abs(stamp - captured) > .05:
        return None, 'skew'
    camera = Camera(**cfg.get('camera', {}))
    if shape[:2] != (camera.height, camera.width):
        return None, 'shape_mismatch'
    l, _, r, _ = box
    clusters, group = [], []
    for point in points:
        if point is None:
            group = []
            continue
        x, y, z = point
        if not all(map(math.isfinite, point)) or x <= camera.x + .10:
            group = []
            continue
        if group and math.dist(group[-1], point) > .12:
            group = []
        if not group:
            clusters.append(group)
        group.append(point)
    hits, edges = [], []
    for group in clusters:
        if len(group) < 4:
            continue
        xs, ys, zs = zip(*group)
        u = [camera.pixel(x - camera.x, y, z)[0] for x, y, z in group]
        if max(u) < l or min(u) > r:
            continue
        margin = .20 * (r - l)
        if max(u) < l + margin or min(u) > r - margin:
            edges.append(min(xs) - camera.x)
            continue
        width = max(ys) - min(ys)
        if (not l <= statistics.median(u) <= r or max(xs) - min(xs) > .35
                or not .035 <= width <= 1.9):
            return None, 'wall_or_wide'
        hits.append(dict(m=statistics.median(xs) - camera.x, width=width, points=len(xs)))
    if not hits:
        return None, 'edge_only' if edges else 'no_points'
    if len(hits) != 1:
        return None, 'multi_cluster'
    if any(x <= hits[0]['m'] + .20 for x in edges):
        return None, 'edge_closer'
    return hits[0], 'ok'


def _match_videos_with_metadata(videos, rows, analysis_dir):
    """Match video files to CSV rows using take ID / metadata first, falling back to index only if needed."""
    sample_row = rows[0] if rows else {}
    # 1. Direct take/path column in detections CSV
    for col in ('take', 'take_id', 'video_name', 'dir', 'path'):
        if col in sample_row:
            by_key = {}
            for v in videos:
                take_id = v.parent.name
                by_key[take_id] = v
                by_key[v.name] = v
                by_key[str(v)] = v
            mapping = []
            for key in sorted({r[col] for r in rows}):
                matched = by_key.get(key) or next((v for v in videos if key in str(v)), None)
                if matched:
                    mapping.append((key, matched, f'csv_column:{col}'))
            if mapping:
                return mapping, col

    # 2. Cross-reference runs.csv if present in analysis_dir
    if analysis_dir is not None:
        runs_csv = Path(analysis_dir) / 'runs.csv'
        if runs_csv.is_file():
            with runs_csv.open() as f:
                runs = list(csv.DictReader(f))
            vid_by_take = {v.parent.name: v for v in videos}
            mapping = []
            for r in runs:
                vid_idx = r.get('video') or r.get('id') or r.get('idx')
                take = r.get('take') or r.get('dir') or r.get('name') or ''
                matched = vid_by_take.get(take) or next((v for k, v in vid_by_take.items() if take and take in k), None)
                if vid_idx is not None and matched is not None:
                    mapping.append((str(vid_idx), matched, 'runs.csv_metadata'))
            if mapping:
                return mapping, 'video'

    # 3. Fallback: numeric `video` index matched to sorted take directories (explicitly flagged)
    return [(str(i), v, 'fallback_sorted_index_only') for i, v in enumerate(videos)], 'video'


def eval_lidar_1223(session_dir: Path, detections_csv: Path, analysis_dir: Path = None, confs=(0.25, 0.35, 0.50), diagnose_1m: bool = False):
    import cv2
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from corridor.bridge import points
    from corridor.policy import projection_debug, extract_projection_clusters

    with detections_csv.open() as f:
        rows = [r for r in csv.DictReader(f) if r.get('method', 'raw') == 'raw']

    videos = sorted(session_dir.rglob('video.avi'))
    mapping, key_col = _match_videos_with_metadata(videos, rows, analysis_dir)
    mapping_report = [dict(key=k, take=v.parent.name, method=m) for k, v, m in mapping]

    summary = dict(video_mapping=mapping_report, db_errors=[], diag_1m_samples=[], results={})
    for conf in confs:
        stats = defaultdict(lambda: dict(
            total_frames=0,
            undetected_frames=0,
            multi_person_frames=0,
            single_person_frames=0,
            legacy_ok=0, new_ok=0,
            legacy_vals=[], new_vals=[],
            legacy_err=[], new_err=[],
            legacy_gt=[], new_gt=[],
            legacy_reasons=Counter(), new_reasons=Counter(),
        ))
        for idx_i, (vid_key, video, _) in enumerate(mapping):
            split = 'tune' if idx_i % 2 == 0 else 'eval'
            frames_csv = video.parent / 'frames.csv'
            db_files = list(video.parent.rglob('*.db3'))
            if not frames_csv.is_file() or not db_files:
                continue
            with frames_csv.open() as f:
                times = {int(r['frame']): int(r['ros_ns']) for r in csv.DictReader(f)}
            db = sqlite3.connect(db_files[0].resolve().as_uri() + '?immutable=1', uri=True)
            cap = cv2.VideoCapture(str(video))
            try:
                def stream(topic, cls):
                    for (blob,) in db.execute(
                        'select data from messages where topic_id in '
                        '(select id from topics where name=?)', (topic,)
                    ):
                        yield deserialize_message(blob, cls)
                tf = next(
                    t.transform for m in stream('/tf_static', TFMessage) for t in m.transforms
                    if t.child_frame_id == 'robot/hokuyo_link'
                    and t.header.frame_id == 'robot/base_footprint'
                )
                scans = [
                    (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, m)
                    for m in stream('/hokuyo_scan', LaserScan)
                ]
                w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                shape = (h, w, 3)

                vid_rows = [r for r in rows if str(r.get(key_col)) == str(vid_key)]
                prev_m = None
                for r in vid_rows:
                    frame = int(r['frame'])
                    if frame not in times:
                        continue
                    gt_d = float(r['d'])
                    bucket = f'{split}|d={gt_d:.1f}m'
                    st = stats[bucket]
                    st['total_frames'] += 1

                    boxes = [b for b in json.loads(r['boxes']) if b[4] >= conf and b[5] == 0]
                    if len(boxes) == 0:
                        st['undetected_frames'] += 1
                        prev_m = None
                        continue
                    if len(boxes) > 1:
                        st['multi_person_frames'] += 1
                        prev_m = None
                        continue
                    st['single_person_frames'] += 1
                    box = boxes[0][:4]

                    t = times[frame]
                    ts, msg = min(scans, key=lambda s: abs(s[0] - t))
                    skew = (ts - t) * 1e-9
                    pts = points(msg, tf)

                    hit_old, r_old = legacy_projection({'camera': {}}, shape, box, (skew, pts), 0.0, max(0.0, skew))
                    hit_new, r_new = projection_debug(
                        {'camera': {}}, shape, box, (skew, pts), 0.0, max(0.0, skew),
                        prev_distance=prev_m,
                    )
                    st['legacy_reasons'][r_old] += 1
                    st['new_reasons'][r_new] += 1
                    if hit_old is not None:
                        st['legacy_ok'] += 1
                        st['legacy_vals'].append(hit_old['m'])
                        st['legacy_gt'].append(gt_d)
                        st['legacy_err'].append(abs(hit_old['m'] - gt_d))
                    if hit_new is not None:
                        st['new_ok'] += 1
                        st['new_vals'].append(hit_new['m'])
                        st['new_gt'].append(gt_d)
                        st['new_err'].append(abs(hit_new['m'] - gt_d))
                        prev_m = hit_new['m']
                    else:
                        if diagnose_1m and conf == 0.50 and abs(gt_d - 1.0) < 0.05 and r_new == 'multi_cluster' and len(summary['diag_1m_samples']) < 16:
                            c_stat, c_hits, c_edges, _ = extract_projection_clusters(
                                {'camera': {}}, shape, box, (skew, pts)
                            )
                            c_info = [
                                dict(
                                    n=h['points'],
                                    m=round(h['m'], 3),
                                    width_y=round(h['width'], 3),
                                    depth_x=round(h['depth_spread'], 3),
                                    y_min=round(h['min_y'], 3),
                                    y_max=round(h['max_y'], 3),
                                    u_med=round(h['u_med'], 1),
                                )
                                for h in c_hits
                            ]
                            summary['diag_1m_samples'].append(dict(
                                bucket=bucket, take=video.parent.name, frame=frame,
                                box=[round(float(v), 1) for v in box],
                                cluster_status=c_stat,
                                n_clusters=len(c_hits),
                                clusters=c_info,
                                edges=[round(float(e), 3) for e in c_edges],
                            ))
                        prev_m = None
            except sqlite3.DatabaseError as exc:
                summary['db_errors'].append(dict(take=video.parent.name, db=str(db_files[0]), error=repr(exc)))
            finally:
                db.close()
                cap.release()

        out_conf = {}
        for k, st in sorted(stats.items()):
            sp = max(1, st['single_person_frames'])
            # Separate >45cm error rate from likely false-association (background/wall jump >0.60m from bucket median or >gt+0.80m)
            def _err_breakdown(vals, gts, errs):
                if not errs:
                    return None, 0.0, 0.0
                med_val = statistics.median(vals)
                over45 = sum(1 for e in errs if e > 0.45)
                false_assoc = sum(
                    1 for v, g, e in zip(vals, gts, errs)
                    if e > 0.45 and (abs(v - med_val) > 0.60 or v > g + 0.80)
                )
                return (
                    round(statistics.median(errs), 3),
                    round(over45 / len(errs), 4),
                    round(false_assoc / len(errs), 4),
                )

            old_med, old_over45, old_false = _err_breakdown(st['legacy_vals'], st['legacy_gt'], st['legacy_err'])
            new_med, new_over45, new_false = _err_breakdown(st['new_vals'], st['new_gt'], st['new_err'])
            out_conf[k] = dict(
                total_frames=st['total_frames'],
                undetected_frames=st['undetected_frames'],
                multi_person_frames=st['multi_person_frames'],
                single_person_frames=st['single_person_frames'],
                legacy_ranging_rate=round(st['legacy_ok'] / sp, 4),
                new_ranging_rate=round(st['new_ok'] / sp, 4),
                legacy_rejected=st['single_person_frames'] - st['legacy_ok'],
                new_rejected=st['single_person_frames'] - st['new_ok'],
                legacy_med_err_m=old_med,
                new_med_err_m=new_med,
                legacy_err_over_45cm_rate=old_over45,
                new_err_over_45cm_rate=new_over45,
                legacy_likely_false_assoc_rate=old_false,
                new_likely_false_assoc_rate=new_false,
                legacy_reasons=dict(st['legacy_reasons']),
                new_reasons=dict(st['new_reasons']),
            )
        summary['results'][f'conf_{conf:.2f}'] = out_conf
    return summary


def eval_lidar_1221(session_1221: Path):
    """Inspect all 12/21 pose rosbags (01_standing..05_lying) read-only by take ID."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from corridor.bridge import points

    poses = {}
    for pose_dir in sorted(p for p in session_1221.iterdir() if p.is_dir()):
        db_files = sorted(pose_dir.rglob('*.db3'))
        if not db_files:
            continue
        db_path = db_files[0]
        take_id = db_path.parent.parent.name
        db = sqlite3.connect(db_path.resolve().as_uri() + '?immutable=1', uri=True)
        try:
            def stream(topic, cls):
                for (blob,) in db.execute(
                    'select data from messages where topic_id in '
                    '(select id from topics where name=?)', (topic,)
                ):
                    yield deserialize_message(blob, cls)
            tf = next(
                (t.transform for m in stream('/tf_static', TFMessage) for t in m.transforms
                 if t.child_frame_id == 'robot/hokuyo_link'
                 and t.header.frame_id == 'robot/base_footprint'),
                None,
            )
            scans = list(stream('/hokuyo_scan', LaserScan))
            min_front = []
            if tf is not None:
                for msg in scans:
                    pts = [p for p in points(msg, tf) if p is not None and p[0] > 0.30 and abs(p[1]) < 0.60]
                    if pts:
                        min_front.append(min(p[0] - 0.20 for p in pts))
            poses[pose_dir.name] = dict(
                take_id=take_id,
                hokuyo_scans=len(scans),
                tf_ok=tf is not None,
                front_corridor_scans=len(min_front),
                front_min_median_m=round(statistics.median(min_front), 3) if min_front else None,
            )
        finally:
            db.close()
    return poses


def eval_uniform_modes(analysis_dir: Path = None):
    """Compare legacy, single, two_frame, and adaptive_v8 on care-facility bench + any 12/23 VLM JSONs."""
    from vision_lab import assessment as a

    rows = [
        dict(name='夜間ポロ', upper_color='紺', upper_type='ポロシャツ', lower_color='黒', note='夜間職員用'),
        dict(name='ピンクスクラブ', upper_color='ピンク', upper_type='スクラブ', other='予備'),
    ]
    cases = [
        ('staff_exact_1frame', '職員', [dict(
            track=1, frame='f1', clear=True, aspect=0.45,
            features=dict(upper_color='navy', upper_type='polo shirt', inner_color='unknown',
                          lower_color='black', lower_type='pants', posture='standing',
                          upper_features=[], accessories=[], carried_items=[],
                          visible_body_parts=['torso', 'legs'], uncertain_features=[]),
        )]),
        ('staff_exact_2frames', '職員', [
            dict(track=2, frame='f1', clear=True, aspect=0.45,
                 features=dict(upper_color='navy', upper_type='polo shirt', inner_color='unknown',
                               lower_color='black', lower_type='pants', posture='standing',
                               upper_features=[], accessories=[], carried_items=[],
                               visible_body_parts=['torso'], uncertain_features=[])),
            dict(track=2, frame='f2', clear=True, aspect=0.45,
                 features=dict(upper_color='navy', upper_type='polo shirt', inner_color='unknown',
                               lower_color='black', lower_type='pants', posture='standing',
                               upper_features=[], accessories=[], carried_items=[],
                               visible_body_parts=['torso'], uncertain_features=[])),
        ]),
        ('staff_similar_2frames', '職員', [
            dict(track=3, frame='f1', clear=True, aspect=0.45,
                 features=dict(upper_color='blue', upper_type='shirt', inner_color='unknown',
                               lower_color='black', lower_type='pants', posture='standing',
                               upper_features=[], accessories=[], carried_items=[],
                               visible_body_parts=['torso'], uncertain_features=[])),
            dict(track=3, frame='f2', clear=True, aspect=0.45,
                 features=dict(upper_color='blue', upper_type='shirt', inner_color='unknown',
                               lower_color='black', lower_type='pants', posture='standing',
                               upper_features=[], accessories=[], carried_items=[],
                               visible_body_parts=['torso'], uncertain_features=[])),
        ]),
        ('resident_non_staff', '非職員', [
            dict(track=4, frame='f1', clear=True, aspect=0.45,
                 features=dict(upper_color='white', upper_type='cardigan', inner_color='unknown',
                               lower_color='beige', lower_type='pants', posture='standing',
                               upper_features=[], accessories=[], carried_items=[],
                               visible_body_parts=['torso'], uncertain_features=[])),
            dict(track=4, frame='f2', clear=True, aspect=0.45,
                 features=dict(upper_color='white', upper_type='cardigan', inner_color='unknown',
                               lower_color='beige', lower_type='pants', posture='standing',
                               upper_features=[], accessories=[], carried_items=[],
                               visible_body_parts=['torso'], uncertain_features=[])),
        ]),
        ('lying_person_never_staff', '判定不能', [
            dict(track=5, frame='f1', clear=True, aspect=1.5,
                 features=dict(upper_color='navy', upper_type='polo shirt', inner_color='unknown',
                               lower_color='black', lower_type='pants', posture='lying',
                               upper_features=[], accessories=[], carried_items=[],
                               visible_body_parts=['torso'], uncertain_features=[])),
        ]),
    ]

    modes = ('legacy', 'single', 'two_frame', 'adaptive_v8')
    bench = {}
    for mode in modes:
        res = {}
        correct = 0
        false_pass = 0
        calls_needed = 0
        for cname, expected, obs in cases:
            verdict = a.classify(rows, obs, mode=mode)
            res[cname] = dict(expected=expected, got=verdict)
            if verdict == expected:
                correct += 1
            if expected != '職員' and verdict == '職員':
                false_pass += 1
            calls_needed += 2 if a.needs_second_inference(rows, obs[:1], mode=mode) else 1
        bench[mode] = dict(
            correct=f'{correct}/{len(cases)}',
            false_staff_pass=false_pass,
            avg_vlm_calls=round(calls_needed / len(cases), 2),
            cases=res,
        )

    # Also scan analysis_dir for any real 12/23 VLM feature JSON files
    real_json_count = 0
    if analysis_dir is not None and Path(analysis_dir).is_dir():
        for jp in sorted(Path(analysis_dir).rglob('*.json')):
            try:
                obj = json.loads(jp.read_text(encoding='utf-8'))
            except Exception:
                continue
            if isinstance(obj, dict) and 'upper_color' in obj and 'posture' in obj:
                real_json_count += 1
    return dict(benchmark=bench, real_vlm_jsons_found=real_json_count)


def benchmark_gemma(
    images_dir: Path,
    model_key: str,
    max_images: int = 4,
    uniforms_path: Path = None,
    base_url: str = 'http://127.0.0.1:1234',
    expected_device: str = None,
    require_remote: bool = True,
):
    import cv2
    from vision_lab import assessment as a, local_vlm

    meta = local_vlm.resolve_model(model_key, allow_remote=True)
    dev_id = meta.get('deviceIdentifier')
    if require_remote and dev_id is None:
        raise RuntimeError(
            f'ローカルCPUモデル ({meta.get("identifier")}) は禁止されています。LM Linkリモート端末のGemmaを指定してください。'
        )
    if expected_device and dev_id != expected_device:
        raise RuntimeError(
            f'端末不一致: expected deviceIdentifier={expected_device}, got={dev_id} ({meta.get("identifier")})'
        )

    rows = a.load(uniforms_path) if (uniforms_path and uniforms_path.is_file()) else [
        dict(name='夜間ポロ', upper_color='紺', upper_type='ポロシャツ', lower_color='黒'),
        dict(name='黒上着', upper_color='黒', upper_type='ジャケット', lower_color='黒'),
    ]
    imgs = sorted(list(images_dir.rglob('*.jpg')) + list(images_dir.rglob('*.png')))[:max_images]
    profiles = [
        ('320_v8_repro', 320, False, local_vlm.V8_PERSON_PROMPT, 384),
        ('384_v8_repro', 384, False, local_vlm.V8_PERSON_PROMPT, 384),
        ('480_v8_repro', 480, False, local_vlm.V8_PERSON_PROMPT, 384),
        ('320_care_structured', 320, True, local_vlm.PROMPT, 384),
        ('384_care_structured', 384, True, local_vlm.PROMPT, 384),
        ('480_care_structured', 480, True, local_vlm.PROMPT, 384),
        ('320_care_unstructured', 320, False, local_vlm.PROMPT, 384),
        ('384_care_unstructured', 384, False, local_vlm.PROMPT, 384),
    ]
    quant = meta.get('quantization')
    quant_name = quant.get('name') if isinstance(quant, dict) else str(quant or 'unknown')
    out = dict(
        requested_model=model_key,
        resolved_identifier=meta.get('identifier'),
        model_key=meta.get('modelKey'),
        quantization=quant_name,
        device_identifier=dev_id,
        is_remote_lm_link=dev_id is not None,
        base_url=base_url,
        uniform_patterns_used=len(rows),
        profiles={},
        normal_nav2_budget_3_5m_to_2_01m_s=1.66,
        normal_nav2_budget_5_0m_to_2_01m_s=3.32,
    )
    for label, side, structured, prompt, max_tok in profiles:
        runs = []
        for idx, img_path in enumerate(imgs, 1):
            img = cv2.imread(str(img_path))
            if img is None:
                continue
            crop = local_vlm.prepare(img, None, None, side)
            t0 = time.monotonic()
            res = local_vlm.infer(
                crop,
                model_key,
                prompt=prompt,
                structured=structured,
                max_tokens=max_tok,
                base_url=base_url,
                allow_remote=True,
            )
            dt = time.monotonic() - t0
            feats = res.get('features') if res.get('schema_ok') and res.get('json_ok') else None
            obs = [dict(track=idx, frame=f'f{idx}', clear=True, aspect=0.45, features=feats)] if feats else []
            verdicts = {
                m: a.classify(rows, obs, mode=m) if obs else '推論失敗'
                for m in ('legacy', 'single', 'adaptive_v8')
            }
            runs.append(dict(
                file=img_path.name,
                total_e2e_s=round(dt, 3),
                http_rtt_s=round(float(res.get('http_rtt_s', dt)), 3),
                encode_ms=res.get('encode_ms'),
                schema_ok=bool(res.get('schema_ok')),
                json_ok=bool(res.get('json_ok')),
                size=res.get('size'),
                usage=res.get('usage'),
                upper_color=(feats or {}).get('upper_color'),
                upper_type=(feats or {}).get('upper_type'),
                lower_color=(feats or {}).get('lower_color'),
                lower_type=(feats or {}).get('lower_type'),
                posture=(feats or {}).get('posture'),
                verdicts=verdicts,
            ))
        out['profiles'][label] = dict(
            runs=runs,
            median_e2e_s=round(statistics.median([r['total_e2e_s'] for r in runs]), 3) if runs else None,
            median_http_rtt_s=round(statistics.median([r['http_rtt_s'] for r in runs]), 3) if runs else None,
            schema_ok_rate=round(sum(1 for r in runs if r['schema_ok']) / max(1, len(runs)), 3),
        )
    return out


def _save_task_json(results_dir: Path, filename: str, payload: dict):
    if results_dir is None:
        return
    results_dir.mkdir(parents=True, exist_ok=True)
    (results_dir / filename).write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8'
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, required=True, help='Isolated worktree root of care-patrol-thesis')
    parser.add_argument(
        '--tasks', default='all',
        help='Comma-separated tasks: all or subset of uniform,lidar,diag_1m,gemma_lmlink',
    )
    parser.add_argument('--results-dir', type=Path, help='Save each task JSON independently to preserve partial results')
    parser.add_argument('--session-1223', type=Path, help='Extracted 12/23 recording root (contains video.avi & .db3)')
    parser.add_argument('--detections-1223', type=Path, help='12/23 n.csv with raw YOLO boxes')
    parser.add_argument('--analysis-1223', type=Path, help='12/23 analysis dir (for runs.csv metadata & VLM JSONs)')
    parser.add_argument('--session-1221', type=Path, help='12/21 LiDAR pose dir (~/Downloads/care_lidar_20261221)')
    parser.add_argument('--diagnose-1m', action='store_true', help='Dump Hokuyo cluster geometry for d=1.0m multi_cluster frames')
    parser.add_argument('--gemma-model', help='Loaded LM Studio / LM Link Gemma vision model identifier')
    parser.add_argument('--expected-device', help='Expected LM Link deviceIdentifier (guards against wrong host)')
    parser.add_argument('--allow-local-cpu', action='store_true', help='Explicitly allow local CPU Gemma (disabled by default)')
    parser.add_argument('--gemma-base-url', default='http://127.0.0.1:1234', help='LM Studio base URL')
    parser.add_argument('--gemma-images', type=Path, help='Directory of person crops for Gemma latency benchmark')
    parser.add_argument('--uniforms', type=Path, help='Optional uniforms.json for Gemma accuracy check')
    parser.add_argument('--out', type=Path, default=Path('/tmp/corridor_devpc_eval.json'))
    parser.add_argument('--strict-exit', action='store_true', help='Exit non-zero if any task fails')
    args = parser.parse_args(argv)

    sys.path.insert(0, str(args.repo.resolve()))
    all_tasks = {'uniform', 'lidar', 'diag_1m', 'gemma_lmlink'}
    wanted = all_tasks if args.tasks.strip() == 'all' else {t.strip() for t in args.tasks.split(',') if t.strip()}
    if args.diagnose_1m:
        wanted.add('diag_1m')

    report = dict(
        timestamp=time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        repo=str(args.repo),
        task_status={},
    )
    any_error = False

    if 'uniform' in wanted:
        try:
            res = eval_uniform_modes(args.analysis_1223)
            report['uniform_modes'] = res
            report['task_status']['uniform'] = 'ok'
            _save_task_json(args.results_dir, 'uniform_modes.json', res)
        except Exception as exc:
            any_error = True
            report['task_status']['uniform'] = f'error: {exc!r}'

    if ('lidar' in wanted or 'diag_1m' in wanted) and (args.session_1223 or args.session_1221):
        want_diag = 'diag_1m' in wanted
        lidar_out = {}
        try:
            if args.session_1223 and args.detections_1223:
                l1223 = eval_lidar_1223(
                    args.session_1223, args.detections_1223, args.analysis_1223, diagnose_1m=want_diag
                )
                report['lidar_1223'] = l1223
                lidar_out['lidar_1223'] = l1223
                if want_diag:
                    _save_task_json(args.results_dir, 'diag_1m.json', dict(samples=l1223.get('diag_1m_samples', [])))
                    report['task_status']['diag_1m'] = f"ok ({len(l1223.get('diag_1m_samples', []))} samples)"
            if 'lidar' in wanted and args.session_1221 and args.session_1221.is_dir():
                l1221 = eval_lidar_1221(args.session_1221)
                report['lidar_1221'] = l1221
                lidar_out['lidar_1221'] = l1221
            if 'lidar' in wanted:
                report['task_status']['lidar'] = 'ok'
                _save_task_json(args.results_dir, 'lidar_1221_1223.json', lidar_out)
        except Exception as exc:
            any_error = True
            if 'lidar' in wanted:
                report['task_status']['lidar'] = f'error: {exc!r}'
            if want_diag:
                report['task_status']['diag_1m'] = f'error: {exc!r}'

    if 'gemma_lmlink' in wanted:
        if not (args.gemma_model and args.gemma_images):
            report['task_status']['gemma_lmlink'] = 'skipped (missing --gemma-model or --gemma-images)'
        else:
            try:
                gres = benchmark_gemma(
                    args.gemma_images,
                    args.gemma_model,
                    uniforms_path=args.uniforms,
                    base_url=args.gemma_base_url,
                    expected_device=args.expected_device,
                    require_remote=not args.allow_local_cpu,
                )
                report['gemma_benchmark'] = gres
                report['task_status']['gemma_lmlink'] = 'ok'
                _save_task_json(args.results_dir, 'gemma_lmlink.json', gres)
            except Exception as exc:
                any_error = True
                report['task_status']['gemma_lmlink'] = f'error: {exc!r}'

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(report['task_status'], ensure_ascii=False, indent=2))
    print(f'Saved combined report: {args.out}')
    if args.results_dir:
        print(f'Saved per-task results under: {args.results_dir}')
    if any_error and args.strict_exit:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
