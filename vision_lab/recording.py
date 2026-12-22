"""Static camera experiment. All offsets use monotonic seconds, never nominal FPS."""

import csv
import json
import math
import os
from pathlib import Path
import shutil
import sqlite3
import statistics
import time
import cv2
import yaml
from .record_sensors import PRIMARY, static_ok

ROOT = Path.home() / "care_vision_experiments"
POSES = {
    "01_standing": "直立",
    "02_stooped": "前傾",
    "03_sitting": "椅子に座る",
    "04_crouching": "しゃがむ",
    "05_lying": "床に横たわる",
}
REFS = [
    "両足首中点",
    "両足首中点（体幹の前出量は備考）",
    "骨盤中心",
    "骨盤中心",
    "胴体中心（最近点と向きも記入）",
]
DIST = ["5.0", "3.0", "1.8"]
GB = 10**9


def dump(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False))
    os.replace(tmp, path)


def table(path, rows):
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    os.replace(tmp, path)


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def plan(pose, prep, hold):
    if pose == "00_test":
        distances = [""]
        prep, hold = 0, 10
        ref = "試験"
    else:
        if not (1 <= prep <= 300 and 1 <= hold <= 300):
            raise ValueError("秒数は1〜300")
        ref = REFS[list(POSES).index(pose)]
        distances = DIST
    rows = []
    for i, d in enumerate(distances):
        start = i * (prep + hold)
        rows.append(
            dict(
                pose=pose,
                distance_m=d,
                move_start_s=start,
                planned_start_s=start + prep,
                planned_end_s=start + prep + hold,
                reference=ref,
                actual_start_s="",
                actual_end_s="",
                confirmed="no",
                nearest_m="",
                notes="",
            )
        )
    return rows


def confirm(folder, index, start, end, nearest, notes):
    rows = read(folder / "segments.csv")
    frames = read(folder / "frames.csv")
    if not 0 <= start <= end < len(frames) or any(
        f["saved"] != "1" for f in frames[start : end + 1]
    ):
        raise ValueError("保存済み区間を指定してください")
    if nearest and not (0 < float(nearest) < 100):
        raise ValueError("最近点は正の距離を入力")
    rows[index].update(
        actual_start_s=frames[start]["offset_s"],
        actual_end_s=frames[end]["offset_s"],
        confirmed="yes",
        nearest_m=nearest,
        notes=notes,
    )
    last = -1
    for row in rows:
        if row["confirmed"] == "yes":
            if float(row["actual_start_s"]) <= last:
                raise ValueError("区間が重複または逆順です")
            last = float(row["actual_end_s"])
    table(folder / "segments.csv", rows)


def allocate(session, pose, seconds):
    required = 2 * GB + int((seconds + 6) * 28e6)
    if shutil.disk_usage(session).free < required:
        raise OSError(f"空き容量不足。目安 {required/GB:.1f} GB 以上")
    path = session / pose / ("take_" + str(time.time_ns()))
    path.mkdir(parents=True)
    return path


def sync_stats(stamps, frames):
    import bisect

    stamps = sorted(stamps)
    delta = []
    for t in frames:
        i = bisect.bisect_left(stamps, t)
        delta.append(min(abs(t - u) for u in stamps[max(0, i - 1) : i + 1]) / 1e6)
    delta.sort()
    return dict(
        median_ms=statistics.median(delta),
        p95_ms=delta[math.ceil(0.95 * len(delta)) - 1],
        max_ms=max(delta),
        over50=sum(d > 50 for d in delta),
    )


def audit_bag(folder, frames):
    base = folder / "rosbag"
    info = yaml.safe_load((base / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    counts = {
        r["topic_metadata"]["name"]: r["message_count"] for r in info["topics_with_message_count"]
    }
    with sqlite3.connect(next(base.glob("*.db3")).as_uri() + "?mode=ro", uri=True) as conn:
        actual = dict(
            conn.execute(
                "SELECT name,count(*) FROM messages JOIN topics ON topics.id=messages.topic_id GROUP BY name"
            )
        )
    conn.close()
    entries = read(folder / "sensors.csv")
    edges = {(r["frame_id"], r["child"]) for r in entries if r["topic"] == "/tf_static"}
    ok = (
        static_ok(edges)
        and actual.get("/tf_static", 0) > 0
        and all(actual.get(k, 0) == v for k, v in counts.items())
    )
    stats = dict(
        counts=actual, tf_ok=static_ok(edges), bag_duration_s=info["duration"]["nanoseconds"] / GB
    )
    for topic, frame in PRIMARY.items():
        rows = [r for r in entries if r["topic"] == topic]
        if not rows:
            ok = False
            continue
        stamps = [int(r["header_ns"]) for r in rows]
        receipt = [int(r["record_ns"]) for r in rows]
        sync = sync_stats(stamps, frames)
        covered = all(
            ts[0] <= frames[0]
            and ts[-1] >= frames[-1]
            and all(0 < b - a < GB for a, b in zip(ts, ts[1:]))
            for ts in (receipt, stamps)
        )
        stats[topic] = dict(covered=covered, duration_s=(receipt[-1] - receipt[0]) / GB, **sync)
        ok = (
            ok
            and covered
            and len(rows) == actual.get(topic)
            and all(r["frame_id"] == frame for r in rows)
        )
    stats["complete"] = ok
    return stats


def audit_video(folder):
    rows = read(folder / "frames.csv")
    cap = cv2.VideoCapture(str(folder / "video.avi"))
    count = 0
    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        while cap.read()[0]:
            count += 1
    finally:
        cap.release()
    saved = [r for r in rows if r["saved"] == "1"]
    if not count or not saved or not fps:
        raise ValueError("動画再生失敗")
    duration = float(saved[-1]["offset_s"]) - float(saved[0]["offset_s"])
    drops = sum(int(r["estimated_missing"]) for r in rows)
    ok = count == len(rows) == len(saved) and all(
        int(a["ros_ns"]) < int(b["ros_ns"]) for a, b in zip(saved, saved[1:])
    )
    if count != len(saved):
        for row in saved:
            row["saved"] = "unverified"
        table(folder / "frames.csv", rows)
    return dict(
        decoded=count,
        rows=len(rows),
        estimated_missing=drops,
        failed=len(rows) - len(saved),
        real_fps=round((count - 1) / duration, 2) if duration else 0,
        video_s=count / fps,
        capture_s=duration,
        ok=ok,
    )


def record(folder, rows, camera, sensors, stop, progress, video_only=False):
    table(folder / "segments.csv", rows)
    result = dict(state="記録準備", video_only=video_only, errors=[], complete=False)
    dump(folder / "metadata.json", result)
    writer = None
    duration = rows[-1]["planned_end_s"]
    try:
        if not video_only:
            sensors.begin(folder)
            progress("LiDAR 前録り中", 0)
            stop.wait(2)
            status = sensors.status(True)
            dump(folder / "sensor_config.json", status)
            if not any(status[k]["fresh"] for k in PRIMARY) or status["error"]:
                raise RuntimeError("LiDAR受信不足。接続を確認し再試行")
        if stop.is_set():
            raise InterruptedError("開始前中止")
        fps = camera.fps
        writer = cv2.VideoWriter(
            str(folder / "video.avi"), cv2.VideoWriter_fourcc(*"MJPG"), fps, tuple(camera.config.get("requested", [640, 480])[:2])
        )
        if not writer.isOpened():
            raise OSError("MJPEG録画を開始できません")
        dump(folder / "camera_config.json", camera.config)
        with (folder / "frames.csv").open("x", newline="", buffering=1) as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "frame",
                    "offset_s",
                    "system_ns",
                    "monotonic_ns",
                    "ros_ns",
                    "video_s",
                    "saved",
                    "estimated_missing",
                    "read_ms",
                    "sequence",
                ]
            )
            start = time.monotonic_ns()
            prev = start
            seq = camera.sequence
            index = 0
            while not stop.is_set():
                try:
                    img, mono, wall, ros, ms, num = camera.next(seq)
                except Exception:
                    w.writerow(
                        [
                            index,
                            (time.monotonic_ns() - start) / GB,
                            time.time_ns(),
                            time.monotonic_ns(),
                            "",
                            "",
                            0,
                            1,
                            "",
                            "",
                        ]
                    )
                    raise
                offset = (mono - start) / GB
                if offset < 0:
                    seq = num
                    continue
                missed = max(num - seq - 1, round((mono - prev) * fps / GB) - 1, 0)
                saved = 0
                try:
                    if img is None:
                        raise OSError("カメラ切断")
                    writer.write(img)
                    saved = 1
                finally:
                    w.writerow(
                        [index, offset, wall, mono, ros, index / fps, saved, missed, ms, num]
                    )
                index += 1
                prev, seq = mono, num
                progress("録画", offset)
                if offset >= duration:
                    break
                if index % 15 == 0 and shutil.disk_usage(folder).free < GB:
                    raise OSError("残容量1GB未満")
            result["interrupted"] = stop.is_set()
    except Exception as exc:
        result["errors"].append(str(exc))
    finally:
        if writer is not None:
            writer.release()
        progress("保存・検査中", 0)
        if not video_only:
            time.sleep(2)
            try:
                sensors.end()
                if sensors.failure:
                    result["errors"].append(sensors.failure)
            except Exception as exc:
                result["errors"].append(str(exc))
    try:
        v = result["video"] = audit_video(folder)
        if not video_only:
            stamps = [int(f["ros_ns"]) for f in read(folder / "frames.csv") if f["saved"] == "1"]
            result["bag"] = audit_bag(folder, stamps)
        result["complete"] = bool(
            not result["errors"]
            and not result.get("interrupted")
            and v["ok"]
            and v["capture_s"] >= duration - 0.5
            and result.get("bag", {}).get("complete")
        )
    except Exception as exc:
        result["errors"].append(str(exc))
    result["state"] = "同時記録確認済" if result["complete"] else "要確認・同時記録未完了"
    if result["complete"] and (
        v["estimated_missing"] or any(result["bag"][k]["over50"] for k in PRIMARY)
    ):
        result["state"] = "記録済・欠落または時差要確認"
    result["bytes"] = sum(p.stat().st_size for p in folder.rglob("*") if p.is_file())
    dump(folder / "metadata.json", result)
    return result
