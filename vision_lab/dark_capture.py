import time, shutil, math
import cv2
from . import recording as rec
from .dark_devices import Control, audio, gaps, PRIMARY
from .record_camera import Camera


def phase(rows, seconds):
    for i, r in enumerate(rows):
        if seconds < r["planned_end_s"]:
            hold = seconds >= r["planned_start_s"]
            left = math.ceil((r["planned_end_s"] if hold else r["planned_start_s"]) - seconds)
            target = str(r["distance_m"]) + "m " if r["distance_m"] != "" else ""
            if r["action"] == "無言":
                return (i, hold), f"■ 無言　残り{left}秒"
            if len(rows) > 1 and rows[0]["action"] == "無言":
                cue = "● 発話中" if hold else "■ 発話を止める・次の準備"
                return (i, hold), f"{cue}　{left}秒　{r['action']}"
            return (i, hold), ("開始 " if hold else "準備 ") + target + r[
                "action"
            ] + f"  残り{left}秒"
    return ("end", True), "記録終了"


def wait(stop, seconds, status, label):
    for i in range(seconds, 0, -1):
        status(f"{label} {i} 秒", 0)
        if stop.wait(1):
            raise InterruptedError("中断")


def capture(folder, task, cfg, sensors, stop, status, preview):
    rows = task["rows"]
    duration = rows[-1]["planned_end_s"]
    source = task["source"]
    profile = task["profile"]
    camera = ctl = None
    meta = dict(
        task=task,
        settings=cfg,
        started_ns=time.time_ns(),
        complete=False,
        errors=[],
        warnings=[],
        cues=[],
    )
    rec.dump(folder / "trial.json", meta)
    rec.table(folder / "segments.csv", rows)
    prev = None

    def update(state, t):
        nonlocal prev
        if state in ("録画", "録音"):
            key, text = phase(rows, t)
            if key != prev:
                meta["cues"].append(
                    dict(index=key[0], active=key[1], offset_s=t, system_ns=time.time_ns())
                )
                prev = key
                n = 2 if key[1] else 1
                if source == "C":
                    n = int(cfg["voice_cues"] and not key[1])
                if key[0] == "end":
                    n = 0
                status(text, n)
            else:
                status(text, 0)
        else:
            status(state, 0)

    try:
        if task["cloth"]:
            outfit = cfg["clothes"][task["cloth"]]
            if any(not outfit.get(k) for k in ("上種類", "上色", "下種類", "下色")):
                meta["warnings"].append("服装の記入漏れを確認")
        light = cfg["lights"].get(task["light"], {})
        if light.get("led") and not light.get("LED種類"):
            meta["warnings"].append("LEDの種類未記入")
        if source != "C":
            device = cfg["device"]
            if profile:
                ctl = Control(device, profile, cfg, folder)
            size = (1280, 720) if profile == "720p" else (640, 480)
            fps = cfg["fps"] if profile == "別FPS" else 15
            camera = Camera(device, sensors.node.get_clock(), size, fps, ctl.apply if ctl else None)
            preview(camera)
            wait(stop, cfg["settle"], status, "露出安定待ち")
            if ctl:
                ctl.verify()
                meta["controls"] = ctl.report["actual"]["controls"]
                if abs(camera.fps - fps) > 0.5:
                    raise RuntimeError("FPS要求値と読戻しが異なります")
            if source == "B":
                info = sensors.status(True)
                rec.dump(folder / "sensor_config.json", info)
                if not all(info[t]["fresh"] for t in PRIMARY) or not info["tf_ok"] or info["error"]:
                    raise RuntimeError("北陽・Velodyne・固定TFを確認。撮影未開始")
        wait(stop, cfg["count"], status, "記録開始まで")
        if source == "C":
            a = meta["audio"] = audio(folder, cfg, rows, stop, update)
            if not a["ok"]:
                meta["warnings"].append("音声長・飽和・無信号を確認")
        else:
            result = rec.record(folder, rows, camera, sensors, stop, update, source == "A")
            meta.update(result)
            video = result.get("video", {})
            if not video.get("ok") or (
                not stop.is_set() and video.get("capture_s", 0) < duration - 0.5
            ):
                meta["errors"].append("動画の長さまたは時刻不一致")
            if video and abs(video.get("real_fps", 0) - camera.fps) > camera.fps * 0.1:
                meta["warnings"].append("実FPSが読戻し値から10%以上変化")
            if video.get("estimated_missing"):
                meta["warnings"].append("推定フレーム欠落")
            if source == "B":
                detail = meta["gaps"] = gaps(folder)
                meta["queue_overflow"] = sensors.overflow
                meta["queue"] = dict(
                    accepted=sensors.accepted,
                    written=sensors.written,
                    overflow=len(sensors.overflow),
                    drained=sensors.drained,
                )
                if (
                    not sensors.drained
                    or sensors.overflow
                    or sensors.written != sum(result.get("bag", {}).get("counts", {}).values())
                ):
                    meta["errors"].append("保存キュー溢れ・書込件数不一致")
                if not result.get("complete"):
                    meta["errors"].append("bag・時刻・固定TF不整合")
                if (
                    sensors.overflow
                    or detail["scan3_without_cloud_ns"]
                    or any(detail.get(k) for k in PRIMARY)
                ):
                    meta["warnings"].append("LiDAR欠落候補あり")
                if any(result.get("bag", {}).get(k, {}).get("over50") for k in PRIMARY):
                    meta["warnings"].append("時差50ms超あり")
                if "/scan3" in detail["no_messages"]:
                    meta["warnings"].append("/scan3未受信")
            if task["mode"] == "登録画像" and not stop.is_set():
                cap = cv2.VideoCapture(str(folder / "video.avi"))
                try:
                    target = duration - 1.5
                    row = min(
                        rec.read(folder / "frames.csv"),
                        key=lambda r: abs(float(r["offset_s"]) - target),
                    )
                    cap.set(cv2.CAP_PROP_POS_FRAMES, int(row["frame"]))
                    ok, img = cap.read()
                    if not ok or not cv2.imwrite(str(folder / "registration.png"), img):
                        raise RuntimeError("PNG保存失敗")
                    meta["registration_frame"] = row["frame"]
                finally:
                    cap.release()
    except Exception as e:
        meta["errors"].append(str(e))
    finally:
        preview(None)
        if camera:
            try:
                camera.close()
            except Exception as e:
                meta["errors"].append("カメラ終了 " + str(e))
        if ctl:
            try:
                ctl.restore()
                meta["restored"] = ctl.report["restored"]
            except Exception as e:
                meta["restore_failed"] = True
                meta["errors"].append("カメラ復元要確認 " + str(e))
        meta["interrupted"] = stop.is_set()
        meta["complete"] = not meta["errors"] and not stop.is_set()
        meta["state"] = (
            "再撮影必要" if not meta["complete"] else "要確認" if meta["warnings"] else "取得済み"
        )
        meta["finished_ns"] = time.time_ns()
        meta["free_bytes"] = shutil.disk_usage(folder).free
        meta["files"] = {
            str(p.relative_to(folder)): p.stat().st_size for p in folder.rglob("*") if p.is_file()
        }
        rec.dump(folder / "quality_check.json", meta)
        rec.dump(folder / "metadata.json", meta)
    return meta
