"""Offline stills and reusable per-frame analysis. No ROS dependencies."""

import argparse
import csv
import json
import os
from pathlib import Path
import time
import cv2
from . import local_vlm as vlm
from .assessment import Tracks, load, compare, metrics, suspect, overlap, classify

OUTPUT = Path.home() / ".local/state/care-vision"
MARGINS = {"全体": None, "枠のみ": 0.0, "15%": 0.15, "30%": 0.3, "45%": 0.45}


class Analyzer:
    def __init__(self, weights):
        path = Path(weights).expanduser().resolve(strict=True)
        if not path.is_file() or path.suffix != ".pt":
            raise ValueError("信頼できるローカルYOLOの .pt を選択してください")
        os.environ["YOLO_OFFLINE"] = "true"
        os.environ["YOLO_AUTOINSTALL"] = "false"
        from ultralytics import YOLO

        self.model = YOLO(str(path))
        self.tracks = Tracks()

    def detect(self, image, stamp=None):
        args = dict(classes=[0], device="cpu", conf=0.35, imgsz=640, verbose=False)
        start = time.perf_counter()
        if stamp is None:
            out = self.model.predict(image, **args)[0]
        else:
            out = self.model.track(image, persist=True, tracker="bytetrack.yaml", **args)[0]
        duration = time.perf_counter() - start
        people = []
        for box in out.boxes:
            m = metrics(image, box.xyxy[0].tolist())
            m.update(
                id=int(box.id.item()) if box.id is not None else None,
                confidence=box.conf.item(),
                staff="判定不能",
                priority=suspect(m, None),
            )
            people.append(m)
        for i, p in enumerate(people):
            p["crowded"] = any(
                i != j and overlap(p["xyxy"], q["xyxy"]) > 0.05 for j, q in enumerate(people)
            )
        if stamp is not None:
            self.tracks.update(image, people, stamp)
        return dict(
            count=len(people),
            people=people,
            yolo_s=duration,
            inference_ms=out.speed["inference"],
            width=image.shape[1],
            height=image.shape[0],
            motion_authorized=False,
        )

    def attach(self, person, frame_id, result, patterns):
        # Reject a delayed result if ByteTrack has lost or changed the segment.
        current = self.tracks.last.get(person.get("id"))
        if not current or current["track"] != person.get("track"):
            return "判定不能"
        history = current["observations"]
        if history and frame_id <= history[-1]["frame"]:
            return "判定不能"
        history.append(
            dict(
                person,
                features=result.get("features") if result.get("schema_ok") else None,
                frame=frame_id,
            )
        )
        del history[:-2]
        return classify(patterns, history)


def draw(image, people):
    canvas = image.copy()
    for i, p in enumerate(people, 1):
        a, b, c, d = map(int, p["xyxy"])
        color = (20, 65, 240) if p["priority"] else (40, 220, 100)
        cv2.rectangle(canvas, (a, b), (c, d), color, 2)
        label = f"#{p.get('track') or i} {p['confidence']:.2f} A:{p['area']:.1%}"
        cv2.putText(
            canvas,
            label,
            (max(0, min(a, image.shape[1] - 230)), max(b, 22)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
        )
    return canvas


def describe(image, p, identifier, margin, side, patterns, prompt=vlm.PROMPT, structured=True):
    if p["crowded"]:
        p["error"] = "検出枠が重なるため個別照合を保留"
        return
    try:
        view = vlm.prepare(image, p["xyxy"], margin, side)
        result = vlm.infer(view, identifier, prompt, structured=structured)
        p["vlm"] = result
        if result["schema_ok"]:
            p["features"] = result["features"]
            p["matches"] = [compare(r, p["features"]) for r in patterns]
            p["priority"] = suspect(p, p["features"])
        elif prompt == vlm.PROMPT:
            p["error"] = "特徴JSON不成立"
    except Exception as exc:
        p["error"] = str(exc)


def write_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError("画像保存失敗")


def batch(
    files,
    weights,
    identifier="",
    margin=0.15,
    side=480,
    metadata=None,
    notify=print,
    folder=OUTPUT,
    prompt=vlm.PROMPT,
    structured=True,
):
    analyzer = Analyzer(weights)
    patterns = load()
    dest = folder / str(time.time_ns())
    dest.mkdir(parents=True, mode=0o700)
    with (dest / "results.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "index",
                "count",
                "width",
                "height",
                "yolo_s",
                "inference_ms",
                "confidence",
                "xyxy",
                "box_w",
                "box_h",
                "wr",
                "hr",
                "area",
                "edge",
                "top_touch",
                "bottom_touch",
                "priority",
                "staff",
                "vlm_s",
                "features",
                "error",
                "metadata",
            ]
        )
        for index, path in enumerate(files, 1):
            frame = cv2.imread(str(path))
            if frame is None:
                notify(f"{index} 読み込み失敗")
                writer.writerow([index] + [""] * 19 + ["読込失敗"])
                continue
            row = analyzer.detect(frame)
            row.update(
                source=Path(path).name,
                metadata=metadata,
                margin=margin,
                side=side,
                prompt="care" if prompt == vlm.PROMPT else "legacy",
                structured=structured,
            )
            people = row["people"]
            for p in people:
                if p["priority"]:
                    notify(f"{index} 横たわり疑い・優先確認（形状）")
            notify(f"{index} 検出 {len(people)}人  YOLO {row['inference_ms']:.1f} ms")
            for p in people or [{}]:
                if p:
                    notify(
                        f"信頼度 {p['confidence']:.3f}  幅 {p['wr']:.1%}  高さ {p['hr']:.1%}  面積 {p['area']:.1%}"
                    )
                    if identifier:
                        if len(people) > 1 and margin != 0:
                            p["error"] = (
                                "複数人のため余白・全体照合を保留。枠のみを選択してください"
                            )
                        else:
                            describe(
                                frame, p, identifier, margin, side, patterns, prompt, structured
                            )
                        if p["priority"]:
                            notify("横たわり疑い・優先確認")
                        notify(
                            "Gemma "
                            + (f"{p['vlm']['seconds']:.2f} 秒" if "vlm" in p else "未完了")
                            + "　"
                            + p.get("error", "")
                        )
                        notify(
                            json.dumps(
                                p.get("features") or p.get("vlm", {}).get("features"),
                                ensure_ascii=False,
                            )
                        )
                        notify(
                            "単一画像は判定不能　"
                            + json.dumps(p.get("matches", []), ensure_ascii=False)
                        )
                writer.writerow(
                    [index]
                    + [row[k] for k in ("count", "width", "height", "yolo_s", "inference_ms")]
                    + [
                        p.get(k)
                        for k in (
                            "confidence",
                            "xyxy",
                            "box_w",
                            "box_h",
                            "wr",
                            "hr",
                            "area",
                            "edge",
                            "top_touch",
                            "bottom_touch",
                            "priority",
                            "staff",
                        )
                    ]
                    + [
                        p.get("vlm", {}).get("seconds"),
                        json.dumps(p.get("features"), ensure_ascii=False),
                        p.get("error"),
                        json.dumps(metadata, ensure_ascii=False),
                    ]
                )
            (dest / f"{index}.json").write_text(json.dumps(row, ensure_ascii=False, indent=2))
            write_image(dest / f"{index}.jpg", draw(frame, people))
            f.flush()
    notify("保存先 " + str(dest))
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", required=True)
    parser.add_argument("--model", default="")
    parser.add_argument("--margin", choices=MARGINS, default="15%")
    parser.add_argument("--side", type=int, choices=(0, 320, 480, 640), default=480)
    parser.add_argument("--legacy-source", type=Path)
    parser.add_argument("--plain", action="store_true")
    parser.add_argument("images", nargs="+", type=Path)
    args = parser.parse_args()
    os.umask(0o077)
    batch(
        args.images,
        args.weights,
        args.model,
        MARGINS[args.margin],
        args.side,
        prompt=vlm.legacy_prompt(args.legacy_source) if args.legacy_source else vlm.PROMPT,
        structured=not args.plain and not args.legacy_source,
    )
