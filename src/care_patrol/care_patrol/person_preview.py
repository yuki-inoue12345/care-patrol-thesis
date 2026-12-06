"""Optional diagnostic preview. Never opens a second camera or controls motion."""

from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import sys
from threading import Condition, Thread
from time import sleep, time

import cv2


@dataclass(frozen=True)
class PersonBox:
    x1: int
    y1: int
    x2: int
    y2: int
    confidence: float
    height_ratio: float
    area_ratio: float
    clipped: bool


def make_box(coords, confidence, width, height):
    if len(coords) != 4 or not all(math.isfinite(float(v)) for v in coords):
        return None
    if width <= 0 or height <= 0:
        return None
    x1, y1, x2, y2 = map(float, coords)
    clipped = x1 <= 1 or y1 <= 1 or x2 >= width - 1 or y2 >= height - 1
    x1 = max(0, min(width, x1))
    y1 = max(0, min(height, y1))
    x2 = max(0, min(width, x2))
    y2 = max(0, min(height, y2))
    if x2 <= x1 or y2 <= y1:
        return None
    return PersonBox(int(x1), int(y1), int(x2), int(y2), float(confidence),
                     (y2 - y1) / height,
                     (x2 - x1) * (y2 - y1) / (width * height), clipped)


def draw_preview(frame, meta, boxes):
    image = frame.copy()
    for box in boxes:
        color = (30, 220, 80)
        cv2.rectangle(image, (box.x1, box.y1), (box.x2, box.y2), color, 2)
        text = (f'{box.confidence:.2f} H:{box.height_ratio:.0%} '
                f'A:{box.area_ratio:.0%}' + (' EDGE' if box.clipped else ''))
        cv2.putText(image, text, (max(0, box.x1), max(38, box.y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv2.LINE_AA)
    if meta is None:
        return image
    lines = [
        f"people={meta['count']}  "
        f"gate={meta['consecutive']}/{meta['required']}",
        f"detected={meta['detected']}  {meta['state']}",
    ]
    cv2.rectangle(image, (0, 0), (image.shape[1], 37), (20, 20, 20), -1)
    for i, text in enumerate(lines):
        cv2.putText(image, text, (5, 14 + i * 16), cv2.FONT_HERSHEY_SIMPLEX,
                    0.44, (255, 255, 255), 1, cv2.LINE_AA)
    return image


def atomic_bytes(path, data):
    tmp = path.with_name(path.name + '.part')
    tmp.write_bytes(data)
    os.replace(tmp, path)


def write_jpeg(path, frame):
    ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise RuntimeError('JPEG encoding failed')
    atomic_bytes(path, encoded.tobytes())


class PreviewWriter:
    """Bounded latest-frame mailbox plus a reserved, one-shot event slot."""

    def __init__(self, directory):
        self.path = Path(directory).expanduser()
        self.path.mkdir(mode=0o700, parents=True, exist_ok=False)
        self.cv = Condition()
        self.latest = None
        self.event = None
        self.closed = False
        self.latched = False
        self.thread = Thread(target=self._run, daemon=True, name='person-preview')
        self.thread.start()

    def submit(self, frame, observation, meta, event=False):
        # Frame ownership is transferred only after inference/stop dispatch.
        item = (frame.copy(), observation.boxes, dict(meta))
        with self.cv:
            if self.closed or self.latched:
                return
            if event:
                self.latched = True
                self.latest = None
                self.event = item
            else:
                self.latest = item
            self.cv.notify()

    def _run(self):
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.closed or self.event is not None
                                 or self.latest is not None)
                event = self.event is not None
                item = self.event if event else self.latest
                if event:
                    self.event = None
                else:
                    self.latest = None
                if item is None:
                    return
            try:
                frame, boxes, meta = item
                meta['boxes'] = [asdict(box) for box in boxes]
                meta['frame_width'] = frame.shape[1]
                meta['frame_height'] = frame.shape[0]
                preview = draw_preview(frame, meta, boxes)
                if event:
                    write_jpeg(self.path / 'stop_raw.jpg', frame)
                    write_jpeg(self.path / 'stop_annotated.jpg', preview)
                    atomic_bytes(self.path / 'stop_event.json',
                                 json.dumps(meta, indent=2).encode())
                write_jpeg(self.path / 'latest.jpg', preview)
                # Metadata only, no continuous raw image retention.
                with (self.path / 'samples.jsonl').open('a') as stream:
                    stream.write(json.dumps(meta) + '\n')
            except Exception as exc:
                print(f'PREVIEW WRITE ERROR: {exc}', file=sys.stderr, flush=True)

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify()
        self.thread.join(timeout=1.0)
        if self.thread.is_alive():
            print('PREVIEW writer did not finish; event files may be incomplete',
                  file=sys.stderr, flush=True)


def main():
    """Read diagnostic images only. No ROS, camera, or service access."""
    path = Path(sys.argv[1])
    log = Path(sys.argv[2]) if len(sys.argv) > 2 else path.parent / 'guard.log'
    name = 'Care patrol preview (diagnostic only)'
    cv2.namedWindow(name, cv2.WINDOW_NORMAL)
    try:
        while True:
            image_path = path / 'latest.jpg'
            if image_path.exists():
                image = cv2.imread(str(image_path))
                if image is not None:
                    status = 'waiting for state log'
                    if log.exists():
                        with log.open('rb') as stream:
                            stream.seek(max(0, log.stat().st_size - 16384))
                            for line in stream.read().decode(errors='replace').splitlines():
                                if 'state=' in line and 'interaction_state=' not in line:
                                    status = line.split('state=', 1)[1].split(':', 1)[0]
                                elif 'monitoring ready:' in line:
                                    status = 'monitoring'
                    age = max(0., time() - image_path.stat().st_mtime)
                    latched = (path / 'stop_event.json').exists()
                    label = 'LATCH FRAME (NOT LIVE)' if latched else (
                        'STALE (NOT LIVE)' if age > 2.0 else 'PREVIEW')
                    cv2.rectangle(image, (0, image.shape[0] - 26),
                                  (image.shape[1], image.shape[0]), (20, 20, 20), -1)
                    cv2.putText(image, f'{label} | {status}', (5, image.shape[0] - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
                    cv2.imshow(name, image)
            if cv2.waitKey(40) & 0xff in (ord('q'), 27):
                break
            sleep(0.04)
    finally:
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
