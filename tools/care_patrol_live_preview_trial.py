#!/usr/bin/env python3
"""Stationary, camera-only diagnostic: no ROS node, pause, or motor commands."""
import argparse
import json
from threading import Condition, Event, Thread
from time import monotonic

import cv2
import numpy as np


class Latest:
    def __init__(self):
        self.cv = Condition()
        self.value = None
        self.seq = 0

    def put(self, value):
        with self.cv:
            self.seq += 1
            self.value = (self.seq, monotonic(), value)
            self.cv.notify_all()

    def get(self):
        with self.cv:
            return self.value

    def newer(self, seq, stop):
        with self.cv:
            self.cv.wait_for(lambda: self.seq > seq or stop.is_set(), timeout=0.2)
            return self.value if self.seq > seq and not stop.is_set() else None


def fit(frame, width, height):
    h, w = frame.shape[:2]
    scale = min(width / w, height / h)
    ww, hh = max(1, round(w * scale)), max(1, round(h * scale))
    dst = np.zeros((height, width, 3), dtype=np.uint8)
    x, y = (width - ww) // 2, (height - hh) // 2
    dst[y:y+hh, x:x+ww] = cv2.resize(frame, (ww, hh))
    return dst


def label(frame, text, y=25, color=(255, 255, 255)):
    cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                color, 1, cv2.LINE_AA)


def main():
    from care_patrol.person_stop_guard import OpenCvFrameSource, YoloPersonDetector
    from care_patrol.person_preview import draw_preview
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--seconds', type=float, default=35.)
    args = parser.parse_args()
    if args.seconds < 5:
        parser.error('--seconds must be at least 5')
    detector = YoloPersonDetector(args.model, 0.5, 640)
    stop = Event()
    raw, analyzed = Latest(), Latest()
    errors = []
    metrics = {'capture': [], 'inference': [], 'display': [], 'inference_ms': []}

    def capture():
        source = None
        try:
            source = OpenCvFrameSource(input_mode='camera', video_path='',
                camera_device=args.camera, allow_direct_camera=True,
                refuse_if_camera_v7_running=True,
                camera_lock_path='/tmp/care_patrol_c920.lock',
                camera_width=640, camera_height=480, camera_fps=30.)
            while not stop.is_set():
                ok, frame = source.read()
                if not ok or frame is None:
                    raise RuntimeError('camera read failed')
                raw.put(frame.copy())
                metrics['capture'].append(monotonic())
        except Exception as exc:
            errors.append(f'capture: {exc}')
            stop.set()
        finally:
            if source is not None:
                source.close()

    def inference():
        last, consecutive = 0, 0
        try:
            while not stop.is_set():
                item = raw.newer(last, stop)
                if item is None:
                    continue
                last, captured, frame = item
                start = monotonic()
                result = detector.detect(frame.copy())
                consecutive = consecutive + 1 if result.detected else 0
                meta = {'count': result.count, 'consecutive': consecutive,
                        'required': 3, 'detected': result.detected,
                        'state': 'DIAGNOSTIC ONLY'}
                annotated = draw_preview(frame, meta, result.boxes)
                now = monotonic()
                analyzed.put((last, captured, annotated))
                metrics['inference'].append(now)
                metrics['inference_ms'].append((now - start) * 1000)
                stop.wait(max(0., 0.2 - (now - start)))
        except Exception as exc:
            errors.append(f'inference: {exc}')
            stop.set()

    name = 'Care patrol LIVE trial - Q to quit, D to switch view'
    cv2.namedWindow(name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(name, 1280, 800)
    threads = [Thread(target=capture, daemon=True), Thread(target=inference, daemon=True)]
    for thread in threads:
        thread.start()
    first = monotonic()
    last_displayed = 0
    mode = False
    try:
        while not stop.is_set() and monotonic() - first < args.seconds:
            item, result = raw.get(), analyzed.get()
            canvas = np.zeros((800, 1280, 3), dtype=np.uint8)
            label(canvas, 'CAMERA ONLY - NO ROBOT CONTROL | Q quit | D switch view', 25)
            if item:
                seq, captured, frame = item
                age = monotonic() - captured
                if seq != last_displayed:
                    metrics['display'].append(monotonic())
                    last_displayed = seq
                live = fit(frame, 960, 720)
                if not mode:
                    canvas[45:765, :960] = live
                    label(canvas, f'LIVE #{seq} | age {age*1000:.0f}ms', 792,
                          (100, 230, 100) if age < 0.5 else (0, 80, 255))
                else:
                    canvas[45:285, 960:] = fit(frame, 320, 240)
                    label(canvas[285:320, 960:], 'LIVE' if age < 0.5 else 'STALE')
            if result:
                _, _, (seq, captured, frame) = result
                age = monotonic() - captured
                if mode:
                    canvas[45:765, :960] = fit(frame, 960, 720)
                    label(canvas, f'YOLO SNAPSHOT #{seq} | age {age*1000:.0f}ms', 792)
                else:
                    canvas[45:285, 960:] = fit(frame, 320, 240)
                    label(canvas[285:320, 960:], 'YOLO SNAPSHOT')
                    label(canvas[320:355, 960:], f'Age: {age*1000:.0f}ms')
            else:
                label(canvas[45:90, 960:], 'YOLO warming up')
            cv2.imshow(name, canvas)
            key = cv2.waitKey(15) & 0xff
            if key in (ord('q'), 27):
                break
            if key == ord('d'):
                mode = not mode
            if cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=5.)
        cv2.destroyAllWindows()
        if any(t.is_alive() for t in threads):
            errors.append('worker did not finish within timeout')
        def rate(ts):
            return round((len(ts)-1)/(ts[-1]-ts[0]), 2) if len(ts)>1 and ts[-1]>ts[0] else 0.
        summary = {k+'_fps': rate(metrics[k]) for k in ('capture', 'inference', 'display')}
        summary.update({k+'_frames': len(metrics[k]) for k in ('capture','inference','display')})
        summary['inference_mean_ms'] = (round(sum(metrics['inference_ms'])/len(metrics['inference_ms']),2)
                                        if metrics['inference_ms'] else None)
        summary['errors'] = errors
        print('TRIAL_RESULT=' + json.dumps(summary), flush=True)
    return 1 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
