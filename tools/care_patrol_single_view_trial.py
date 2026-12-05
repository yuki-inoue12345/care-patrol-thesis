#!/usr/bin/env python3
"""Stationary single-view performance trial. No ROS node or motion commands."""
import argparse
import json
import os
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Condition, Event, Thread
from time import monotonic, process_time

import cv2
import numpy as np


class Latest:
    def __init__(self):
        self.cv = Condition()
        self.item = None
        self.seq = 0

    def put(self, value):
        with self.cv:
            self.seq += 1
            self.item = (self.seq, monotonic(), value)
            self.cv.notify_all()

    def get(self):
        with self.cv:
            return self.item

    def newer(self, seq, stop):
        with self.cv:
            self.cv.wait_for(lambda: self.seq > seq or stop.is_set(), timeout=.1)
            return self.item if self.seq > seq and not stop.is_set() else None


def rate(times):
    return round((len(times)-1)/(times[-1]-times[0]), 2) if len(times)>1 and times[-1]>times[0] else 0.


def stats(values):
    return ({'mean': round(float(np.mean(values)), 2),
             'p95': round(float(np.percentile(values, 95)), 2),
             'max': round(float(max(values)), 2)} if values else None)


def overlay(frame, captured, result, now, max_age, cap_fps, inf_fps, view_fps):
    """Render at native resolution. Old boxes are never represented as live."""
    image = frame.copy()
    h, w = image.shape[:2]
    usable = result is not None and 0 <= captured-result[1] <= max_age and 0 <= now-result[1] <= max_age
    status = 'YOLO WARMING UP' if result is None else 'YOLO STALE - BOXES HIDDEN'
    if usable:
        seq, stamp, observation, consecutive = result
        for box in observation.boxes:
            color = (30, 220, 80)
            cv2.rectangle(image, (box.x1, box.y1), (box.x2, box.y2), color, 2)
            msg = f'Person {box.confidence:.2f} H:{box.height_ratio:.0%} A:{box.area_ratio:.0%}'
            if box.clipped:
                msg += ' EDGE'
            cv2.putText(image, msg, (max(0, min(box.x1, w-235)), max(53, box.y1-5)),
                        cv2.FONT_HERSHEY_SIMPLEX, .43, color, 1, cv2.LINE_AA)
        status = f'Person:{observation.count} Gate:{consecutive}/3 | Box age:{(now-stamp)*1000:.0f}ms'
    elif result is not None:
        status += f' ({(now-result[1])*1000:.0f}ms)'
    if now-captured > .5:
        status = 'CAMERA STALE - NOT LIVE'
    cv2.rectangle(image, (0, 0), (w, 35), (20, 20, 20), -1)
    cv2.putText(image, 'CARE PATROL | DIAGNOSTIC ONLY | Q quit', (6, 13),
                cv2.FONT_HERSHEY_SIMPLEX, .44, (255,255,255), 1, cv2.LINE_AA)
    cv2.putText(image, f'CAM {cap_fps:.1f} | YOLO {inf_fps:.1f} | VIEW {view_fps:.1f} FPS', (6, 29),
                cv2.FONT_HERSHEY_SIMPLEX, .44, (255,255,255), 1, cv2.LINE_AA)
    cv2.rectangle(image, (0, h-25), (w, h), (20,20,20), -1)
    cv2.putText(image, status, (6, h-8), cv2.FONT_HERSHEY_SIMPLEX, .44,
                (100,230,100) if usable else (0,180,255), 1, cv2.LINE_AA)
    return image, usable


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera', required=True)
    p.add_argument('--model', required=True)
    p.add_argument('--seconds', type=float, default=35.)
    p.add_argument('--torch-threads', type=int, default=2, help='0 preserves PyTorch default')
    p.add_argument('--display-hz', type=float, default=10.)
    p.add_argument('--box-max-age', type=float, default=.5)
    p.add_argument('--record', type=Path, help='optional annotated MJPG AVI; off for benchmark')
    args = p.parse_args()
    if not 1 <= args.display_hz <= 30:
        p.error('display-hz must be between 1 and 30')
    if not 5 <= args.seconds <= 600 or args.torch_threads < 0 or not .1 <= args.box_max_age <= 1:
        p.error('invalid duration, threads, or box age')
    if args.record and (args.record.suffix.lower() != '.avi' or args.record.exists()):
        p.error('--record must be a new .avi path')
    os.umask(0o077)
    cv2.setNumThreads(1)
    import torch
    before = torch.get_num_threads()
    if args.torch_threads:
        torch.set_num_threads(args.torch_threads)
        torch.set_num_interop_threads(1)
    from care_patrol.person_stop_guard import OpenCvFrameSource, YoloPersonDetector
    print('TRIAL_CONFIG='+json.dumps({'torch_threads_before': before,
          'torch_threads': torch.get_num_threads(), 'torch_interop': torch.get_num_interop_threads(),
          'opencv_threads': cv2.getNumThreads(), 'logical_cpus': os.cpu_count(),
          'recording': bool(args.record), 'confidence': .5, 'imgsz': 640,
          'display_target_hz': args.display_hz, 'inference_target_hz': 5, 'box_max_age_sec': args.box_max_age}), flush=True)
    detector = YoloPersonDetector(args.model, .5, 640)
    stop = Event()
    raw, analyzed = Latest(), Latest()
    errors = []
    metrics = {k: [] for k in ('capture','inference','display','infer_ms','infer_age_ms','display_age_ms','render_ms')}
    record_queue = Queue(maxsize=8)
    record_done = Event()
    recording = {'written': 0, 'dropped': 0}

    def capture():
        source = None
        try:
            source = OpenCvFrameSource(input_mode='camera', video_path='',
                camera_device=args.camera, allow_direct_camera=True,
                refuse_if_camera_v7_running=True, camera_lock_path='/tmp/care_patrol_c920.lock',
                camera_width=640, camera_height=480, camera_fps=30.)
            while not stop.is_set():
                ok, frame = source.read()
                if not ok or frame is None:
                    raise RuntimeError('camera read failed')
                raw.put(frame)  # OpenCV read returns a new ndarray; consumers do not mutate it.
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
                last, stamp, frame = item
                start = monotonic()
                result = detector.detect(frame.copy())
                end = monotonic()
                consecutive = min(3, consecutive+1) if result.detected else 0
                analyzed.put((last, stamp, result, consecutive))
                metrics['inference'].append(end)
                metrics['infer_ms'].append((end-start)*1000)
                metrics['infer_age_ms'].append((end-stamp)*1000)
                stop.wait(max(0., .2-(end-start)))
        except Exception as exc:
            errors.append(f'inference: {exc}')
            stop.set()

    def recorder():
        writer = None
        try:
            args.record.parent.mkdir(parents=True, exist_ok=True)
            with args.record.with_suffix('.frames.jsonl').open('x') as log:
                while not record_done.is_set() or not record_queue.empty():
                    try:
                        seq, stamp, image = record_queue.get(timeout=.1)
                    except Empty:
                        continue
                    if writer is None:
                        h,w = image.shape[:2]
                        writer = cv2.VideoWriter(str(args.record), cv2.VideoWriter_fourcc(*'MJPG'), 30., (w,h))
                        if not writer.isOpened():
                            raise RuntimeError('VideoWriter open failed')
                    writer.write(image)
                    recording['written'] += 1
                    log.write(json.dumps({'frame': recording['written'], 'capture_seq': seq,
                                          'capture_monotonic_sec': stamp})+'\n')
        except Exception as exc:
            errors.append(f'record: {exc}')
        finally:
            if writer is not None:
                writer.release()

    name = 'Care patrol single LIVE view - Q quit'
    cv2.namedWindow(name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(name, 1280, 960)
    threads = [Thread(target=capture, daemon=True), Thread(target=inference, daemon=True)]
    rec = Thread(target=recorder, daemon=True) if args.record else None
    first, cpu_start = monotonic(), process_time()
    last_displayed = 0
    valid_boxes_frames = 0
    next_rate = first
    next_display = first
    rates = [0.,0.,0.]
    try:
        if rec:
            rec.start()
        for t in threads:
            t.start()
        while not stop.is_set() and monotonic()-first < args.seconds:
            item, analyzed_item = raw.get(), analyzed.get()
            now = monotonic()
            if now >= next_rate:
                rates = [rate(metrics[k][-60:]) for k in ('capture','inference','display')]
                next_rate = now+1
            if item and now >= next_display:
                seq, stamp, frame = item
                if seq != last_displayed or now-stamp > .5:
                    start = monotonic()
                    image, valid = overlay(frame, stamp, analyzed_item[2] if analyzed_item else None,
                                           start, args.box_max_age, *rates)
                    cv2.imshow(name, image)
                    next_display = now + 1.0 / args.display_hz
                    if seq != last_displayed:
                        metrics['display'].append(monotonic())
                        metrics['display_age_ms'].append((monotonic()-stamp)*1000)
                        metrics['render_ms'].append((monotonic()-start)*1000)
                        last_displayed = seq
                        valid_boxes_frames += int(valid)
                        if rec:
                            try:
                                record_queue.put_nowait((seq,stamp,image))
                            except Full:
                                recording['dropped'] += 1
            if cv2.waitKey(10)&0xff in (ord('q'), 27):
                break
            if cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE)<1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        record_done.set()
        for t in threads:
            t.join(timeout=5.)
        if rec:
            rec.join(timeout=5.)
        cv2.destroyAllWindows()
        if any(t.is_alive() for t in threads+([rec] if rec else [])):
            errors.append('worker did not finish; results may be incomplete')
        summary = {k+'_fps':rate(metrics[k]) for k in ('capture','inference','display')}
        summary.update({k+'_frames':len(metrics[k]) for k in ('capture','inference','display')})
        for k in ('infer_ms','infer_age_ms','display_age_ms','render_ms'):
            summary[k] = stats(metrics[k])
        summary.update({'fresh_result_display_ratio':round(valid_boxes_frames/max(1,len(metrics['display'])),3),
                        'cpu_core_equivalents':round((process_time()-cpu_start)/max(.01,monotonic()-first),2),
                        'recording':recording if rec else None, 'record_path':str(args.record) if rec else None,
                        'errors':errors})
        print('TRIAL_RESULT='+json.dumps(summary),flush=True)
    return int(bool(errors))


if __name__ == '__main__':
    raise SystemExit(main())
