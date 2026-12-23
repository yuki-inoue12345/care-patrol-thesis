"""Replay Dec 23 raw YOLO rows against immutable Hokuyo bag and video. No ROS graph."""
import csv
import json
from pathlib import Path
import sqlite3

import cv2
from .bridge import points
from .policy import projection


def replay(session, detections):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    with detections.open() as f:
        rows = [r for r in csv.DictReader(f) if r['method']=='raw']
    for i, video in enumerate(sorted(session.rglob('video.avi'))):
        with (video.parent/'frames.csv').open() as f:
            times = {int(r['frame']):int(r['ros_ns']) for r in csv.DictReader(f)}
        db = sqlite3.connect(next(video.parent.rglob('*.db3')).resolve().as_uri()+'?immutable=1', uri=True)
        cap = cv2.VideoCapture(str(video))
        try:
            def stream(topic, cls):
                for (blob,) in db.execute('select data from messages where topic_id in '
                                          '(select id from topics where name=?)', (topic,)):
                    yield deserialize_message(blob, cls)
            tf = next(t.transform for m in stream('/tf_static', TFMessage) for t in m.transforms
                      if t.child_frame_id=='robot/hokuyo_link' and t.header.frame_id=='robot/base_footprint')
            scans = [(m.header.stamp.sec*10**9+m.header.stamp.nanosec,m)
                     for m in stream('/hokuyo_scan', LaserScan)]
            for dist in ('3.0','1.8','1.0'):
                group = [r for r in rows if int(r['video'])==i and float(r['d'])==float(dist)]
                row = group[len(group)//2]
                frame = int(row['frame'])
                cap.set(cv2.CAP_PROP_POS_FRAMES, frame)
                ok, image = cap.read()
                if not ok:
                    raise ValueError('frame decode failed')
                t = times[frame]
                ts, msg = min(scans, key=lambda s: abs(s[0]-t))
                boxes = [b for b in json.loads(row['boxes']) if b[4]>=.5 and b[5]==0]
                skew = (ts-t)*1e-9
                d = projection({'camera':{}}, image.shape, boxes[0][:4] if len(boxes)==1 else None,
                               (skew,points(msg,tf)), 0., max(0.,skew))
                print(i, dist, frame, len(boxes), round(skew*1000,1), round(d['m'],3) if d else '-')
        finally:
            db.close()
            cap.release()


if __name__ == '__main__':
    import sys
    replay(*map(Path, sys.argv[1:]))
