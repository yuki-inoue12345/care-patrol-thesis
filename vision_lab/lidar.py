"""Offline hypotheses only. Callers must provide calibrated, synchronized base-frame points."""

from math import isfinite
from statistics import median


def candidate(camera, boxes, points, delta_s, *, calibrated=False):
    # An isolated return is not evidence of a person. Use only for labelled tests.
    if not calibrated or not isfinite(delta_s) or abs(delta_s) > 0.05 or len(boxes) != 1:
        return None
    left, top, right, bottom = boxes[0]
    depths = []
    for x, y, z in points:
        if x <= camera.x or not all(map(isfinite, (x, y, z))):
            continue
        try:
            u, v = camera.pixel(x - camera.x, y, z)
        except ValueError:
            continue
        if left <= u <= right and top <= v <= bottom:
            depths.append(x)
    if len(depths) < 3 or max(depths) - min(depths) > 0.35:
        return None
    return dict(base_forward_m=median(depths), samples=len(depths), verified_person=False)


def scan_timing(path):
    from mcap.reader import make_reader
    import numpy as np
    import struct

    ticks = {"/scan3": [], "/hokuyo_scan": []}
    with open(path, "rb") as f:
        for schema, c, msg in make_reader(f).iter_messages(topics=list(ticks)):
            if schema.name != "sensor_msgs/msg/LaserScan" or msg.data[:2] != bytes([0, 1]):
                raise ValueError("ROS 2 CDR little-endian LaserScan only")
            sec, ns = struct.unpack_from("<iI", msg.data, 4)
            ticks[c.topic].append(sec + ns / 1e9)
    a, b = (np.sort(ticks[k]) for k in ticks)
    if not len(a) or len(b) < 2:
        raise ValueError("two scan streams required")
    j = np.searchsorted(b, a).clip(1, len(b) - 1)
    dt = 1000 * np.minimum(abs(b[j] - a), abs(b[j - 1] - a))
    return dict(
        scan3=len(a),
        hokuyo=len(b),
        abs_ms=np.percentile(dt, [50, 95, 100]).tolist(),
        over_50ms=int((dt > 50).sum()),
    )


if __name__ == "__main__":
    import sys

    print(scan_timing(sys.argv[1]))
