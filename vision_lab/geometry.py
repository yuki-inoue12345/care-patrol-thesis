"""Sensitivity analysis only. Depth is measured from the camera plane, in metres."""

import csv
from dataclasses import dataclass
from math import cos, sin, radians, tan, atan, sqrt, isfinite
from pathlib import Path

DISTANCES = (0.9, 1.0, 1.2, 1.5, 1.8, 2.0, 2.5, 3.0, 4.0, 5.0)
HEIGHTS = range(140, 181, 5)


@dataclass(frozen=True)
class Camera:
    width: int = 640
    height: int = 480
    fx: float = 525.0
    fy: float = 525.0
    cx: float = 319.5
    cy: float = 239.5
    up: float = 7.5
    z: float = 0.6967
    left: float = 0.094
    x: float = 0.20

    def pixel(self, distance, left, height):
        a = radians(self.up)
        y = height - self.z
        depth = distance * cos(a) + y * sin(a)
        if depth <= 0:
            raise ValueError("behind camera")
        return (
            self.cx + self.fx * (self.left - left) / depth,
            self.cy + self.fy * (distance * sin(a) - y * cos(a)) / depth,
        )

    def floor(self, bottom, feet_visible):
        if not feet_visible or bottom >= self.height * 0.98 or bottom <= 0:
            return None
        angle = atan((bottom - self.cy) / self.fy) - radians(self.up)
        return self.z / tan(angle) if angle > 0 else None

    def standing(self, cm, distance, width):
        # Upright rectangle, centred on the robot axis. Clip in 3D before projection.
        angles = [radians(self.up) - atan((v - self.cy) / self.fy) for v in (self.height, 0)]
        lo, hi = [self.z + distance * tan(a) for a in angles]
        top, bottom = max(lo, min(hi, cm / 100)), max(0.0, lo)
        _, y0 = self.pixel(distance, 0, top)
        _, y1 = self.pixel(distance, 0, bottom)
        x0, x1 = [self.pixel(distance, x, bottom)[0] for x in (width / 2, -width / 2)]
        w = max(0, min(self.width, x1) - max(0, x0)) / self.width
        h = max(0, y1 - y0) / self.height
        return dict(w=w, h=h, area=w * h, feet_cut=lo > 0, head_cut=hi < cm / 100)


def ideal(cm, distance, proportional=True):
    scale = cm / 175
    width = scale if proportional else 1.0
    return dict(
        rel_w=width * 1.8 / distance,
        rel_h=scale * 1.8 / distance,
        rel_area=width * scale * (1.8 / distance) ** 2,
        inferred_m=distance / sqrt(width * scale),
        trigger_m=1.8 * sqrt(width * scale),
    )


def request_distance(target, speed, latency, braking, error):
    # Braking is measured after latency. No defaults, no permission to drive.
    if any(not isfinite(v) or v < 0 for v in (target, speed, latency, braking, error)):
        raise ValueError("missing measurement")
    return target + speed * latency + braking + error


def export(path):
    modes = dict(
        ar_reference=Camera(),
        review_pinhole=Camera(fx=658.6575, fy=657.3184, cx=322.9545, cy=239.1993, up=11.7),
        simulated_wide=Camera(1280, 720, 787.5, 787.5, 639.5, 359.5),
    )
    with Path(path).open("w", newline="") as f:
        writer = None
        for name, cam in modes.items():
            for cm in HEIGHTS:
                for d in DISTANCES:
                    for proportional in (False, True):
                        width = 0.5 * (cm / 175 if proportional else 1)
                        box = cam.standing(cm, d, width)
                        area_ref = cam.standing(175, 1.8, 0.5)["area"]
                        row = dict(
                            mode=name,
                            cm=cm,
                            depth_m=d,
                            proportional=proportional,
                            width_m=width,
                            **box,
                            **ideal(cm, d, proportional),
                            area_inferred_m=1.8 * sqrt(area_ref / box["area"])
                        )
                        if writer is None:
                            writer = csv.DictWriter(f, row)
                            writer.writeheader()
                        writer.writerow(row)


if __name__ == "__main__":
    import sys

    export(sys.argv[1])
