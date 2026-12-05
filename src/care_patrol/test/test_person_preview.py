"""Unit tests for image-size observation and non-controlling diagnostics."""

import json
from types import SimpleNamespace

from care_patrol.person_preview import (
    make_box,
    PreviewWriter,
)
import cv2
import numpy as np
import pytest


def obs(*boxes, count=None):
    return SimpleNamespace(detected=True, boxes=boxes,
                           count=len(boxes) if count is None else count)


def box(height):
    return make_box((100, 50, 200, 50 + height), 0.9, 640, 480)


def test_ratio_and_area():
    result = box(192)
    assert result.height_ratio == pytest.approx(0.4)
    assert result.area_ratio == pytest.approx(0.0625)


@pytest.mark.parametrize('height', [20, 100, 192, 250])
def test_geometry_records_all_sizes(height):
    assert box(height).height_ratio == pytest.approx(height / 480)


def test_edge_and_invalid_geometry():
    edge = make_box((0, 100, 20, 150), 0.9, 640, 480)
    assert edge.clipped
    assert make_box((0, 0, 0, 3), 0.9, 640, 480) is None
    assert make_box((0, 0, float('nan'), 3), 0.9, 640, 480) is None


def test_one_shot_event_keeps_raw_and_annotated(tmp_path):
    root = tmp_path / 'preview'
    writer = PreviewWriter(root)
    frame = np.zeros((480, 640, 3), np.uint8)
    observation = obs(box(192))
    meta = {
        'count': 1, 'consecutive': 3, 'required': 3, 'detected': True,
        'state': 'request_sent', 'sequence': 1, 'triggered': True,
    }
    writer.submit(frame, observation, meta, event=True)
    writer.submit(frame + 150, observation, dict(meta, sequence=2))
    writer.close()
    assert not writer.thread.is_alive()
    event = json.loads((root / 'stop_event.json').read_text())
    assert event['sequence'] == 1 and event['boxes'][0]['height_ratio'] == 0.4
    assert event['frame_height'] == 480
    assert np.max(cv2.imread(str(root / 'stop_raw.jpg'))) == 0
    assert np.max(cv2.imread(str(root / 'stop_annotated.jpg'))) > 0
    assert (root / 'latest.jpg').read_bytes() == (root / 'stop_annotated.jpg').read_bytes()
    assert not list(root.glob('*.part'))
