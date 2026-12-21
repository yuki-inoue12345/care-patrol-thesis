import json
import os
import csv
import numpy as np
import pytest

from vision_lab import assessment as a, local_vlm as v, evaluate as e, geometry as g, lidar, stream


def feature(**changes):
    d = dict.fromkeys(v.SCALARS, "unknown")
    d.update({k: [] for k in v.LISTS})
    d.update(
        upper_color="navy",
        upper_type="jacket",
        upper_features=["star patch"],
        visible_body_parts=["torso"],
        posture="standing",
    )
    return dict(d, **changes)


RULE = dict(upper_color="紺", upper_type="ジャケット", distinct="star patch")
IMG = np.full((100, 100, 3), 100, np.uint8)


def pair():
    return [dict(track=1, frame=i, clear=True, features=feature(), aspect=0.6) for i in (1, 2)]


def test_register(tmp_path):
    file = tmp_path / "store"
    with pytest.raises(ValueError):
        a.save([dict(name="only")], file)
    a.save([RULE] * 5, file)
    assert len(a.load(file)) == 5 and file.stat().st_mode & 0o777 == 0o600
    a.save([], file)
    assert a.load(file) == []
    assert a.suggest("紺色のポロシャツ、腰に消毒液")["upper_type"] == "polo shirt"
    assert not a.suggest("白色のシャツではない")


def test_partial():
    assert a.compare(RULE, feature(upper_color="unknown"))["coverage"] == pytest.approx(2 / 3)
    assert a.classify([RULE], pair()) == "職員"
    assert a.classify([RULE], pair()[:1]) == "判定不能"
    assert a.classify([RULE, RULE], pair()) == "判定不能"
    assert a.classify([dict(upper_color="navy")], pair()) == "判定不能"
    assert a.classify([dict(RULE, note="要確認")], pair()) == "判定不能"
    assert (
        a.classify([dict(upper_color="white", upper_type="shirt", upper_features="red")], pair())
        == "非職員"
    )


@pytest.mark.parametrize(
    "change",
    [
        dict(track=2),
        dict(clear=False),
        dict(frame=1),
        dict(features=None),
        dict(features=feature(posture="lying")),
        dict(features=feature(posture="unknown")),
        dict(features=feature(uncertain_features=["color"])),
        dict(features=feature(upper_color="black")),
    ],
)
def test_veto(change):
    rows = pair()
    rows[-1].update(change)
    assert a.classify([RULE], rows) == "判定不能"


def test_parse():
    assert v.decode("bad") == (None, False)
    assert v.decode("```json\n{}\n```") == ({}, False)
    assert v.valid(feature()) and not v.valid(feature(accessories="hat"))
    assert not v.valid(feature(extra=True))


@pytest.mark.parametrize("device", [{}, dict(deviceIdentifier="elsewhere")])
def test_remote(monkeypatch, device):
    mock = json.dumps([dict(device, identifier="model", vision=True, modelKey="gemma")])
    monkeypatch.setattr(v.subprocess, "check_output", lambda *args, **kwargs: mock)
    with pytest.raises(ValueError):
        v.infer(IMG, "model")


def test_resize():
    assert v.prepare(IMG, (20, 20, 60, 80), 0, 480).shape == (60, 40, 3)
    assert v.prepare(IMG, (20, 20, 60, 80), 0.15, 39).shape == (39, 26, 3)
    assert v.prepare(IMG, None, None, 0) is IMG
    p = a.metrics(IMG, [20, 0, 70, 100])
    assert p["area"] == 0.5 and p["edge"] and p["top_touch"] and p["bottom_touch"]


def person():
    return dict(a.metrics(IMG, [10, 20, 90, 30]), id=1, priority=True, crowded=False)


def test_urgent():
    t = a.Tracks()
    p = dict(person(), track=1, staff="職員")
    q = dict(p, track=2, staff="判定不能", aspect=0.5, area=0.5)
    one = t.report([p, q], 0)
    assert one["urgent"] and one["count"] == 2 and one["representative"] == 1
    assert t.report([p, q], 1)["notices"] == [1]
    assert not one["motion_authorized"]
    assert a.suspect(q, feature(posture="lying"))


def test_continuity():
    t = a.Tracks()
    p = person()
    t.update(IMG, [p], 0)
    first = p.copy()
    t.update(IMG, [p, dict(p, id=2)], 0.1)
    assert not p["track"]
    t.update(IMG, [p], 0.2)
    assert first["track"] != p["track"]
    analyzer = e.Analyzer.__new__(e.Analyzer)
    analyzer.tracks = t
    assert analyzer.attach(first, 1, {}, []) == "判定不能"
    assert not t.last[1]["observations"]


def test_stream(monkeypatch):
    detector = e.Analyzer.__new__(e.Analyzer)
    detector.tracks = a.Tracks()

    def detect(img, stamp):
        p = person()
        detector.tracks.update(img, [p], stamp)
        return dict(people=[p])

    detector.detect = detect
    events = []
    monkeypatch.setattr(
        stream, "describe", lambda p, x, *args: x.update(features=feature(posture="lying"))
    )
    worker = stream.FrameAnalysis(detector, "local", [], lambda *args: events.append(args))
    assert worker.process(IMG, 1)["review"]["urgent"]
    worker.close()
    assert events[0][0] == "横たわり疑い" and events[-1][2]["staff"] == "判定不能"


def test_geometry(tmp_path):
    c = g.Camera()
    assert c.standing(175, 1.8, 0.5)["feet_cut"]
    assert c.floor(479, False) is None
    assert c.floor(c.pixel(4, 0, 0)[1], True) == pytest.approx(4)
    assert g.ideal(140, 1.8)["trigger_m"] == pytest.approx(1.44)
    with pytest.raises(ValueError):
        g.request_distance(1, 0.1, float("nan"), 0, 0)
    path = tmp_path / "out"
    g.export(path)
    assert len(path.read_text().splitlines()) == 541


def test_lidar():
    c = g.Camera()
    boxes = [[100, 50, 500, 450]]
    pts = [(2, 0, 0.72)] * 3
    assert lidar.candidate(c, boxes, pts, 0) is None
    for b, p, d in [(boxes * 2, pts, 0), (boxes, pts, 0.06), (boxes, pts + [(3, 0, 0.72)], 0)]:
        assert lidar.candidate(c, b, p, d, calibrated=True) is None
    assert lidar.candidate(c, boxes, pts, 0, calibrated=True)["base_forward_m"] == 2


def test_export(monkeypatch, tmp_path):
    path = tmp_path / "input.jpg"
    e.write_image(path, IMG)

    class Fake:
        def detect(self, image):
            return dict(count=0, width=100, height=100, people=[], yolo_s=0, inference_ms=0)

    monkeypatch.setattr(e, "Analyzer", lambda _: Fake())
    monkeypatch.setattr(e, "load", lambda: [])
    dest = e.batch([path], None, folder=tmp_path)
    header, row = list(csv.reader((dest / "results.csv").open()))
    assert len(row) == len(header) and (dest / "1.jpg").exists()
    assert json.loads((dest / "1.json").read_text())["count"] == 0


@pytest.mark.skipif(not os.getenv("DISPLAY"), reason="requires Tk display")
def test_gui(tmp_path, monkeypatch):
    from vision_lab import gui

    load, save = a.load, a.save
    monkeypatch.setattr(a, "load", lambda: load(tmp_path / "db"))
    monkeypatch.setattr(a, "save", lambda rows: save(rows, tmp_path / "db"))
    monkeypatch.setattr(gui.messagebox, "askyesno", lambda *args, **kw: True)
    root = gui.tk.Tk()
    root.withdraw()
    app = gui.Lab(root)
    app.show(IMG)
    app.fields["note"].set("紺色のジャケット")
    app.suggest()
    app.store()
    app.names.selection_set(0)
    app.select(None)
    assert app.fields["upper_type"].get() == "jacket"
    app.fields["name"].set("test")
    app.store()
    assert app.patterns[0]["name"] == "test"
    app.names.selection_set(0)
    app.select(None)
    app.remove()
    assert app.patterns == []
    app.close()


def test_best_and_new_segment():
    t = a.Tracks()
    p = person()
    t.update(IMG, [p], 1)
    first = p["track"]
    p["edge"] = True
    t.update(IMG, [p], 1.2)
    assert set(t.last[1]["best"]) == {"detail", "overview"}
    t.update(IMG, [p], 3)
    assert p["track"] != first and "overview" not in t.last[1]["best"]


def test_stale_result_rejected():
    detector = e.Analyzer.__new__(e.Analyzer)
    detector.tracks = a.Tracks()
    p = person()
    detector.tracks.update(IMG, [p], 1)
    p.update(clear=True, aspect=0.6)
    ok = dict(schema_ok=True, features=feature())
    assert detector.attach(p, 2, ok, [RULE]) == "判定不能"
    assert detector.attach(p, 1, ok, [RULE]) == "判定不能"
    assert detector.attach(p, 3, dict(ok, schema_ok=False), [RULE]) == "判定不能"
