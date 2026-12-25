"""No ROS initialization, motors, actions, or live processes."""
import ast
from collections import deque
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'desktop'))
import external_patrol as ui


@pytest.mark.parametrize('loop', [False, True])
def test_external_selection(tmp_path, loop):
    mp, image, route = [tmp_path/s for s in ('alternate.yaml','floor.pgm','short.yaml')]
    mp.write_text('image: floor.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    image.write_bytes(b'P5\n1 1\n255\n\xff')
    route.write_text(yaml.safe_dump(dict(waypoints=[dict(number=1, x=0., y=0., angle_radians=0.)])))
    choice = ui.selection(mp, route, loop)
    assert choice['plan']['count'] == 1 and choice['plan']['loop'] is loop
    image.write_bytes(b'changed')
    assert choice != ui.selection(mp, route, loop)
    (tmp_path/'release.json').write_text('{}')
    with pytest.raises(ValueError, match='現場承認'):
        ui.release_files(choice, tmp_path)
    with pytest.raises(ValueError, match='未承認'):
        ui.worker_cmd('run', tmp_path)
    assert 'Downloads' not in str(ui.worker_cmd('audit', tmp_path))


def test_control_interlocks():
    held = dict(phase='held', ready=True, pending=False, sent=42., manual=False, present=False)
    assert ui.controls(held,42.) == {'c'}
    assert ui.controls(dict(held,manual=True),42.) == {'r'}
    assert ui.controls(dict(held,phase='running'),42.) == {'p'}
    for field in (dict(phase='fault'), dict(present=True), dict(present=None), dict(pending=True),
                  dict(ready=False), dict(sent=41.), dict(sent=43.)):
        assert not ui.controls({**held, **field},42.)


def test_manual_evidence_is_not_person():
    # Isolate the camera callbacks from ROS and the hardware-backed detector.
    tree = ast.parse((Path(__file__).parent/'camera_terminal.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name=='Camera')
    env = dict(fresh=lambda t, age, now=1.: 0 <= now-t <= age, FRAME_AGE=.5,
               decode=lambda msg: msg, monotonic=lambda: 1., SAMPLES=3)
    methods = [f for f in cls.body if getattr(f,'name','') in ('_status','_publish_observation')]
    exec(compile(ast.Module(methods, type_ignores=[]),'camera_terminal.py','exec'),env)
    records = []
    camera = NS(status={'manual_hold':True}, candidates=deque(), clear_frames=deque(),
                camera='abc', record=None, supervised=True, pending=None, generation='g',
                journal=NS(start=lambda rec, *_: records.append(rec) or True),
                _send=lambda *a,**kw: None)
    obs = NS(detected=False, count=0, boxes=[])
    env['_publish_observation'](camera, (9,None,((9,1.,None),obs,None,None)),1.)
    assert not camera.candidates
    env['_status'](camera,dict(sent=1., generation='g', trial_mode='supervised', event='manual_abc_9',
                               phase='held', index=1))
    assert records[0]['detected'] is False and records[0]['source'] == 'manual'


@pytest.mark.skipif(not ui.os.getenv('DISPLAY'), reason='Tk display required')
def test_window_without_ros(tmp_path, monkeypatch):
    root = ui.tk.Tk()
    root.withdraw()
    try:
        app = ui.ExternalApp(root)
        assert app.buttons['run'].instate(['disabled'])
        assert app.buttons['resume'].instate(['disabled'])
        assert app.buttons['audit'].instate(['!disabled'])
        sent = []
        app.job = NS(kind='run',send=lambda command: sent.append(command) or True)
        app.run = ui.RunState()
        app.candidate = dict(plan=dict(count=4))
        app.status = dict(sent=time.monotonic(), index=2, phase='held', present=False, manual=True,
                          pending=False, ready=False)
        app.tick()
        assert '2/4' in app.motion.get() and '人物なし' in app.motion.get()
        app.buttons['resume'].invoke()
        assert sent == ['r']
        app.resume()
        assert sent == ['r']
    finally:
        root.destroy()


def test_gate_closed_saves_audit_and_never_supervises(tmp_path, monkeypatch):
    import json
    report = dict(release_gate=False, checks=dict(fresh_stationary_diagnostics=True,
                  lifecycle_active=True, map_parameter_matches=True))
    monkeypatch.setattr(ui, 'live_audit', lambda *a, **kw: report)
    monkeypatch.setattr(ui, 'supervise', lambda *a, **kw: pytest.fail('unexpected process start'))
    for case, choice, expected_stop in (
        ('default', dict(map='a', plan=dict(waypoints='b', loop=False)), 1.0),
        ('explicit', dict(map='a', plan=dict(waypoints='b', loop=False), stop_target_m=1.25), 1.25),
    ):
        out = tmp_path/case
        out.mkdir()
        (out/'selection.json').write_text(json.dumps(choice))
        seen = []

        def fake_selection(mp, route, loop, stop_target_m=1.0):
            seen.append((mp, route, loop, stop_target_m))
            return choice

        monkeypatch.setattr(ui, 'selection', fake_selection)
        with pytest.raises(ValueError, match='承認ゲート'):
            ui.worker('run', out)
        assert seen == [(Path('a'), 'b', False, expected_stop)]
        assert json.loads((out/'audit.json').read_text()) == report


def test_manual_only_when_clear_and_fresh():
    status = dict(phase='held', manual=True, pending=False, sent=1., present=False, ready=False)
    assert ui.controls(status,1.) == {'r'}
    assert not ui.controls(dict(status, present=True),1.)
    assert not ui.controls(status,1.6)
