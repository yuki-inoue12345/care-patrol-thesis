"""Isolated integration regressions for v19.4.2. No ROS graph or real inference."""
import ast
import json
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest
from scipy.io import wavfile

from corridor import bridge, interaction, policy, runtime
from vision_lab import assessment, dark_devices

ROOT = Path(__file__).resolve().parents[1]
CFG = dict(camera={}, target_m=1., latency_s=.2, brake_m=.15, error_m=.1,
           speed_m_s=.9, gemma='mock', stop_distance_ref='bumper')
UP = NS(x1=250, y1=45, x2=421, y2=405, confidence=.95)
DOWN = NS(x1=5, y1=250, x2=205, y2=325, confidence=.91)
FRAME = np.random.default_rng(7).integers(50, 200, (480,640,3), dtype=np.uint8)
FRAME[235:340, :225] = (0,0,200)


@pytest.fixture
def run(tmp_path, monkeypatch):
    monkeypatch.setattr(assessment, 'STORE', tmp_path/'uniforms.json')
    sessions = []
    def create(**opts):
        sent = []
        def transport(p, attachments=None):
            sent.append((p, attachments))
            return dict(accepted=True, receipt_id='receipt')
        cfg = bridge.apply_gui_stop_distance(dict(CFG, **opts),
                                              dict(stop_target_m=1., stop_distance_ref='bumper'))
        rt = runtime.Runtime(tmp_path/str(len(sessions)), cfg, notifier=transport)
        sessions.append(rt)
        rt.scan = lambda t: (t, [(1.5, k*.02, .11) for k in range(-6,7)])
        return rt, sent
    yield create
    for rt in sessions:
        rt.close()


def observe(rt, boxes, t=10., phase='running'):
    obs = NS(boxes=boxes, count=len(boxes), detected=bool(boxes))
    return rt.observe(str(t),t,FRAME,obs,t,dict(index=1,phase=phase))


@pytest.mark.parametrize('explicit',[False,True])
@pytest.mark.parametrize('match',[False,True])
def test_registration_file(run, explicit, match):
    path = assessment.STORE
    assessment.save([dict(name='夜勤',upper_type='ポロシャツ',upper_color='紺',lower_color='黒')],path)
    before = path.read_bytes()
    rt, _ = run(**({'uniforms':str(path)} if explicit else {}))
    assert rt.rows == assessment.load(path)
    calls = []
    def infer(crop, model):
        calls.append(model)
        return dict(json_ok=True,schema_ok=True,features=dict(
            upper_color='navy' if match else 'white',upper_type='polo shirt' if match else 'cardigan',
            lower_color='black' if match else 'beige',lower_type='pants',inner_color='unknown',
            upper_features=[],accessories=[],carried_items=[],visible_body_parts=['torso','legs'],
            uncertain_features=[],posture='standing'))
    rt.infer = infer
    rt.scan = lambda t: (t, [(3.4, k*.02, .11) for k in range(-6,7)])
    assert observe(rt,[UP])['action']=='far'
    for _ in range(100):
        if not rt.results.empty():
            break
        time.sleep(.01)
    observe(rt,[UP],10.1)
    assert calls == ['mock']
    assert rt.verdict == ('職員' if match else '非職員')
    assert path.read_bytes() == before


def test_missing_registration(run):
    rt,_ = run()
    assert not rt.rows and observe(rt,[UP])['action']=='stop' and not rt.busy


def test_reference():
    cfg = bridge.apply_gui_stop_distance(CFG,dict(stop_target_m=1.,stop_distance_ref='bumper'))
    g = policy.stop_geometry(cfg)
    assert g['distance_ref']=='bumper'
    for k,v in dict(bumper=1.43,camera=1.53,base=1.73,hokuyo=1.534).items():
        assert g[k+'_request_m']==pytest.approx(v)
    assert policy.limit(dict(cfg,distance_ref='bumper'))==policy.limit(cfg)


def test_ref_conflict():
    with pytest.raises(ValueError):
        bridge.apply_gui_stop_distance(dict(CFG,distance_ref='camera'),dict(stop_target_m=1.))
    with pytest.raises(ValueError):
        policy.stop_geometry(dict(CFG,distance_ref='camera'))


@pytest.mark.parametrize('boxes', [[UP,DOWN],[DOWN,UP],[DOWN],[UP]])
def test_priority_and_motion(run,boxes):
    rt,sent = run()
    out = observe(rt,boxes)
    assert rt.notifier.wait_idle(2.)
    if DOWN in boxes:
        assert len(sent)==1 and sent[0][0]['notification_type']=='fall_suspect'
        crop = cv2.imread(sent[0][1]['staff_image_local_path'])
        assert crop.shape[1] > crop.shape[0] and crop[:,:,2].mean()>crop[:,:,0].mean()+80
        assert sent[0][0]['audio_status']=='not_applicable'
    else:
        assert not sent
    assert policy.response(out,True,rt.threshold,.01)==('stop' if UP in boxes else 'continue')
    assert rt.audio.job is None


def test_fall_during_normal_hold(run):
    rt,sent = run()
    observe(rt,[UP])
    track = rt.track
    rt.phase='held'
    rt.bound=('10.0',track,'stop',rt.distance)
    rt.issued='10.0'
    rt.audio.key=('10.0','w',1)
    rt.audio.job=NS(is_alive=lambda:True,join=lambda **kw:None)
    rt.audio.cancel=interaction.StopLease(time.monotonic()+1)
    observe(rt,[UP,DOWN],10.1,'held')
    rt.tick(dict(event='10.0',window='w',area_session=1,phase='held',sent=10.1,manual_hold=False,
                 area_ack=True,trial_mode='supervised',interaction_safe=True,
                 timing=dict(event_id='10.0',nav2_terminal=10.,stationary_confirmed=10.05)),10.1)
    assert rt.notifier.wait_idle(2.) and len(sent)==1
    assert not rt.audio.cancel.is_set() and rt.track==track
    assert rt.phase=='held' and rt.requested is None
    rt.audio.job=None


def test_mixed_unknown():
    people=[dict(priority=False,track=None),dict(priority=True,track=None)]
    assert policy.decide(people,None,'判定不能',False,2.)=='hold'


def test_repeat_keep_range(run):
    rt,_=run()
    observe(rt,[UP])
    rt.completed_encounters[1]=dict(patrol_cycle=0,waypoint=1,track=rt.track)
    for t,x,action in [(10.1,3.4,'continue'),(10.2,1.5,'stop')]:
        rt.scan=lambda stamp:(stamp,[(x,k*.02,.11) for k in range(-6,7)])
        out=observe(rt,[UP],t)
        assert policy.response(out,True,rt.threshold,.01)==action
    rt.scan=lambda stamp:None
    assert policy.response(observe(rt,[UP],10.3),True,rt.threshold,.01)=='fault'


def test_camera_completion(run):
    tree=ast.parse((ROOT/'tools/camera_terminal.py').read_text())
    fn=next(f for f in ast.walk(tree) if isinstance(f,ast.FunctionDef) and f.name=='completion_blocker')
    env=dict(fresh=lambda t,age,now:0<=now-t<=age,FRAME_AGE=.5,SAMPLES=3)
    exec(compile(ast.Module([fn],type_ignores=[]),'camera_terminal.py','exec'),env)
    rt,_=run()
    rt.phase='held'
    rt.audio.key=('e','w',1)
    rt.audio.encounter_id='enc'
    rt.bound=('e',1,'stop',{})
    status=dict(phase='held',sent=100,event='e',window='w',area_session=1,manual_hold=False,
                absent=3,completion_blocker=None)
    cam=NS(corridor=rt,real_audit=False,status=status,failure='',pending=None,last_seq=3,
           journal=NS(evidence_saved=lambda e:True))
    def check():
        return env['completion_blocker'](cam,(3,None,((3,100,None),NS(detected=False,count=0))),100)
    assert check() is not None
    rt.audio.stream_a_done=True
    assert check() is not None
    rt.notified_key=rt.audio.key
    rt.notified_at=99
    assert check() is not None
    assert rt.request_staff_resume(100,encounter_id='enc')
    assert check() is None
    status['window']='new'
    assert check() is not None


def test_desktop_without_qr(tmp_path):
    code="""import sys
sys.path.insert(0,sys.argv[1])
import external_patrol
try: external_patrol.selection('missing-map','missing-wp',False)
except FileNotFoundError: pass
from corridor import policy
"""
    subprocess.run([sys.executable,'-I','-B','-c',code,str(ROOT/'desktop')],cwd=tmp_path,check=True)


@pytest.mark.parametrize('n,minor',[(3,True),(16000,False),(0,False)])
def test_real_audio_keys(tmp_path,n,minor):
    samples=np.zeros(320000,dtype=np.int16)
    samples[:n]=32767
    wavfile.write(tmp_path/'audio.wav',16000,samples)
    q=dark_devices.audit_audio(tmp_path,len(samples),16000,1)
    assert not q['ok'] and q['clips']==n
    assert interaction._minor_clipping_only(q) is minor


def test_gui_file_to_runtime_without_qr(tmp_path):
    """Use the two real Tk forms in an empty home. Stop before launching the ROS worker."""
    import os
    if not os.environ.get('DISPLAY'):
        pytest.skip('requires Tk display')
    code = r"""
from pathlib import Path
import sys,json,tkinter as tk
sys.path.insert(0,sys.argv[1])
import external_patrol as ui
root=tk.Tk()
root.withdraw()
app=ui.ExternalApp(root)
mp=Path('map.yaml')
mp.write_text('image: floor.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
Path('floor.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
wp=Path('route.yaml')
wp.write_text('waypoints:\n- {number: 1, x: 0.0, y: 0.0, angle_radians: 0.0}\n')
app.fields[0].set(str(mp.resolve()))
app.fields[1].set(str(wp.resolve()))
ui.STATE.mkdir(parents=True,exist_ok=True)
ui.Session=lambda *args:None
ui.messagebox.askyesno=lambda *args,**kwargs:True
app.begin('audit')
assert app._qr_win is None and app.candidate['stop_distance_ref']=='bumper'
sel=json.loads(next(ui.STATE.glob('external_*/selection.json')).read_text())
from vision_lab.gui import Lab
from vision_lab import assessment
from corridor import bridge, runtime
assert assessment.STORE.is_relative_to(Path.cwd())
lab=Lab(tk.Toplevel(root))
lab.root.withdraw()
lab.fields['upper_color'].set('紺')
lab.fields['upper_type'].set('ポロシャツ')
lab.store()
assert len(lab.patterns)==1
cfg=bridge.apply_gui_stop_distance(json.loads(sys.argv[2]),sel)
rt=runtime.Runtime(Path.cwd(),cfg)
assert rt.rows==lab.patterns and rt.geometry['distance_ref']=='bumper'
rt.close()
root.destroy()
"""
    env = dict(os.environ,HOME=str(tmp_path))
    for name in ('CARE_EXTERNAL_MODE','CARE_NOTIFY_URL','CARE_ROBOT_TOKEN','CARE_NOTIFY_TOKEN'):
        env.pop(name,None)
    subprocess.run([sys.executable,'-I','-B','-c',code,str(ROOT/'desktop'),json.dumps(CFG)],
                   cwd=tmp_path,env=env,check=True,timeout=15)


def test_held_fall_only_no_restart(run):
    rt,sent=run()
    observe(rt,[DOWN],10.,'held')
    rt.tick(dict(event='e',window='w',area_session=1,phase='held',sent=10.,manual_hold=False,
                 area_ack=True,trial_mode='supervised',interaction_safe=True,
                 timing=dict(event_id='e',nav2_terminal=9.,stationary_confirmed=9.5)),10.)
    assert rt.notifier.wait_idle(2.) and len(sent)==1
    assert rt.phase=='held' and not rt.audio.job and not rt.pending_resume_request()


def test_geometry_non_default_camera_and_front():
    cfg = dict(CFG, camera=dict(x=.18),front_bumper_x=.35)
    g = policy.stop_geometry(cfg)
    assert g['base_request_m']==pytest.approx(1.78)
    assert g['camera_request_m']==pytest.approx(1.60)
    assert g['bumper_request_m']==pytest.approx(1.43)
    assert policy.limit(dict(cfg,distance_ref='bumper'))==pytest.approx(1.60)


def test_completed_flag_does_not_bypass_bad_measurements():
    data = dict(threshold=2.,action='clear',completed=True)
    for d in (None,dict(age=.8,skew=0.,width=.3,m=4.,points=9),
              dict(age=.1,skew=0.,width=1.5,m=4.,points=9)):
        assert policy.response(dict(data,distance=d),True,2.,.1)=='fault'
