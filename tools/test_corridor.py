"""No transport, hardware, or live services."""
from types import SimpleNamespace as NS
import threading
import time

import numpy as np
import pytest

from corridor import bridge, policy, speech, interaction, runtime
from test_person_area_offline import Run, world


CFG = dict(camera={}, latency_s=.4, brake_m=.08, error_m=.1, gemma='mock')
D = dict(age=.03, skew=0., width=.3, points=9, m=1.8)
SOURCE = 'alsa_input.usb-Anker_Anker_PowerConf_ACTIONS-DEV-SN0-01.mono-fallback.3'
INFO = dict(description='Anker PowerConf Mono', mute=False, volume=dict(mono=dict(value=65536)),
            sample_specification='s16le 1ch 16000Hz')


def points(x=2.):
    return [(x, k*.02, .11) for k in range(-6,7)]


def test_distance():
    def project(p, t=10):
        return policy.projection(CFG,(480,640),[220,50,450,460],(t,p),10,10.04)
    assert project(points())['m']==1.8
    assert not project(points(),9.9)
    assert not project(points()+[None]+points(3))
    assert not project([(2,1.,.11)]*5)
    assert not project([])
    assert policy.limit(CFG)==pytest.approx(2.04)
    with pytest.raises(ValueError):
        bridge.points(NS(header=NS(frame_id='bad')), NS(translation=None,rotation=None))


@pytest.mark.parametrize('cause',['lost','hold','stale','bad','missing'])
def test_no_blind_approach(world,cause):
    r=Run(world)
    r.f.action_client.accept()
    r.f.corridor_threshold=2.
    dist = dict(D, age=1.) if cause=='stale' else D
    proposal = dict(action=cause if cause in ('lost','hold') else 'match', threshold=2., distance=dist)
    if cause=='bad':
        proposal.update(threshold=1.)
    r.advance()
    r.message('observation', sequence=1, capture=r.c.t, event=f'{r.camera}_1',
              present=cause!='lost', corridor=None if cause=='missing' else proposal)
    assert r.f.phase=='fault' and not r.releases()


def test_supervised_sequence_with_fake_transport(world):
    r=Run(world)
    h=r.f.action_client.accept()
    r.f.corridor_threshold=2.
    for action in ['clear','far','match','match','match','stop']:
        r.advance()
        r.seq+=1
        r.message('observation',sequence=r.seq,capture=r.c.t,event=f'{r.camera}_{r.seq}',
                  present=action!='clear',corridor=dict(action=action,threshold=2.,
                  distance=dict(D,m=3 if action=='far' else 1.8)))
        assert r.f.phase==('stopping' if action=='stop' else 'running')
    r.hold(h)
    r.resume()
    assert r.f.index==0 and r.releases()==1


@pytest.mark.parametrize('verdict,action',[('職員','match'),('判定不能','stop'),('非職員','stop')])
def test_policy(verdict, action):
    p=dict(track=1,priority=False)
    assert policy.decide([p],D,verdict,False,2)==action
    assert policy.decide([p,p],D,verdict,False,2)=='hold'
    assert policy.decide([p],None,verdict,False,2)=='hold'
    assert policy.decide([dict(p,priority=True)],None,verdict,False,2)=='priority'


def held():
    return dict(phase='held', event='e', window='w', area_ack=True, area_session=1,
                timing=dict(event_id='e',nav2_terminal=9,stationary_confirmed=9.5),
                sent=10,trial_mode='supervised',interaction_safe=True,manual_hold=False)


def test_audio_requires_proof(tmp_path):
    rt=runtime.Runtime(tmp_path,CFG)
    calls=[]
    rt.audio.capture=lambda *args:calls.append('capture')
    wait=threading.Event()
    rt.audio.process=lambda *args:wait.wait(3)
    rt.intent, rt.track, rt.distance, rt.last='stop',1,D,10.
    rt.pending.append(('e',1,'stop',D))
    for patch in [dict(sent=8),dict(area_ack=False),dict(manual_hold=True),dict(interaction_safe=False),
                  dict(phase='stopping'),dict(timing={}),dict(trial_mode='mock')]:
        rt.tick(dict(held(),**patch),10.1)
    assert rt.audio.job is None
    rt.tick(held(),10.1)
    rt.audio.job.join(1)
    rt.tick(held(),10.2)
    rt.tick(dict(held(), window='new'),10.3)
    assert calls==['capture'] and not rt.audio.blocked() and rt.audio.worker.is_alive()
    wait.set()


def test_delayed_gemma(tmp_path):
    wait=threading.Event()
    def slow(*args):
        wait.wait(3)
        return dict(schema_ok=False)
    rt=runtime.Runtime(tmp_path,CFG,infer=slow)
    rt.rows=[{}]
    rt.scan=lambda t:(t,points(3.2))
    frame=np.random.default_rng(1).integers(0,225,(480,640,3),dtype=np.uint8)
    box=NS(x1=250,y1=40,x2=410,y2=390,confidence=.8)
    def view(n, seen=True):
        return rt.observe(str(n),n*.1,frame,NS(boxes=[box] if seen else [],count=int(seen),
                          detected=seen),n*.1,dict(phase='running'))['action']
    assert view(1)=='far' and rt.busy
    rt.scan=lambda t:(t,points())
    assert view(2)=='stop'
    assert view(3,False)=='lost'
    wait.set()
    for _ in range(100):
        if not rt.results.empty():
            break
        time.sleep(.01)
    assert view(4)=='stop' and not rt.samples and not rt.busy


def test_anker():
    assert interaction.anker({SOURCE:INFO})==SOURCE
    for src in [{},{'C920':INFO},{SOURCE:dict(INFO,mute=True)},
                {SOURCE:INFO,SOURCE[:-1]+'4':INFO}]:
        with pytest.raises(ValueError):
            interaction.anker(src)


def test_order_and_error(tmp_path):
    calls=[]
    player=NS(preflight=lambda:None,start=lambda:calls.append('start'),
              poll=lambda:True,close=lambda:calls.append('closed'))
    def audio(folder,cfg,rows,*args):
        assert rows[-1]['planned_end_s']==20 and cfg['mic']==SOURCE
        calls.append('audio')
        raise OSError('disconnected')
    devices=NS(sources=lambda:{SOURCE:INFO}, audio=audio)
    def capture(*args):
        interaction.play_record(*args,player=player,devices=devices)
    e=interaction.Encounter(tmp_path,CFG,lambda *a,**kw:None,capture)
    e.update('key',True,True)
    e.job.join(2)
    assert calls==['start','closed','audio'] and e.blocked() and 'disconnected' in e.error


def test_close(tmp_path):
    def capture(folder,cancel,*args):
        assert cancel.wait(2)
    e=interaction.Encounter(tmp_path,CFG,lambda *a,**kw:None,capture)
    e.update('key',True,True)
    e.close()
    assert e.error and not e.job.is_alive()


def test_post_failure(tmp_path,monkeypatch):
    raw=tmp_path/'audio.wav'
    speech.write(raw,np.zeros(320000))
    original=raw.read_bytes()
    def fail(*args):
        raise ValueError('failed')
    monkeypatch.setattr(speech,'adaptive',fail)
    result=speech.process(tmp_path,dict(input='raw',model='small',asr_dir=tmp_path),lambda *a,**kw:None)
    assert len(result['errors'])==2 and result['unrecognized'] and raw.read_bytes()==original
    assert (tmp_path/'transcript.json').is_file()


def test_no_site_approval(tmp_path):
    f=tmp_path/'conf'
    f.write_text('{}')
    with pytest.raises(ValueError):
        bridge.config(f)


def test_matching_track_then_loss(tmp_path):
    features=dict(upper_color='blue',upper_type='shirt',inner_color='white',lower_color='navy',
                  lower_type='pants',posture='standing',upper_features=['red star'],
                  accessories=[],carried_items=[],visible_body_parts=['torso'],uncertain_features=[])
    rt=runtime.Runtime(tmp_path,CFG,infer=lambda *_:dict(schema_ok=True,json_ok=True,features=features))
    rt.rows=[dict(upper_color='blue',upper_type='shirt',distinct='red star')]
    rt.scan=lambda t:(t,points(3.2))
    frame=np.random.default_rng(1).integers(0,225,(480,640,3),dtype=np.uint8)
    box=NS(x1=250,y1=40,x2=410,y2=390,confidence=.8)
    obs=NS(boxes=[box],count=1,detected=True)
    for n, action in enumerate(['far','far','match','match']):
        if n==3:
            rt.scan=lambda t:(t,points())
        assert rt.observe(str(n+1),n*.1,frame,obs,n*.1,dict(phase='running'))['action']==action
        for _ in range(100):
            if not rt.busy or not rt.results.empty():
                break
            time.sleep(.01)
    assert not rt.audio.job
    assert rt.observe('5',.4,frame,NS(boxes=[],count=0,detected=False),.4,dict(phase='running'))['action']=='lost'
    assert rt.verdict=='判定不能'


def test_expired_stop_proof_blocks_audio(tmp_path):
    lease=interaction.StopLease(time.monotonic()-1)
    player=NS(preflight=lambda:None,close=lambda:None,start=lambda:pytest.fail('playback'))
    devices=NS(sources=lambda:{SOURCE:INFO})
    with pytest.raises(RuntimeError,match='失効'):
        interaction.play_record(tmp_path,lease,lambda *args:None,player=player,devices=devices)
