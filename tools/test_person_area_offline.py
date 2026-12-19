"""Execute exact pinned parent and adapter method bodies with fake transport.
Not a ROS, robot, camera, physical stop or performance test.
"""
import ast
from dataclasses import dataclass, field, replace
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
from types import ModuleType, SimpleNamespace as NS
from typing import Optional, Any
from uuid import uuid4

import pytest

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / 'src/care_patrol/care_patrol'
PARENT = Path(os.environ['CARE_PATROL_PARENT_FILE'])
BLOB = '0b27cff321b73270ea45813c924ab8f0683ae9c7'

class Clock:
    t = 100.0
    def monotonic(self): return self.t
    def ns(self): return round(self.t * 1e9)
    def now(self): return Time(self.ns())
    def advance(self, s): self.t += s

class Time:
    def __init__(self, n=0): self.nanoseconds = n
    def __sub__(self, other): return Time(self.nanoseconds - other.nanoseconds)
    def to_msg(self): return NS(sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)

class Bool:
    def __init__(self, data=False): self.data = data
class String:
    def __init__(self, data=''): self.data = data
class GoalStatus:
    STATUS_ACCEPTED, STATUS_EXECUTING, STATUS_CANCELING = 1, 2, 3
    STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 4, 5, 6
class GoalInfo:
    def __init__(self): self.goal_id = NS(uuid=[])
class PoseStamped:
    def __init__(self): self.header = NS(); self.pose = NS(position=NS(), orientation=NS())
class Twist:
    def __init__(self): self.linear = NS(x=0.,y=0.,z=0.); self.angular = NS(x=0.,y=0.,z=0.)
class Future:
    def __init__(self): self.callbacks=[]; self.done=False; self.value=None
    def add_done_callback(self, cb):
        self.callbacks.append(cb)
        if self.done: cb(self)
    def result(self):
        assert self.done
        return self.value
    def finish(self, value):
        assert not self.done
        self.done=True; self.value=value
        for cb in list(self.callbacks): cb(self)
class Handle:
    def __init__(self, goal_id, accepted=True):
        self.goal_id=goal_id; self.accepted=accepted; self.cancel=Future(); self.result=Future(); self.calls=0
    def get_result_async(self): return self.result
    def cancel_goal_async(self): self.calls+=1; return self.cancel
    def cancel_ack(self, good=True):
        self.cancel.finish(NS(return_code=0 if good else 1, goals_canceling=[NS(goal_id=self.goal_id)] if good else []))
    def terminal(self, status=GoalStatus.STATUS_CANCELED): self.result.finish(NS(status=status))
class Client:
    def __init__(self): self.sent=[]
    def send_goal_async(self, goal, **kwargs):
        f=Future(); self.sent.append(NS(goal=goal, f=f, id=kwargs['goal_uuid'], feedback=kwargs.get('feedback_callback'))); return f
    def accept(self, accepted=True):
        record=self.sent[-1]; h=Handle(record.id, accepted); record.f.finish(h); return h
    def server_is_ready(self): return True
class Publisher:
    def __init__(self): self.messages=[]
    def publish(self, msg): self.messages.append(msg)
class Logger:
    def __getattr__(self, _): return lambda *a, **kw: None
class Node: pass
class NavigationGuard: pass
class ElevatorTaskLink: pass
class TransformException(Exception): pass

def load_parts(path, name, env, pick):
    module=ModuleType(name); sys.modules[name]=module; module.__dict__.update(env)
    tree=ast.parse(path.read_text(), filename=str(path))
    parts=[ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0)]
    parts.extend(n for n in tree.body if pick(n))
    exec(compile(ast.fix_missing_locations(ast.Module(body=parts,type_ignores=[])),str(path),'exec'),module.__dict__)
    return module

def named(n, names): return isinstance(n,(ast.ClassDef,ast.FunctionDef)) and n.name in names

@pytest.fixture
def world():
    data=PARENT.read_bytes()
    assert hashlib.sha1(f'blob {len(data)}\0'.encode()+data).hexdigest()==BLOB
    clock=Clock()
    env=dict(globals(), monotonic=clock.monotonic,time_ns=clock.ns,
             rclpy=NS(time=NS(Time=Time)), NavigateToPose=NS(Goal=NS),NavigateThroughPoses=NS(Goal=NS),
             TERMINAL_STATUSES={4,5,6},SHUTDOWN_TIMEOUT_SEC=1.5,SHUTDOWN_ZERO_SETTLE_SEC=.5,SHUTDOWN_SPIN_SEC=.05)
    parent=load_parts(PARENT,'audit_parent',env,lambda n: isinstance(n,ast.ClassDef) or named(n,{
        'yaw_to_quaternion','goal_uuids_equal','waypoint_uses_person_search','route_uses_person_search',
        'validate_person_search_route','waypoint_arrival_threshold','navigation_segment_end','limit_section_length',
        'split_nearby_endpoint','split_ambiguous_section','hokuyo_disabled_at','hokuyo_switch_indices'}))
    protocol=load_parts(PKG/'thesis_protocol.py','audit_protocol',dict(env,hypot=math.hypot),lambda n: isinstance(n,(ast.Assign,ast.FunctionDef)))
    tracker=load_parts(PKG/'person_stop_guard.py','audit_tracker',env,lambda n: named(n,{'StopConfirmationTracker'}))
    drive_evidence = load_parts(PKG / 'real_drive_evidence.py', 'audit_drive_evidence',
                                dict(env, isfinite=math.isfinite),
                                lambda n: named(n, {'parse_drive_status'}))
    env.update({k:v for k,v in vars(protocol).items() if not k.startswith('__')})
    env.update(renya=parent, StopConfirmationTracker=tracker.StopConfirmationTracker,
               parse_drive_status=drive_evidence.parse_drive_status)
    adapter=load_parts(PKG/'thesis_follower.py','audit_adapter',env,lambda n: isinstance(n,ast.ClassDef) or (isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='SUPERVISED_RELEASE_REVIEWED' for t in n.targets)))
    return NS(clock=clock,parent=parent,protocol=protocol,adapter=adapter,tracker=tracker)

class Run:
    def __init__(self,w, mode='to_pose',index=0):
        self.w=w; self.c=w.clock; self.f=w.adapter.CarePatrolFollower.__new__(w.adapter.CarePatrolFollower); f=self.f
        f.__dict__.update(dict(index=index,waypoints=[NS(number=i+1,x=(i+1)*4.,y=0.,angle_radians=0.,person_area=False,stop=False,wait_time=0.,change_map='',elevator='',hokuyo_disable_for=0,threshold=0.) for i in range(4)],
            navigation_only=False,navigation_mode=mode,loop=True,goal_handle=None,goal_result_future=None,goal_serial=0,goal_records={},
            transition_in_progress=False,cancel_transition_generation=0,active_cancel_transition_generation=None,person_area_cancel_started_at=None,
            person_area_stop_pending=False,person_area_stop_started_at=None,person_area_stop_starts_search=False,
            holding_stop=False,waiting_until=None,waiting_finishes_route=False,person_search_waiting=False,person_search_faulted=False,person_search_fault_reason='',person_search_goal_index=None,person_search_started_at=None,person_search_session_id=0,person_search_arrival_acknowledged=False,person_search_ack_received_at=None,person_search_last_detail='',
            manual_paused=False,manual_pause_started_at=None,single_goal_recovery=False,finished=False,map_switch=None,elevator_task=None,tf_retry=None,initial_localization_pending=False,
            person_area_cancel_timeout_sec=3.,person_area_zero_settle_sec=.5,person_search_ack_timeout_sec=5.,person_search_timeout_sec=60.,map_frame='map',base_frame='base',max_section_length=20.,section_switch_distance=0.,precise_threshold=.35,default_threshold=.5,
            shutdown_state='RUNNING',shutdown_request=w.parent.ShutdownRequest(),cleanup_confirmed=False,cleanup_io_failed=False,
            supervised=False,own_lock=False,area_index=None,area_stage=None,drive_sample=None,external_stop=False,pending_event='',nav_active={},start_dispatched=True,phase='running',reason='',generation=uuid4().hex,camera=None,event='',window='',last_seq=0,last_capture=-1.,last_valid=None,latest_present=None,present=0,absent=0,recovery_samples=0,recovery_deadline=None,stop_cutoff=0,stop_stamp=0,resume_serial=None,resume_deadline=None,wait_deadline=None,manual_hold=False,stops_confirmed=0,resumes_confirmed=0,held_since=None,completion_ack=None,operator_ended=False,event_timing={},parent_version='d70f22d',tf_stable_since=self.c.t-3.,tf_recovery_stable_sec=2.,tf_readiness_reason=''))
        self.healthy=True; self.owned=True; self.camera=uuid4().hex; self.seq=0
        f.get_clock=lambda:self.c; f.get_logger=lambda:Logger(); f._publish_hokuyo_state=lambda:None
        f._sample_tf_health=lambda:(self.healthy,'test TF'); f._owns_stop=lambda:self.owned
        f._through_poses_tree=lambda:''; f.tf_buffer=NS(lookup_transform=lambda *args:NS(transform=NS(translation=NS(x=0.,y=0.))))
        f.action_client=Client(); f.stop_publisher=Publisher(); f.safety_cmd_vel_publisher=Publisher(); f._status=Publisher()
        f.tracker=w.tracker.StopConfirmationTracker(require_odometry=True,stationary_samples=3,linear_threshold=.03,angular_threshold=.05,stop_observation_timeout_sec=.5,odometry_observation_timeout_sec=1.,clock=self.c.monotonic)
        assert f._send_current_goal()
    def advance(self,s=.04): self.c.advance(s)
    def message(self,kind,**kw):
        self.f._on_camera(self.w.protocol.encode(kind=kind,generation=self.f.generation,camera=self.camera,sent=self.c.t,**kw))
    def observe(self,present,n=1):
        for _ in range(n):
            self.advance(); self.seq+=1
            self.message('observation',sequence=self.seq,capture=self.c.t,event=f'{self.camera}_{self.seq}',present=present)
    def start(self):
        self.observe(True,3); assert self.f.phase=='stopping'; assert self.f.area_stage=='cancel'
    def tick(self): self.f._continue_area_stop(self.c.t)
    def settle(self):
        self.tick(); assert self.f.area_stage=='settle'; self.advance(.51); self.tick(); assert self.f.area_stage=='search'
    def sample(self,speed=0.):
        self.advance(); f=self.f
        f._on_stop(Bool(True),{'source_timestamp':self.c.ns()}); self.advance(.01)
        t=Twist(); t.linear.x=speed
        f._on_odom(NS(header=NS(stamp=self.c.now().to_msg()),twist=NS(twist=t)))
    def hold(self,h):
        h.cancel_ack(); h.terminal(); self.settle()
        for _ in range(3): self.sample()
        self.tick(); assert self.f.phase=='held'; assert self.f.person_search_waiting
    def ack(self,session=None):
        self.message('arrival_ack',event=self.f.event,session=self.f.person_search_session_id if session is None else session)
    def completion(self,**kw):
        f=self.f; data=dict(event=f.event,window=f.window,sequence=f.last_seq,session=f.person_search_session_id,attempt=uuid4().hex); data.update(kw); self.message('complete',**data)
    def prepare(self):
        self.ack(); self.observe(False,3); self.sample()
    def resume(self):
        self.prepare(); self.completion(); assert self.f.phase=='resuming'
        assert self.f.stop_publisher.messages[-1].data is True
        h=self.f.action_client.accept(); assert self.f.phase=='running'; return h
    def releases(self): return sum(not m.data for m in self.f.stop_publisher.messages)

@pytest.mark.parametrize('mode',['to_pose','through_poses'])
@pytest.mark.parametrize('index',[0,1,3])
def test_five_native_area_cycles_same_unpassed(world,mode,index):
    r=Run(world,mode,index); h=r.f.action_client.accept(); initial=r.f.action_client.sent[0].goal
    for i in range(5):
        r.start(); assert h.calls==1; r.tick(); assert r.f.area_stage=='cancel'; assert r.releases()==i
        r.hold(h); assert r.f.person_search_session_id==i+1; assert r.f.person_search_goal_index==index
        assert r.f.index==index; assert not r.f.finished
        h=r.resume(); assert r.f.index==index; assert r.releases()==i+1
        current=r.f.action_client.sent[-1].goal
        assert (current.pose.pose.position.x if mode=='to_pose' else current.poses[0].pose.position.x)==r.f.waypoints[index].x
    assert r.f.stops_confirmed==r.f.resumes_confirmed==5

@pytest.mark.parametrize('order',['ack_first','terminal_first','late_accept'])
def test_cancel_barrier(world,order):
    r=Run(world)
    if order!='late_accept': h=r.f.action_client.accept()
    r.start()
    if order=='late_accept': h=r.f.action_client.accept(); assert h.calls==1
    if order=='terminal_first': h.terminal()
    else: h.cancel_ack()
    r.tick(); assert r.f.area_stage=='cancel'; assert not r.f.person_search_waiting
    if order=='terminal_first': h.cancel_ack()
    else: h.terminal()
    r.settle(); assert r.releases()==0

@pytest.mark.parametrize('case',['no_ack','wrong_ack','wrong_session','wrong_event','wrong_window','wrong_sequence','manual','present','stale','owner','tf','moving'])
def test_completion_rejected(world,case):
    r=Run(world); h=r.f.action_client.accept(); r.start(); r.hold(h)
    if case=='wrong_ack': r.ack(0)
    elif case!='no_ack': r.ack()
    r.observe(False,3); r.sample(); kw={}
    if case=='wrong_session': kw['session']=0
    if case=='wrong_event': kw['event']='bad'
    if case=='wrong_window': kw['window']='bad'
    if case=='wrong_sequence': kw['sequence']=0
    if case=='manual': r.f.manual_hold=True
    if case=='present': r.observe(True)
    if case=='stale': r.advance(.51); r.sample()
    if case=='owner': r.owned=False
    if case=='tf': r.healthy=False
    if case=='moving': r.sample(.2)
    r.completion(**kw); assert r.f.phase in ('held','fault'); assert r.releases()==0; assert len(r.f.action_client.sent)==1


@pytest.mark.parametrize('kind', ['arrival_ack', 'complete'])
def test_camera_callback_cannot_outrun_native_area_timeout(world, kind):
    run = Run(world)
    handle = run.f.action_client.accept()
    run.start()
    run.hold(handle)
    follower = run.f

    # Deliver a fresh message after the active session's deadline, before the timer.
    if kind == 'arrival_ack':
        follower.person_search_started_at = Time(
            run.c.ns() - round((follower.person_search_ack_timeout_sec + .01) * 1e9))
        run.ack()
        expected = 'person_search_ack_timeout'
    else:
        run.prepare()
        follower.person_search_ack_received_at = Time(
            run.c.ns() - round((follower.person_search_timeout_sec + .01) * 1e9))
        run.completion()
        expected = 'person_search_timeout'

    assert follower.phase == 'fault' and follower.reason == expected
    assert len(follower.action_client.sent) == 1 and run.releases() == 0
    assert follower.stop_publisher.messages[-1].data is True


@pytest.mark.parametrize(('stop_age', 'encoder_age', 'hold_current'), [
    ('0.05', '0.04', True),
    ('0.25', '0.04', False),
    ('0.05', '0.25', False),
    ('unknown', '0.04', False),
    ('nan', '0.04', False),
    ('-0.02', '0.04', False),
])
def test_drive_evidence_is_from_current_interruption(world, stop_age, encoder_age, hold_current):
    run = Run(world)
    follower = run.f
    follower.supervised = True  # exercise the decision only, without a ROS graph
    follower.nav_status_invalid = False
    follower.nav_active = {"navigate_to_pose": set(), "navigate_through_poses": set()}
    follower.stop_cutoff = run.c.ns()
    run.advance(.20)
    fields = dict.fromkeys(('measured_right_rpm', 'measured_left_rpm', 'command_linear_x_mps',
                            'command_angular_z_radps', 'command_right_rpm', 'command_left_rpm'), '0')
    fields.update(serial_open='true', encoder_initialized='true', measured_velocity_valid='true',
                  last_stop_request='true', stop_request_age_sec=stop_age, encoder_age_sec=encoder_age)
    status = NS(name='roboteq/drive', level=b'\x00',
                values=[NS(key=key, value=value) for key, value in fields.items()])
    follower._on_drive(NS(header=NS(stamp=run.c.now().to_msg()), status=[status]))

    assert follower._drive_ready(stationary=True)
    assert follower._drive_ready(stationary=True, stopped=True) is hold_current
    follower.nav_active["navigate_to_pose"].add(b"foreign")
    assert not follower._drive_ready(stationary=True)

@pytest.mark.parametrize('case',['cancel_rejected','no_terminal','no_odom','resume_rejected','resume_person','resume_timeout','unscoped_native_done','changed_index'])
def test_fault_retains_lock(world,case):
    r=Run(world); h=r.f.action_client.accept(); r.start()
    if case=='cancel_rejected': h.cancel_ack(False); h.terminal(); r.advance(3.1); r.tick()
    elif case=='no_terminal': h.cancel_ack(); r.advance(3.1); r.tick()
    elif case=='no_odom': h.cancel_ack(); h.terminal(); r.settle(); r.advance(2.); r.tick()
    elif case=='changed_index': r.f.index+=1; r.tick()
    else:
        r.hold(h)
        if case=='unscoped_native_done': r.f._finish_person_search(True)
        else:
            r.prepare(); r.completion(); assert r.f.phase=='resuming'
            if case=='resume_rejected': r.f.action_client.accept(False)
            elif case=='resume_person': r.observe(True); late=r.f.action_client.accept(); assert late.calls==1
            elif case=='resume_timeout': r.advance(.6); r.f._timer_callback()
    assert r.f.phase=='fault'; assert r.f.stop_publisher.messages[-1].data; assert r.releases()==0

def test_replayed_old_completion_does_not_release_new_event(world):
    r=Run(world); h=r.f.action_client.accept(); r.start(); r.hold(h); r.prepare()
    old=dict(event=r.f.event,window=r.f.window,sequence=r.f.last_seq,session=r.f.person_search_session_id)
    r.completion(); h=r.f.action_client.accept(); r.start(); r.hold(h); r.prepare(); r.completion(**old)
    assert r.f.phase=='held'; assert r.releases()==1

def test_route_not_mutated_and_native_task_boundary(world):
    r=Run(world,'through_poses'); f=r.f
    f.waypoints[-1].change_map='next-map'; before=[vars(w).copy() for w in f.waypoints]
    with pytest.raises(ValueError, match='single-floor'): f._validate_route_tasks()
    assert [vars(w) for w in f.waypoints]==before
    assert world.parent.navigation_segment_end(f.waypoints,0)==3

def test_deployment_disabled_and_domains(world,monkeypatch):
    assert world.adapter.SUPERVISED_RELEASE_REVIEWED is False
    monkeypatch.setenv('ROS_DOMAIN_ID','54')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE','LOCALHOST')
    with pytest.raises(ValueError): world.protocol.require_isolated('/care_patrol_trial_123456789abc')
    with pytest.raises(RuntimeError,match='review not completed'): world.adapter.CarePatrolFollower('/care_patrol',supervised=True)

@pytest.mark.parametrize('mode',['to_pose','through_poses'])
def test_final_waypoint_native_loop_after_real_arrival(world,mode):
    r=Run(world,mode,index=3); f=r.f; h=f.action_client.accept()
    r.start(); r.hold(h); h=r.resume()
    assert f.index==3 and not f.finished
    f.tf_buffer.lookup_transform=lambda *args:NS(transform=NS(translation=NS(x=f.waypoints[3].x,y=0.)))
    h.terminal(GoalStatus.STATUS_SUCCEEDED)
    assert f.index==0 and not f.finished
    goal=f.action_client.sent[-1].goal
    assert (goal.pose.pose.position.x if mode=='to_pose' else goal.poses[0].pose.position.x)==f.waypoints[0].x

@pytest.mark.parametrize('mode',['to_pose','through_poses'])
def test_final_waypoint_not_looping(world,mode):
    r=Run(world,mode,index=3); f=r.f; f.loop=False; h=f.action_client.accept()
    r.start(); r.hold(h); h=r.resume()
    assert not f.finished and f.index==3
    f.tf_buffer.lookup_transform=lambda *args:NS(transform=NS(translation=NS(x=f.waypoints[3].x,y=0.)))
    h.terminal(GoalStatus.STATUS_SUCCEEDED)
    assert f.finished and f.shutdown_request.requested and len(f.action_client.sent)==2

def test_legacy_static_markers_are_not_changed(world):
    r=Run(world); f=r.f
    for wp in f.waypoints: wp.person_area=True
    with pytest.raises(ValueError): f._validate_route_tasks()
    f.navigation_only=True; f._validate_route_tasks()
    world.parent.validate_person_search_route(f.waypoints,1,True,True)
    assert all(wp.person_area for wp in f.waypoints)

@pytest.mark.parametrize('case',['serial_closed','no_encoder','stale_encoder','bad_level','duplicate','nan','nonzero','valid'])
def test_read_only_drive_diagnostic_parser(case):
    sys.path.insert(0,str(PKG.parent))
    from care_patrol.real_drive_evidence import parse_drive_status
    data={k:'0' for k in ('encoder_age_sec','measured_right_rpm','measured_left_rpm','command_linear_x_mps','command_angular_z_radps','command_right_rpm','command_left_rpm')}
    data.update(serial_open='true',encoder_initialized='true',measured_velocity_valid='true',last_stop_request='true')
    level=b'\x00'
    if case=='serial_closed': data['serial_open']='false'
    if case=='no_encoder': data['encoder_initialized']='false'
    if case=='stale_encoder': data['encoder_age_sec']='0.31'
    if case=='bad_level': level=b'\x02'
    if case=='nan': data['measured_right_rpm']='nan'
    if case=='nonzero': data['measured_right_rpm']='3'
    pairs=list(data.items())
    if case=='duplicate': pairs.append(('serial_open','true'))
    out=parse_drive_status(level,pairs)
    if case in ('valid','nonzero'):
        assert out['valid'] and not out['motion_authorized'] and not out['stop_confirmed']
        assert out['near_zero_wheel_sample']==(case=='valid')
    else: assert not out['valid']

@pytest.mark.parametrize('case',['no_own_lock','unresolved','other_owner','area_active','fault'])
def test_map_release_does_not_unlock_unowned_stop(world,case):
    r=Run(world); f=r.f; h=f.action_client.accept()
    if case!='unresolved':
        # Do not dispatch an arrival; emulate terminal ownership bookkeeping.
        f.goal_records[f.goal_serial].terminal_status=GoalStatus.STATUS_SUCCEEDED
    f.map_switch={'stage':'localizing'}
    if case=='other_owner': r.owned=False
    if case=='area_active': f.area_index=f.index
    if case=='fault': f.phase='fault'
    assert not f._publish_stop(False)
    assert r.releases()==0


@pytest.mark.parametrize('case', ['none', 'terminal_opt_in', 'terminal_default', 'intermediate', 'multiple'])
def test_single_floor_actual_yaml_loader(world, tmp_path, case):
    # Actual pinned loader, not a reimplementation of the waypoint schema.
    import importlib.util
    import yaml
    module_name = 'pinned_waypoint_io'
    spec = importlib.util.spec_from_file_location(module_name, PARENT.parent / 'waypoint_io.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    rows = [dict(number=i+1, x=float(i), y=0., angle_radians=0.) for i in range(30)]
    if case in ('terminal_opt_in', 'terminal_default', 'multiple'):
        rows[-1]['change_map'] = '15F-0821-rouka'
    if case in ('intermediate', 'multiple'):
        rows[12]['change_map'] = 'other-floor'
    path = tmp_path / 'original.yaml'
    path.write_text(yaml.safe_dump({'format_version': '1.0', 'waypoints': rows}))
    original = path.read_bytes()
    f = Run(world).f
    f.waypoints = module.load_waypoints(str(path))
    before = list(f.waypoints)
    if case in ('terminal_default', 'intermediate', 'multiple'):
        with pytest.raises(ValueError, match='single-floor'):
            f._prepare_single_floor_route(case != 'terminal_default')
        assert f.waypoints == before
    else:
        f._prepare_single_floor_route(case == 'terminal_opt_in')
        f._validate_route_tasks()
        assert len(f.waypoints) == 30
        assert f.waypoints[:-1] == before[:-1]
        assert f.waypoints[-1] == replace(before[-1], change_map='')
    assert path.read_bytes() == original


def test_map_dispatch_is_blocked(world):
    r = Run(world)
    r.f.action_client.accept()
    r.f._start_map_switch()
    assert r.f.phase == 'fault'
    assert r.releases() == 0
    assert r.f.stop_publisher.messages[-1].data


def set_hold(r, pause):
    response = NS(success=False, message='')
    return r.f._set_paused(NS(data=pause), response).success


def test_manual_stop_uses_evidence_and_existing_resume(world):
    r = Run(world)
    h = r.f.action_client.accept()
    saved = r.f.index
    assert set_hold(r, True)
    assert not set_hold(r, False)
    r.hold(h)
    assert not set_hold(r, False)
    r.observe(False, 3)
    r.sample()
    assert set_hold(r, False)
    assert r.f.event == f'manual_{r.camera}_{r.seq}'
    assert r.f.absent == 0 and r.releases() == 0
    r.observe(False, 3)
    r.completion()
    assert r.f.phase == 'held' and not r.releases()
    r.resume()
    assert r.f.index == saved and r.releases() == 1


def test_manual_overlap_keeps_person_event(world):
    r = Run(world)
    h = r.f.action_client.accept()
    assert set_hold(r, True)
    r.hold(h)
    r.observe(True, 3)
    event = r.f.event
    assert event == f'{r.camera}_{r.seq}'
    assert set_hold(r, False)
    assert r.f.event == event
    r.ack()
    r.completion()
    assert r.f.phase == 'held' and r.releases() == 0


def test_person_after_manual_clear_requires_new_ack(world):
    r = Run(world)
    h = r.f.action_client.accept()
    assert set_hold(r, True)
    r.hold(h)
    r.observe(False, 3)
    r.sample()
    assert set_hold(r, False)
    manual = r.f.event
    r.ack()
    r.observe(True, 3)
    assert manual != r.f.event and not r.f.person_search_arrival_acknowledged
    r.message('arrival_ack', event=manual, session=r.f.person_search_session_id)
    r.observe(False, 3)
    r.sample()
    r.completion()
    assert r.f.phase == 'held' and not r.releases()
