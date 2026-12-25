"""No transport, hardware, or live services."""
from types import SimpleNamespace as NS
import threading
import time

import numpy as np
import pytest

from corridor import bridge, notify, policy, speech, interaction, runtime
from vision_lab import assessment as a
import test_person_area_offline as _tpa
from test_person_area_offline import Run


class CorridorRun(Run):
    """Run subclass that propagates the verified parent profile instead of hardcoding d70f22d."""

    def __init__(self, w, mode='to_pose', index=0):
        super().__init__(w, mode=mode, index=index)
        self.f.parent_version = w.parent_version


@pytest.fixture
def corridor_world():
    """Coco-Kaigo fixture accepting ONLY audited Renya profiles via verify_reviewed_parent_dir."""
    import ast as _ast
    import hashlib as _hashlib
    import math as _math
    import os as _os
    from pathlib import Path as _Path

    parent_path = _Path(_os.environ['CARE_PATROL_PARENT_FILE']).resolve()
    tf_path = _tpa.PKG / 'thesis_follower.py'
    profile_names = {
        'RENYA_SHA256', 'RENYA_NEW_BLOB', 'RENYA_NEW_MODULES', 'RENYA_NUC_20261224_BLOB',
        'RENYA_REVIEWED_PROFILES', 'REVIEWED_SUPERVISED_PARENTS',
    }
    verifier = _tpa.load_parts(
        tf_path,
        'audit_corridor_verifier',
        dict(hashlib=_hashlib, Path=_Path, frozenset=frozenset),
        lambda n: (
            (isinstance(n, _ast.Assign) and any(
                isinstance(t, _ast.Name) and t.id in profile_names for t in n.targets
            ))
            or _tpa.named(n, {'_git_blob', 'verify_reviewed_parent_dir'})
        ),
    )
    parent_version = verifier.verify_reviewed_parent_dir(parent_path, v4_opt_in=True)
    assert parent_version in verifier.REVIEWED_SUPERVISED_PARENTS
    data = parent_path.read_bytes()
    actual_blob = verifier._git_blob(data)
    assert actual_blob == verifier.RENYA_REVIEWED_PROFILES[parent_version]['waypoint_follow.py']

    clock = _tpa.Clock()
    env = dict(
        {k: v for k, v in vars(_tpa).items() if not k.startswith('__')},
        monotonic=clock.monotonic,
        time_ns=clock.ns,
        rclpy=NS(time=NS(Time=_tpa.Time)),
        NavigateToPose=NS(Goal=NS),
        NavigateThroughPoses=NS(Goal=NS),
        TERMINAL_STATUSES={4, 5, 6},
        NAVIGATION_ERROR_NAMES={},
        SHUTDOWN_TIMEOUT_SEC=1.5,
        SHUTDOWN_ZERO_SETTLE_SEC=0.5,
        SHUTDOWN_SPIN_SEC=0.05,
    )
    parent = _tpa.load_parts(
        parent_path,
        'audit_corridor_parent',
        env,
        lambda n: isinstance(n, _ast.ClassDef) or _tpa.named(n, {
            'yaw_to_quaternion', 'goal_uuids_equal', 'waypoint_uses_person_search',
            'route_uses_person_search', 'validate_person_search_route',
            'waypoint_arrival_threshold', 'navigation_segment_end', 'limit_section_length',
            'split_nearby_endpoint', 'split_ambiguous_section',
            'hokuyo_disabled_at', 'hokuyo_switch_indices',
        }),
    )
    protocol = _tpa.load_parts(
        _tpa.PKG / 'thesis_protocol.py',
        'audit_corridor_protocol',
        dict(env, hypot=_math.hypot),
        lambda n: isinstance(n, (_ast.Assign, _ast.FunctionDef)),
    )
    tracker = _tpa.load_parts(
        _tpa.PKG / 'person_stop_guard.py',
        'audit_corridor_tracker',
        env,
        lambda n: _tpa.named(n, {'StopConfirmationTracker'}),
    )
    drive_evidence = _tpa.load_parts(
        _tpa.PKG / 'real_drive_evidence.py',
        'audit_corridor_drive_evidence',
        dict(env, isfinite=_math.isfinite),
        lambda n: _tpa.named(n, {'parse_drive_status'}),
    )
    env.update({k: v for k, v in vars(protocol).items() if not k.startswith('__')})
    env.update(
        renya=parent,
        StopConfirmationTracker=tracker.StopConfirmationTracker,
        parse_drive_status=drive_evidence.parse_drive_status,
    )
    adapter = _tpa.load_parts(
        tf_path,
        'audit_corridor_adapter',
        env,
        lambda n: isinstance(n, _ast.ClassDef) or (
            isinstance(n, _ast.Assign)
            and any(isinstance(t, _ast.Name) and t.id == 'SUPERVISED_RELEASE_REVIEWED' for t in n.targets)
        ),
    )
    return NS(
        clock=clock,
        parent=parent,
        protocol=protocol,
        adapter=adapter,
        tracker=tracker,
        parent_version=parent_version,
        parent_file=parent_path,
        parent_blob=actual_blob,
        reviewed_profiles=verifier.RENYA_REVIEWED_PROFILES,
        reviewed_supervised_parents=verifier.REVIEWED_SUPERVISED_PARENTS,
    )


CFG = dict(camera={}, latency_s=.4, brake_m=.08, error_m=.1, gemma='mock')
D = dict(age=.03, skew=0., width=.3, points=9, m=1.8)
SOURCE = 'alsa_input.usb-Anker_Anker_PowerConf_ACTIONS-DEV-SN0-01.mono-fallback.3'
INFO = dict(description='Anker PowerConf Mono', mute=False, volume=dict(mono=dict(value=65536)),
            sample_specification='s16le 1ch 16000Hz')


def points(x=2.):
    return [(x, k*.02, .11) for k in range(-6, 7)]


def test_distance():
    def project(p, t=10):
        return policy.projection(CFG, (480, 640), [220, 50, 450, 460], (t, p), 10, 10.04)
    assert project(points())['m'] == 1.8
    assert not project(points(), 9.9)
    assert not project(points() + [None] + points(3))
    assert not project([(2, 1., .11)] * 5)
    assert not project([])
    assert policy.limit(CFG) == pytest.approx(2.04)
    with pytest.raises(ValueError):
        bridge.points(NS(header=NS(frame_id='bad')), NS(translation=None, rotation=None))


def test_near_range_split_legs_and_edge_projection():
    # At ~1.0 m (x=1.2 m in base_footprint => m=1.0 m from camera x=0.20),
    # left and right ankles form two separate clusters separated by ~0.26 m (> 0.12 m).
    left_leg = [(1.22, 0.10 + k * 0.015, 0.11) for k in range(5)]
    right_leg = [(1.20, -0.10 - k * 0.015, 0.11) for k in range(5)]
    hit, reason = policy.projection_debug(
        CFG, (480, 640), [180, 20, 560, 478], (10.0, left_leg + [None] + right_leg), 10.0, 10.03
    )
    assert hit is not None and reason == 'ok_merged_legs' and hit['merged_legs'] is True
    assert hit['m'] == pytest.approx(1.0, abs=1e-6)  # conservative nearer leg

    # Competing object at different depth (>0.30 m apart) must still be rejected without track match
    far_obj = [(2.4, -0.05 + k * 0.02, 0.11) for k in range(6)]
    hit_multi, reason_multi = policy.projection_debug(
        CFG, (480, 640), [180, 20, 560, 478], (10.0, left_leg + [None] + far_obj), 10.0, 10.03
    )
    assert hit_multi is None and reason_multi == 'multi_cluster'

    # With tracking continuity near 1.0 m, uniquely consistent cluster succeeds
    hit_tracked, reason_tracked = policy.projection_debug(
        CFG, (480, 640), [180, 20, 560, 478], (10.0, left_leg + [None] + far_obj), 10.0, 10.03,
        prev_distance=1.05,
    )
    assert hit_tracked is not None and reason_tracked == 'ok_tracked' and hit_tracked['m'] == pytest.approx(1.02)

    # Wide wall (>0.35 m depth spread or >1.9 m width) is still rejected
    wall = [(1.2 + k * 0.08, -0.1 + k * 0.02, 0.11) for k in range(8)]
    hit_wall, reason_wall = policy.projection_debug(
        CFG, (480, 640), [180, 20, 560, 478], (10.0, wall), 10.0, 10.03
    )
    assert hit_wall is None and reason_wall == 'wall_or_wide'


def test_stop_geometry_four_origins_and_normal_nav2():
    cfg_1m = dict(camera={}, target_m=1.0, distance_ref='bumper', speed_m_s=0.90,
                  latency_s=0.40, brake_m=0.45, error_m=0.10, gemma='mock')
    g = policy.stop_geometry(cfg_1m)
    assert g['bumper_offset_m'] == pytest.approx(0.10)
    assert g['camera_request_m'] == pytest.approx(2.01)
    assert g['base_request_m'] == pytest.approx(2.21)
    assert g['hokuyo_request_m'] == pytest.approx(2.014)
    assert g['bumper_request_m'] == pytest.approx(1.91)

    driver = {'drive_diagnostics_active_queries': False, 'wheel_circumference': 0.6283}
    ctrl = {'FollowPath.vx_min': -0.30, 'FollowPath.vx_max': 0.90, 'FollowPath.wz_max': 0.90}
    smoother = {'max_velocity': [0.90, 0.0, 0.90], 'min_velocity': [-0.30, 0.0, -0.90]}
    assert policy.check_normal_nav2_limits(cfg_1m, driver, ctrl, smoother) is True
    assert policy.check_normal_nav2_limits(dict(cfg_1m, speed_m_s=0.15), driver, ctrl, smoother) is False
    # All safety checks from legacy check_limits remain enforced
    assert policy.check_normal_nav2_limits(cfg_1m, dict(driver, drive_diagnostics_active_queries=True), ctrl, smoother) is False
    assert policy.check_normal_nav2_limits(dict(cfg_1m, wheel_circumference=0.594), driver, ctrl, smoother) is False
    assert policy.check_normal_nav2_limits(cfg_1m, driver, dict(ctrl, **{'FollowPath.wz_max': 1.5}), smoother) is False
    assert policy.check_normal_nav2_limits(cfg_1m, driver, ctrl, dict(smoother, min_velocity=[-0.50, 0.0, -0.90])) is False


def test_temporary_loss_guard_and_hold_mode():
    guard = policy.TemporaryLossGuard(max_hold_s=1.5)
    assert guard.observe(True, 10.0) == 'ok'
    assert guard.observe(False, 10.2) == 'safe_hold'
    assert guard.observe(False, 11.6) == 'safe_hold'
    assert guard.observe(False, 11.8) == 'fault'
    assert guard.observe(True, 12.0) == 'ok'

    # Default response keeps 'fault' for hold (backward compatible); hold_mode='stop' stops safely, never 'continue'
    proposal = dict(action='hold', threshold=2.0, distance=None)
    assert policy.response(proposal, True, 2.0, 0.05) == 'fault'
    assert policy.response(proposal, True, 2.0, 0.05, hold_mode='stop') == 'stop'


def test_uniform_v8_free_registration_and_multi_pattern():
    # Free registration without `distinct`, with Japanese memo in `note`/`other`
    rows = [
        dict(name='夜間ポロ', upper_color='紺', upper_type='ポロシャツ', lower_color='黒', note='夜間職員用'),
        dict(name='ピンクスクラブ', upper_color='ピンク', upper_type='スクラブ', other='予備'),
    ]
    staff_obs1 = dict(
        track=1, frame='f1', clear=True, aspect=0.45,
        features=dict(
            upper_color='navy', upper_type='polo shirt', inner_color='unknown',
            lower_color='black', lower_type='pants', posture='standing',
            upper_features=[], accessories=[], carried_items=[],
            visible_body_parts=['torso', 'legs'], uncertain_features=[],
        ),
    )
    # Legacy fails completely due to missing distinct & non-empty note
    assert a.classify(rows, [staff_obs1, dict(staff_obs1, frame='f2')], mode='legacy') == '判定不能'
    # Improved adaptive_v8 confirms high-confidence match in 1 image and skips 2nd inference
    assert a.classify(rows, [staff_obs1], mode='adaptive_v8') == '職員'
    assert a.needs_second_inference(rows, [staff_obs1], mode='adaptive_v8') is False

    # Similar color/garment (blue shirt vs navy polo shirt) is moderate -> requests 2nd image, confirms on 2nd
    mod_obs1 = dict(
        track=2, frame='f3', clear=True, aspect=0.45,
        features=dict(
            upper_color='blue', upper_type='shirt', inner_color='unknown',
            lower_color='black', lower_type='pants', posture='standing',
            upper_features=[], accessories=[], carried_items=[],
            visible_body_parts=['torso'], uncertain_features=[],
        ),
    )
    mod_obs2 = dict(mod_obs1, frame='f4')
    assert a.classify(rows, [mod_obs1], mode='adaptive_v8') == '判定不能'
    assert a.needs_second_inference(rows, [mod_obs1], mode='adaptive_v8') is True
    assert a.classify(rows, [mod_obs1, mod_obs2], mode='adaptive_v8') == '職員'

    # Non-staff resident (white cardigan + beige pants) must NOT be falsely passed as staff
    resident_obs = dict(
        track=3, frame='f5', clear=True, aspect=0.45,
        features=dict(
            upper_color='white', upper_type='cardigan', inner_color='unknown',
            lower_color='beige', lower_type='pants', posture='standing',
            upper_features=[], accessories=[], carried_items=[],
            visible_body_parts=['torso'], uncertain_features=[],
        ),
    )
    assert a.classify(rows, [resident_obs], mode='adaptive_v8') == '非職員'


@pytest.mark.parametrize('cause', ['lost', 'hold', 'stale', 'bad', 'missing'])
def test_no_blind_approach(corridor_world, cause):
    r = CorridorRun(corridor_world)
    r.f.action_client.accept()
    r.f.corridor_threshold = 2.
    dist = dict(D, age=1.) if cause == 'stale' else D
    proposal = dict(action=cause if cause in ('lost', 'hold') else 'match', threshold=2., distance=dist)
    if cause == 'bad':
        proposal.update(threshold=1.)
    r.advance()
    r.message('observation', sequence=1, capture=r.c.t, event=f'{r.camera}_1',
              present=cause != 'lost', corridor=None if cause == 'missing' else proposal)
    assert r.f.phase == 'fault' and not r.releases()


def test_supervised_sequence_with_fake_transport(corridor_world):
    r = CorridorRun(corridor_world)
    h = r.f.action_client.accept()
    r.f.corridor_threshold = 2.
    for action in ['clear', 'far', 'match', 'match', 'match', 'stop']:
        r.advance()
        r.seq += 1
        r.message('observation', sequence=r.seq, capture=r.c.t, event=f'{r.camera}_{r.seq}',
                  present=action != 'clear', corridor=dict(action=action, threshold=2.,
                  distance=dict(D, m=3 if action == 'far' else 1.8)))
        assert r.f.phase == ('stopping' if action == 'stop' else 'running')
    r.hold(h)
    r.resume()
    assert r.f.index == 0 and r.releases() == 1


@pytest.mark.parametrize('verdict,action', [('職員', 'match'), ('判定不能', 'stop'), ('非職員', 'stop')])
def test_policy(verdict, action):
    p = dict(track=1, priority=False)
    assert policy.decide([p], D, verdict, False, 2) == action
    assert policy.decide([p, p], D, verdict, False, 2) == 'hold'
    assert policy.decide([p], None, verdict, False, 2) == 'hold'
    assert policy.decide([dict(p, priority=True)], None, verdict, False, 2) == 'priority'
    # Natural pass-through after staff match returns 'clear', whereas unmatched missing returns 'lost'
    assert policy.decide([], None, '判定不能', True, 2, passed_match=True) == 'clear'
    assert policy.decide([], None, '判定不能', True, 2, passed_match=False) == 'lost'


def held():
    return dict(phase='held', event='e', window='w', area_ack=True, area_session=1,
                timing=dict(event_id='e', nav2_terminal=9, stationary_confirmed=9.5),
                sent=10, trial_mode='supervised', interaction_safe=True, manual_hold=False)


def test_audio_requires_proof(tmp_path):
    rt = runtime.Runtime(tmp_path, CFG)
    calls = []
    rt.audio.capture = lambda *args: calls.append('capture')
    wait = threading.Event()
    rt.audio.process = lambda *args: wait.wait(3)
    rt.intent, rt.track, rt.distance, rt.last = 'stop', 1, D, 10.
    rt.pending.append(('e', 1, 'stop', D))
    for patch in [dict(sent=8), dict(area_ack=False), dict(manual_hold=True), dict(interaction_safe=False),
                  dict(phase='stopping'), dict(timing={}), dict(trial_mode='mock')]:
        rt.tick(dict(held(), **patch), 10.1)
    assert rt.audio.job is None
    rt.tick(held(), 10.1)
    rt.audio.job.join(1)
    rt.tick(held(), 10.2)
    rt.tick(dict(held(), window='new'), 10.3)
    assert calls == ['capture'] and not rt.audio.blocked() and rt.audio.worker.is_alive()
    wait.set()


def test_delayed_gemma(tmp_path):
    wait = threading.Event()

    def slow(*args):
        wait.wait(3)
        return dict(schema_ok=False)

    rt = runtime.Runtime(tmp_path, CFG, infer=slow)
    rt.rows = [{}]
    rt.scan = lambda t: (t, points(3.2))
    frame = np.random.default_rng(1).integers(0, 225, (480, 640, 3), dtype=np.uint8)
    box = NS(x1=250, y1=40, x2=410, y2=390, confidence=.8)

    def view(n, seen=True):
        return rt.observe(str(n), n*.1, frame, NS(boxes=[box] if seen else [], count=int(seen),
                          detected=seen), n*.1, dict(phase='running'))['action']

    assert view(1) == 'far' and rt.busy
    rt.scan = lambda t: (t, points())
    assert view(2) == 'stop'
    assert view(3, False) == 'lost'
    wait.set()
    for _ in range(100):
        if not rt.results.empty():
            break
        time.sleep(.01)
    assert view(4) == 'stop' and not rt.samples and not rt.busy


def test_anker():
    assert interaction.anker({SOURCE: INFO}) == SOURCE
    for src in [{}, {'C920': INFO}, {SOURCE: dict(INFO, mute=True)},
                {SOURCE: INFO, SOURCE[:-1] + '4': INFO}]:
        with pytest.raises(ValueError):
            interaction.anker(src)


def test_order_and_error(tmp_path):
    calls = []
    player = NS(preflight=lambda: None, start=lambda: calls.append('start'),
                poll=lambda: True, close=lambda: calls.append('closed'))

    def audio(folder, cfg, rows, *args):
        assert rows[-1]['planned_end_s'] == 20 and cfg['mic'] == SOURCE
        calls.append('audio')
        raise OSError('disconnected')

    devices = NS(sources=lambda: {SOURCE: INFO}, audio=audio)

    def capture(*args):
        interaction.play_record(*args, player=player, devices=devices)

    e = interaction.Encounter(tmp_path, CFG, lambda *a, **kw: None, capture)
    e.update('key', True, True)
    e.job.join(2)
    assert calls == ['start', 'closed', 'audio'] and e.blocked() and 'disconnected' in e.error


def test_minor_clipping_warning_and_resume_decoupling(tmp_path):
    events = []
    player = NS(preflight=lambda: None, start=lambda: None, poll=lambda: True, close=lambda: None)

    def audio_clip(folder, cfg, rows, *args):
        return dict(seconds=20, ok=False, clipped=3, clip_ratio=0.0001, reason='clipped')

    devices = NS(sources=lambda: {SOURCE: INFO}, audio=audio_clip)
    lease = interaction.StopLease(time.monotonic() + 5)
    interaction.play_record(
        tmp_path, lease, lambda label, **kw: events.append((label, kw)),
        player=player, devices=devices, volume_percent=55,
    )
    assert any(lbl == '声かけ開始' and kw['volume_percent'] == 55 for lbl, kw in events)
    assert any(lbl == '録音品質警告' for lbl, _ in events)

    # Audio device error with block_resume_on_audio_error=False does NOT permanently block resume
    cfg_nonblock = dict(CFG, block_resume_on_audio_error=False)
    e = interaction.Encounter(
        tmp_path, cfg_nonblock, lambda *a, **kw: None,
        capture=lambda *a: (_ for _ in ()).throw(OSError('mic glitch')),
    )
    e.update('key', True, True)
    e.job.join(2)
    assert e.error and not e.blocked()


def test_parallel_two_stream_audio_and_echo_guard(tmp_path):
    # Stream A fires on_staff_ready before ASR and never waits for ASR
    raw = tmp_path / 'audio.wav'
    speech.write(raw, np.zeros(320000))
    order = []
    result = speech.process(
        tmp_path, dict(input='raw', model='small', asr_dir=tmp_path, run_asr=False),
        lambda label, **kw: order.append(label),
        on_staff_ready=lambda folder, path, wins: order.append(f'notify:{path.name}'),
    )
    assert result['staff_ready'] is True and 'notify:staff.wav' in order and not result['errors']

    # Stream B suppresses robot self-speech and segments subsequent resident utterance
    stream_b = speech.RealtimeVADStream(
        enabled=True, rms_threshold=0.02, min_speech_s=0.2, end_silence_s=0.3,
        asr_fn=lambda pcm: 'トイレに行きたいです',
    )
    tee = speech.ParallelAudioTee(target_samples=16000, stream_b=stream_b)
    loud = (np.ones(1600, dtype=np.int16) * 5000).tobytes()
    quiet = np.zeros(1600, dtype=np.int16).tobytes()

    # Robot speaking (t=10.0..11.0): suppressed by echo guard
    stream_b.mute_for(1.0, now=10.0)
    for k in range(5):
        tee.feed_bytes(loud, now=10.1 + k * 0.1)
    assert not stream_b.utterances

    # Resident speaking after echo guard (t=11.5..12.3), then silence
    for k in range(4):
        tee.feed_bytes(loud, now=11.5 + k * 0.1)
    for k in range(4):
        tee.feed_bytes(quiet, now=12.0 + k * 0.1)
    out_dir = tmp_path / 'tee_out'
    out_dir.mkdir()
    tee.finalize_raw(out_dir)
    assert (out_dir / 'audio.wav').is_file()
    assert len(stream_b.utterances) == 1 and stream_b.utterances[0]['intent'] == 'toilet'


def test_close(tmp_path):
    def capture(folder, cancel, *args):
        assert cancel.wait(2)
    e = interaction.Encounter(tmp_path, CFG, lambda *a, **kw: None, capture)
    e.update('key', True, True)
    e.close()
    assert e.error and not e.job.is_alive()


def test_post_failure(tmp_path, monkeypatch):
    raw = tmp_path / 'audio.wav'
    speech.write(raw, np.zeros(320000))
    original = raw.read_bytes()

    def fail(*args):
        raise ValueError('failed')

    monkeypatch.setattr(speech, 'adaptive', fail)
    result = speech.process(tmp_path, dict(input='raw', model='small', asr_dir=tmp_path), lambda *a, **kw: None)
    assert len(result['errors']) == 2 and result['unrecognized'] and raw.read_bytes() == original
    assert (tmp_path / 'transcript.json').is_file()


def test_no_site_approval(tmp_path):
    f = tmp_path / 'conf'
    f.write_text('{}')
    with pytest.raises(ValueError):
        bridge.config(f)


def test_matching_track_natural_exit_without_fault(tmp_path):
    features = dict(upper_color='blue', upper_type='shirt', inner_color='white', lower_color='navy',
                    lower_type='pants', posture='standing', upper_features=['red star'],
                    accessories=[], carried_items=[], visible_body_parts=['torso'], uncertain_features=[])
    rt = runtime.Runtime(tmp_path, CFG, infer=lambda *_: dict(schema_ok=True, json_ok=True, features=features))
    rt.rows = [dict(upper_color='blue', upper_type='shirt', distinct='red star')]
    rt.scan = lambda t: (t, points(3.2))
    frame = np.random.default_rng(1).integers(0, 225, (480, 640, 3), dtype=np.uint8)
    box = NS(x1=250, y1=40, x2=410, y2=390, confidence=.8)
    obs = NS(boxes=[box], count=1, detected=True)
    # 1st frame triggers inference -> high-confidence match confirms on 2nd frame without needing a 2nd Gemma call!
    assert rt.observe('1', 0.0, frame, obs, 0.0, dict(phase='running'))['action'] == 'far'
    for _ in range(100):
        if not rt.busy or not rt.results.empty():
            break
        time.sleep(.01)
    assert rt.observe('2', 0.1, frame, obs, 0.1, dict(phase='running'))['action'] == 'match'
    rt.scan = lambda t: (t, points())
    assert rt.observe('3', 0.2, frame, obs, 0.2, dict(phase='running'))['action'] == 'match'
    assert not rt.audio.job
    # Passing the matched staff member naturally exits to 'clear' (no emergency 'lost' fault!)
    assert rt.observe('4', 0.3, frame, NS(boxes=[], count=0, detected=False), 0.3, dict(phase='running'))['action'] == 'clear'
    assert rt.verdict == '判定不能'


def test_expired_stop_proof_blocks_audio(tmp_path):
    lease = interaction.StopLease(time.monotonic() - 1)
    player = NS(preflight=lambda: None, close=lambda: None, start=lambda: pytest.fail('playback'))
    devices = NS(sources=lambda: {SOURCE: INFO})
    with pytest.raises(RuntimeError, match='失効'):
        interaction.play_record(tmp_path, lease, lambda *args: None, player=player, devices=devices)


def test_matched_staff_midframe_drop_vs_genuine_pass(tmp_path):
    features = dict(upper_color='blue', upper_type='shirt', inner_color='white', lower_color='navy',
                    lower_type='pants', posture='standing', upper_features=['red star'],
                    accessories=[], carried_items=[], visible_body_parts=['torso'], uncertain_features=[])
    rt = runtime.Runtime(tmp_path, CFG, infer=lambda *_: dict(schema_ok=True, json_ok=True, features=features))
    rt.rows = [dict(upper_color='blue', upper_type='shirt', distinct='red star')]
    rt.scan = lambda t: (t, points(3.2))  # 3.0 m from camera (far!)
    frame = np.random.default_rng(1).integers(0, 225, (480, 640, 3), dtype=np.uint8)
    center_box = NS(x1=250, y1=40, x2=410, y2=390, confidence=.8)  # cx=0.515, not near edge
    obs = NS(boxes=[center_box], count=1, detected=True)
    assert rt.observe('1', 0.0, frame, obs, 0.0, dict(phase='running'))['action'] == 'far'
    for _ in range(100):
        if not rt.busy or not rt.results.empty():
            break
        time.sleep(.01)
    assert rt.observe('2', 0.1, frame, obs, 0.1, dict(phase='running'))['action'] == 'match'
    # Sudden YOLO drop while staff is still centered at 3.0 m must NOT be treated as pass-through
    assert rt.observe('3', 0.2, frame, NS(boxes=[], count=0, detected=False), 0.2, dict(phase='running'))['action'] == 'lost'


def test_runtime_temporary_loss_guard_and_response_escalation(tmp_path):
    cfg = dict(CFG, max_hold_s=0.5)
    rt = runtime.Runtime(tmp_path, cfg)
    rt.scan = lambda t: (t, [])  # no LiDAR points -> 'hold'
    frame = np.random.default_rng(2).integers(0, 225, (480, 640, 3), dtype=np.uint8)
    box = NS(x1=250, y1=40, x2=410, y2=390, confidence=.8)
    obs = NS(boxes=[box], count=1, detected=True)
    r1 = rt.observe('1', 10.0, frame, obs, 10.0, dict(phase='running'))
    assert r1['action'] == 'hold' and r1['loss_state'] == 'safe_hold'
    assert policy.response(r1, True, rt.threshold, 0.02, hold_mode='stop') == 'stop'
    # After exceeding max_hold_s, loss_state escalates to 'fault' even under hold_mode='stop'
    r2 = rt.observe('2', 10.7, frame, obs, 10.7, dict(phase='running'))
    assert r2['action'] == 'hold' and r2['loss_state'] == 'fault'
    assert policy.response(r2, True, rt.threshold, 0.02, hold_mode='stop') == 'fault'


def test_production_play_record_wires_parallel_audio_tee(tmp_path):
    events = []
    player = NS(preflight=lambda: None, start=lambda: None, poll=lambda: True, close=lambda: None)

    def audio_with_pcm(folder, cfg, rows, stop, update, *, on_pcm=None):
        assert on_pcm is not None
        loud = (np.ones(1600, dtype=np.int16) * 6000).tobytes()
        quiet = np.zeros(1600, dtype=np.int16).tobytes()
        for _ in range(5):
            on_pcm(loud)
        for _ in range(8):
            on_pcm(quiet)
        return dict(seconds=20, ok=True)

    devices = NS(sources=lambda: {SOURCE: INFO}, audio=audio_with_pcm)
    lease = interaction.StopLease(time.monotonic() + 5)
    interaction.play_record(
        tmp_path, lease, lambda label, **kw: events.append((label, kw)),
        player=player, devices=devices, cfg=dict(stream_b_enabled=True),
    )
    end_ev = [kw for lbl, kw in events if lbl == '録音終了']
    assert end_ev and end_ev[-1]['stream_b_utterances'] == 1


def test_stream_b_whisper_wiring(tmp_path, monkeypatch):
    seen_wavs = []

    def fake_transcribe(wav_path, cfg):
        seen_wavs.append((wav_path.name, cfg['model'], wav_path.stat().st_size))
        return dict(text='トイレに行きたいです', segments=[], inference_s=0.1)

    monkeypatch.setattr(speech, 'transcribe', fake_transcribe)
    events = []
    player = NS(preflight=lambda: None, start=lambda: None, poll=lambda: True, close=lambda: None)

    def audio_with_pcm(folder, cfg, rows, stop, update, *, on_pcm=None):
        loud = (np.ones(1600, dtype=np.int16) * 6000).tobytes()
        quiet = np.zeros(1600, dtype=np.int16).tobytes()
        for _ in range(5):
            on_pcm(loud)
        for _ in range(8):
            on_pcm(quiet)
        return dict(seconds=20, ok=True)

    devices = NS(sources=lambda: {SOURCE: INFO}, audio=audio_with_pcm)
    lease = interaction.StopLease(time.monotonic() + 5)
    interaction.play_record(
        tmp_path, lease, lambda label, **kw: events.append((label, kw)),
        player=player, devices=devices,
        cfg=dict(stream_b_enabled=True, asr_dir=str(tmp_path), model='small'),
    )
    deadline = time.monotonic() + 2.0
    while len(seen_wavs) < 1 and time.monotonic() < deadline:
        time.sleep(0.02)
    assert len(seen_wavs) == 1 and seen_wavs[0][1] == 'small' and seen_wavs[0][2] > 44
    utt = [kw for lbl, kw in events if lbl == '発話区間暫定処理']
    assert len(utt) == 1 and utt[0]['text'] == 'トイレに行きたいです' and utt[0]['intent'] == 'toilet'


def test_local_vlm_accepts_lm_link_remote_vision_and_rejects_non_vision():
    from vision_lab import local_vlm

    loaded = [
        dict(
            identifier="kotantu-gemma-4-e2b-it-qat",
            modelKey="gemma-4-e2b-it-qat",
            deviceIdentifier="2fabf097427fa87308d1ee69bb1034b4",
            vision=True,
            quantization=dict(name="Q4_0", bits=4),
        ),
        dict(
            identifier="sirius-gemma-novision",
            modelKey="gemma-4-e2b-it-qat",
            deviceIdentifier="86a42756b5bdea277c5c280ae09aa92a",
            vision=False,
            quantization=dict(name="Q4_0", bits=4),
        ),
        dict(
            identifier="local-gemma-4-e2b",
            modelKey="google/gemma-4-e2b",
            deviceIdentifier=None,
            vision=True,
            quantization=dict(name="Q4_K_M", bits=4),
        ),
    ]
    row = local_vlm.local_model("kotantu-gemma-4-e2b-it-qat", models=loaded)
    assert row["deviceIdentifier"] == "2fabf097427fa87308d1ee69bb1034b4"
    assert row["vision"] is True

    # Must reject vision=false model (sirius-jazzy-nuc gemma-4-e2b-it-qat)
    try:
        local_vlm.local_model("sirius-gemma-novision", models=loaded)
        assert False, "should reject vision=false"
    except ValueError as exc:
        assert "vision=false" in str(exc)

    # Must reject remote when allow_remote=False
    try:
        local_vlm.local_model("kotantu-gemma-4-e2b-it-qat", allow_remote=False, models=loaded)
        assert False, "should reject remote when allow_remote=False"
    except ValueError:
        pass

    # Must NOT silently fall back to local CPU when requested LM Link ID is absent
    try:
        local_vlm.local_model("missing-remote-gemma", models=loaded)
        assert False, "should not fall back to local CPU"
    except ValueError as exc:
        assert "ローカルCPUへ自動切替はしません" in str(exc)


def test_v8_to_care_features_mapping():
    from vision_lab import local_vlm

    v8_out = {
        "person": {"apparent_age": {"value": "adult", "confidence": "medium"}},
        "head": {"headwear_type": {"value": "none", "confidence": "high"}},
        "par_attributes": {
            "upper_color": {"value": "navy", "confidence": "high"},
            "upper_secondary_color": {"value": "unknown", "confidence": "low"},
            "upper_pattern": {"value": "solid", "confidence": "high"},
            "upper_type": {"value": "polo_shirt", "confidence": "high"},
            "lower_color": {"value": "black", "confidence": "high"},
            "lower_secondary_color": {"value": "unknown", "confidence": "low"},
            "lower_pattern": {"value": "solid", "confidence": "high"},
            "lower_type": {"value": "pants", "confidence": "high"},
        },
        "visibility": {"body_visible": "full_body"},
    }
    mapped = local_vlm.v8_to_care_features(v8_out)
    assert local_vlm.valid(mapped)
    assert mapped["upper_color"] == "navy"
    assert mapped["upper_type"] == "polo_shirt"
    assert mapped["lower_color"] == "black"
    assert mapped["posture"] == "unknown"


def test_night_enhancement_methods_and_html_report(tmp_path):
    import numpy as np
    import eval_night_enhancement_devpc as neh

    img = np.full((120, 160, 3), (18, 22, 26), dtype=np.uint8)
    img[30:90, 50:110] = (40, 45, 55)
    for m in neh.ENHANCERS:
        out = neh.apply_enhancement(img, m)
        assert out.shape == img.shape and out.dtype == np.uint8
        qm = neh.image_metrics(out, img)
        assert "l_mean" in qm and "delta_chroma_vs_raw" in qm

    html_path = tmp_path / "report.html"
    samples = [dict(sample_id="s1", light="弱", pose="standing", distance_m=1.8, take="t1", image=img)]
    res = neh.build_staff_visual_html(samples, html_path, max_scenes=1)
    assert html_path.is_file()
    txt = html_path.read_text(encoding="utf-8")
    assert "数値だけで" in txt
    assert res["scenes_rendered"] == 1


def test_extract_projection_clusters_and_verify_script_fault_isolation(tmp_path):
    from pathlib import Path
    from corridor.policy import extract_projection_clusters, projection_debug
    import verify_corridor_on_devpc as vdev

    # 2 leg-like clusters at 1.2m
    pts = [(1.4, -0.10 + i * 0.015, 0.11) for i in range(6)] + [(1.42, 0.15 + i * 0.015, 0.11) for i in range(6)]
    status, hits, edges, saw = extract_projection_clusters({'camera': {}}, (480, 640, 3), (180, 20, 460, 470), (0.0, pts))
    assert status == 'ok' and len(hits) == 2 and saw is True
    hit_dbg, reason = projection_debug({'camera': {}}, (480, 640, 3), (180, 20, 460, 470), (0.0, pts), 0.0, 0.0)
    assert hit_dbg is not None and reason == 'ok_merged_legs'

    # End-to-end CLI invocation with fault isolation: uniform succeeds even if gemma_lmlink has no model
    res_dir = tmp_path / "results"
    out_json = tmp_path / "combined.json"
    vdev.main([
        "--repo", str(Path(__file__).resolve().parents[1]),
        "--tasks", "uniform,gemma_lmlink",
        "--results-dir", str(res_dir),
        "--out", str(out_json),
    ])
    assert (res_dir / "uniform_modes.json").is_file()
    assert out_json.is_file()


def test_eval_night_enhancement_cli_end_to_end_fault_isolation(tmp_path):
    from pathlib import Path
    import csv, json
    import cv2
    import numpy as np
    import eval_night_enhancement_devpc as neh

    # Build a tiny synthetic 12/23-like video + n.csv
    take_dir = tmp_path / "session" / "take_weak_standing"
    take_dir.mkdir(parents=True)
    vid_path = take_dir / "video.avi"
    writer = cv2.VideoWriter(str(vid_path), cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (160, 120))
    frame = np.full((120, 160, 3), (20, 24, 28), dtype=np.uint8)
    frame[25:95, 50:110] = (45, 50, 60)
    for _ in range(5):
        writer.write(frame)
    writer.release()

    det_csv = tmp_path / "n.csv"
    with det_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["video", "frame", "d", "method", "boxes"])
        for i in range(5):
            w.writerow(["0", str(i), "1.8", "raw", json.dumps([[50, 25, 110, 95, 0.85, 0]])])

    res_dir = tmp_path / "results"
    html_out = tmp_path / "report.html"
    out_json = tmp_path / "enh.json"
    neh.main([
        "--repo", str(Path(__file__).resolve().parents[1]),
        "--tasks", "enh_yolo,enh_gemma,enh_staff_compare,enh_load,enh_html",
        "--results-dir", str(res_dir),
        "--session-1223", str(tmp_path / "session"),
        "--detections-1223", str(det_csv),
        "--html-out", str(html_out),
        "--out", str(out_json),
    ])
    assert (res_dir / "enh_staff_compare.json").is_file()
    assert (res_dir / "enh_load.json").is_file()
    assert (res_dir / "enh_html_summary.json").is_file()
    assert html_out.is_file()
    assert "数値だけで" in html_out.read_text(encoding="utf-8")


def test_projection_fg_occludes_far_background_but_rejects_near_competitor():
    from corridor.policy import projection_debug

    # Exact eval|d=1.0m geometry: centered person at x=1.25 (m=1.05m, 25 pts, width ~0.40m)
    # + far background wall at x=3.89 (m=3.69m, 12 pts) peeking near right box edge
    person_pts = [(1.25, -0.18 + i * 0.016, 0.11) for i in range(25)]
    bg_wall_pts = [(3.89, -0.95 + i * 0.025, 0.11) for i in range(12)]
    box = (250.0, 1.0, 508.0, 479.0)
    hit, reason = projection_debug({'camera': {}}, (480, 640, 3), box, (0.0, person_pts + bg_wall_pts), 0.0, 0.0)
    assert hit is not None and reason == 'ok_fg_occludes_bg'
    assert abs(hit['m'] - 1.05) < 0.05

    # Safety check: competing object only 0.75m behind (< 1.50m) MUST still reject as multi_cluster
    near_comp = [(2.00, -0.45 + i * 0.02, 0.11) for i in range(12)]
    hit2, reason2 = projection_debug({'camera': {}}, (480, 640, 3), box, (0.0, person_pts + near_comp), 0.0, 0.0)
    assert hit2 is None and reason2 == 'multi_cluster'


def test_local_vlm_ttl_cache_and_invalidation(monkeypatch):
    import subprocess
    from vision_lab import local_vlm

    calls = []
    def fake_check_output(cmd, timeout=12):
        calls.append(cmd)
        return b'[{"identifier":"kotantu-gemma-4-e2b-it-qat","modelKey":"gemma-4-e2b-it-qat","deviceIdentifier":"2fab","vision":true}]'

    monkeypatch.setattr(subprocess, "check_output", fake_check_output)
    local_vlm.invalidate_model_cache()
    m1 = local_vlm.resolve_model("kotantu-gemma-4-e2b-it-qat")
    m2 = local_vlm.resolve_model("kotantu-gemma-4-e2b-it-qat")
    assert m1["identifier"] == m2["identifier"]
    assert len(calls) == 1
    local_vlm.invalidate_model_cache()
    _ = local_vlm.resolve_model("kotantu-gemma-4-e2b-it-qat")
    assert len(calls) == 2


def test_staff_notification_gamma_only_brightens_dark_frames():
    import numpy as np
    from corridor.runtime import apply_staff_notification_gamma

    dark = np.full((60, 80, 3), (20, 25, 30), dtype=np.uint8)
    out_dark = apply_staff_notification_gamma(dark, gamma=0.50)
    assert float(out_dark.mean()) > float(dark.mean()) + 30.0

    bright = np.full((60, 80, 3), (140, 145, 150), dtype=np.uint8)
    out_bright = apply_staff_notification_gamma(bright, gamma=0.50)
    assert np.array_equal(out_bright, bright)


# =============================================================================
# v9 End-to-End Integration Tests (Non-ROS, Simulated Clock)
# =============================================================================

class _SimClock:
    def __init__(self, start=100.0):
        self.t = float(start)

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += float(dt)
        return self.t


def _make_wav(path, duration_s=0.1, rate=16000):
    import wave
    n = int(rate * duration_s)
    pcm = np.zeros(n, dtype='<i2')
    with wave.open(str(path), 'wb') as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        wf.writeframes(pcm.tobytes())
    return path


def _make_dark_frame():
    rng = np.random.default_rng(7)
    frame = rng.integers(0, 225, (480, 640, 3), dtype=np.uint8)
    return frame


def test_e2e_staff_match_continues_patrol_without_stop(tmp_path):
    clk = _SimClock(100.0)
    sent = []
    staff_features = dict(upper_color='navy', upper_type='polo', inner_color='white', lower_color='beige',
                          lower_type='pants', posture='standing', upper_features=['facility logo'],
                          accessories=[], carried_items=[], visible_body_parts=['torso'], uncertain_features=[])
    rt = runtime.Runtime(
        tmp_path, dict(CFG, target_m=1.0, distance_ref='bumper', speed_m_s=0.90),
        infer=lambda *_: dict(schema_ok=True, json_ok=True, features=staff_features),
        notifier=lambda p, attachments=None: (sent.append(p), dict(accepted=True, receipt_id='r-match'))[1],
        clock=clk,
    )
    rt.rows = [dict(upper_color='navy', upper_type='polo', distinct='facility logo')]
    rt.scan = lambda t: (t, points(3.5))
    frame = _make_dark_frame()
    box = NS(x1=240, y1=40, x2=420, y2=400, confidence=0.9)

    out1 = rt.observe('e1', clk(), frame, NS(boxes=[box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert out1['action'] == 'far' and rt.busy
    for _ in range(100):
        if not rt.results.empty():
            break
        time.sleep(0.01)
    clk.advance(0.1)
    rt.scan = lambda t: (t, points(3.2))
    out2 = rt.observe('e2', clk(), frame, NS(boxes=[box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert out2['action'] == 'match'
    assert policy.response(out2, True, rt.threshold, 0.05) == 'continue'
    assert sent == [] and rt.audio.job is None


def test_e2e_normal_encounter_full_lifecycle_and_reset(tmp_path):
    clk = _SimClock(200.0)
    sent_payloads = []
    asr_gate = threading.Event()
    stream_a_notified = threading.Event()

    def fake_notifier(payload, attachments=None):
        sent_payloads.append((dict(payload), dict(attachments or {})))
        stream_a_notified.set()
        return dict(accepted=True, receipt_id=f'rcpt-{len(sent_payloads)}')

    def fake_capture(folder, stop, emit):
        _make_wav(folder / 'audio.wav', duration_s=20.0)
        emit('録音終了', quality=dict(ok=True, seconds=20))

    def fake_process(folder, cfg, report, on_staff_ready=None, on_staff_failed=None):
        staff_wav = _make_wav(folder / 'staff.wav', duration_s=20.0)
        if on_staff_ready:
            on_staff_ready(folder, staff_wav, [[1.0, 3.0]])
        # Simulate slow Stream B / ASR still running after Stream A already triggered notification
        asr_gate.wait(2.0)
        report('暫定認識', text='テスト発話', unrecognized=False)

    non_staff = dict(upper_color='red', upper_type='sweater', inner_color='white', lower_color='black',
                     lower_type='pants', posture='standing', upper_features=[],
                     accessories=[], carried_items=[], visible_body_parts=['torso'], uncertain_features=[])
    cfg = dict(CFG, target_m=1.0, distance_ref='bumper', speed_m_s=0.90, resume_wait_s=60.0)
    rt = runtime.Runtime(tmp_path, cfg, infer=lambda *_: dict(schema_ok=True, json_ok=True, features=non_staff),
                         notifier=fake_notifier, clock=clk)
    rt.rows = [dict(name='staff_a', upper_color='navy', upper_type='polo')]
    rt.locate = lambda: dict(x=1.2, y=3.4, ros_ns=123456789)
    rt.audio.capture = fake_capture
    rt.audio.process = fake_process

    frame = _make_dark_frame()
    box = NS(x1=240, y1=40, x2=420, y2=400, confidence=0.9)

    # 1. Approach at 3.5m -> capture approach image + Gemma inference
    rt.scan = lambda t: (t, points(3.5))
    out1 = rt.observe('ev-far', clk(), frame, NS(boxes=[box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert out1['action'] == 'far'
    from pathlib import Path
    assert rt.best_person_path and Path(rt.best_person_path).is_file()
    assert rt.best_staff_image_path and Path(rt.best_staff_image_path).is_file()
    saved_raw = Path(rt.best_person_path)
    saved_staff = Path(rt.best_staff_image_path)

    for _ in range(100):
        if not rt.results.empty():
            break
        time.sleep(0.01)

    # 2a. Still at 3.0m -> collect Gemma result -> non-staff verdict
    clk.advance(0.1)
    rt.scan = lambda t: (t, points(3.0))
    out_mid = rt.observe('ev-mid', clk(), frame, NS(boxes=[box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert out_mid['action'] == 'far' and rt.verdict == '非職員'

    # 2b. Reach stop threshold -> stop
    clk.advance(0.1)
    rt.scan = lambda t: (t, points(1.2))
    out2 = rt.observe('ev-stop', clk(), frame, NS(boxes=[box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert out2['action'] == 'stop' and rt.verdict == '非職員'

    # 3. Confirmed stop -> voice + 20s recording -> Stream A notifies BEFORE ASR finishes
    clk.advance(0.1)
    st_held = dict(held(), event='ev-stop', sent=clk(),
                   timing=dict(event_id='ev-stop', nav2_terminal=clk() - 0.2, stationary_confirmed=clk() - 0.1))
    rt.tick(st_held, clk())
    rt.audio.job.join(2.0)
    try:
        assert stream_a_notified.wait(2.0), 'Stream A must notify even while ASR is still blocked'
        for _ in range(100):
            if rt.notified_at is not None:
                break
            time.sleep(0.01)
        assert rt.audio.worker.is_alive(), 'ASR worker should still be running when notification fired'
        assert len(sent_payloads) == 1
        payload, attachments = sent_payloads[0]
        assert payload['notification_type'] == 'normal'
        assert payload['audio_status'] == 'ok' and payload['audio_ref'] == 'staff.wav'
        assert payload['staff_image_ref'] == saved_staff.name
        assert payload['raw_image_ref'] == saved_raw.name and '/' not in payload['raw_image_ref']
        assert 'transcript' not in payload and 'text' not in payload
        assert payload['position'] == dict(x=1.2, y=3.4, ros_ns=123456789)
        assert rt.notified_at is not None
    finally:
        asr_gate.set()
        if rt.audio.worker:
            rt.audio.worker.join(2.0)

    # 4. 59s after notification -> NOT yet requested; 60s -> requested once
    clk.advance(59.0)
    rt.last = clk()
    rt.tick(dict(st_held, sent=clk()), clk())
    assert rt.requested is None

    clk.advance(1.5)
    rt.last = clk()
    rt.tick(dict(st_held, sent=clk()), clk())
    assert rt.requested == ('ev-stop', 'w', 1)

    # 5. Confirmed resume (resuming -> running) resets encounter state WITHOUT deleting files
    prev_gen = rt.encounter_gen
    clk.advance(0.5)
    rt.tick(dict(st_held, phase='resuming', sent=clk()), clk())
    clk.advance(0.5)
    rt.tick(dict(st_held, phase='running', sent=clk()), clk())
    assert rt.encounter_gen == prev_gen + 1
    assert rt.notified_at is None and rt.best_person_path is None and rt.best_staff_image_path is None
    assert rt.samples == [] and rt.requested is None
    assert saved_raw.is_file() and saved_staff.is_file()

    # 6. Same person immediately re-detected at same WP -> suppressed (no re-stop, no re-notify)
    clk.advance(0.2)
    rt.scan = lambda t: (t, points(1.2))
    out_again = rt.observe('ev-again', clk(), frame, NS(boxes=[box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert out_again['action'] == 'clear'
    assert len(sent_payloads) == 1

    # 7. Same person transitions to fall suspicion -> NOT suppressed, triggers immediate priority notify
    clk.advance(0.2)
    lying_box = NS(x1=150, y1=260, x2=490, y2=410, confidence=0.85)  # aspect > 2.2
    out_fall = rt.observe('ev-fall', clk(), frame, NS(boxes=[lying_box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert out_fall['action'] == 'priority'
    assert policy.response(out_fall, True, rt.threshold, 0.05) == 'continue'
    assert rt.notifier.wait_idle(2.0)
    assert len(sent_payloads) == 2 and sent_payloads[1][0]['notification_type'] == 'fall_suspect'
    rt.close()


def test_e2e_stream_b_auto_reply_echo_suppression_and_stream_a_continuity(tmp_path):
    clk = _SimClock(50.0)
    events = []
    played = []
    wav_distress = _make_wav(tmp_path / 'zundamon_distress.wav', duration_s=0.2)

    class FakeReplyPlayer:
        def __init__(self, path, vol):
            self.path, self.vol = path, vol
            self.polls = 0
        def preflight(self): pass
        def start(self):
            clk.advance(0.05)
            played.append((self.path, self.vol, clk()))
        def poll(self):
            self.polls += 1
            clk.advance(0.05)
            return self.polls >= 2
        def close(self): pass

    reply_fn_player = interaction.make_reply_player(
        dict(reply_wavs=dict(distress=str(wav_distress))),
        stop=threading.Event(),
        player_factory=FakeReplyPlayer,
        volume_percent=75,
    )
    asr_calls = []
    stream_b = speech.RealtimeVADStream(
        enabled=True,
        min_speech_s=0.1,
        end_silence_s=0.1,
        asr_fn=lambda pcm: (asr_calls.append(len(pcm)), '痛い、助けて')[1],
        reply_player_fn=reply_fn_player,
        echo_tail_s=0.35,
        clock=clk,
        notify=lambda label, **kw: events.append((label, kw)),
    )
    tee = speech.ParallelAudioTee(target_samples=16000, stream_b=stream_b)
    loud = (np.ones(1600, dtype=np.int16) * 6000)
    quiet = np.zeros(1600, dtype=np.int16)

    # Feed user speech + silence -> triggers ASR + VOICEVOX WAV reply + dynamic echo suppression
    for _ in range(2):
        tee.feed_bytes(loud, now=clk()); clk.advance(0.1)
    for _ in range(2):
        tee.feed_bytes(quiet, now=clk()); clk.advance(0.1)
    stream_b.finish()

    assert len(played) == 1 and played[0][0] == str(wav_distress)
    assert any(l == '自己音声抑制記録' for l, _ in events)
    assert any(l == '自動返答再生完了' for l, _ in events)

    # Feed echo during suppress window -> ASR ignores it, but Stream A STILL records every sample!
    echo_now = stream_b.suppress_until - 0.1
    tee.feed_bytes(loud, now=echo_now)
    tee.feed_bytes(quiet, now=echo_now + 0.05)
    stream_b.finish()
    assert len(asr_calls) == 1, 'Self-speech echo must not trigger a second ASR call'

    raw_wav = tee.finalize_raw(tmp_path)
    assert raw_wav.is_file() and tee._count == 6 * 1600


def test_e2e_fall_suspect_priority_continues_patrol_and_no_unconditional_resume(tmp_path):
    clk = _SimClock(300.0)
    sent = []
    gemma_called = []
    rt = runtime.Runtime(
        tmp_path, dict(CFG, target_m=1.0, distance_ref='bumper', speed_m_s=0.90),
        infer=lambda *_: (gemma_called.append(True), dict(schema_ok=True, json_ok=True, features={}))[1],
        notifier=lambda p, attachments=None: (sent.append(p), dict(accepted=True, receipt_id='fall-1'))[1],
        clock=clk,
    )
    rt.rows = [dict(name='staff_a', upper_color='navy')]
    rt.scan = lambda t: (t, points(3.5))
    frame = _make_dark_frame()
    lying_box = NS(x1=140, y1=260, x2=500, y2=400, confidence=0.85)  # aspect = 360/140 = 2.57

    out = rt.observe('f1', clk(), frame, NS(boxes=[lying_box], count=1, detected=True), clk(), dict(phase='running', index=2))
    assert out['action'] == 'priority'
    assert policy.response(out, True, rt.threshold, 0.05) == 'continue'
    assert gemma_called == [], 'Fall suspicion must not wait for or call Gemma'
    assert rt.audio.job is None, 'Fall suspicion must not start voice/20s recording'
    assert rt.notifier.wait_idle(2.0)
    assert len(sent) == 1 and sent[0]['notification_type'] == 'fall_suspect'
    assert sent[0]['audio_status'] == 'not_applicable' and sent[0]['audio_ref'] is None

    # Deduplication: second frame of same fall track does not send duplicate notification
    clk.advance(0.1)
    rt.observe('f2', clk(), frame, NS(boxes=[lying_box], count=1, detected=True), clk(), dict(phase='running', index=2))
    assert len(sent) == 1

    # Already safely stopped (held) + priority does NOT trigger unconditional resume
    rt.phase = 'held'
    assert rt.requested is None and not rt.staff_resume_requested


def test_e2e_notification_failure_blocks_60s_timer_and_retries_safely(tmp_path):
    clk = _SimClock(400.0)
    attempts = []

    def flaky_notifier(payload, attachments=None):
        attempts.append(payload['encounter_id'])
        if len(attempts) == 1:
            return dict(accepted=False, error='server_503')
        return dict(accepted=True, receipt_id='rcpt-retry-ok')

    rt = runtime.Runtime(tmp_path, dict(CFG, resume_wait_s=60.0, notify_retry_interval_s=5.0),
                         notifier=flaky_notifier, clock=clk)
    rt.audio.capture = lambda folder, stop, emit: _make_wav(folder / 'audio.wav', duration_s=20.0)
    rt.audio.process = lambda folder, cfg, report, on_staff_ready=None, on_staff_failed=None: (
        on_staff_ready(folder, _make_wav(folder / 'staff.wav', duration_s=20.0), [])
    )
    rt.intent, rt.track, rt.distance, rt.last = 'stop', 1, D, clk()
    rt.pending.append(('e-flaky', 1, 'stop', D))

    st = dict(held(), event='e-flaky', sent=clk(),
              timing=dict(event_id='e-flaky', nav2_terminal=clk() - 0.2, stationary_confirmed=clk() - 0.1))
    rt.tick(st, clk())
    rt.audio.job.join(2.0)
    rt.audio.worker.join(2.0)
    assert rt.notifier.wait_idle(2.0)

    # First notification failed -> notified_at is None -> 60s timer MUST NOT fire!
    assert len(attempts) == 1 and rt.notified_at is None
    clk.advance(4.0)
    rt.last = clk()
    rt.tick(dict(st, sent=clk()), clk())
    assert rt.notifier.wait_idle(2.0)
    assert rt.notified_at is None and rt.requested is None

    # At +5s retry succeeds -> notified_at set -> 60s timer starts NOW
    clk.advance(2.0)
    rt.last = clk()
    rt.tick(dict(st, sent=clk()), clk())
    assert rt.notifier.wait_idle(2.0)
    assert len(attempts) == 2 and rt.notified_at == clk()
    assert rt.requested is None
    rt.close()

    # 60s after retry acceptance -> resume requested once
    clk.advance(60.1)
    rt.last = clk()
    rt.tick(dict(st, sent=clk()), clk())
    assert rt.requested == ('e-flaky', 'w', 1)

    # Unconfigured HttpStaffNotifier never pretends local log is accepted
    unconf = notify.HttpStaffNotifier(None)
    assert unconf.send(dict(encounter_id='x', notification_type='normal'))['accepted'] is False


def test_e2e_audio_capture_and_processing_failure_still_notifies_and_staff_early_resume(tmp_path):
    clk = _SimClock(500.0)
    sent = []
    rt = runtime.Runtime(
        tmp_path, dict(CFG, block_resume_on_audio_error=False),
        notifier=lambda p, attachments=None: (sent.append(p), dict(accepted=True, receipt_id='err-ok'))[1],
        clock=clk,
    )
    rt.audio.capture = lambda folder, stop, emit: (_ for _ in ()).throw(RuntimeError('mic_disconnected'))
    rt.intent, rt.track, rt.distance, rt.last = 'stop', 1, D, clk()
    rt.pending.append(('e-capfail', 1, 'stop', D))
    st = dict(held(), event='e-capfail', sent=clk(),
              timing=dict(event_id='e-capfail', nav2_terminal=clk() - 0.2, stationary_confirmed=clk() - 0.1))
    rt.tick(st, clk())
    rt.audio.job.join(2.0)
    assert rt.notifier.wait_idle(2.0)

    assert len(sent) == 1
    assert sent[0]['audio_status'] == 'capture_failed'
    assert sent[0]['audio_ref'] is None and sent[0]['audio_error_code'] == 'CAPTURE_FAILED' and 'mic_disconnected' not in sent[0]['audio_error']

    # Staff early resume request works when held and not blocked
    assert rt.request_staff_resume(clk()) is True
    assert rt.staff_resume_requested is True

    # When audio error blocks resume (default True), staff early resume is refused
    rt_blocked = runtime.Runtime(tmp_path / 'b', dict(CFG, block_resume_on_audio_error=True), clock=clk)
    rt_blocked.phase = 'held'
    rt_blocked.audio.error = 'fatal_capture_err'
    assert rt_blocked.request_staff_resume(clk()) is False


def test_e2e_stale_generation_async_gemma_rejected_and_asr_reply_failure_isolated(tmp_path):
    clk = _SimClock(600.0)
    gate = threading.Event()

    def slow_gemma(*_):
        gate.wait(2.0)
        return dict(schema_ok=True, json_ok=True, features=dict(upper_color='navy', upper_type='polo'))

    rt = runtime.Runtime(tmp_path, CFG, infer=slow_gemma, clock=clk)
    rt.rows = [dict(name='staff_a', upper_color='navy', upper_type='polo')]
    rt.scan = lambda t: (t, points(3.5))
    frame = _make_dark_frame()
    box = NS(x1=240, y1=40, x2=420, y2=400, confidence=0.9)

    rt.observe('g1', clk(), frame, NS(boxes=[box], count=1, detected=True), clk(), dict(phase='running', index=1))
    assert rt.busy
    # Simulate patrol resume -> generation increments
    rt.phase = 'resuming'
    rt.tick(dict(phase='running', event='g1', sent=clk()), clk())
    assert rt.encounter_gen == 1
    gate.set()
    for _ in range(100):
        if not rt.results.empty():
            break
        time.sleep(0.01)
    clk.advance(0.1)
    rt.collect(True)
    assert rt.samples == [] and rt.verdict == '判定不能', 'Stale generation Gemma result must be discarded'

    # ASR failure and reply playback failure must not crash RealtimeVADStream or Stream A
    errs = []
    sb_asr_fail = speech.RealtimeVADStream(
        enabled=True, min_speech_s=0.1, end_silence_s=0.1,
        asr_fn=lambda _: (_ for _ in ()).throw(RuntimeError('whisper_crash')),
        notify=lambda l, **kw: errs.append(l), clock=clk,
    )
    sb_play_fail = speech.RealtimeVADStream(
        enabled=True, min_speech_s=0.1, end_silence_s=0.1,
        asr_fn=lambda _: '痛い',
        reply_player_fn=lambda _: (_ for _ in ()).throw(RuntimeError('cvlc_failed')),
        notify=lambda l, **kw: errs.append(l), clock=clk,
    )
    loud = np.ones(1600, dtype=np.int16) * 6000
    quiet = np.zeros(1600, dtype=np.int16)
    for sb in (sb_asr_fail, sb_play_fail):
        for _ in range(2): sb.feed(loud, now=clk()); clk.advance(0.1)
        for _ in range(2): sb.feed(quiet, now=clk()); clk.advance(0.1)
        sb.finish()
    assert '発話区間処理エラー' in errs and '自動返答再生エラー' in errs


def test_e2e_bumper_stop_config_and_four_safety_gates_closed():
    import ast
    from pathlib import Path
    cfg_1m = policy.default_stop_config()
    assert cfg_1m == dict(target_m=1.0, distance_ref='bumper')
    geom = policy.stop_geometry(dict(camera={}, speed_m_s=0.90, latency_s=0.25, brake_m=0.50, error_m=0.15, **cfg_1m))
    assert geom['bumper_request_m'] < geom['camera_request_m']
    with pytest.raises(ValueError):
        policy.default_stop_config(0.2)
    with pytest.raises(ValueError):
        policy.default_stop_config(1.0, distance_ref='camera')

    from pathlib import Path as _Path
    repo_root = _Path(__file__).resolve().parents[1]
    checks = [
        ('desktop/external_patrol.py', 'APPROVED', 'frozenset()'),
        ('desktop/external_patrol.py', 'NORMAL_SPEED_REVIEWED', 'False'),
        ('corridor/bridge.py', 'REVIEWED', 'frozenset()'),
        ('src/care_patrol/care_patrol/thesis_follower.py', 'SUPERVISED_RELEASE_REVIEWED', 'False'),
    ]
    for rel, var, expected in checks:
        tree = ast.parse((repo_root / rel).read_text(encoding='utf-8'))
        val = next(ast.unparse(n.value) for n in tree.body if isinstance(n, ast.Assign)
                   for t in n.targets if isinstance(t, ast.Name) and t.id == var)
        assert val == expected, f'{rel}:{var} must stay {expected}, got {val}'

# =============================================================================
# v10 Step 1 & Step 2 Tests (Real HTTP multipart + SQLite + Async + Safety)
# =============================================================================


def _start_local_staff_server(tmp_path, *, auth_token='test-secret-token', map_yaml=None, retention_days=7):
    from wsgiref.simple_server import make_server, WSGIRequestHandler
    from corridor import staff_server

    class _QuietHandler(WSGIRequestHandler):
        def log_message(self, format, *args):
            pass

    db_path = tmp_path / 'staff_server' / 'notifications.sqlite3'
    media_dir = tmp_path / 'staff_server' / 'media'
    app = staff_server.create_wsgi_app(
        db_path, media_dir,
        auth_token=auth_token,
        map_yaml=map_yaml,
        retention_days=retention_days,
    )
    store = staff_server.StaffNotificationStore(
        db_path, media_dir,
        auth_token=auth_token,
        map_yaml=map_yaml,
        retention_days=retention_days,
    )
    httpd = make_server('127.0.0.1', 0, app, handler_class=_QuietHandler)
    port = httpd.server_address[1]
    thread = threading.Thread(target=httpd.serve_forever, kwargs={'poll_interval': 0.05}, daemon=True)
    thread.start()
    return httpd, thread, store, f'http://127.0.0.1:{port}'


def _http_req(url, *, method='GET', body=None, headers=None):
    from urllib import request as urlreq, error as urlerr
    req = urlreq.Request(url, data=body, headers=headers or {}, method=method)
    try:
        with urlreq.urlopen(req, timeout=3.0) as resp:
            return resp.status, resp.read(), dict(resp.headers)
    except urlerr.HTTPError as exc:
        return exc.code, exc.read(), dict(exc.headers)


def test_v10_http_server_multipart_upload_media_sqlite_and_dedup(tmp_path):
    """Real TCP/HTTP multipart/form-data upload, image/WAV retrieval, SQLite dedup, auth, map, resume."""
    import cv2
    import json as _json
    from corridor import notify

    # Create a real ROS map image (100x80) and YAML
    map_img = np.full((80, 100), 220, dtype=np.uint8)
    cv2.imwrite(str(tmp_path / 'corridor.pgm'), map_img)
    map_yaml = tmp_path / 'corridor.yaml'
    map_yaml.write_text('image: corridor.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\n')

    # Create real staff JPEG (gamma 0.5 preview) and WAV audio
    img_path = tmp_path / 'staff_gamma05.jpg'
    cv2.imwrite(str(img_path), np.full((64, 96, 3), 140, dtype=np.uint8))
    wav_path = _make_wav(tmp_path / 'staff.wav', duration_s=1.0)
    expected_img_bytes = img_path.read_bytes()
    expected_wav_bytes = wav_path.read_bytes()

    token = 'v10-unit-test-token'
    httpd, thread, store, base_url = _start_local_staff_server(
        tmp_path, auth_token=token, map_yaml=map_yaml, retention_days=7,
    )
    try:
        # 1. Unauthenticated POST must be rejected (401)
        bad_notifier = notify.HttpStaffNotifier(f'{base_url}/api/notifications', auth_token='wrong-token')
        payload, _audit = notify.build_staff_notification(
            encounter_id='enc-http-1',
            notification_type='normal',
            position=dict(x=1.0, y=0.5),
            staff_image_path=img_path,
            raw_image_path=img_path,
            audio_path=wav_path,
            audio_status='ok',
        )
        res_unauth = bad_notifier.send(payload, attachments=dict(staff_image_path=img_path, audio_path=wav_path))
        assert res_unauth['accepted'] is False and res_unauth['status_code'] == 401

        # 2. Authenticated real multipart/form-data upload succeeds and persists to SQLite
        notifier = notify.HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=token)
        res_ok = notifier.send(payload, attachments=_audit)
        assert res_ok['accepted'] is True and res_ok['receipt_id']

        # 3. Duplicate retry (e.g. lost response) is deduplicated cleanly in SQLite
        res_dup = notifier.send(payload, attachments=_audit)
        assert res_dup['accepted'] is True and res_dup.get('deduplicated') is True
        assert res_dup['receipt_id'] == res_ok['receipt_id']

        # 4. List API returns 1 persisted notification, map pixel overlay, no local NUC paths or transcript
        st, body, _ = _http_req(f'{base_url}/api/notifications', headers={'X-Care-Token': token})
        assert st == 200
        data = _json.loads(body.decode('utf-8'))
        assert len(data['notifications']) == 1
        item = data['notifications'][0]
        assert item['encounter_id'] == 'enc-http-1'
        assert item['map_pixel'] is not None and item['map_pixel']['in_bounds'] is True
        # x=1.0, origin_x=-1.0, res=0.05 -> px=40; y=0.5, origin_y=-2.0, res=0.05, h=80 -> py=80-1-50=29
        assert item['map_pixel']['px'] == pytest.approx(40.0)
        assert item['map_pixel']['py'] == pytest.approx(29.0)
        raw_text = body.decode('utf-8')
        assert str(tmp_path) not in raw_text
        assert 'transcript' not in item

        # 5. Real image and audio bytes are downloadable via server media endpoints
        st_img, got_img, _ = _http_req(f"{base_url}{item['staff_image_url']}", headers={'X-Care-Token': token})
        assert st_img == 200 and got_img == expected_img_bytes
        st_aud, got_aud, _ = _http_req(f"{base_url}{item['audio_url']}", headers={'X-Care-Token': token})
        assert st_aud == 200 and got_aud == expected_wav_bytes

        # 6. Forbidden keys (transcript / local path) rejected by server
        bad_meta = dict(payload, encounter_id='enc-bad-1', transcript='漏洩テスト')
        mbody, ctype = notify.encode_multipart_formdata({'metadata': _json.dumps(bad_meta)}, [])
        st_forb, _, _ = _http_req(
            f'{base_url}/api/notifications', method='POST', body=mbody,
            headers={'Content-Type': ctype, 'X-Care-Token': token},
        )
        assert st_forb == 400

        # 7. Fall suspect with missing position -> fall_suspect=True and map_pixel=None (位置取得不能)
        fall_payload, _ = notify.build_staff_notification(
            encounter_id='enc-fall-1',
            notification_type='fall_suspect',
            position=None,
            staff_image_path=img_path,
            raw_image_path=img_path,
            audio_path=None,
            audio_status='not_applicable',
            fall_suspect=True,
        )
        res_fall = notifier.send(fall_payload, attachments=dict(staff_image_path=img_path))
        assert res_fall['accepted'] is True
        st2, body2, _ = _http_req(f'{base_url}/api/notifications', headers={'X-Care-Token': token})
        items2 = _json.loads(body2.decode('utf-8'))['notifications']
        assert len(items2) == 2
        fall_item = next(x for x in items2 if x['encounter_id'] == 'enc-fall-1')
        assert fall_item['fall_suspect'] is True and fall_item['map_pixel'] is None

        # 8. Smartphone HTML UI served cleanly
        st_html, html_bytes, _ = _http_req(f'{base_url}/')
        assert st_html == 200 and 'ココ介護' in html_bytes.decode('utf-8')

        # 9. Resume request API: unauth -> 401, empty/invalid encounter -> 400, valid -> 201 + pollable
        st_r_unauth, _, _ = _http_req(
            f'{base_url}/api/resume', method='POST',
            body=_json.dumps({'encounter_id': 'enc-http-1'}).encode('utf-8'),
            headers={'Content-Type': 'application/json'},
        )
        assert st_r_unauth == 401
        st_r_bad, _, _ = _http_req(
            f'{base_url}/api/resume', method='POST',
            body=_json.dumps({'encounter_id': ''}).encode('utf-8'),
            headers={'Content-Type': 'application/json', 'X-Care-Token': token},
        )
        assert st_r_bad == 400
        st_r_ok, r_body, _ = _http_req(
            f'{base_url}/api/resume', method='POST',
            body=_json.dumps({'encounter_id': 'enc-http-1', 'operator': 'staff_browser', 'note': 'staff_confirmed'}).encode('utf-8'),
            headers={'Content-Type': 'application/json', 'X-Care-Token': token},
        )
        assert st_r_ok in (200, 201) and _json.loads(r_body.decode('utf-8'))['accepted'] is True
        st_poll, poll_body, _ = _http_req(f'{base_url}/api/resume/pending', headers={'X-Care-Token': token})
        assert st_poll == 200 and _json.loads(poll_body.decode('utf-8'))['requests'][0]['encounter_id'] == 'enc-http-1'

        # 10. Retention purge cleans up old rows and files
        purged = store.purge_expired(now_s=time.time() + 8 * 86400)
        assert purged == 2
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2.0)


def test_v10_nonblocking_http_does_not_stall_runtime_tick(tmp_path):
    """Slow HTTP transport never blocks NotificationManager.enqueue() or safety loop, and fall priority jumps queue."""
    from corridor import notify

    order = []
    release = threading.Event()

    def slow_transport(payload, attachments=None):
        order.append((payload['encounter_id'], payload['notification_type']))
        if payload['encounter_id'] == 'e0':
            release.wait(timeout=1.0)
        return dict(accepted=True, receipt_id='r-' + payload['encounter_id'])

    mgr = notify.NotificationManager(slow_transport, max_queue=4)
    try:
        t0 = time.monotonic()
        p0, _ = notify.build_staff_notification(encounter_id='e0', notification_type='normal', staff_image_path=None, raw_image_path=None)
        p1, _ = notify.build_staff_notification(encounter_id='e1', notification_type='normal', staff_image_path=None, raw_image_path=None)
        p_fall, _ = notify.build_staff_notification(encounter_id='e-fall', notification_type='fall_suspect', staff_image_path=None, raw_image_path=None)
        mgr.enqueue(p0)
        time.sleep(0.03)  # let worker pick up e0 and block on slow HTTP
        mgr.enqueue(p1)
        mgr.enqueue(p_fall, priority=True)
        elapsed = time.monotonic() - t0
        assert elapsed < 0.25, f'enqueue blocked safety loop: {elapsed:.3f}s'
        release.set()
        assert mgr.wait_idle(2.0)
        # e0 started first, then e-fall MUST jump ahead of queued normal e1
        assert order == [('e0', 'normal'), ('e-fall', 'fall_suspect'), ('e1', 'normal')]
    finally:
        release.set()
        mgr.close()


def test_v10_60s_timer_starts_strictly_after_server_acceptance(tmp_path):
    """delivered_at is recorded strictly AFTER HTTP acceptance, not before send."""
    clk = _SimClock(1000.0)

    def delayed_accept(payload, attachments=None):
        clk.advance(12.0)
        return dict(accepted=True, receipt_id='rcpt-delayed')

    rt = runtime.Runtime(tmp_path, dict(CFG, resume_wait_s=60.0), notifier=delayed_accept, clock=clk)
    try:
        rt.audio.capture = lambda folder, stop, emit: _make_wav(folder / 'audio.wav', duration_s=1.0)
        rt.audio.process = lambda folder, cfg, report, on_staff_ready=None, on_staff_failed=None: (
            on_staff_ready(folder, _make_wav(folder / 'staff.wav', duration_s=1.0), [])
        )
        rt.intent, rt.track, rt.distance, rt.last = 'stop', 1, D, clk()
        rt.pending.append(('e-post-ack', 1, 'stop', D))
        st = dict(held(), event='e-post-ack', sent=clk(),
                  timing=dict(event_id='e-post-ack', nav2_terminal=clk() - 0.2, stationary_confirmed=clk() - 0.1))
        rt.tick(st, clk())
        rt.audio.job.join(2.0)
        rt.audio.worker.join(2.0)
        assert rt.notifier.wait_idle(2.0)

        # Accepted at 1012.0 (NOT 1000.0!)
        assert rt.notified_at == 1012.0

        # At 1065.0 (65s after send start, but only 53s after acceptance) -> MUST NOT resume yet!
        clk.advance(53.0)
        rt.last = clk()
        rt.tick(dict(st, sent=clk()), clk())
        assert rt.requested is None

        # At 1072.1 (60.1s after acceptance) -> resume requested
        clk.advance(7.1)
        rt.last = clk()
        rt.tick(dict(st, sent=clk()), clk())
        assert rt.requested == ('e-post-ack', 'w', 1)
    finally:
        rt.close()


def test_v10_stream_b_independence_generation_guard_and_worker_bound(tmp_path):
    """Stream A never waits for slow Stream B ASR; stale generation ASR/reply is rejected; workers bounded."""
    from corridor import speech

    started = threading.Event()
    release_asr = threading.Event()
    replies = []
    asr_calls = []
    gen = [1]

    def slow_asr(pcm_bytes, sample_rate=16000):
        asr_calls.append(len(pcm_bytes))
        started.set()
        release_asr.wait(timeout=1.5)
        return dict(text='トイレに行きたいです', segments=[], inference_s=0.4)

    stream = speech.RealtimeVADStream(
        enabled=True,
        rms_threshold=0.015,
        min_speech_s=0.2,
        end_silence_s=0.2,
        asr_fn=slow_asr,
        reply_player_fn=lambda wav: replies.append(wav),
        encounter_gen=1,
        current_gen_fn=lambda: gen[0],
        max_pending_workers=2,
    )
    loud = (np.ones(1600, dtype=np.int16) * 6000)
    quiet = np.zeros(1600, dtype=np.int16)

    # Push 4 rapid utterances -> bounded to max_pending_workers=2
    for _ in range(4):
        for _ in range(4):
            stream.feed(loud)
        for _ in range(4):
            stream.feed(quiet)

    assert started.wait(timeout=1.0)
    # finish(wait=False) MUST return immediately without blocking Stream A
    t0 = time.monotonic()
    stream.finish(wait=False)
    assert time.monotonic() - t0 < 0.15

    # Advance encounter generation (simulating patrol resumed) BEFORE ASR finishes
    gen[0] = 2
    release_asr.set()
    time.sleep(0.15)
    # Stale ASR result MUST NOT play auto-reply, and workers were bounded <= 2
    assert replies == []
    assert len(asr_calls) <= 2


def test_v10_lidar_fall_heuristic_off_by_default(tmp_path):
    """Unvalidated nighttime LiDAR fall heuristic is OFF by default."""
    clk = _SimClock(1500.0)
    rt = runtime.Runtime(tmp_path, CFG, clock=clk)
    try:
        assert rt.cfg.get('enable_lidar_fall_heuristic', False) is False
        # Standing person bbox (not lying aspect), but wide horizontal LiDAR cluster
        frame = np.full((480, 640, 3), 25, dtype=np.uint8)
        standing_box = NS(x1=260, y1=100, x2=380, y2=420, confidence=0.85)
        wide_pts = [(1.2, y, 0.11) for y in np.linspace(-0.45, 0.45, 19)]
        rt.scan = lambda t: (t, wide_pts)
        out = rt.observe('ev-wide', clk(), frame, NS(boxes=[standing_box], count=1, detected=True),
                         clk(), dict(phase='running', index=1))
        assert out['action'] != 'priority'
    finally:
        rt.close()


def test_v10_reencounter_patrol_pass_memory_over_120s(tmp_path):
    """Patrol-pass + spatial-slot memory prevents re-stopping same stationary person even after >120s."""
    clk = _SimClock(2000.0)
    rt = runtime.Runtime(tmp_path, CFG, clock=clk)
    try:
        rt.index = 2
        rt.track = 10
        rt.position = dict(x=3.0, y=1.0)
        rt.notified_at = clk()
        rt._reset_encounter_state(clk())

        # Same patrol pass (patrol_cycle=0), same tracked person, 300s later (>120s!) -> STILL suppressed
        clk.advance(300.0)
        assert rt._is_recently_completed(10, 2, clk(), position=dict(x=3.2, y=1.1)) is True

        # Different track ID on same pass -> NOT assumed to be same person by unverified distance cutoff
        assert rt._is_recently_completed(99, 2, clk(), position=dict(x=3.2, y=1.1)) is False

        # Next patrol cycle (new lap) -> NOT suppressed
        rt.patrol_cycle += 1
        assert rt._is_recently_completed(10, 2, clk(), position=dict(x=3.0, y=1.0)) is False
    finally:
        rt.close()


def test_v10_gui_stop_distance_propagation_and_hash_guard(tmp_path):
    """GUI selection.json propagates stop_target_m safely without bypassing REVIEWED SHA256 check."""
    import json as _json
    from corridor import bridge, policy

    cfg_path = tmp_path / 'corridor.json'
    cfg_path.write_text(_json.dumps(CFG))
    sel_path = tmp_path / 'selection.json'
    sel_path.write_text(_json.dumps(dict(stop_target_m=1.4, stop_distance_ref='bumper')))

    # 1. Unreviewed corridor.json MUST still fail SHA256 gate even with selection.json
    with pytest.raises(ValueError):
        bridge.config_with_selection(cfg_path, sel_path)

    # 2. Without explicit reviewed_target_range_m, changing target_m MUST be rejected
    base_cfg = dict(CFG, target_m=1.0, stop_distance_ref='bumper')
    with pytest.raises(ValueError):
        bridge.apply_gui_stop_distance(base_cfg, dict(stop_target_m=1.4, stop_distance_ref='bumper'))

    # 3. With explicit reviewed_target_range_m in approved cfg, in-range target_m propagates consistently
    ranged_cfg = dict(base_cfg, reviewed_target_range_m=[1.0, 1.5])
    base_limit = policy.limit(ranged_cfg)
    updated = bridge.apply_gui_stop_distance(ranged_cfg, dict(stop_target_m=1.4, stop_distance_ref='bumper'))
    assert updated['target_m'] == pytest.approx(1.4)
    assert updated['stop_distance_ref'] == 'bumper'
    assert policy.limit(updated) == pytest.approx(base_limit + 0.4)

    # 4. Out-of-range target_m (below or above) AND changing stop_distance_ref (bumper->camera) MUST be rejected
    with pytest.raises(ValueError):
        bridge.apply_gui_stop_distance(ranged_cfg, dict(stop_target_m=0.8, stop_distance_ref='bumper'))
    with pytest.raises(ValueError):
        bridge.apply_gui_stop_distance(ranged_cfg, dict(stop_target_m=1.8, stop_distance_ref='bumper'))
    with pytest.raises(ValueError):
        bridge.apply_gui_stop_distance(ranged_cfg, dict(stop_target_m=1.0, stop_distance_ref='camera'))


def test_v10_safety_approval_gates_remain_closed():
    """All 4 safety approval gates remain strictly closed."""
    from corridor import bridge

    from pathlib import Path as _Path
    repo_root = _Path(__file__).resolve().parents[1]
    ext_src = (repo_root / 'desktop/external_patrol.py').read_text()
    assert 'APPROVED = frozenset()' in ext_src
    assert 'NORMAL_SPEED_REVIEWED = False' in ext_src
    assert bridge.REVIEWED == frozenset()
    follower_src = (repo_root / 'src/care_patrol/care_patrol/thesis_follower.py').read_text()
    assert 'SUPERVISED_RELEASE_REVIEWED = False' in follower_src
# =============================================================================
# v11 Tests (Encounter Snapshot Isolation, Dual-Lane Non-Dropping Queue,
#            Audio Error vs Safety Fault, Real HTTP Resume-to-Runtime Wiring)
# =============================================================================


def test_v11_detection_timestamp_position_source_and_encounter_isolation(tmp_path):
    """Detection time/position/image are frozen per encounter_id; concurrent changes & fall alerts never mix."""
    import cv2

    clk = _SimClock(3000.0)
    sent = []
    pos_box = [dict(x=1.25, y=0.75)]
    release_proc = threading.Event()
    proc_started = threading.Event()

    def capture_transport(payload, attachments=None):
        sent.append((dict(payload), dict(attachments or {})))
        return dict(accepted=True, receipt_id='rcpt-' + payload['encounter_id'])

    rt = runtime.Runtime(tmp_path, dict(CFG, resume_wait_s=60.0), notifier=capture_transport, clock=clk)
    try:
        rt.locate = lambda: (dict(pos_box[0]) if pos_box[0] is not None else None)
        rt.scan = lambda t: (t, points(1.2))

        # 1. Detect person A at (1.25, 0.75)
        frame_a = np.full((480, 640, 3), 30, dtype=np.uint8)
        box_a = NS(x1=240, y1=80, x2=400, y2=430, confidence=0.90)
        out_a = rt.observe('ev-a', clk(), frame_a, NS(boxes=[box_a], count=1, detected=True),
                           clk(), dict(phase='running', index=1))
        assert out_a['action'] == 'stop'
        det_snap = rt.track_snapshots[(rt.encounter_gen, rt.track)]
        orig_det_ns = det_snap['detected_at_ns']
        orig_staff_img = det_snap['staff_image_path']
        assert orig_staff_img is not None

        # 2. Start recording & pause Stream A processing mid-flight
        rt.audio.capture = lambda folder, stop, emit: _make_wav(folder / 'audio.wav', duration_s=1.0)

        def slow_process(folder, cfg, report, on_staff_ready=None, on_staff_failed=None):
            proc_started.set()
            release_proc.wait(timeout=2.0)
            on_staff_ready(folder, _make_wav(folder / 'staff.wav', duration_s=1.0), [])

        rt.audio.process = slow_process
        st_held = dict(held(), event='ev-a', sent=clk(),
                       timing=dict(event_id='ev-a', nav2_terminal=clk() - 0.1, stationary_confirmed=clk() - 0.05))
        rt.tick(st_held, clk())
        assert proc_started.wait(timeout=2.0)

        # 3. While Stream A is processing: robot pose moves, person A disappears, AND a fall suspect appears!
        time.sleep(0.02)
        pos_box[0] = dict(x=9.99, y=8.88)
        clk.advance(1.0)
        rt.observe('ev-empty', clk(), frame_a, NS(boxes=[], count=0, detected=False),
                   clk(), dict(phase='held', index=1))
        clk.advance(0.2)
        frame_fall = np.full((480, 640, 3), 180, dtype=np.uint8)
        lying_box = NS(x1=100, y1=260, x2=520, y2=400, confidence=0.88)
        rt.observe('ev-fall', clk(), frame_fall, NS(boxes=[lying_box], count=1, detected=True),
                   clk(), dict(phase='held', index=1))

        # 4. Finish Stream A -> normal notification MUST still carry person A's frozen snapshot!
        release_proc.set()
        rt.audio.job.join(2.0)
        rt.audio.worker.join(2.0)
        assert rt.notifier.wait_idle(2.0)

        normal_items = [x for x in sent if x[0]['notification_type'] == 'normal']
        fall_items = [x for x in sent if x[0]['notification_type'] == 'fall_suspect']
        assert len(normal_items) == 1 and len(fall_items) == 1
        norm_p, norm_att = normal_items[0]
        fall_p, fall_att = fall_items[0]

        assert norm_p['detected_at_ns'] == orig_det_ns
        assert norm_p['notification_created_at_ns'] > norm_p['detected_at_ns']
        assert norm_p['position'] == dict(x=1.25, y=0.75)
        assert norm_p['position_source'] == 'robot_pose_at_detection'
        assert norm_att['staff_image_local_path'] == orig_staff_img
        # Fall notification has its own independent image & position (zero cross-contamination)
        assert fall_p['position'] == dict(x=9.99, y=8.88)
        assert fall_att['staff_image_local_path'] != orig_staff_img
    finally:
        release_proc.set()
        rt.close()


def test_v11_dual_lane_priority_not_stalled_by_normal_timeout_and_no_silent_drop(tmp_path):
    """Fall priority lane bypasses a stalled normal HTTP request, and queue overflow retains unsent items."""
    from corridor import notify

    normal_started = threading.Event()
    release_normal = threading.Event()
    delivered = []

    def transport(payload, attachments=None):
        if payload['encounter_id'] == 'norm-stall':
            normal_started.set()
            release_normal.wait(timeout=1.5)
        delivered.append(payload['encounter_id'])
        return dict(accepted=True, receipt_id='r-' + payload['encounter_id'])

    clk = _SimClock(4000.0)
    mgr = notify.NotificationManager(
        transport, clock=clk, retry_interval_s=5.0, max_queue=1, spool_dir=tmp_path / 'spool',
    )
    try:
        p_norm, _ = notify.build_staff_notification(
            encounter_id='norm-stall', notification_type='normal', staff_image_path=None, raw_image_path=None,
        )
        p_q1, _ = notify.build_staff_notification(
            encounter_id='norm-q1', notification_type='normal', staff_image_path=None, raw_image_path=None,
        )
        p_over, _ = notify.build_staff_notification(
            encounter_id='norm-overflow', notification_type='normal', staff_image_path=None, raw_image_path=None,
        )
        p_fall, _ = notify.build_staff_notification(
            encounter_id='fall-urgent', notification_type='fall_suspect', staff_image_path=None, raw_image_path=None,
        )

        # 1. Stall normal worker lane
        mgr.enqueue(p_norm)
        assert normal_started.wait(timeout=1.0)

        # 2. Enqueue fall_suspect -> MUST complete on priority lane WITHOUT waiting for stalled normal lane!
        t0 = time.monotonic()
        mgr.enqueue(p_fall, priority=True)
        deadline = time.monotonic() + 0.5
        while 'fall-urgent' not in delivered and time.monotonic() < deadline:
            time.sleep(0.01)
        assert 'fall-urgent' in delivered and (time.monotonic() - t0) < 0.4

        # 3. Fill max_queue=1 and trigger overflow -> MUST NOT drop; retained in pending + spool!
        r1 = mgr.enqueue(p_q1)
        r2 = mgr.enqueue(p_over)
        assert r1['queued'] is True
        assert r2['queued'] is False and r2['retained_unsent'] is True and r2['state'] == 'unsent_overflow'
        assert (tmp_path / 'spool' / 'unsent_notifications.jsonl').is_file()

        # 4. Release normal lane and retry_due -> overflow item is delivered without loss!
        release_normal.set()
        assert mgr.wait_idle(2.0)
        clk.advance(6.0)
        mgr.retry_due(clk(), async_dispatch=True)
        assert mgr.wait_idle(2.0)
        assert set(delivered) == {'norm-stall', 'fall-urgent', 'norm-q1', 'norm-overflow'}
        assert mgr.status_summary()['pending_count'] == 0
    finally:
        release_normal.set()
        mgr.close()


def test_v11_audio_failure_does_not_permanently_block_resume_while_fatal_error_blocks(tmp_path):
    """Non-safety audio capture error allows safe resume after notification; fatal_error still blocks."""
    clk = _SimClock(5000.0)
    sent = []

    def ok_transport(payload, attachments=None):
        sent.append(payload)
        return dict(accepted=True, receipt_id='rcpt-aud-fail')

    rt = runtime.Runtime(tmp_path, dict(CFG, resume_wait_s=60.0), notifier=ok_transport, clock=clk)
    try:
        def failing_capture(folder, stop, emit):
            raise RuntimeError('usb_mic_disconnected')

        rt.audio.capture = failing_capture
        rt.intent, rt.track, rt.distance, rt.last = 'stop', 1, D, clk()
        rt.pending.append(('e-audfail', 1, 'stop', D))
        st = dict(held(), event='e-audfail', sent=clk(),
                  timing=dict(event_id='e-audfail', nav2_terminal=clk() - 0.1, stationary_confirmed=clk() - 0.05))
        rt.tick(st, clk())
        rt.audio.job.join(2.0)
        assert rt.notifier.wait_idle(2.0)

        # Notification sent with capture_failed, and audio.blocked() is False (non-safety audio error)
        assert len(sent) == 1 and sent[0]['audio_status'] == 'capture_failed'
        assert rt.audio.error is not None and rt.audio.fatal_error is None
        assert rt.audio.resume_blocked() is False and rt.audio.blocked() is True

        # 60s after acceptance -> resume request proceeds cleanly
        clk.advance(60.1)
        rt.last = clk()
        rt.tick(dict(st, sent=clk()), clk())
        assert rt.pending_resume_request() is True

        # Safety fatal_error MUST still block resume!
        rt.audio.fatal_error = 'stop_proof_lost'
        assert rt.audio.resume_blocked() is True and rt.audio.blocked() is True
        assert rt.pending_resume_request() is False
    finally:
        rt.close()


def test_v11_staff_resume_http_to_runtime_and_security_hardening(tmp_path):
    """Real HTTP server -> HttpResumePoller -> Runtime resume wiring, stale rejection, no path leakage."""
    import importlib.util
    import json as _json
    import cv2
    from corridor import notify

    token = 'v11-resume-token'
    httpd, thread, store, base_url = _start_local_staff_server(tmp_path, auth_token=token)
    try:
        # If Flask is installed on this host (e.g. dev PC), verify native Flask is actually used.
        if importlib.util.find_spec('flask') is not None:
            import flask
            assert isinstance(httpd.get_app(), flask.Flask)

        # 1. Invalid attachment (corrupt JPEG) rejected with 400 and NO local path leaked in error message
        bad_payload, _ = notify.build_staff_notification(
            encounter_id='enc-bad-img', notification_type='normal',
            staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
        )
        mbody, ctype = notify.encode_multipart_formdata(
            {'metadata': _json.dumps(bad_payload)},
            [('staff_image', 'fake.jpg', 'image/jpeg', b'NOT_A_JPEG_HEADER')],
        )
        st_bad, body_bad, _ = _http_req(
            f'{base_url}/api/notifications', method='POST', body=mbody,
            headers={'Content-Type': ctype, 'X-Care-Token': token},
        )
        assert st_bad == 400
        assert str(tmp_path) not in body_bad.decode('utf-8')

        # 2. Path traversal attempt on /api/media rejected (404)
        st_trav, _, _ = _http_req(f'{base_url}/api/media/..%2F..%2Fetc%2Fpasswd', headers={'X-Care-Token': token})
        assert st_trav == 404

        # 3. Unknown encounter_id resume request rejected (404)
        st_unk, _, _ = _http_req(
            f'{base_url}/api/resume', method='POST',
            body=_json.dumps({'encounter_id': 'nonexistent-enc', 'operator': 'staff'}).encode('utf-8'),
            headers={'Content-Type': 'application/json', 'X-Care-Token': token},
        )
        assert st_unk == 404

        # 4. Real Runtime + HttpStaffNotifier + HttpResumePoller end-to-end resume request flow
        clk = _SimClock(6000.0)
        cfg = dict(CFG, notify_url=f'{base_url}/api/notifications', notify_auth_token=token,
                   resume_poll_interval_s=0.1, resume_wait_s=60.0)
        rt = runtime.Runtime(tmp_path / 'rt', cfg, clock=clk)
        try:
            rt.audio.capture = lambda folder, stop, emit: _make_wav(folder / 'audio.wav', duration_s=0.5)
            rt.audio.process = lambda folder, cfg, report, on_staff_ready=None, on_staff_failed=None: (
                on_staff_ready(folder, _make_wav(folder / 'staff.wav', duration_s=0.5), [])
            )
            rt.intent, rt.track, rt.distance, rt.last = 'stop', 1, D, clk()
            rt.pending.append(('e-http-res', 1, 'stop', D))
            st_held = dict(held(), event='e-http-res', sent=clk(),
                           timing=dict(event_id='e-http-res', nav2_terminal=clk() - 0.1, stationary_confirmed=clk() - 0.05))
            rt.tick(st_held, clk())
            rt.audio.job.join(2.0)
            rt.audio.worker.join(2.0)
            assert rt.notifier.wait_idle(2.0)
            enc_id = rt.audio.encounter_id
            assert enc_id and rt.notified_at is not None

            # Smartphone posts resume request for active encounter_id
            st_ok, _, _ = _http_req(
                f'{base_url}/api/resume', method='POST',
                body=_json.dumps({'encounter_id': enc_id, 'operator': 'nurse_a'}).encode('utf-8'),
                headers={'Content-Type': 'application/json', 'X-Care-Token': token},
            )
            assert st_ok == 201

            # Runtime triggers non-blocking async poll, then consumes fetched resume request on next tick
            clk.advance(0.5)
            rt.last = clk()
            rt.tick(dict(st_held, sent=clk()), clk())
            assert rt.resume_poller.wait_idle(2.0)
            clk.advance(0.05)
            rt.last = clk()
            rt.tick(dict(st_held, sent=clk()), clk())
            assert rt.pending_resume_request() is True
            assert rt.encounter_gen == 0
            assert rt.resume_poller.wait_idle(2.0)

            # Server pending queue is now empty (consumed & acked asynchronously)
            st_p, body_p, _ = _http_req(f'{base_url}/api/resume/pending', headers={'X-Care-Token': token})
            assert st_p == 200 and _json.loads(body_p.decode('utf-8'))['requests'] == []

            # Duplicate staff resume request does not double-fire
            assert rt.request_staff_resume(clk(), encounter_id=enc_id) is False
            # Stale encounter_id request is rejected
            assert rt.request_staff_resume(clk(), encounter_id='old-enc-999') is False

            # Confirmed patrol resume (resuming -> running) resets encounter state
            clk.advance(0.2)
            rt.tick(dict(st_held, phase='resuming', sent=clk()), clk())
            clk.advance(0.2)
            rt.tick(dict(st_held, phase='running', sent=clk()), clk())
            assert rt.encounter_gen == 1 and rt.pending_resume_request() is False
        finally:
            rt.close()
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2.0)


def test_v12_notification_manager_bounded_memory_without_losing_unsent(tmp_path):
    """NotificationManager bounds history/accepted_keys/states/pending while preserving ALL unsent via disk spool."""
    from corridor import notify

    clk = _SimClock(7000.0)
    delivered = []
    allow_send = {'ok': True}

    def fake_send(payload, attachments=None):
        if not allow_send['ok']:
            return dict(accepted=False, error='temporary_offline')
        delivered.append(payload['encounter_id'])
        return dict(accepted=True, receipt_id=f"r-{payload['encounter_id']}", transport='fake')

    mgr = notify.NotificationManager(
        fake_send,
        clock=clk,
        retry_interval_s=1.0,
        max_retries=5,
        max_queue=4,
        max_history=5,
        max_accepted_keys=5,
        max_states=6,
        max_pending=4,
        spool_dir=tmp_path / 'spool',
    )
    try:
        # 1. Send 20 accepted notifications -> verify all in-memory structures stay strictly bounded
        for i in range(20):
            p, audit = notify.build_staff_notification(
                encounter_id=f'ok-{i:02d}', notification_type='normal',
                staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
            )
            res = mgr.send(p, internal_audit=audit, now=clk())
            assert res['accepted'] is True
            clk.advance(0.1)
        assert len(mgr.history) <= 5
        assert len(mgr.accepted_keys) <= 5
        assert len(mgr.states) <= 6

        # 2. Fail 10 notifications -> in-memory pending bounded to 4, yet ALL 10 preserved on disk and delivered later
        allow_send['ok'] = False
        for i in range(10):
            p, audit = notify.build_staff_notification(
                encounter_id=f'fail-{i:02d}', notification_type='normal',
                staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
            )
            res = mgr.send(p, internal_audit=audit, now=clk())
            assert res['accepted'] is False
            clk.advance(0.1)
        assert len(mgr.pending) <= 4
        assert mgr.spooled_evicted_count >= 6

        # Recover transport and drain all retries (including disk-evicted entries)
        allow_send['ok'] = True
        for _ in range(5):
            clk.advance(2.0)
            mgr.retry_due(clk(), async_dispatch=False)
        for i in range(10):
            assert f'fail-{i:02d}' in delivered
        assert len(mgr.pending) == 0
        assert mgr._has_disk_backlog is False
    finally:
        mgr.close()


def test_v12_priority_and_normal_queue_capacity_isolated(tmp_path):
    """Filling the normal queue to capacity NEVER overflows or stalls a fall_suspect priority alert."""
    from corridor import notify

    normal_release = threading.Event()
    normal_started = threading.Event()
    fall_delivered = threading.Event()

    def slow_normal_fast_fall(payload, attachments=None):
        if payload['notification_type'] == 'normal':
            normal_started.set()
            normal_release.wait(timeout=3.0)
            return dict(accepted=True, receipt_id='norm-ok', transport='fake')
        fall_delivered.set()
        return dict(accepted=True, receipt_id='fall-ok', transport='fake')

    mgr = notify.NotificationManager(
        slow_normal_fast_fall,
        max_normal_queue=1,
        max_priority_queue=4,
        spool_dir=tmp_path / 'spool',
    )
    try:
        # 1st normal occupies worker, 2nd fills normal_q (cap=1), 3rd overflows normal lane
        for idx in range(3):
            p, a_rec = notify.build_staff_notification(
                encounter_id=f'norm-{idx}', notification_type='normal',
                staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
            )
            res = mgr.enqueue(p, internal_audit=a_rec, priority=False)
            if idx == 0:
                assert normal_started.wait(1.0)
            elif idx == 2:
                assert res.get('retained_unsent') is True and res.get('state') == 'unsent_overflow'

        # While normal lane is saturated & blocked, fall_suspect MUST enqueue & deliver immediately
        p_fall, a_fall = notify.build_staff_notification(
            encounter_id='fall-urgent-1', notification_type='fall_suspect',
            staff_image_path=None, raw_image_path=None, audio_status='not_applicable', fall_suspect=True,
        )
        res_fall = mgr.enqueue(p_fall, internal_audit=a_fall, priority=True)
        assert res_fall.get('queued') is True and res_fall.get('priority') is True
        assert fall_delivered.wait(1.0) is True
    finally:
        normal_release.set()
        mgr.close()


def test_v12_spool_restart_recovery_with_attachments_and_dedup(tmp_path):
    """After process restart, NotificationManager reloads unsent spool with real image/audio and preserves dedup."""
    import json as _json
    import cv2
    from corridor import notify

    token = 'v12-spool-token'
    httpd, thread, store, base_url = _start_local_staff_server(tmp_path / 'srv', auth_token=token)
    spool_dir = tmp_path / 'spool'
    img_path = tmp_path / 'staff_bright.jpg'
    cv2.imwrite(str(img_path), np.full((64, 64, 3), 120, dtype=np.uint8))
    wav_path = _make_wav(tmp_path / 'staff.wav', duration_s=0.3)

    try:
        # Run 1: send 1 accepted notification, then 1 failed notification while server URL is unreachable
        mgr1 = notify.NotificationManager(
            notify.HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=token),
            spool_dir=spool_dir, retry_interval_s=0.1,
        )
        p_done, a_done = notify.build_staff_notification(
            encounter_id='enc-already-sent', notification_type='normal',
            staff_image_path=str(img_path), raw_image_path=str(img_path),
            audio_path=str(wav_path), audio_status='ok',
        )
        r_done = mgr1.send(p_done, internal_audit=a_done)
        assert r_done['accepted'] is True
        mgr1.close()

        # Simulate offline failure for enc-unsent-restart
        mgr1_off = notify.NotificationManager(
            notify.HttpStaffNotifier('http://127.0.0.1:1/api/notifications', auth_token=token, timeout_s=0.2),
            spool_dir=spool_dir, retry_interval_s=0.1,
        )
        p_unsent, a_unsent = notify.build_staff_notification(
            encounter_id='enc-unsent-restart', notification_type='normal',
            staff_image_path=str(img_path), raw_image_path=str(img_path),
            audio_path=str(wav_path), audio_status='ok',
        )
        r_fail = mgr1_off.send(p_unsent, internal_audit=a_unsent)
        assert r_fail['accepted'] is False
        mgr1_off.close()

        # Run 2 (simulated restart): brand-new NotificationManager pointed at real server + same spool_dir
        send_calls = []
        real_http = notify.HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=token)

        def tracked_send(payload, attachments=None):
            send_calls.append(payload['encounter_id'])
            return real_http.send(payload, attachments=attachments)

        mgr2 = notify.NotificationManager(tracked_send, spool_dir=spool_dir, retry_interval_s=0.1)
        try:
            # Dedup across restart: enc-already-sent is recognized as accepted and NOT re-sent
            r_dup = mgr2.send(p_done, internal_audit=a_done)
            assert r_dup['accepted'] is True and r_dup['deduplicated'] is True
            assert 'enc-already-sent' not in send_calls

            # Unsent entry was restored automatically and delivers WITH real image + audio attachments
            results = mgr2.retry_due(async_dispatch=False)
            assert len(results) == 1
            key, res = results[0]
            assert key == ('enc-unsent-restart', 'normal')
            assert res['accepted'] is True
            assert set(res['files_sent']) == {'staff_image', 'audio'}

            # Verify server stored both notifications cleanly without duplicates
            st, body, _ = _http_req(f'{base_url}/api/notifications', headers={'X-Care-Token': token})
            assert st == 200
            data_n = _json.loads(body.decode('utf-8')); items = data_n.get('notifications', data_n.get('items', []))
            ids = [it['encounter_id'] for it in items]
            assert ids.count('enc-already-sent') == 1
            assert ids.count('enc-unsent-restart') == 1
        finally:
            mgr2.close()
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2.0)


def test_v12_audio_error_sanitizes_local_paths(tmp_path):
    """build_staff_notification uses allowlisted error codes/Japanese text (zero path/exception leakage)."""
    from corridor import notify

    raw1 = "FileNotFoundError(2, 'No such file', '/home/inoue-yuki/care_patrol_ws/enc/audio.wav')"
    p1, audit1 = notify.build_staff_notification(
        encounter_id='enc-path-1', notification_type='normal',
        staff_image_path=None, raw_image_path=None, audio_status='capture_failed',
        audio_error=raw1,
    )
    assert '/home/inoue-yuki' not in p1['audio_error']
    assert 'care_patrol_ws' not in p1['audio_error']
    assert p1['audio_error_code'] == 'AUDIO_FILE_MISSING'
    assert p1['audio_error'] == notify.AUDIO_ERROR_CATALOG['AUDIO_FILE_MISSING']
    assert audit1['raw_audio_error'] == raw1

    p2, _ = notify.build_staff_notification(
        encounter_id='enc-path-2', notification_type='normal',
        staff_image_path=None, raw_image_path=None, audio_status='processing_failed',
        audio_error='OSError: ~/private/secret.wav and ../卒業研究/test.wav failed',
    )
    assert '~/private' not in p2['audio_error']
    assert '卒業研究' not in p2['audio_error']
    assert p2['audio_error_code'] == 'PROCESSING_FAILED'
    assert p2['audio_error'] == notify.AUDIO_ERROR_CATALOG['PROCESSING_FAILED']
    # Internal sanitizer also redacts Japanese/relative/home paths
    san = notify.sanitize_error_text('err /home/inoue-yuki/卒業研究/a.wav ./rel/b.wav ~/c/d.wav')
    assert '/home/inoue-yuki' not in san and '卒業研究' not in san and './rel' not in san and '~/c' not in san


def test_v12_async_resume_poller_does_not_block_runtime_tick(tmp_path):
    """Slow HTTP server (1.0s delay) on /api/resume/pending & /ack NEVER blocks Runtime.tick()."""
    import json as _json
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    acked = []

    class SlowResumeHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            time.sleep(0.6)
            body = _json.dumps({'requests': [{'id': 42, 'encounter_id': 'enc-slow-test', 'status': 'pending'}]}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            length = int(self.headers.get('Content-Length', '0') or '0')
            raw = self.rfile.read(length) if length else b'{}'
            time.sleep(0.6)
            acked.append((self.path, _json.loads(raw.decode('utf-8'))))
            body = b'{"ok": true}'
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    srv = ThreadingHTTPServer(('127.0.0.1', 0), SlowResumeHandler)
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        clk = _SimClock(8000.0)
        poller = runtime.HttpResumePoller(
            f'http://127.0.0.1:{port}', timeout_s=2.0, poll_interval_s=0.1, clock=clk,
        )
        rt = runtime.Runtime(
            tmp_path / 'rt',
            dict(CFG, resume_wait_s=60.0),
            notifier=lambda p, attachments=None: dict(accepted=True, receipt_id='ok'),
            resume_poller=poller,
            clock=clk,
        )
        try:
            rt.phase = 'held'
            rt.audio.encounter_id = 'enc-slow-test'
            rt.audio.key = ('e-slow', 'w', 1)
            st = dict(held(), event='e-slow', sent=clk())

            # Tick 1 triggers async GET -> MUST return in < 0.1s despite 0.6s server delay
            t0 = time.monotonic()
            rt.tick(st, clk())
            dt1 = time.monotonic() - t0
            assert dt1 < 0.1, f'Runtime.tick blocked by poll: {dt1:.3f}s'

            # Wait for background poll to finish
            assert poller.wait_idle(3.0)

            # Tick 2 consumes fetched request & enqueues async ACK -> MUST return in < 0.1s despite 0.6s ACK delay
            clk.advance(0.05)
            t1 = time.monotonic()
            rt.tick(dict(st, sent=clk()), clk())
            dt2 = time.monotonic() - t1
            assert dt2 < 0.1, f'Runtime.tick blocked by ack: {dt2:.3f}s'
            assert rt.pending_resume_request() is True

            # Wait for async ACK to reach server
            assert poller.wait_idle(3.0)
            assert len(acked) == 1 and acked[0][0] == '/api/resume/42/ack'
            assert acked[0][1]['status'] == 'consumed'
        finally:
            rt.close()
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=2.0)


def test_v13_p2_disk_write_failure_retains_unsent_in_memory(tmp_path, monkeypatch):
    """P2: If disk spool write fails (OSError), pending MUST NOT evict/drop unsent notifications."""
    from corridor import notify

    clk = _SimClock(9000.0)
    delivered = []
    allow_send = {'ok': False}

    def fake_send(payload, attachments=None):
        if not allow_send['ok']:
            return dict(accepted=False, error='offline')
        delivered.append(payload['encounter_id'])
        return dict(accepted=True, receipt_id=f"r-{payload['encounter_id']}", transport='fake')

    mgr = notify.NotificationManager(
        fake_send, clock=clk, retry_interval_s=1.0, max_retries=5,
        max_pending=2, spool_dir=tmp_path / 'spool',
    )
    try:
        # Simulate disk full / permission error on spool persistence
        orig_persist = mgr._persist_unsent_spool

        def failing_persist(*args, **kwargs):
            mgr.spool_write_failures += 1
            mgr.last_spool_error = 'OSError'
            return False

        monkeypatch.setattr(mgr, '_persist_unsent_spool', failing_persist)

        for i in range(5):
            p, a_rec = notify.build_staff_notification(
                encounter_id=f'diskfail-{i}', notification_type='normal',
                staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
            )
            res = mgr.send(p, internal_audit=a_rec, now=clk())
            assert res['accepted'] is False
            clk.advance(0.1)

        # All 5 must remain safely retained in RAM because disk persistence failed
        assert len(mgr.pending) == 5
        assert mgr.spool_write_failures > 0

        # Once transport & disk recover, all 5 are delivered without any loss
        monkeypatch.setattr(mgr, '_persist_unsent_spool', orig_persist)
        allow_send['ok'] = True
        clk.advance(2.0)
        mgr.retry_due(clk(), async_dispatch=False)
        for i in range(5):
            assert f'diskfail-{i}' in delivered
        assert len(mgr.pending) == 0
    finally:
        mgr.close()


def test_v13_p3_sustained_load_bounds_notify_and_runtime_memory(tmp_path):
    """P3: Sustained load keeps NotificationManager & Runtime collections bounded without losing active state."""
    clk = _SimClock(9100.0)
    rt = runtime.Runtime(
        tmp_path / 'rt',
        dict(CFG, max_track_snapshots=6, max_encounters=6, max_completed_encounters=8, max_consumed_resume_ids=16),
        notifier=lambda p, attachments=None: dict(accepted=True, receipt_id='ok'),
        clock=clk,
    )
    try:
        rt.audio.encounter_id = 'active-enc-keep'
        rt._store_encounter('active-enc-keep', {'encounter_id': 'active-enc-keep', 'encounter_gen': 0})
        for i in range(30):
            rt._store_encounter(f'old-enc-{i}', {'encounter_id': f'old-enc-{i}', 'encounter_gen': 0})
            rt._record_consumed_resume_id(i)
            rt.track = i
            rt._ensure_track_snapshot(i, f'ev-{i}', clk(), 1)
            rt.patrol_cycle = i // 5
            rt.index = i % 3
            rt.bound = (f'ev-{i}', i, 'stop', D)
            rt._reset_encounter_state(clk())
            rt.audio.encounter_id = 'active-enc-keep'
        assert len(rt.encounters) <= 6
        assert 'active-enc-keep' in rt.encounters
        assert len(rt.completed_encounters) <= 8
        assert len(rt._consumed_resume_ids) <= 16
        assert len(rt.track_snapshots) <= 6
    finally:
        rt.close()


def test_v13_p4_priority_and_tick_not_blocked_by_spool_compaction(tmp_path):
    """P4: Slow spool compaction under _spool_lock NEVER blocks Runtime.tick() or fall_suspect priority delivery."""
    from corridor import notify

    fall_done = threading.Event()

    def fast_send(payload, attachments=None):
        if payload['notification_type'] == 'fall_suspect':
            fall_done.set()
        return dict(accepted=True, receipt_id=f"r-{payload['encounter_id']}", transport='fake')

    clk = _SimClock(9200.0)
    rt = runtime.Runtime(tmp_path / 'rt', dict(CFG), notifier=fast_send, clock=clk)
    try:
        # Hold _spool_lock in a background thread to simulate heavy disk compaction
        lock_acquired = threading.Event()
        release_spool = threading.Event()

        def hold_spool():
            with rt.notifier._spool_lock:
                lock_acquired.set()
                release_spool.wait(timeout=3.0)

        bg = threading.Thread(target=hold_spool, daemon=True)
        bg.start()
        assert lock_acquired.wait(1.0)

        # Runtime.tick() MUST complete in < 0.05s while _spool_lock is held
        rt.notifier._has_disk_backlog = True
        t0 = time.monotonic()
        rt.tick(dict(held(), sent=clk()), clk())
        dt = time.monotonic() - t0
        assert dt < 0.05, f'Runtime.tick blocked by _spool_lock: {dt:.3f}s'

        # Priority fall_suspect alert MUST enqueue and deliver immediately while _spool_lock is held
        p_fall, a_fall = notify.build_staff_notification(
            encounter_id='fall-during-compact', notification_type='fall_suspect',
            staff_image_path=None, raw_image_path=None, audio_status='not_applicable', fall_suspect=True,
        )
        enq = rt.notifier.enqueue(p_fall, internal_audit=a_fall, priority=True)
        assert enq.get('queued') is True
        assert fall_done.wait(1.0) is True

        release_spool.set()
        bg.join(timeout=2.0)
    finally:
        rt.close()


def test_v13_p5_resume_poller_ack_retry_overflow_and_stale_isolation(tmp_path):
    """P5: Failed ACKs retry automatically; exhausted ACKs retained in unacked_failed (no silent drop)."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from corridor import notify

    attempts_by_id = {}
    mode = {'fail_until': 2}

    class FlakyAckHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_POST(self):
            req_id = int(self.path.split('/')[-2])
            attempts_by_id[req_id] = attempts_by_id.get(req_id, 0) + 1
            if attempts_by_id[req_id] <= mode['fail_until']:
                self.send_response(500)
                self.end_headers()
                return
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"ok": true}')

    srv = ThreadingHTTPServer(('127.0.0.1', 0), FlakyAckHandler)
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        poller = notify.HttpResumePoller(
            f'http://127.0.0.1:{port}', timeout_s=1.0,
            max_ack_retries=3, ack_retry_interval_s=0.05, max_ack_queue=4,
        )
        try:
            # Transient failure (fails 2 times, succeeds on 3rd attempt)
            assert poller.ack(101, status='consumed', note='ok') is True
            assert poller.wait_idle(2.0)
            assert attempts_by_id[101] == 3
            assert 101 not in poller.unacked_failed

            # Permanent failure (fails > max_ack_retries) -> retained explicitly in unacked_failed
            mode['fail_until'] = 99
            assert poller.ack(202, status='consumed', note='ok') is True
            assert poller.wait_idle(2.0)
            assert 202 in poller.unacked_failed

            # Recovery via retry_failed_acks()
            mode['fail_until'] = 0
            assert poller.retry_failed_acks() == 1
            assert poller.wait_idle(2.0)
            assert 202 not in poller.unacked_failed
        finally:
            poller.close()
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=2.0)


def test_v13_p6_missing_attachments_explicit_status_and_fall_not_blocked(tmp_path):
    """P6: Missing image/audio NEVER pretend ok; still sends 1 notification & never blocks fall alerts."""
    import json as _json
    from corridor import notify

    token = 'v13-missing-attach-token'
    httpd, thread, store, base_url = _start_local_staff_server(tmp_path / 'srv', auth_token=token)
    try:
        notifier = notify.HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=token)

        # Normal notification pointing to deleted image & deleted audio
        p_norm, a_norm = notify.build_staff_notification(
            encounter_id='enc-missing-both', notification_type='normal',
            staff_image_path=str(tmp_path / 'gone.jpg'), raw_image_path=str(tmp_path / 'gone_raw.jpg'),
            audio_path=str(tmp_path / 'gone.wav'), audio_status='ok',
        )
        res_norm = notifier.send(p_norm, attachments=a_norm)
        assert res_norm['accepted'] is True
        assert res_norm['files_sent'] == []
        assert set(res_norm['missing_attachments']) == {'staff_image', 'audio'}
        assert res_norm['effective_image_status'] == 'missing'
        assert res_norm['effective_audio_status'] == 'processing_failed'

        # Verify stored metadata explicitly reflects missing status (not falsely 'ok')
        st, body, _ = _http_req(f'{base_url}/api/notifications', headers={'X-Care-Token': token})
        assert st == 200
        data = _json.loads(body.decode('utf-8'))
        items = data.get('notifications', data.get('items', []))
        rec = next(it for it in items if it['encounter_id'] == 'enc-missing-both')
        assert rec['audio_status'] == 'processing_failed'
        assert rec['audio_error'] == notify.AUDIO_ERROR_CATALOG['AUDIO_FILE_MISSING']

        # Fall suspect with missing image MUST still be sent immediately
        p_fall, a_fall = notify.build_staff_notification(
            encounter_id='fall-missing-img', notification_type='fall_suspect',
            staff_image_path=str(tmp_path / 'gone_fall.jpg'), raw_image_path=None,
            audio_status='not_applicable', fall_suspect=True,
        )
        res_fall = notifier.send(p_fall, attachments=a_fall)
        assert res_fall['accepted'] is True
        assert res_fall['effective_image_status'] == 'missing'
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2.0)


def test_v13_p8_retention_dedup_survives_ram_cache_eviction(tmp_path):
    """P8: Evicted accepted keys within retention_days remain deduplicated via disk spool."""
    from corridor import notify

    wall = {'t': 1_700_000_000.0}
    sent_ids = []

    def fake_send(payload, attachments=None):
        sent_ids.append(payload['encounter_id'])
        return dict(accepted=True, receipt_id=f"r-{payload['encounter_id']}", transport='fake')

    mgr = notify.NotificationManager(
        fake_send, wall_clock=lambda: wall['t'],
        max_accepted_keys=3, retention_days=7, compact_every=10,
        spool_dir=tmp_path / 'spool',
    )
    try:
        # Send 6 notifications -> enc-0 evicted from RAM accepted_keys (cap=3)
        for i in range(6):
            p, a_rec = notify.build_staff_notification(
                encounter_id=f'ret-{i}', notification_type='normal',
                staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
            )
            assert mgr.send(p, internal_audit=a_rec)['accepted'] is True
        assert ('ret-0', 'normal') not in mgr.accepted_keys

        # Retry ret-0 within 7-day retention -> MUST still deduplicate without re-sending!
        p0, a0 = notify.build_staff_notification(
            encounter_id='ret-0', notification_type='normal',
            staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
        )
        res_dup = mgr.send(p0, internal_audit=a0)
        assert res_dup['accepted'] is True and res_dup['deduplicated'] is True
        assert sent_ids.count('ret-0') == 1
    finally:
        mgr.close()


def test_v13_p9_60s_timer_no_reset_on_duplicate_and_no_prior_process_monotonic(tmp_path):
    """P9: Duplicate acceptance does NOT reset running 60s timer; prior-process monotonic time is rejected."""
    from corridor import notify

    clk = _SimClock(9500.0)
    rt = runtime.Runtime(
        tmp_path / 'rt', dict(CFG, resume_wait_s=60.0),
        notifier=lambda p, attachments=None: dict(accepted=True, receipt_id='ok'),
        clock=clk,
    )
    try:
        rt.phase = 'held'
        rt.audio.encounter_id = 'enc-p9'
        rt.audio.key = ('e-p9', 'w', 1)

        # 1. Prior-process acceptance (from_prior_process=True or delivered_at=None) MUST NOT start timer
        assert rt._record_normal_acceptance(
            encounter_id='enc-p9', key=('e-p9', 'w', 1), gen_snapshot=0,
            res=dict(accepted=True, delivered_at=None, from_prior_process=True),
        ) is False
        assert rt.notified_at is None

        # 2. First valid acceptance starts timer at t=9500.0
        assert rt._record_normal_acceptance(
            encounter_id='enc-p9', key=('e-p9', 'w', 1), gen_snapshot=0,
            res=dict(accepted=True, delivered_at=9500.0, from_prior_process=False),
        ) is True
        assert rt.notified_at == 9500.0

        # 3. Duplicate acceptance 30s later MUST NOT reset notified_at to 9530.0
        assert rt._record_normal_acceptance(
            encounter_id='enc-p9', key=('e-p9', 'w', 1), gen_snapshot=0,
            res=dict(accepted=True, delivered_at=9530.0, deduplicated=True, from_prior_process=False),
        ) is True
        assert rt.notified_at == 9500.0

        # 4. Stale encounter acceptance MUST NOT affect current encounter
        assert rt._record_normal_acceptance(
            encounter_id='enc-old', key=('e-p9', 'w', 1), gen_snapshot=0,
            res=dict(accepted=True, delivered_at=9540.0, from_prior_process=False),
        ) is False
        assert rt.notified_at == 9500.0

        # 5. Restarted NotificationManager loads accepted_notifications.jsonl with delivered_at=None
        spool = tmp_path / 'spool_p9'
        m1 = notify.NotificationManager(
            lambda p, attachments=None: dict(accepted=True, receipt_id='r1'),
            clock=clk, spool_dir=spool,
        )
        p, a_rec = notify.build_staff_notification(
            encounter_id='enc-reboot', notification_type='normal',
            staff_image_path=None, raw_image_path=None, audio_status='not_applicable',
        )
        assert m1.send(p, internal_audit=a_rec)['delivered_at'] == 9500.0
        m1.close()

        m2 = notify.NotificationManager(
            lambda p, attachments=None: dict(accepted=True, receipt_id='r2'),
            clock=clk, spool_dir=spool,
        )
        try:
            restored = m2.accepted_keys[('enc-reboot', 'normal')]
            assert restored['delivered_at'] is None
            assert restored['from_prior_process'] is True
        finally:
            m2.close()
    finally:
        rt.close()


# =============================================================================
# v14 P1 Tests (NUC Current Renya Compatibility, Profile Blob Pinning,
#               ShutdownRequest 4-Tuple / exit_code, Single-Floor Isolation)
# =============================================================================

def _load_thesis_follower_blob_verifier():
    """Load pure-Python blob verifier from thesis_follower.py even without rclpy."""
    import ast as _ast
    import hashlib as _hashlib
    from pathlib import Path as _Path

    tf_file = _Path(__file__).resolve().parents[1] / 'src/care_patrol/care_patrol/thesis_follower.py'
    tree = _ast.parse(tf_file.read_text(encoding='utf-8'), filename=str(tf_file))
    keep_names = {
        'RENYA_SHA256', 'RENYA_NEW_BLOB', 'RENYA_NEW_MODULES',
        'RENYA_NUC_20261224_BLOB', 'RENYA_REVIEWED_PROFILES',
        'REVIEWED_SUPERVISED_PARENTS', '_git_blob', 'verify_reviewed_parent_dir',
    }
    selected = []
    for node in tree.body:
        if isinstance(node, _ast.Assign):
            targets = {t.id for t in node.targets if isinstance(t, _ast.Name)}
            if targets & keep_names:
                selected.append(node)
        elif isinstance(node, _ast.FunctionDef) and node.name in keep_names:
            selected.append(node)
    ns = dict(hashlib=_hashlib, Path=_Path)
    exec(compile(_ast.Module(body=selected, type_ignores=[]), str(tf_file), 'exec'), ns)
    return ns


def test_v14_p1_reviewed_parent_profiles_reject_unknown_and_mixed_blobs(tmp_path):
    """P1: verify_reviewed_parent_dir accepts d70f22d and d70f22d-nuc-20261224 atomically, rejecting unknown/mixed blobs."""
    ns = _load_thesis_follower_blob_verifier()
    profiles = ns['RENYA_REVIEWED_PROFILES']
    verify_dir = ns['verify_reviewed_parent_dir']
    git_blob = ns['_git_blob']

    assert 'd70f22d' in profiles
    assert 'd70f22d-nuc-20261224' in profiles
    assert profiles['d70f22d']['waypoint_follow.py'] == '0b27cff321b73270ea45813c924ab8f0683ae9c7'
    assert profiles['d70f22d-nuc-20261224']['waypoint_follow.py'] == 'ff121ccf026f2320be4fa2c39f70dc2e631fb81d'
    assert profiles['d70f22d-nuc-20261224']['navigation_guard.py'] == 'f8c9e4ff51842a62cf1d1e976f0e5d0109371591'
    assert profiles['d70f22d-nuc-20261224']['waypoint_io.py'] == '0adb52f7d4bbc082bc7b54ab5d979d861f8ff6ca'

    # Helper: synthesize deterministic blob matching via monkeypatched _git_blob on fake files
    def _make_dir(name, blob_map):
        d = tmp_path / name
        d.mkdir()
        for fname, bhash in blob_map.items():
            (d / fname).write_text(f'# fake {fname} {bhash}\n', encoding='utf-8')
        return d

    orig_git_blob = ns['_git_blob']
    try:
        def _fake_git_blob(data):
            text = data.decode('utf-8', errors='replace').strip()
            if text.startswith('# fake '):
                return text.split()[-1]
            return orig_git_blob(data)

        ns['_git_blob'] = _fake_git_blob

        # 1. Baseline d70f22d accepted with v4 opt-in, rejected without opt-in
        d_base = _make_dir('base', profiles['d70f22d'])
        assert verify_dir(d_base / 'waypoint_follow.py', v4_opt_in=True) == 'd70f22d'
        with pytest.raises(RuntimeError):
            verify_dir(d_base / 'waypoint_follow.py', v4_opt_in=False)

        # 2. NUC current d70f22d-nuc-20261224 accepted with v4 opt-in
        d_nuc = _make_dir('nuc', profiles['d70f22d-nuc-20261224'])
        assert verify_dir(d_nuc / 'waypoint_follow.py', v4_opt_in=True) == 'd70f22d-nuc-20261224'

        # 3. Unknown waypoint_follow.py blob rejected
        d_unknown = _make_dir('unknown', {**profiles['d70f22d-nuc-20261224'], 'waypoint_follow.py': '0' * 40})
        with pytest.raises(RuntimeError):
            verify_dir(d_unknown / 'waypoint_follow.py', v4_opt_in=True)

        # 4. Mixed-version directory (NUC waypoint_follow + baseline navigation_guard or waypoint_io) MUST be rejected
        d_mixed_ng = _make_dir('mixed_ng', {
            **profiles['d70f22d-nuc-20261224'],
            'navigation_guard.py': profiles['d70f22d']['navigation_guard.py'],
        })
        with pytest.raises(RuntimeError, match='navigation_guard.py'):
            verify_dir(d_mixed_ng / 'waypoint_follow.py', v4_opt_in=True)

        d_mixed_io = _make_dir('mixed_io', {
            **profiles['d70f22d-nuc-20261224'],
            'waypoint_io.py': profiles['d70f22d']['waypoint_io.py'],
        })
        with pytest.raises(RuntimeError, match='waypoint_io.py'):
            verify_dir(d_mixed_io / 'waypoint_follow.py', v4_opt_in=True)

        # 5. Missing required module file MUST be rejected
        d_missing = _make_dir('missing', {
            k: v for k, v in profiles['d70f22d-nuc-20261224'].items() if k != 'waypoint_io.py'
        })
        with pytest.raises(RuntimeError, match='waypoint_io.py'):
            verify_dir(d_missing / 'waypoint_follow.py', v4_opt_in=True)
    finally:
        ns['_git_blob'] = orig_git_blob

    # Sanity check real _git_blob calculation
    assert git_blob(b'') == 'e69de29bb2d1d6434b8b29ae775ad8c2e48c5391'


def test_v14_p1_shutdown_request_4tuple_exit_code_and_route_completed_contract():
    """P1: CarePatrolFollower inherits parent request_shutdown(reason, *, exit_code=1) and preserves route completed."""
    import ast as _ast
    from pathlib import Path as _Path

    tf_file = _Path(__file__).resolve().parents[1] / 'src/care_patrol/care_patrol/thesis_follower.py'
    src = tf_file.read_text(encoding='utf-8')
    tree = _ast.parse(src, filename=str(tf_file))

    follower_cls = next(
        n for n in tree.body if isinstance(n, _ast.ClassDef) and n.name == 'CarePatrolFollower'
    )
    overridden_methods = {n.name for n in follower_cls.body if isinstance(n, _ast.FunctionDef)}
    # CarePatrolFollower must NOT override request_shutdown with an incompatible signature
    assert 'request_shutdown' not in overridden_methods
    # Normal completion string contract in main()
    assert "request.reason not in ('SIGINT', 'SIGTERM', 'route completed')" in src
    # Never directly unpack ShutdownRequest internal tuple
    assert '_latched[' not in src and '_requests[' not in src

    # If real robotbase_waypoint.waypoint_follow is importable (dev PC / ROS env), verify ShutdownRequest directly
    try:
        from robotbase_waypoint import waypoint_follow as _wf
    except Exception:
        return

    req_sig = _wf.ShutdownRequest()
    req_sig.request('SIGINT', 2)
    assert req_sig.requested is True
    assert req_sig.reason == 'SIGINT'
    assert req_sig.signum == 2
    assert req_sig.started_at is not None

    req_clean = _wf.ShutdownRequest()
    req_clean.request('cleanup')
    assert req_clean.requested is True
    assert req_clean.reason == 'cleanup'

    # If NUC current exit_code support is present, verify default=1 and explicit exit_code=0
    if hasattr(req_sig, 'exit_code'):
        assert req_sig.exit_code == 1
        req_done = _wf.ShutdownRequest()
        req_done.request('route completed', exit_code=0)
        assert req_done.reason == 'route completed'
        assert req_done.exit_code == 0


def test_v14_p1_nuc_nav2_and_roboteq_normal_limits_compatibility():
    """P1: Normal Nav2 (vx_max=0.90) and Roboteq (wheel_circumference=0.594) limits remain compatible."""
    from corridor import policy

    cfg = dict(speed_m_s=0.90, vx_min_m_s=-0.30, wz_max_rad_s=0.90, wheel_circumference=0.594)
    driver = dict(drive_diagnostics_active_queries=False, wheel_circumference=0.594)
    controller = {'FollowPath.vx_min': -0.30, 'FollowPath.vx_max': 0.90, 'FollowPath.wz_max': 0.90}
    smoother = dict(max_velocity=[0.90, 0.0, 0.90], min_velocity=[-0.30, 0.0, -0.90])

    assert policy.check_normal_nav2_limits(cfg, driver, controller, smoother) is True
    # Active diagnostic queries or altered wheel_circumference or altered vx_max MUST fail
    assert policy.check_normal_nav2_limits(cfg, {**driver, 'drive_diagnostics_active_queries': True}, controller, smoother) is False
    assert policy.check_normal_nav2_limits(cfg, {**driver, 'wheel_circumference': 0.628}, controller, smoother) is False
    assert policy.check_normal_nav2_limits(cfg, driver, {**controller, 'FollowPath.vx_max': 0.50}, smoother) is False


def test_v14_p1_single_floor_guard_blocks_elevator_and_map_switch():
    """P1: CarePatrolFollower still forbids elevator/change_map/hokuyo_disable_for and external_patrol uses REVIEWED_SUPERVISED_PARENTS."""
    from pathlib import Path as _Path

    repo_root = _Path(__file__).resolve().parents[1]
    tf_src = (repo_root / 'src/care_patrol/care_patrol/thesis_follower.py').read_text(encoding='utf-8')
    ep_src = (repo_root / 'desktop/external_patrol.py').read_text(encoding='utf-8')

    assert 'elevator/Hokuyo-disable tasks not commissioned for care patrol' in tf_src
    assert 'map switching is outside single-floor patrol scope' in tf_src
    assert 'REVIEWED_SUPERVISED_PARENTS' in tf_src
    assert 'REVIEWED_SUPERVISED_PARENTS' in ep_src
    # All 4 safety approval gates remain strictly closed
    assert 'APPROVED = frozenset()' in ep_src
    assert 'NORMAL_SPEED_REVIEWED = False' in ep_src
    assert 'SUPERVISED_RELEASE_REVIEWED = False' in tf_src


def test_v14_p1_ros_follower_parent_profile_and_shutdown_exit_code_with_fake_transport(corridor_world):
    """P1 (ROS fake transport): Verify actual loaded parent class/profile, single-floor fail-closed safety, and shutdown exit_code."""
    import copy as _copy
    import dataclasses as _dataclasses
    import inspect as _inspect
    import os as _os
    from pathlib import Path as _Path

    def _clone_waypoint(wp, **updates):
        if _dataclasses.is_dataclass(wp):
            return _dataclasses.replace(wp, **updates)
        cloned = _copy.copy(wp)
        for key, value in updates.items():
            setattr(cloned, key, value)
        return cloned

    r = CorridorRun(corridor_world)

    # In-process proof that CarePatrolFollower inherits the actual Renya WaypointFollower from CARE_PATROL_PARENT_FILE
    expected_parent_file = _Path(_os.environ['CARE_PATROL_PARENT_FILE']).resolve()
    assert corridor_world.parent_file == expected_parent_file
    assert isinstance(r.f, corridor_world.adapter.CarePatrolFollower)
    assert isinstance(r.f, corridor_world.parent.WaypointFollower)
    assert issubclass(corridor_world.adapter.CarePatrolFollower, corridor_world.parent.WaypointFollower)
    assert corridor_world.parent.WaypointFollower.__module__ == 'audit_corridor_parent'
    assert corridor_world.adapter.CarePatrolFollower.__module__ == 'audit_corridor_adapter'
    assert _Path(corridor_world.parent.WaypointFollower.request_shutdown.__code__.co_filename).resolve() == expected_parent_file
    assert _Path(corridor_world.parent.ShutdownRequest.request.__code__.co_filename).resolve() == expected_parent_file
    assert r.f.parent_version in corridor_world.reviewed_supervised_parents
    assert corridor_world.parent_blob == corridor_world.reviewed_profiles[r.f.parent_version]['waypoint_follow.py']

    assert r.f.map_switch is None
    assert not r.f._native_busy()
    assert r.f.phase != 'fault'
    assert r.f.shutdown_state == 'RUNNING'
    assert not r.f.shutdown_request.requested
    assert not r.f._is_shutting_down()

    # Single-floor route safety: current route is valid, while elevator/map-switch/hokuyo-disable MUST raise ValueError
    r.f._validate_route_tasks()
    orig_wps = list(r.f.waypoints)
    assert len(orig_wps) >= 1
    try:
        for bad_kw in (dict(elevator=True), dict(change_map='14F'), dict(hokuyo_disable_for=1)):
            bad_wp = _clone_waypoint(orig_wps[0], **bad_kw)
            assert bad_wp is not orig_wps[0]
            r.f.waypoints = [bad_wp, *orig_wps[1:]]
            with pytest.raises(ValueError):
                r.f._validate_route_tasks()
    finally:
        r.f.waypoints = orig_wps
    assert not getattr(orig_wps[0], 'elevator', False)
    assert not getattr(orig_wps[0], 'change_map', '')
    assert not getattr(orig_wps[0], 'hokuyo_disable_for', 0)
    r.f._validate_route_tasks()

    # Defence-in-depth: invoking map switch on CarePatrolFollower MUST fail closed without releasing stop lock
    r.f._start_map_switch()
    assert r.f.phase == 'fault'
    assert 'map switching' in r.f.reason
    assert not r.releases()
    assert not r.f.shutdown_request.requested

    # Verify request_shutdown & ShutdownRequest match the actual loaded parent profile (d70f22d vs d70f22d-nuc-20261224)
    sig = _inspect.signature(r.f.request_shutdown)
    if r.f.parent_version == 'd70f22d-nuc-20261224':
        assert 'exit_code' in sig.parameters
        assert sig.parameters['exit_code'].default == 1
        assert hasattr(corridor_world.parent.ShutdownRequest, 'exit_code')
        r.f.request_shutdown('route completed', exit_code=0)
        assert r.f.shutdown_request.reason == 'route completed'
        assert r.f.shutdown_request.exit_code == 0
    else:
        assert r.f.parent_version == 'd70f22d'
        assert 'exit_code' not in sig.parameters
        assert not hasattr(corridor_world.parent.ShutdownRequest, 'exit_code')
        r.f.request_shutdown('route completed')
        assert r.f.shutdown_request.reason == 'route completed'
    assert r.f.shutdown_request.requested is True
    assert r.f.shutdown_request.started_at is not None
    assert r.f._is_shutting_down() is True


# =============================================================================
# v15 P10: Staff Notification Operational Readiness Tests
# =============================================================================

def _start_threaded_wsgi_test_server(app, *, handler_cls=None):
    from corridor.staff_server import SanitizedWSGIRequestHandler, create_threaded_wsgi_server
    import threading as _th
    cls = handler_cls or SanitizedWSGIRequestHandler
    srv = create_threaded_wsgi_server(app, host='127.0.0.1', port=0, handler_class=cls)
    port = srv.server_address[1]
    t = _th.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, t, f'http://127.0.0.1:{port}'


def test_v15_p10_wsgi_threaded_server_notification_and_token_log_redaction(tmp_path):
    """P10-1 & P10-8: Threaded WSGI server serves multipart uploads, enforces auth, and redacts ?token= in logs."""
    import io
    import json
    import urllib.error
    import urllib.request
    import wave
    import cv2
    from corridor.notify import HttpStaffNotifier, build_staff_notification
    from corridor.staff_server import SanitizedWSGIRequestHandler, create_wsgi_app

    log_buf = io.StringIO()

    class CapturingHandler(SanitizedWSGIRequestHandler):
        log_stream = log_buf

    secret_tok = 'p10-secret-lan-token-98765'
    app = create_wsgi_app(
        tmp_path / 'staff.db',
        tmp_path / 'media',
        auth_token=secret_tok,
        status_stale_s=30.0,
    )
    srv, th, base_url = _start_threaded_wsgi_test_server(app, handler_cls=CapturingHandler)
    try:
        # Health endpoint is accessible without auth and reports WAL + stale threshold
        with urllib.request.urlopen(f'{base_url}/api/health', timeout=2.0) as resp:
            health = json.loads(resp.read().decode('utf-8'))
        assert health['ok'] is True
        assert health['journal_mode'] == 'wal'
        assert health['status_stale_s'] == 30.0

        # Unauthenticated requests to protected endpoints MUST return 401
        for ep in ('/api/notifications', '/api/status', '/api/media/0123456789abcdef0123456789abcdef.jpg'):
            with pytest.raises(urllib.error.HTTPError) as exc_info:
                urllib.request.urlopen(f'{base_url}{ep}', timeout=2.0)
            assert exc_info.value.code == 401

        # Prepare valid JPEG and WAV files
        img_path = tmp_path / 'staff.jpg'
        cv2.imwrite(str(img_path), np.full((32, 32, 3), 120, np.uint8))
        wav_path = tmp_path / 'staff.wav'
        with wave.open(str(wav_path), 'wb') as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(16000)
            wf.writeframes(b'\x00\x00' * 1600)

        payload, _audit = build_staff_notification(
            encounter_id='enc-p10-wsgi-1',
            notification_type='normal',
            staff_image_path=img_path,
            raw_image_path=img_path,
            audio_path=wav_path,
            audio_status='ok',
            image_status='ok',
            position={'x': 1.2, 'y': 2.3},
            position_source='robot_pose_at_detection',
        )
        notifier = HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=secret_tok, timeout_s=3.0)
        res1 = notifier.send(payload, attachments={'staff_image_path': str(img_path), 'audio_path': str(wav_path)})
        assert res1['accepted'] is True
        assert res1['deduplicated'] is False
        # Duplicate is idempotent
        res2 = notifier.send(payload, attachments={'staff_image_path': str(img_path), 'audio_path': str(wav_path)})
        assert res2['accepted'] is True
        assert res2['deduplicated'] is True

        # Query-string token auth works for media/API, and raw token MUST be redacted from WSGI access logs
        with urllib.request.urlopen(f'{base_url}/api/notifications?token={secret_tok}', timeout=2.0) as resp:
            data = json.loads(resp.read().decode('utf-8'))
        assert len(data['notifications']) == 1
        assert data['notifications'][0]['encounter_id'] == 'enc-p10-wsgi-1'
        assert data['notifications'][0]['image_status'] == 'ok'

        # Path traversal MUST be rejected even with valid token
        req = urllib.request.Request(f'{base_url}/api/media/..%2F..%2Fetc%2Fpasswd', headers={'X-Care-Token': secret_tok})
        with pytest.raises(urllib.error.HTTPError) as exc_info:
            urllib.request.urlopen(req, timeout=2.0)
        assert exc_info.value.code in (400, 404)

        logs = log_buf.getvalue()
        assert secret_tok not in logs
        assert 'token=' not in logs
        assert '"GET /api/notifications" 200' in logs
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=2.0)


def test_v15_p10_sqlite_wal_busy_timeout_and_concurrent_access(tmp_path):
    """P10-2: SQLite uses WAL + busy_timeout=10000 + NORMAL + FK=ON and handles concurrent threads without lock errors."""
    import threading as _th
    from corridor.staff_server import StaffNotificationStore

    db_path = tmp_path / 'concurrent.db'
    store = StaffNotificationStore(db_path, tmp_path / 'media', auth_token='tok-wal')
    assert store.journal_mode == 'wal'

    with store._connect() as con:
        assert con.execute('PRAGMA busy_timeout').fetchone()[0] == 10000
        assert con.execute('PRAGMA foreign_keys').fetchone()[0] == 1
        assert con.execute('PRAGMA synchronous').fetchone()[0] == 1  # NORMAL
        assert str(con.execute('PRAGMA journal_mode').fetchone()[0]).lower() == 'wal'

    errors = []
    created_ids = []
    id_lock = _th.Lock()

    def writer_notifications():
        try:
            for i in range(20):
                enc = f'enc-conc-{i:02d}'
                store.register_notification({
                    'encounter_id': enc,
                    'notification_type': 'normal',
                    'detected_at_iso': '2026-12-24T10:00:00+00:00',
                    'audio_status': 'not_applicable',
                    'image_status': 'missing',
                    'image_error_code': 'IMAGE_MISSING',
                })
                with id_lock:
                    created_ids.append(enc)
        except Exception as exc:
            errors.append(('writer_notifications', exc))

    def reader_notifications():
        try:
            for _ in range(30):
                store.list_notifications()
        except Exception as exc:
            errors.append(('reader_notifications', exc))

    def status_worker():
        try:
            for i in range(30):
                store.update_status('running' if i % 2 == 0 else 'held', f'step-{i}')
                st = store.get_status()
                assert st['connection_state'] == 'connected'
        except Exception as exc:
            errors.append(('status_worker', exc))

    def resume_worker():
        try:
            handled = set()
            deadline = time.monotonic() + 5.0
            while len(handled) < 10 and time.monotonic() < deadline:
                with id_lock:
                    candidates = [e for e in created_ids if e not in handled]
                for enc in candidates[:3]:
                    rec = store.create_resume_request(encounter_id=enc, operator='nurse-A')
                    store.ack_resume_request(rec['id'], status='consumed', note='ok')
                    handled.add(enc)
                time.sleep(0.005)
        except Exception as exc:
            errors.append(('resume_worker', exc))

    threads = [
        _th.Thread(target=writer_notifications),
        _th.Thread(target=reader_notifications),
        _th.Thread(target=status_worker),
        _th.Thread(target=resume_worker),
    ]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=10.0)

    assert not errors, f'Concurrent SQLite errors: {errors}'
    rows = store.list_notifications(limit=50)
    assert len(rows) == 20


def test_v15_p10_sqlite_schema_migration_preserves_existing_data(tmp_path):
    """P10-2: Existing pre-v15 SQLite DB migrates cleanly without losing rows and backfills missing-image status."""
    import sqlite3
    from corridor.staff_server import StaffNotificationStore

    db_path = tmp_path / 'legacy.db'
    con = sqlite3.connect(str(db_path))
    con.executescript("""
        CREATE TABLE notifications (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            receipt_id TEXT NOT NULL UNIQUE,
            encounter_id TEXT NOT NULL,
            notification_type TEXT NOT NULL,
            staff_image_file TEXT,
            raw_image_ref TEXT,
            audio_file TEXT,
            audio_status TEXT NOT NULL,
            audio_error TEXT,
            pos_x REAL,
            pos_y REAL,
            position_source TEXT NOT NULL DEFAULT 'unavailable',
            detected_at_ns INTEGER NOT NULL,
            detected_at_iso TEXT NOT NULL,
            person_count INTEGER NOT NULL,
            fall_suspect INTEGER NOT NULL,
            fall_evidence_json TEXT,
            created_at_s REAL NOT NULL,
            UNIQUE(encounter_id, notification_type)
        );
        INSERT INTO notifications (
            receipt_id, encounter_id, notification_type, staff_image_file,
            audio_status, detected_at_ns, detected_at_iso, person_count, fall_suspect, created_at_s
        ) VALUES
            ('rcpt-1', 'legacy-with-img', 'normal', 'aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa.jpg',
             'not_applicable', 1766451600000000000, '2026-12-23T01:00:00+00:00', 1, 0, 1766451600.0),
            ('rcpt-2', 'legacy-no-img', 'fall_suspect', NULL,
             'not_applicable', 1766451900000000000, '2026-12-23T01:05:00+00:00', 1, 1, 1766451900.0);
    """)
    con.commit()
    con.close()

    store = StaffNotificationStore(db_path, tmp_path / 'media', auth_token='tok-mig')
    rows = {r['encounter_id']: r for r in store.list_notifications(limit=10)}
    assert set(rows.keys()) == {'legacy-with-img', 'legacy-no-img'}
    assert rows['legacy-with-img']['image_status'] == 'ok'
    assert rows['legacy-with-img']['image_error_code'] is None
    assert rows['legacy-no-img']['image_status'] == 'missing'
    assert rows['legacy-no-img']['image_error_code'] == 'IMAGE_MISSING'
    assert '画像' in (rows['legacy-no-img']['image_error_message'] or '')


def test_v15_p10_missing_image_status_in_db_api_and_ui_without_dropping_notification(tmp_path):
    """P10-3: Missing image status/code/message propagate to DB, API, and Japanese UI without leaking paths or dropping notification."""
    import json
    import urllib.request
    from corridor.notify import HttpStaffNotifier, build_staff_notification
    from corridor.staff_server import SMARTPHONE_HTML, create_wsgi_app

    tok = 'tok-img-miss'
    app = create_wsgi_app(tmp_path / 'staff.db', tmp_path / 'media', auth_token=tok)
    srv, th, base_url = _start_threaded_wsgi_test_server(app)
    try:
        payload, _audit = build_staff_notification(
            encounter_id='enc-img-missing-1',
            notification_type='normal',
            staff_image_path=tmp_path / 'nonexistent_frame.jpg',
            raw_image_path=None,
            audio_path=None,
            audio_status='capture_failed',
            audio_error='[audio_capture_failed] /home/inoue-yuki/private/rec.wav',
            image_status='missing',
            image_error_code='IMAGE_MISSING',
        )
        notifier = HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=tok, timeout_s=3.0)
        res = notifier.send(payload, attachments={'staff_image_path': str(tmp_path / 'nonexistent_frame.jpg')})
        assert res['accepted'] is True

        req = urllib.request.Request(f'{base_url}/api/notifications', headers={'X-Care-Token': tok})
        with urllib.request.urlopen(req, timeout=2.0) as resp:
            raw_json = resp.read().decode('utf-8')
        assert '/home/inoue-yuki' not in raw_json
        assert 'nonexistent_frame.jpg' not in raw_json
        body = json.loads(raw_json)
        assert len(body['notifications']) == 1
        n = body['notifications'][0]
        assert n['encounter_id'] == 'enc-img-missing-1'
        assert n['staff_image_url'] is None
        assert n['image_status'] == 'missing'
        assert n['image_error_code'] == 'IMAGE_MISSING'
        assert '画像' in (n['image_error_message'] or '')
        assert n['audio_status'] == 'capture_failed'

        # Verify staff smartphone HTML explicitly handles missing image + preserves audio notice + 3s polling
        assert 'media-missing' in SMARTPHONE_HTML
        assert 'image_status' in SMARTPHONE_HTML
        assert 'image_error_message' in SMARTPHONE_HTML
        assert 'audio_status' in SMARTPHONE_HTML
        assert 'setInterval' in SMARTPHONE_HTML and '3000' in SMARTPHONE_HTML
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=2.0)


def test_v15_p10_ack_retry_wired_into_runtime_tick_and_duplicate_resume_safe(tmp_path):
    """P10-4: Failed resume ACKs are retried via Runtime.tick() even after leaving held, without duplicate patrol resume."""
    from corridor.notify import HttpResumePoller
    from corridor.runtime import Runtime
    from corridor.staff_server import create_wsgi_app

    tok = 'tok-ack-wire'
    app = create_wsgi_app(tmp_path / 'staff.db', tmp_path / 'media', auth_token=tok)
    store = app.config['STAFF_STORE'] if hasattr(app, 'config') else app.staff_store
    srv, th, base_url = _start_threaded_wsgi_test_server(app)
    rt = None
    try:
        store.register_notification({
            'encounter_id': 'enc-ack-1',
            'notification_type': 'normal',
            'detected_at_iso': '2026-12-24T12:00:00+00:00',
            'audio_status': 'ok',
            'image_status': 'missing',
            'image_error_code': 'IMAGE_MISSING',
        })
        req1 = store.create_resume_request(encounter_id='enc-ack-1', operator='nurse-1')

        poller = HttpResumePoller(
            base_url,
            auth_token=tok,
            timeout_s=2.0,
            poll_interval_s=0.05,
            max_ack_retries=1,
            ack_retry_interval_s=0.05,
            failed_ack_retry_interval_s=0.05,
            max_failed_ack_cycles=5,
        )
        orig_do_ack = poller._do_http_ack
        ack_gate = {'allow': False, 'calls': 0}

        def gated_ack(request_id, status, note):
            ack_gate['calls'] += 1
            if not ack_gate['allow']:
                return False
            return orig_do_ack(request_id, status, note)

        poller._do_http_ack = gated_ack

        cfg = dict(CFG, notify_url=f'{base_url}/api/notifications', notify_auth_token=tok, enable_status_publish=False)
        rt = Runtime(
            tmp_path / 'rt',
            cfg,
            infer=lambda *a, **kw: None,
            resume_poller=poller,
        )
        # Put runtime into held state for enc-ack-1
        key = ('ev-1', 1, 1)
        rt.phase = 'held'
        rt.audio.key = key
        rt.audio.encounter_id = 'enc-ack-1'
        rt.audio.state = 'done'

        # First poll triggers async fetch; second tick consumes the fetched resume request
        held_status = {'phase': 'held', 'event': 'ev-1', 'window': 1, 'area_session': 1, 'sent': 100.0}
        rt.tick(held_status, now=100.0)
        poller.wait_idle(timeout=2.0)
        rt.tick(held_status, now=100.2)
        poller.wait_idle(timeout=2.0)

        assert rt.staff_resume_requested is True
        assert rt.requested == key
        assert len(poller.unacked_failed) == 1
        assert store.list_resume_requests(status='requested')[0]['id'] == req1['id']

        # Duplicate consumption of the same request ID MUST NOT re-trigger patrol resume
        dup_outcomes = rt.consume_resume_requests([{'id': req1['id'], 'encounter_id': 'enc-ack-1', 'operator': 'nurse-1'}], now=100.3)
        assert dup_outcomes == []

        # Now leave 'held' (patrol resumed) and restore server ACK reachability; Runtime.tick() must retry failed ACKs
        ack_gate['allow'] = True
        rt.tick({'phase': 'running'}, now=100.5)
        poller.wait_idle(timeout=2.0)
        assert len(poller.unacked_failed) == 0
        assert store.list_resume_requests(status='requested') == []
        consumed = store.list_resume_requests(status='consumed')
        assert any(r['id'] == req1['id'] for r in consumed)

        # Stale encounter request is rejected cleanly
        stale_outcomes = rt.consume_resume_requests([{'id': 999, 'encounter_id': 'enc-old-other', 'operator': 'nurse-2'}], now=100.6)
        assert stale_outcomes == [(999, 'rejected', 'stale_or_mismatched_encounter')]
    finally:
        if rt is not None:
            rt.close()
        srv.shutdown()
        srv.server_close()
        th.join(timeout=2.0)


def test_v15_p10_fsync_failure_retains_unsent_and_emergency_cap_preserves_fall_priority(tmp_path, monkeypatch):
    """P10-5: _fsync_file OSError is never swallowed; unsent stays in RAM with spool_degraded and fall_suspect priority under cap."""
    import os as _os
    from corridor.notify import NotificationManager, build_staff_notification

    class AlwaysFailTransport:
        def send(self, payload, attachments=None):
            return {'accepted': False, 'error': 'offline'}

    mgr = NotificationManager(
        AlwaysFailTransport(),
        spool_dir=tmp_path / 'spool',
        max_pending=3,
        max_pending_emergency=6,
        retry_interval_s=999.0,
    )
    try:
        real_fsync = _os.fsync

        def boom_fsync(fd):
            raise OSError(5, 'Input/output error')

        monkeypatch.setattr(_os, 'fsync', boom_fsync)

        # Enqueue 6 normal + 2 fall_suspect notifications while fsync fails (prolonged disk fault)
        for i in range(6):
            p, audit = build_staff_notification(
                encounter_id=f'enc-norm-{i}',
                notification_type='normal',
                staff_image_path=None,
                raw_image_path=None,
                audio_status='not_applicable',
                image_status='missing',
                image_error_code='IMAGE_MISSING',
            )
            mgr.enqueue(p, internal_audit=audit)
        for j in range(2):
            p, audit = build_staff_notification(
                encounter_id=f'enc-fall-{j}',
                notification_type='fall_suspect',
                staff_image_path=None,
                raw_image_path=None,
                audio_status='not_applicable',
                image_status='missing',
                image_error_code='IMAGE_MISSING',
                fall_suspect=True,
            )
            mgr.enqueue(p, internal_audit=audit)
        mgr.wait_idle(timeout=3.0)

        st = mgr.status_summary()
        assert st['spool_degraded'] is True
        assert st['pending_count'] <= 6
        assert st['memory_emergency_evictions'] >= 2
        # Both fall_suspect notifications MUST be preserved over older normal notifications
        assert ('enc-fall-0', 'fall_suspect') in mgr.pending
        assert ('enc-fall-1', 'fall_suspect') in mgr.pending

        # Disk recovers: fsync works again -> next persistence clears spool_degraded
        monkeypatch.setattr(_os, 'fsync', real_fsync)
        p_rec, audit_rec = build_staff_notification(
            encounter_id='enc-recovered',
            notification_type='normal',
            staff_image_path=None,
            raw_image_path=None,
            audio_status='not_applicable',
            image_status='missing',
            image_error_code='IMAGE_MISSING',
        )
        mgr.enqueue(p_rec, internal_audit=audit_rec)
        mgr.wait_idle(timeout=3.0)
        assert mgr.status_summary()['spool_degraded'] is False
    finally:
        mgr.close()


def test_v15_p10_retention_purge_protects_active_resume_and_runs_scheduler(tmp_path):
    """P10-6: purge_expired() protects active requested resume encounters, deletes DB before media, and runs via scheduler."""
    import cv2
    from corridor.staff_server import StaffNotificationStore

    store = StaffNotificationStore(tmp_path / 'purge.db', tmp_path / 'media', auth_token='tok-purge', retention_days=7)
    img_bytes = cv2.imencode('.jpg', np.full((16, 16, 3), 80, np.uint8))[1].tobytes()

    for enc in ('enc-old-free', 'enc-old-active', 'enc-fresh'):
        store.register_notification(
            {
                'encounter_id': enc,
                'notification_type': 'normal',
                'detected_at_iso': '2026-12-24T00:00:00+00:00',
                'audio_status': 'not_applicable',
                'image_status': 'ok',
            },
            image_bytes=img_bytes,
            image_name='img.jpg',
        )
    req_active = store.create_resume_request(encounter_id='enc-old-active', operator='nurse-1')

    rows_before = {r['encounter_id']: r for r in store.list_notifications(limit=10)}
    free_img = store.get_media_path(rows_before['enc-old-free']['staff_image_url'].split('/')[-1])
    active_img = store.get_media_path(rows_before['enc-old-active']['staff_image_url'].split('/')[-1])
    assert free_img is not None and free_img.exists()
    assert active_img is not None and active_img.exists()

    # Backdate enc-old-free and enc-old-active to 10 days ago
    old_ts = time.time() - (10 * 86400)
    with store._connect() as con:
        con.execute("UPDATE notifications SET created_at_s=? WHERE encounter_id IN ('enc-old-free', 'enc-old-active')", (old_ts,))
        con.commit()

    purged = store.purge_expired()
    assert purged == 1
    remaining = {r['encounter_id'] for r in store.list_notifications(limit=10)}
    assert remaining == {'enc-old-active', 'enc-fresh'}
    assert not free_img.exists()
    assert active_img.exists()

    # Acknowledge enc-old-active and backdate resume_requests.created_at_s -> background scheduler purges it cleanly
    store.ack_resume_request(req_active['id'], status='consumed', note='done')
    with store._connect() as con:
        con.execute("UPDATE resume_requests SET created_at_s=? WHERE id=?", (old_ts, req_active['id']))
        con.commit()

    store.start_purge_scheduler(interval_s=0.05)
    try:
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            rem = {r['encounter_id'] for r in store.list_notifications(limit=10)}
            if 'enc-old-active' not in rem:
                break
            time.sleep(0.05)
        assert {r['encounter_id'] for r in store.list_notifications(limit=10)} == {'enc-fresh'}
        assert not active_img.exists()
        assert store.list_resume_requests() == []
    finally:
        store.stop_purge_scheduler(timeout=2.0)


def test_v15_p10_nonblocking_status_publisher_stale_detection_and_60s_timer_preserved(tmp_path):
    """P10-7: HttpStatusPublisher never blocks Runtime.tick(), server/UI detect stale/disconnected status, 60s timer preserved."""
    from http.server import BaseHTTPRequestHandler, HTTPServer
    import json
    import threading as _th
    from corridor.notify import HttpStatusPublisher
    from corridor.runtime import Runtime
    from corridor.staff_server import SMARTPHONE_HTML, StaffNotificationStore

    received = []

    class SlowStatusHandler(BaseHTTPRequestHandler):
        def do_POST(self):
            length = int(self.headers.get('Content-Length') or '0')
            body = json.loads(self.rfile.read(length).decode('utf-8') or '{}')
            time.sleep(0.35)
            received.append(body)
            resp = json.dumps({'ok': True}).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(resp)))
            self.end_headers()
            self.wfile.write(resp)

        def log_message(self, *args):
            pass

    srv = HTTPServer(('127.0.0.1', 0), SlowStatusHandler)
    port = srv.server_address[1]
    th = _th.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    rt = None
    try:
        pub = HttpStatusPublisher(
            f'http://127.0.0.1:{port}',
            auth_token='tok-st',
            timeout_s=2.0,
            publish_interval_s=0.1,
            min_change_interval_s=0.05,
        )
        rt = Runtime(
            tmp_path / 'rt',
            dict(CFG, resume_wait_s=60.0),
            infer=lambda *a, **kw: None,
            status_publisher=pub,
        )
        t0 = time.monotonic()
        rt.tick({'phase': 'running'}, now=10.0)
        elapsed = time.monotonic() - t0
        assert elapsed < 0.1, f'Runtime.tick() blocked by slow /api/status: {elapsed:.3f}s'
        assert pub.wait_idle(timeout=2.0) is True
        assert received and received[-1]['phase'] == 'running'

        # Verify server-side stale & disconnected detection
        store = StaffNotificationStore(tmp_path / 'status.db', tmp_path / 'media', auth_token='tok-st', status_stale_s=30.0)
        st0 = store.get_status(now_s=1000.0)
        assert st0['connection_state'] == 'disconnected'
        assert st0['stale'] is True

        store.update_status('running', 'patrol active')
        st1 = store.get_status()
        assert st1['connection_state'] == 'connected'
        assert st1['stale'] is False
        assert st1['phase'] == 'running'

        st2 = store.get_status(now_s=st1['updated_at_s'] + 35.0)
        assert st2['connection_state'] == 'stale'
        assert st2['stale'] is True
        assert st2['phase'] == 'disconnected' and '通信途絶' in st2['display_status']
        assert 'status-pill' in SMARTPHONE_HTML and 'stale' in SMARTPHONE_HTML

        # Verify 60s auto-resume timer contract still starts strictly from confirmed acceptance
        key = ('ev-60', 1, 1)
        rt.phase = 'held'
        rt.last = 259.0
        rt.audio.key = key
        rt.audio.encounter_id = 'enc-60'
        rt.audio.state = 'done'
        rt.notified_key = key
        rt.notified_at = 200.0
        proven_status = {
            'phase': 'held', 'event': 'ev-60', 'window': 1, 'area_session': 1,
            'trial_mode': 'supervised', 'interaction_safe': True, 'area_ack': True,
            'manual_hold': False, 'operator_ended': False, 'sent': 259.0,
            'timing': {'event_id': 'ev-60', 'nav2_terminal': 190.0, 'stationary_confirmed': 191.0},
        }
        rt.tick(proven_status, now=259.0)
        assert rt.requested != key
        proven_status_60 = dict(proven_status, sent=260.0)
        rt.last = 260.0
        rt.tick(proven_status_60, now=260.0)
        assert rt.requested == key
    finally:
        if rt is not None:
            rt.close()
        srv.shutdown()
        srv.server_close()
        th.join(timeout=2.0)


def _install_mock_ros_for_live_audit(monkeypatch, *, active_queries=False, wheel=0.594,
                                     map_path='/tmp/map.yaml', external_stop=False,
                                     active_goal=False, conflict_stop_pub=False):
    """Install lightweight offline ROS 2 stubs to exercise site_audit.live_audit_for_reviewed_parent."""
    import sys as _sys
    import types as _types

    events = []
    subs_created = []
    destroyed = {'node': 0, 'shutdown': 0, 'clients': 0}
    now_ns = [10_000_000_000]

    class _Endpoint:
        def __init__(self, full_name):
            ns, name = full_name.rsplit('/', 1)
            self.node_namespace = ns or '/'
            self.node_name = name

    class _Clock:
        def now(self):
            return _types.SimpleNamespace(nanoseconds=now_ns[0])

    class _ParameterType:
        PARAMETER_BOOL = 1
        PARAMETER_DOUBLE = 3
        PARAMETER_STRING = 4
        PARAMETER_DOUBLE_ARRAY = 8

    def _pv(val):
        if isinstance(val, bool):
            return _types.SimpleNamespace(type=_ParameterType.PARAMETER_BOOL, bool_value=val)
        if isinstance(val, float):
            return _types.SimpleNamespace(type=_ParameterType.PARAMETER_DOUBLE, double_value=val)
        if isinstance(val, str):
            return _types.SimpleNamespace(type=_ParameterType.PARAMETER_STRING, string_value=val)
        if isinstance(val, list):
            return _types.SimpleNamespace(type=_ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=val)
        return _types.SimpleNamespace(type=0)

    class _GetParameters:
        class Request:
            def __init__(self):
                self.names = []

    class _GetState:
        class Request:
            pass

    class _Future:
        def __init__(self, res):
            self._res = res

        def done(self):
            return True

        def result(self):
            return self._res

    class _Client:
        def __init__(self, srv, path):
            self.srv = srv
            self.path = path

        def wait_for_service(self, timeout_sec=2):
            return True

        def call_async(self, req):
            events.append(('service', self.path, list(getattr(req, 'names', []))))
            if self.path == '/roboteq_ros2_driver/get_parameters':
                vals = []
                for name in req.names:
                    if name == 'drive_diagnostics_active_queries':
                        vals.append(_pv(active_queries))
                    elif name == 'wheel_circumference':
                        vals.append(_pv(wheel))
                    else:
                        vals.append(_pv(None))
                return _Future(_types.SimpleNamespace(values=vals))
            if self.path == '/map_server/get_parameters':
                return _Future(_types.SimpleNamespace(values=[_pv(str(map_path))]))
            if self.path == '/controller_server/get_parameters':
                return _Future(_types.SimpleNamespace(values=[_pv(0.90), _pv(-0.30), _pv(0.90)]))
            if self.path == '/velocity_smoother/get_parameters':
                return _Future(_types.SimpleNamespace(values=[_pv([0.90, 0.0, 0.90]), _pv([-0.30, 0.0, -0.90])]))
            if self.path.endswith('/get_state'):
                return _Future(_types.SimpleNamespace(current_state=_types.SimpleNamespace(label='active')))
            return _Future(None)

    class _Node:
        def __init__(self, name):
            self.name = name
            self._subs = {}
            self._clock = _Clock()
            self._spin_count = 0

        def get_clock(self):
            return self._clock

        def create_subscription(self, msg_type, topic, cb, qos):
            events.append(('sub', topic))
            subs_created.append(topic)
            self._subs[topic] = cb
            return _types.SimpleNamespace(topic=topic)

        def create_client(self, srv, path):
            return _Client(srv, path)

        def destroy_client(self, client):
            destroyed['clients'] += 1

        def destroy_node(self):
            destroyed['node'] += 1

        def get_node_names_and_namespaces(self):
            return [
                ('roboteq_ros2_driver', '/'),
                ('twist_mux', '/'),
                ('bt_navigator', '/'),
            ]

        def get_publishers_info_by_topic(self, topic):
            mapping = {
                '/cmd_vel': ['/twist_mux'],
                '/odom': ['/roboteq_ros2_driver'],
                '/roboteq/drive_diagnostics': ['/roboteq_ros2_driver'],
                '/navigate_to_pose/_action/status': ['/bt_navigator'],
                '/navigate_through_poses/_action/status': ['/bt_navigator'],
            }
            if conflict_stop_pub and topic == '/stop':
                return [_Endpoint('/rogue_stopper')]
            return [_Endpoint(n) for n in mapping.get(topic, [])]

        def get_subscriptions_info_by_topic(self, topic):
            mapping = {
                '/stop': ['/roboteq_ros2_driver', '/twist_mux'],
                '/cmd_vel_direct': ['/twist_mux'],
                '/cmd_vel': ['/roboteq_ros2_driver'],
            }
            return [_Endpoint(n) for n in mapping.get(topic, [])]

    created_nodes = []

    def _spin_once(node, timeout_sec=0.1):
        node._spin_count += 1
        now_ns[0] += 100_000_000
        if '/elevator_safety_stop' in node._subs and node._spin_count == 1:
            node._subs['/elevator_safety_stop'](_types.SimpleNamespace(data=external_stop))
        for action in ('navigate_to_pose', 'navigate_through_poses'):
            t = f'/{action}/_action/status'
            if t in node._subs and node._spin_count == 1:
                st_list = [_types.SimpleNamespace(status=2)] if (active_goal and action == 'navigate_to_pose') else []
                node._subs[t](_types.SimpleNamespace(status_list=st_list))
        if '/roboteq/drive_diagnostics' in node._subs:
            sec = now_ns[0] // 10**9
            nsec = now_ns[0] % 10**9
            diag_msg = _types.SimpleNamespace(
                header=_types.SimpleNamespace(stamp=_types.SimpleNamespace(sec=sec, nanosec=nsec)),
                status=[_types.SimpleNamespace(name='roboteq/drive', level=b'\x01', values=[])],
            )
            node._subs['/roboteq/drive_diagnostics'](diag_msg)

    fake_rclpy = _types.ModuleType('rclpy')
    fake_rclpy.init = lambda **kw: events.append(('init',))
    fake_rclpy.create_node = lambda name, **kw: (created_nodes.append(_Node(name)) or created_nodes[-1])
    fake_rclpy.spin_once = _spin_once
    fake_rclpy.try_shutdown = lambda: destroyed.__setitem__('shutdown', destroyed['shutdown'] + 1)

    fake_qos = _types.ModuleType('rclpy.qos')
    fake_qos.QoSProfile = lambda **kw: kw
    fake_qos.DurabilityPolicy = _types.SimpleNamespace(TRANSIENT_LOCAL=1)
    fake_qos.qos_profile_sensor_data = object()

    fake_signals = _types.ModuleType('rclpy.signals')
    fake_signals.SignalHandlerOptions = _types.SimpleNamespace(NO='NO')

    fake_diag = _types.ModuleType('diagnostic_msgs.msg')
    fake_diag.DiagnosticArray = object
    fake_action = _types.ModuleType('action_msgs.msg')
    fake_action.GoalStatusArray = object
    fake_rcli_srv = _types.ModuleType('rcl_interfaces.srv')
    fake_rcli_srv.GetParameters = _GetParameters
    fake_rcli_msg = _types.ModuleType('rcl_interfaces.msg')
    fake_rcli_msg.ParameterType = _ParameterType
    fake_lc_srv = _types.ModuleType('lifecycle_msgs.srv')
    fake_lc_srv.GetState = _GetState
    fake_std_msg = _types.ModuleType('std_msgs.msg')
    fake_std_msg.Bool = object

    for mod_name, mod_obj in [
        ('rclpy', fake_rclpy),
        ('rclpy.qos', fake_qos),
        ('rclpy.signals', fake_signals),
        ('diagnostic_msgs', _types.ModuleType('diagnostic_msgs')),
        ('diagnostic_msgs.msg', fake_diag),
        ('action_msgs', _types.ModuleType('action_msgs')),
        ('action_msgs.msg', fake_action),
        ('rcl_interfaces', _types.ModuleType('rcl_interfaces')),
        ('rcl_interfaces.srv', fake_rcli_srv),
        ('rcl_interfaces.msg', fake_rcli_msg),
        ('lifecycle_msgs', _types.ModuleType('lifecycle_msgs')),
        ('lifecycle_msgs.srv', fake_lc_srv),
        ('std_msgs', _types.ModuleType('std_msgs')),
        ('std_msgs.msg', fake_std_msg),
    ]:
        monkeypatch.setitem(_sys.modules, mod_name, mod_obj)

    return events, subs_created, destroyed


def _load_site_audit_with_stubs(monkeypatch, parent_version):
    """Import desktop/site_audit.py with controlled reviewed_parent() and real check_autonomy helpers."""
    import importlib
    import importlib.util
    from pathlib import Path
    import sys as _sys
    import types as _types

    repo_root = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(repo_root / 'desktop'))

    if 'psutil' not in _sys.modules and importlib.util.find_spec('psutil') is None:
        monkeypatch.setitem(_sys.modules, 'psutil', _types.ModuleType('psutil'))

    fake_tf = _types.ModuleType('care_patrol.thesis_follower')
    fake_tf.REVIEWED_SUPERVISED_PARENTS = frozenset({'d70f22d', 'd70f22d-nuc-20261224'})
    fake_tf.SUPERVISED_RELEASE_REVIEWED = False
    fake_tf.reviewed_parent = lambda: parent_version

    fake_rde = _types.ModuleType('care_patrol.real_drive_evidence')
    fake_rde.parse_drive_status = lambda level, kv: dict(
        valid=True,
        near_zero_wheel_sample=True,
        zero_driver_command_sample=True,
        last_stop_request='false',
        encoder_age_sec=0.05,
    )

    fake_pkg = _types.ModuleType('care_patrol')
    fake_pkg.__path__ = []
    monkeypatch.setitem(_sys.modules, 'care_patrol', fake_pkg)
    monkeypatch.setitem(_sys.modules, 'care_patrol.thesis_follower', fake_tf)
    monkeypatch.setitem(_sys.modules, 'care_patrol.real_drive_evidence', fake_rde)

    # Provide lightweight site_runtime / normal_launcher only if missing from desktop/
    if not (repo_root / 'desktop/site_runtime.py').is_file():
        sr = _types.ModuleType('site_runtime')
        for attr in ('STATE', 'OVERLAY', 'DRIVER', 'NAV', 'NAV_NODES', 'query',
                     'actual_driver', 'params', 'verify_env', 'graph_snapshot', 'ROOT'):
            setattr(sr, attr, None)
        monkeypatch.setitem(_sys.modules, 'site_runtime', sr)
    if not (repo_root / 'desktop/normal_launcher.py').is_file():
        nl = _types.ModuleType('normal_launcher')
        nl.inputs = None
        nl.launch_process = None
        monkeypatch.setitem(_sys.modules, 'normal_launcher', nl)

    monkeypatch.delitem(_sys.modules, 'site_audit', raising=False)
    import site_audit
    return importlib.reload(site_audit)


def test_v16_live_audit_legacy_d70f22d_delegates_to_check_autonomy(monkeypatch, tmp_path):
    """Legacy d70f22d MUST delegate directly to unmodified launcher.check_autonomy.live_audit."""
    import sys as _sys
    import types as _types

    monkeypatch.setenv('ROS_DOMAIN_ID', '54')
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    site_audit = _load_site_audit_with_stubs(monkeypatch, 'd70f22d')

    called = []
    fake_ca = _types.ModuleType('launcher.check_autonomy')
    fake_ca.ACTIONS = ('navigate_to_pose', 'navigate_through_poses')
    fake_ca.finite = lambda v: isinstance(v, (int, float))
    fake_ca.graph_checks = lambda *a: {}
    fake_ca.summarize_samples = lambda *a: {}
    fake_ca.wait_graph = lambda *a: (None, [])

    def _sentinel_live_audit(plan, expected_map, seconds):
        called.append((plan, expected_map, seconds))
        return {'delegated': True, 'release_gate': False, 'motion_authorized': False}

    fake_ca.live_audit = _sentinel_live_audit
    fake_launcher = _types.ModuleType('launcher')
    fake_launcher.__path__ = []
    monkeypatch.setitem(_sys.modules, 'launcher', fake_launcher)
    monkeypatch.setitem(_sys.modules, 'launcher.check_autonomy', fake_ca)

    mp = tmp_path / '15F.yaml'
    mp.write_text('image: 15F.pgm\n')
    res = site_audit.live_audit_for_reviewed_parent({'count': 2}, mp, 5)
    assert res['delegated'] is True
    assert res['release_gate'] is False
    assert res['motion_authorized'] is False
    assert called == [({'count': 2}, mp, 5)]


def test_v16_live_audit_rejects_unknown_parent_and_wrong_env(monkeypatch, tmp_path):
    """Unknown/mixed parent profile and wrong ROS env MUST raise before ROS init."""
    mp = tmp_path / '15F.yaml'
    mp.write_text('image: 15F.pgm\n')

    # Wrong ROS_DOMAIN_ID / ROS_DISTRO
    monkeypatch.setenv('ROS_DOMAIN_ID', '0')
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    site_audit = _load_site_audit_with_stubs(monkeypatch, 'd70f22d-nuc-20261224')
    with pytest.raises(ValueError, match='explicit ROS Jazzy / domain 54 required'):
        site_audit.live_audit_for_reviewed_parent({'count': 2}, mp, 5)

    # Unknown / mixed parent profile
    monkeypatch.setenv('ROS_DOMAIN_ID', '54')
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    site_audit = _load_site_audit_with_stubs(monkeypatch, 'd70f22d-mixed-unreviewed')
    events, subs_created, _ = _install_mock_ros_for_live_audit(monkeypatch, map_path=mp)
    with pytest.raises(ValueError, match='wrong parent version'):
        site_audit.live_audit_for_reviewed_parent({'count': 2}, mp, 5)
    assert events == [] and subs_created == []


def test_v16_live_audit_nuc_profile_normal_and_presubscription_order(monkeypatch, tmp_path):
    """NUC profile d70f22d-nuc-20261224 runs full audit with pre-subscription passive check & clean shutdown."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '54')
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    mp = tmp_path / '15F.yaml'
    mp.write_text('image: 15F.pgm\n')

    site_audit = _load_site_audit_with_stubs(monkeypatch, 'd70f22d-nuc-20261224')
    events, subs_created, destroyed = _install_mock_ros_for_live_audit(
        monkeypatch, active_queries=False, wheel=0.594, map_path=mp,
    )

    # Advance monotonic clock deterministically without sleeping 8 seconds
    mono = [0.0]

    def _fast_mono():
        mono[0] += 0.25
        return mono[0]

    monkeypatch.setattr(site_audit.time, 'monotonic', _fast_mono)

    report = site_audit.live_audit_for_reviewed_parent({'count': 2}, mp, 3)

    # Passive query parameter check MUST precede /roboteq/drive_diagnostics subscription
    param_idx = next(
        i for i, e in enumerate(events)
        if e[0] == 'service' and e[1] == '/roboteq_ros2_driver/get_parameters'
    )
    diag_sub_idx = next(
        i for i, e in enumerate(events)
        if e == ('sub', '/roboteq/drive_diagnostics')
    )
    assert param_idx < diag_sub_idx

    assert all(report['checks'].values()), {k: v for k, v in report['checks'].items() if not v}
    assert report['driver']['drive_diagnostics_active_queries'] is False
    assert report['driver']['wheel_circumference'] == 0.594
    assert report['controller']['FollowPath.vx_max'] == 0.90
    assert report['release_gate'] is False
    assert report['motion_authorized'] is False
    assert destroyed['node'] == 1 and destroyed['shutdown'] == 1


def test_v16_live_audit_nuc_rejects_active_queries_without_subscribing_and_cleans_up(monkeypatch, tmp_path):
    """Active queries enabled (or unconfirmed) MUST block BEFORE creating diagnostic subscription and clean up ROS."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '54')
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    mp = tmp_path / '15F.yaml'
    mp.write_text('image: 15F.pgm\n')

    site_audit = _load_site_audit_with_stubs(monkeypatch, 'd70f22d-nuc-20261224')
    _, subs_created, destroyed = _install_mock_ros_for_live_audit(
        monkeypatch, active_queries=True, wheel=0.594, map_path=mp,
    )
    mono = [0.0]
    monkeypatch.setattr(site_audit.time, 'monotonic', lambda: (mono.__setitem__(0, mono[0] + 0.25) or mono[0]))

    with pytest.raises(ValueError, match='passive driver not confirmed; no diagnostic subscription created'):
        site_audit.live_audit_for_reviewed_parent({'count': 2}, mp, 3)
    assert '/roboteq/drive_diagnostics' not in subs_created
    assert destroyed['node'] == 1 and destroyed['shutdown'] == 1


def test_v16_live_audit_nuc_detects_conflict_external_stop_and_active_goal(monkeypatch, tmp_path):
    """NUC path MUST preserve graph conflict rejection, external stop detection, and active goal detection."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '54')
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    mp = tmp_path / '15F.yaml'
    mp.write_text('image: 15F.pgm\n')

    # 1. Graph conflict (/stop publisher exists) -> raises and cleans up
    site_audit = _load_site_audit_with_stubs(monkeypatch, 'd70f22d-nuc-20261224')
    _, subs_created, destroyed = _install_mock_ros_for_live_audit(
        monkeypatch, active_queries=False, map_path=mp, conflict_stop_pub=True,
    )
    mono = [0.0]
    monkeypatch.setattr(site_audit.time, 'monotonic', lambda: (mono.__setitem__(0, mono[0] + 0.25) or mono[0]))
    with pytest.raises(ValueError, match='ROS接続競合'):
        site_audit.live_audit_for_reviewed_parent({'count': 2}, mp, 3)
    assert '/roboteq/drive_diagnostics' not in subs_created
    assert destroyed['node'] == 1 and destroyed['shutdown'] == 1

    # 2. External stop + active goal -> checks fail, motion_authorized remains False
    _, _, destroyed2 = _install_mock_ros_for_live_audit(
        monkeypatch, active_queries=False, map_path=mp, external_stop=True, active_goal=True,
    )
    mono2 = [0.0]
    monkeypatch.setattr(site_audit.time, 'monotonic', lambda: (mono2.__setitem__(0, mono2[0] + 0.25) or mono2[0]))
    rep = site_audit.live_audit_for_reviewed_parent({'count': 2}, mp, 3)
    assert rep['checks']['no_external_stop_observed'] is False
    assert rep['checks']['both_action_status_observed_idle'] is False
    assert rep['active_goal_seen'] == ['navigate_to_pose']
    assert rep['release_gate'] is False and rep['motion_authorized'] is False
    assert destroyed2['node'] == 1 and destroyed2['shutdown'] == 1


def test_v16_external_patrol_wiring_preserves_hashes_and_four_gates():
    """external_patrol.py delegates live_audit to site_audit while preserving LAUNCHER hash checks and 4 closed gates."""
    from pathlib import Path
    repo_root = Path(__file__).resolve().parents[1]
    ep_src = (repo_root / 'desktop/external_patrol.py').read_text(encoding='utf-8')
    assert 'from site_audit import live_audit_for_reviewed_parent' in ep_src
    assert 'return live_audit_for_reviewed_parent(plan, expected_map, seconds)' in ep_src
    assert 'verify_file(LAUNCHER/file, HASHES[LAUNCHER/file])' in ep_src
    assert 'APPROVED = frozenset()' in ep_src
    assert 'NORMAL_SPEED_REVIEWED = False' in ep_src

    br_src = (repo_root / 'corridor/bridge.py').read_text(encoding='utf-8')
    tf_src = (repo_root / 'src/care_patrol/care_patrol/thesis_follower.py').read_text(encoding='utf-8')
    assert 'REVIEWED = frozenset()' in br_src
    assert 'SUPERVISED_RELEASE_REVIEWED = False' in tf_src


def test_v17_staff_server_audio_playback_preserved_across_polls_and_new_arrival():
    """SMARTPHONE_HTML MUST NOT replace #latest/#history via innerHTML on 3s polls and MUST keep playing/paused audio intact."""
    import re as _re
    import shutil as _shutil
    import subprocess as _subprocess
    from corridor.staff_server import SMARTPHONE_HTML

    assert 'setInterval(pollAll, 3000);' in SMARTPHONE_HTML
    assert "document.getElementById('latest').innerHTML =" not in SMARTPHONE_HTML
    assert "document.getElementById('history').innerHTML =" not in SMARTPHONE_HTML
    assert 'reconcileNotifications(' in SMARTPHONE_HTML
    assert 'moveCardPreservingPausedTime(' in SMARTPHONE_HTML

    node_bin = _shutil.which('node')
    if not node_bin:
        return
    m = _re.search(r'<script>([\s\S]*?)</script>', SMARTPHONE_HTML)
    assert m is not None
    harness = r"""
const vm = require('vm');
const scriptSrc = process.argv[1];
class NodeEl {
  constructor(tag) {
    this.tagName = tag.toUpperCase(); this.children = []; this.parentNode = null;
    this.dataset = {}; this.className = ''; this.attrs = {}; this._innerHTML = ''; this._textContent = '';
    this.classList = {_set: new Set(), add(c){this._set.add(c);}, toggle(c,v){v?this._set.add(c):this._set.delete(c);}};
    this.listeners = {}; this.paused = true; this.ended = false; this.currentTime = 0; this.duration = 21.0; this.readyState = 4;
    this.interruptedCount = 0;
  }
  get nextSibling() {
    if (!this.parentNode) return null;
    const i = this.parentNode.children.indexOf(this);
    return i >= 0 && i + 1 < this.parentNode.children.length ? this.parentNode.children[i + 1] : null;
  }
  get textContent() { return this._textContent; }
  set textContent(v) { this._textContent = String(v); }
  get innerHTML() { return this._innerHTML; }
  set innerHTML(v) { for (const c of this.children) this._onDetach(c); this.children = []; this._innerHTML = String(v); }
  _onDetach(n) {
    if (n.tagName === 'AUDIO') {
      if (!n.paused && !n.ended) { n.paused = true; n.interruptedCount++; }
      else if (n.paused) { n.currentTime = 0; }
    }
    for (const c of n.children) this._onDetach(c);
  }
  setAttribute(k, v) { this.attrs[k] = String(v); }
  getAttribute(k) { return this.attrs[k] ?? null; }
  addEventListener(ev, fn, opts) { (this.listeners[ev] ||= []).push({fn, once: Boolean(opts && opts.once)}); }
  dispatchEvent(ev) { const l = this.listeners[ev] || []; this.listeners[ev] = l.filter(x => !x.once); for (const x of l) x.fn(); }
  appendChild(c) { if (c.parentNode) c.parentNode.removeChild(c); c.parentNode = this; this.children.push(c); return c; }
  append(...ns) { for (const n of ns) this.appendChild(n); }
  insertBefore(c, r) {
    if (c.parentNode) c.parentNode.removeChild(c);
    c.parentNode = this;
    const i = r ? this.children.indexOf(r) : -1;
    if (i < 0) this.children.push(c); else this.children.splice(i, 0, c);
    return c;
  }
  removeChild(c) { const i = this.children.indexOf(c); if (i >= 0) { this._onDetach(c); this.children.splice(i, 1); c.parentNode = null; } return c; }
  querySelector(s) {
    if (s === 'audio') { if (this.tagName === 'AUDIO') return this; for (const c of this.children) { const f = c.querySelector('audio'); if (f) return f; } return null; }
    if (s === ':scope > .empty-placeholder') return this.children.find(c => c.className.includes('empty-placeholder')) || null;
    return null;
  }
}
const els = {'token-input': Object.assign(new NodeEl('input'), {value: ''}), 'robot-status': new NodeEl('span'), 'latest': new NodeEl('div'), 'history': new NodeEl('div')};
const items = [{id: 1, encounter_id: 'enc-1', notification_type: 'normal', fall_suspect: false, detected_at_iso: '2026-12-25T06:00:00Z', person_count: 1, position: {x: 1, y: 2}, staff_image_url: '/api/media/a.png', image_status: 'ok', audio_url: '/api/media/long21.wav', audio_status: 'ok', map_pixel: null}];
const resumes = [];
const ctx = {
  console, Map, Set, Array, Object, String, Number, Boolean, JSON, encodeURIComponent,
  sessionStorage: {_d: {care_token: 'tok'}, getItem(k){return this._d[k]||'';}, setItem(k,v){this._d[k]=v;}},
  document: {getElementById(id){return els[id]||null;}, createElement(t){return new NodeEl(t);}},
  alert() {}, setInterval(fn, ms) { ctx._ms = ms; return 1; },
  async fetch(url, opts) {
    if (url === '/api/map') return {ok: true, async json(){ return {available: false}; }};
    if (url === '/api/status') return {ok: true, async json(){ return {phase: 'held', connection_state: 'connected', stale: false, display_status: '停止中'}; }};
    if (url === '/api/notifications') return {ok: true, async json(){ return {notifications: JSON.parse(JSON.stringify(items))}; }};
    if (url === '/api/resume') { resumes.push(JSON.parse(opts.body)); return {ok: true, status: 201, async json(){ return {accepted: true}; }}; }
    throw new Error(url);
  }
};
vm.createContext(ctx);
vm.runInContext(scriptSrc, ctx);
(async () => {
  await ctx.pollAll();
  if (ctx._ms !== 3000) throw new Error('interval');
  const c1 = els['latest'].children[0], a1 = c1.querySelector('audio');
  a1.paused = false; a1.ended = false;
  for (let i = 0; i < 4; i++) { a1.currentTime += 3.0; await ctx.pollAll(); if (a1.interruptedCount || a1.paused) throw new Error('poll interrupted'); }
  items.unshift({id: 2, encounter_id: 'enc-2', notification_type: 'fall_suspect', fall_suspect: true, detected_at_iso: '2026-12-25T06:00:15Z', person_count: 1, position: {x: 3, y: 4}, staff_image_url: '/api/media/b.png', image_status: 'ok', audio_url: '/api/media/short.wav', audio_status: 'ok', map_pixel: null});
  a1.currentTime = 15.0; await ctx.pollAll();
  if (!els['latest'].children[0].className.includes('fall')) throw new Error('fall not latest');
  if (a1.interruptedCount || a1.paused || els['latest'].children[1] !== c1) throw new Error('new arrival interrupted');
  a1.currentTime = 21.0; await ctx.pollAll();
  if (a1.interruptedCount || a1.paused) throw new Error('late poll interrupted');
  a1.paused = true; a1.ended = true; a1.dispatchEvent('ended');
  if (els['latest'].children.length !== 1 || els['history'].children[0] !== c1) throw new Error('ended move failed');
  a1.ended = false; a1.currentTime = 9.5; a1.paused = true;
  await ctx.pollAll(); await ctx.pollAll();
  if (!a1.paused || a1.currentTime !== 9.5) throw new Error('paused history reset');
  const c2 = els['latest'].children[0], a2 = c2.querySelector('audio');
  a2.currentTime = 2.5; a2.paused = true;
  items.unshift({id: 3, encounter_id: 'enc-3', notification_type: 'normal', fall_suspect: false, detected_at_iso: '2026-12-25T06:00:25Z', person_count: 1, position: {x: 5, y: 6}, staff_image_url: null, image_status: 'not_applicable', audio_url: null, audio_status: 'not_applicable', map_pixel: null});
  await ctx.pollAll();
  if (els['history'].children[0] !== c2 || !a2.paused || a2.currentTime !== 2.5) throw new Error('paused latest lost');
  await ctx.requestResume('enc-3');
  if (resumes.length !== 1 || resumes[0].encounter_id !== 'enc-3') throw new Error('resume failed');
})().catch(e => { console.error(e); process.exit(1); });
"""
    res = _subprocess.run([node_bin, '-e', harness, m.group(1)], capture_output=True, text=True, timeout=15)
    assert res.returncode == 0, res.stderr or res.stdout


def test_v17_staff_server_media_range_seek_support(tmp_path):
    """Media endpoint MUST advertise Accept-Ranges: bytes and return 206 Partial Content for audio seeking."""
    import http.client as _hc
    import io as _io
    import json as _json
    import wave as _wave
    from corridor.notify import HttpStaffNotifier, build_staff_notification

    tok = 'v17-range-token'
    wav = tmp_path / 'seek_test.wav'
    buf = _io.BytesIO()
    with _wave.open(buf, 'wb') as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(24000)
        wf.writeframes(b'\x00\x01' * 24000)
    raw_wav = buf.getvalue()
    wav.write_bytes(raw_wav)

    httpd, thread, _store, base_url = _start_local_staff_server(tmp_path / 'srv', auth_token=tok)
    try:
        notifier = HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=tok)
        payload, _ = build_staff_notification(
            encounter_id='enc-seek-1', notification_type='normal',
            staff_image_path=None, raw_image_path=None, audio_status='ok', audio_path=str(wav),
        )
        sent = notifier.send(payload, attachments={'audio_path': str(wav)})
        assert sent['accepted'] is True and 'audio' in sent['files_sent']

        host_port = base_url.split('://', 1)[1]
        conn = _hc.HTTPConnection(host_port, timeout=5)
        try:
            conn.request('GET', '/api/notifications', headers={'X-Care-Token': tok})
            items = _json.loads(conn.getresponse().read().decode('utf-8'))['notifications']
            aurl = items[0]['audio_url']
            assert aurl

            conn.request('GET', f'{aurl}?token={tok}')
            r_full = conn.getresponse()
            body_full = r_full.read()
            assert r_full.status == 200
            assert r_full.getheader('Accept-Ranges') == 'bytes'
            assert body_full == raw_wav

            conn.request('GET', f'{aurl}?token={tok}', headers={'Range': 'bytes=100-199'})
            r_part = conn.getresponse()
            body_part = r_part.read()
            assert r_part.status == 206
            assert r_part.getheader('Content-Range') == f'bytes 100-199/{len(raw_wav)}'
            assert body_part == raw_wav[100:200]
        finally:
            conn.close()
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2.0)


def test_v18_staff_server_pwa_endpoints_no_store_and_range_headers(tmp_path):
    """PWA endpoints work cleanly and sensitive APIs (incl. 200 and 206 media) set Cache-Control: no-store on both Flask and stdlib WSGI."""
    import http.client as _hc
    import io as _io
    import json as _json
    import struct as _struct
    import threading as _threading
    import wave as _wave
    from corridor.notify import HttpStaffNotifier, build_staff_notification
    from corridor.staff_server import create_threaded_wsgi_server, create_wsgi_app

    tok = 'v18-pwa-token'
    wav = tmp_path / 'range_nostore.wav'
    buf = _io.BytesIO()
    with _wave.open(buf, 'wb') as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(24000)
        wf.writeframes(b'\x00\x01' * 4800)
    raw_wav = buf.getvalue()
    wav.write_bytes(raw_wav)

    def _verify_server(base_url):
        notifier = HttpStaffNotifier(f'{base_url}/api/notifications', auth_token=tok)
        payload, _ = build_staff_notification(
            encounter_id='enc-v18-ns', notification_type='normal',
            staff_image_path=None, raw_image_path=None, audio_status='ok', audio_path=str(wav),
        )
        sent = notifier.send(payload, attachments={'audio_path': str(wav)})
        assert sent['accepted'] is True

        host_port = base_url.split('://', 1)[1]
        conn = _hc.HTTPConnection(host_port, timeout=5)
        try:
            conn.request('GET', '/')
            r_idx = conn.getresponse()
            html = r_idx.read().decode('utf-8')
            assert r_idx.status == 200
            assert 'rel="manifest" href="/manifest.webmanifest"' in html
            assert 'name="theme-color" content="#2563a0"' in html
            assert 'rel="apple-touch-icon" href="/icon-192.png"' in html
            assert 'onclick="logout()"' in html

            conn.request('GET', '/manifest.webmanifest')
            r_man = conn.getresponse()
            man = _json.loads(r_man.read().decode('utf-8'))
            assert r_man.status == 200
            assert man['name'] == 'ココ介護' and man['start_url'] == '/' and man['display'] == 'standalone'
            assert {(ic['src'], ic['sizes'], ic['type']) for ic in man['icons']} == {
                ('/icon-192.png', '192x192', 'image/png'),
                ('/icon-512.png', '512x512', 'image/png'),
            }

            conn.request('GET', '/sw.js')
            r_sw = conn.getresponse()
            sw_body = r_sw.read().decode('utf-8')
            assert r_sw.status == 200
            assert 'no-cache' in (r_sw.getheader('Cache-Control') or '')
            assert 'notificationclick' in sw_body
            assert 'caches.open' not in sw_body and 'cache.put' not in sw_body

            for sz in (192, 512):
                conn.request('GET', f'/icon-{sz}.png')
                r_ic = conn.getresponse()
                png = r_ic.read()
                assert r_ic.status == 200
                assert png[:8] == b'\x89PNG\r\n\x1a\n'
                assert _struct.unpack('>II', png[16:24]) == (sz, sz)

            # Sensitive APIs must stay 401 without token and carry Cache-Control: no-store.
            for ep in ('/api/notifications', '/api/status', '/api/map'):
                conn.request('GET', ep)
                r_unauth = conn.getresponse()
                r_unauth.read()
                assert r_unauth.status == 401
                assert 'no-store' in (r_unauth.getheader('Cache-Control') or '').lower()

            # Authenticated JSON endpoints must carry Cache-Control: no-store.
            conn.request('GET', '/api/notifications', headers={'X-Care-Token': tok})
            r_list = conn.getresponse()
            items = _json.loads(r_list.read().decode('utf-8'))['notifications']
            assert r_list.status == 200
            assert 'no-store' in (r_list.getheader('Cache-Control') or '').lower()
            aurl = items[0]['audio_url']

            conn.request('GET', '/api/status', headers={'X-Care-Token': tok})
            r_st = conn.getresponse()
            r_st.read()
            assert r_st.status == 200
            assert 'no-store' in (r_st.getheader('Cache-Control') or '').lower()

            # Media 200 and 206 Partial Content must BOTH preserve Range and set Cache-Control: no-store.
            conn.request('GET', f'{aurl}?token={tok}')
            r_full = conn.getresponse()
            b_full = r_full.read()
            assert r_full.status == 200
            assert r_full.getheader('Accept-Ranges') == 'bytes'
            assert 'no-store' in (r_full.getheader('Cache-Control') or '').lower()
            assert b_full == raw_wav

            conn.request('GET', f'{aurl}?token={tok}', headers={'Range': 'bytes=100-199'})
            r_part = conn.getresponse()
            b_part = r_part.read()
            assert r_part.status == 206
            assert r_part.getheader('Accept-Ranges') == 'bytes'
            assert r_part.getheader('Content-Range') == f'bytes 100-199/{len(raw_wav)}'
            assert 'no-store' in (r_part.getheader('Cache-Control') or '').lower()
            assert b_part == raw_wav[100:200]
        finally:
            conn.close()

    # Path 1: default local server (Flask when installed, else WSGI)
    httpd, thread, _store, base_url = _start_local_staff_server(tmp_path / 'srv_default', auth_token=tok)
    try:
        _verify_server(base_url)
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2.0)

    # Path 2: explicit stdlib WSGI backend (force ImportError fallback even when Flask is installed)
    from unittest import mock as _mock
    with _mock.patch('corridor.staff_server.create_app', side_effect=ImportError('force stdlib wsgi')):
        wsgi_app = create_wsgi_app(
            tmp_path / 'srv_wsgi' / 'staff.db',
            tmp_path / 'srv_wsgi' / 'media',
            auth_token=tok,
        )
    httpd_w = create_threaded_wsgi_server(wsgi_app, host='127.0.0.1', port=0)
    port_w = httpd_w.server_address[1]
    th_w = _threading.Thread(target=httpd_w.serve_forever, daemon=True)
    th_w.start()
    try:
        _verify_server(f'http://127.0.0.1:{port_w}')
    finally:
        httpd_w.shutdown()
        httpd_w.server_close()
        th_w.join(timeout=2.0)


def test_v18_staff_server_new_notification_alerts_dedup_and_bounded_keys():
    """Verify initial silence, exact tones/vibrations, silent OS notif, multi-arrival, audio coexistence, and 500-key bound without re-alerting old items."""
    import re as _re
    import shutil as _shutil
    import subprocess as _subprocess
    from corridor.staff_server import SMARTPHONE_HTML

    node_bin = _shutil.which('node')
    if not node_bin:
        pytest.skip('node is not installed')
    m = _re.search(r'<script>(.*?)</script>', SMARTPHONE_HTML, _re.S)
    assert m is not None

    harness = r"""
const vm = require('vm');
const scriptSrc = process.argv[1];
class NodeEl {
  constructor(tag) {
    this.tagName = String(tag || 'div').toUpperCase();
    this.children = []; this.parentNode = null; this.dataset = {};
    this.attrs = {}; this.listeners = {}; this.className = '';
    this._text = ''; this._html = '';
    this.paused = true; this.ended = false; this.currentTime = 0; this.readyState = 1;
    this.interruptedCount = 0;
    this.classList = {
      add: (c) => { if (!this.className.split(' ').includes(c)) this.className = (this.className + ' ' + c).trim(); },
      toggle: (c, on) => { const s = new Set(this.className.split(' ').filter(Boolean)); on ? s.add(c) : s.delete(c); this.className = Array.from(s).join(' '); },
    };
  }
  get nextSibling() { if (!this.parentNode) return null; const i = this.parentNode.children.indexOf(this); return i >= 0 ? (this.parentNode.children[i + 1] || null) : null; }
  set innerHTML(v) { this._html = String(v); this.children = []; }
  get innerHTML() { return this._html; }
  set textContent(v) { this._text = String(v); }
  get textContent() { return this._text; }
  setAttribute(k, v) { this.attrs[k] = String(v); }
  getAttribute(k) { return Object.prototype.hasOwnProperty.call(this.attrs, k) ? this.attrs[k] : null; }
  removeAttribute(k) { delete this.attrs[k]; }
  pause() { this.paused = true; }
  load() {}
  addEventListener(ev, fn, opts) { (this.listeners[ev] = this.listeners[ev] || []).push({fn, once: Boolean(opts && opts.once)}); }
  appendChild(c) { if (c.parentNode) c.parentNode.removeChild(c); c.parentNode = this; this.children.push(c); return c; }
  append(...ns) { for (const n of ns) this.appendChild(n); }
  insertBefore(c, r) {
    if (c.parentNode) c.parentNode.removeChild(c);
    c.parentNode = this;
    const i = r ? this.children.indexOf(r) : -1;
    if (i < 0) this.children.push(c); else this.children.splice(i, 0, c);
    return c;
  }
  removeChild(c) { const i = this.children.indexOf(c); if (i >= 0) { if (c.tagName === 'AUDIO' && !c.paused) { c.paused = true; c.interruptedCount++; } this.children.splice(i, 1); c.parentNode = null; } return c; }
  querySelector(s) {
    if (s === 'audio') { if (this.tagName === 'AUDIO') return this; for (const c of this.children) { const f = c.querySelector('audio'); if (f) return f; } return null; }
    if (s === ':scope > .empty-placeholder') return this.children.find(c => c.className.includes('empty-placeholder')) || null;
    return null;
  }
}
function runScenario(opts) {
  const els = {
    'token-input': Object.assign(new NodeEl('input'), {value: ''}),
    'robot-status': new NodeEl('span'),
    'latest': new NodeEl('div'),
    'history': new NodeEl('div'),
    'alert-status': new NodeEl('span'),
    'alert-enable-btn': new NodeEl('button'),
  };
  const tones = [];
  const vibes = [];
  const osNotifs = [];
  class FakeAudioContext {
    constructor() { this.state = 'suspended'; this.currentTime = 10.0; this.destination = {}; }
    async resume() { this.state = 'running'; }
    createOscillator() {
      const rec = {type: null, frequency: {value: 0}, startAt: null, stopAt: null};
      tones.push(rec);
      return {
        set type(v) { rec.type = v; },
        get frequency() { return rec.frequency; },
        connect() {},
        start(t) { rec.startAt = t; },
        stop(t) { rec.stopAt = t; },
      };
    }
    createGain() {
      return {
        gain: {setValueAtTime(){}, linearRampToValueAtTime(){}, exponentialRampToValueAtTime(){}},
        connect() {},
      };
    }
  }
  const items = opts.initialItems.slice();
  const ctx = {
    console, Map, Set, Array, Object, String, Number, Boolean, JSON, Promise, encodeURIComponent,
    localStorage: {_d: {care_token: 'tok'}, getItem(k){return this._d[k]||'';}, setItem(k,v){this._d[k]=v;}, removeItem(k){delete this._d[k];}},
    sessionStorage: {_d: {}, getItem(k){return this._d[k]||'';}, setItem(k,v){this._d[k]=v;}, removeItem(k){delete this._d[k];}},
    document: {getElementById(id){return els[id]||null;}, createElement(t){return new NodeEl(t);}, addEventListener(){}},
    alert() {}, setInterval() { return 1; },
    async fetch(url) {
      if (url === '/api/map') return {ok: true, status: 200, async json(){ return {available: false}; }};
      if (url === '/api/status') return {ok: true, status: 200, async json(){ return {phase: 'held', connection_state: 'connected', stale: false, display_status: '停止中'}; }};
      if (url === '/api/notifications') return {ok: true, status: 200, async json(){ return {notifications: JSON.parse(JSON.stringify(items))}; }};
      throw new Error(url);
    }
  };
  if (!opts.brokenApis) {
    ctx.AudioContext = FakeAudioContext;
    ctx.Notification = {permission: 'granted', async requestPermission(){ return 'granted'; }};
    ctx.navigator = {
      vibrate(p) { vibes.push(p); return true; },
      serviceWorker: { async register() { return { async showNotification(title, o) { osNotifs.push({title, o}); } }; } }
    };
  } else {
    ctx.AudioContext = function() { throw new Error('no audio'); };
    ctx.Notification = {permission: 'granted'};
    ctx.navigator = {
      vibrate() { throw new Error('no vibrate'); },
      serviceWorker: { async register() { return { async showNotification() { throw new Error('no notif'); } }; } }
    };
  }
  vm.createContext(ctx);
  vm.runInContext(scriptSrc, ctx);
  return {ctx, els, items, tones, vibes, osNotifs};
}
(async () => {
  const mk = (id, ntype) => ({
    id, encounter_id: 'enc-' + id, notification_type: ntype, fall_suspect: ntype === 'fall_suspect',
    detected_at_iso: '2026-12-25T09:00:00Z', person_count: 1, position: {x: 1, y: 2},
    staff_image_url: null, image_status: 'not_applicable', audio_url: '/api/media/a.wav', audio_status: 'ok', map_pixel: null,
  });

  // 1. Initial load with existing items must stay silent.
  const s = runScenario({initialItems: [mk(2, 'fall_suspect'), mk(1, 'normal')]});
  await s.ctx.enableAlertsFromUserGesture();
  await new Promise(r => setTimeout(r, 10));
  if (s.tones.length || s.vibes.length || s.osNotifs.length) throw new Error('initial load alerted');

  // 2. Playing recorded audio + new normal notification -> audio continues, 2-note chime + 2-pulse vibe + silent OS notif.
  const a1 = s.els['latest'].children[0].querySelector('audio');
  a1.paused = false; a1.ended = false;
  s.items.unshift(mk(3, 'normal'));
  await s.ctx.pollAll();
  await new Promise(r => setTimeout(r, 10));
  if (a1.paused || a1.interruptedCount) throw new Error('recorded audio interrupted');
  if (s.tones.length !== 2 || s.tones[0].frequency.value !== 880 || s.tones[1].frequency.value !== 1175) throw new Error('normal tones mismatch');
  if (JSON.stringify(s.vibes) !== JSON.stringify([[400, 200, 400]])) throw new Error('normal vibe mismatch');
  if (s.osNotifs.length !== 1 || s.osNotifs[0].o.silent !== true) throw new Error('normal os notif mismatch');

  // 3. New fall notification -> 6-note candidate C + 3-pulse vibe + silent OS notif.
  s.tones.length = 0; s.vibes.length = 0; s.osNotifs.length = 0;
  s.items.unshift(mk(4, 'fall_suspect'));
  await s.ctx.pollAll();
  await new Promise(r => setTimeout(r, 10));
  if (JSON.stringify(s.tones.map(t => t.frequency.value)) !== JSON.stringify([1047, 1319, 1568, 1047, 1319, 1568])) throw new Error('fall tones mismatch');
  if (JSON.stringify(s.vibes) !== JSON.stringify([[400, 200, 400, 200, 400]])) throw new Error('fall vibe mismatch');
  if (s.osNotifs.length !== 1 || s.osNotifs[0].o.silent !== true || !s.osNotifs[0].title.includes('転倒')) throw new Error('fall os notif mismatch');

  // 4. Multiple notifications in same poll -> both OS notifs fire, fall sound/vibe prioritized once.
  s.tones.length = 0; s.vibes.length = 0; s.osNotifs.length = 0;
  s.items.unshift(mk(5, 'normal'));
  s.items.unshift(mk(6, 'fall_suspect'));
  await s.ctx.pollAll();
  await new Promise(r => setTimeout(r, 10));
  if (s.osNotifs.length !== 2) throw new Error('multi-arrival OS notif dropped');
  if (s.tones.length !== 6 || JSON.stringify(s.vibes) !== JSON.stringify([[400, 200, 400, 200, 400]])) throw new Error('multi-arrival priority mismatch');

  // 5. Bounded seenAlertKeys (<= 500) AND old IDs (e.g., id=1) must NEVER re-alert after > 550 items pass.
  for (let id = 7; id <= 560; id++) {
    s.ctx.rememberAlertKey(mk(id, 'normal'));
  }
  const keyCount = vm.runInContext('seenAlertKeys.size', s.ctx);
  if (keyCount > 500) throw new Error('seenAlertKeys exceeded 500: ' + keyCount);
  s.tones.length = 0; s.vibes.length = 0; s.osNotifs.length = 0;
  s.ctx.handleNewNotificationAlerts([mk(560, 'normal'), mk(1, 'normal'), mk(2, 'fall_suspect')]);
  if (s.tones.length || s.vibes.length || s.osNotifs.length) throw new Error('old item re-alerted after eviction');

  // 6. Reload silence & unsupported API fallback.
  const reloaded = runScenario({initialItems: s.items.slice()});
  await new Promise(r => setTimeout(r, 10));
  if (reloaded.tones.length || reloaded.vibes.length || reloaded.osNotifs.length) throw new Error('reload alerted');

  const broken = runScenario({initialItems: [mk(1, 'normal')], brokenApis: true});
  await new Promise(r => setTimeout(r, 10));
  broken.items.unshift(mk(2, 'fall_suspect'));
  await broken.ctx.pollAll();
  if (!broken.els['latest'].children[0].className.includes('fall')) throw new Error('UI broken on failing APIs');
})().catch(e => { console.error(e); process.exit(1); });
"""
    res = _subprocess.run([node_bin, '-e', harness, m.group(1)], capture_output=True, text=True, timeout=15)
    assert res.returncode == 0, res.stderr or res.stdout


def test_v18_staff_server_logout_token_change_401_and_inflight_race():
    """Verify v18.1 Cookie session login/logout (zero storage persistence, no ?token= in media URLs), inflight discard, duplicate pollAll block, and 401/expiry sensitive DOM/audio clearing."""
    import re as _re
    import shutil as _shutil
    import subprocess as _subprocess
    from corridor.staff_server import SMARTPHONE_HTML

    node_bin = _shutil.which('node')
    if not node_bin:
        pytest.skip('node is not installed')
    m = _re.search(r'<script>(.*?)</script>', SMARTPHONE_HTML, _re.S)
    assert m is not None
    assert '?token=' not in SMARTPHONE_HTML

    harness = r"""
const vm = require('vm');
const scriptSrc = process.argv[1];
class NodeEl {
  constructor(tag) {
    this.tagName = String(tag || 'div').toUpperCase();
    this.children = []; this.parentNode = null; this.dataset = {};
    this.attrs = {}; this.listeners = {}; this.className = '';
    this._text = ''; this._html = '';
    this.paused = true; this.ended = false; this.currentTime = 0; this.readyState = 1;
    this.classList = {
      add: (c) => { if (!this.className.split(' ').includes(c)) this.className = (this.className + ' ' + c).trim(); },
      toggle: (c, on) => { const s = new Set(this.className.split(' ').filter(Boolean)); on ? s.add(c) : s.delete(c); this.className = Array.from(s).join(' '); },
    };
  }
  get nextSibling() { if (!this.parentNode) return null; const i = this.parentNode.children.indexOf(this); return i >= 0 ? (this.parentNode.children[i + 1] || null) : null; }
  set innerHTML(v) { this._html = String(v); this.children = []; }
  get innerHTML() { return this._html; }
  set textContent(v) { this._text = String(v); }
  get textContent() { return this._text; }
  setAttribute(k, v) { this.attrs[k] = String(v); }
  getAttribute(k) { return Object.prototype.hasOwnProperty.call(this.attrs, k) ? this.attrs[k] : null; }
  removeAttribute(k) { delete this.attrs[k]; }
  pause() { this.paused = true; }
  load() {}
  addEventListener(ev, fn, opts) { (this.listeners[ev] = this.listeners[ev] || []).push({fn, once: Boolean(opts && opts.once)}); }
  appendChild(c) { if (c.parentNode) c.parentNode.removeChild(c); c.parentNode = this; this.children.push(c); return c; }
  append(...ns) { for (const n of ns) this.appendChild(n); }
  insertBefore(c, r) {
    if (c.parentNode) c.parentNode.removeChild(c);
    c.parentNode = this;
    const i = r ? this.children.indexOf(r) : -1;
    if (i < 0) this.children.push(c); else this.children.splice(i, 0, c);
    return c;
  }
  removeChild(c) { const i = this.children.indexOf(c); if (i >= 0) { this.children.splice(i, 1); c.parentNode = null; } return c; }
  querySelector(s) {
    if (s === 'audio') { if (this.tagName === 'AUDIO') return this; for (const c of this.children) { const f = c.querySelector('audio'); if (f) return f; } return null; }
    if (s === ':scope > .empty-placeholder') return this.children.find(c => c.className.includes('empty-placeholder')) || null;
    return null;
  }
}
const els = {
  'token-input': Object.assign(new NodeEl('input'), {value: ''}),
  'robot-status': new NodeEl('span'),
  'latest': new NodeEl('div'),
  'history': new NodeEl('div'),
  'alert-status': new NodeEl('span'),
  'alert-enable-btn': new NodeEl('button'),
};
const ls = {_d: {care_token: 'legacy-tok'}, getItem(k){return this._d[k]||'';}, setItem(k,v){this._d[k]=v;}, removeItem(k){delete this._d[k];}};
const ss = {_d: {care_token: 'legacy-tok'}, getItem(k){return this._d[k]||'';}, setItem(k,v){this._d[k]=v;}, removeItem(k){delete this._d[k];}};
let validToken = 'tok-A';
let cookieAuthed = true;
let fetchCalls = 0;
let logoutCalls = 0;
let holdGate = null;
const vibes = [];
const itemA = {id: 10, encounter_id: 'enc-A', notification_type: 'normal', fall_suspect: false, detected_at_iso: '2026-12-25T10:00:00Z', person_count: 1, position: {x: 1, y: 2}, staff_image_url: '/api/media/p.png', image_status: 'ok', audio_url: '/api/media/a.wav', audio_status: 'ok', map_pixel: {px: 10, py: 20, in_bounds: true}};
const itemB = {id: 11, encounter_id: 'enc-B', notification_type: 'fall_suspect', fall_suspect: true, detected_at_iso: '2026-12-25T10:01:00Z', person_count: 1, position: {x: 3, y: 4}, staff_image_url: null, image_status: 'not_applicable', audio_url: null, audio_status: 'not_applicable', map_pixel: null};
let currentItems = [itemA];

const ctx = {
  console, Map, Set, Array, Object, String, Number, Boolean, JSON, Promise, encodeURIComponent,
  localStorage: ls, sessionStorage: ss,
  document: {getElementById(id){return els[id]||null;}, createElement(t){return new NodeEl(t);}, addEventListener(){}},
  navigator: {vibrate(p){ vibes.push(p); return true; }},
  alert() {}, setInterval() { return 1; },
  async fetch(url, opts) {
    if (url === '/api/session') {
      if (!opts || !opts.headers || opts.headers['X-Care-CSRF'] !== '1') return {ok: false, status: 403, async json(){ return {error: 'csrf'}; }};
      const body = JSON.parse(opts.body || '{}');
      if (body.token === validToken) { cookieAuthed = true; return {ok: true, status: 200, async json(){ return {authenticated: true}; }}; }
      return {ok: false, status: 401, async json(){ return {authenticated: false, error: 'unauthorized'}; }};
    }
    if (url === '/api/logout') {
      if (!opts || !opts.headers || opts.headers['X-Care-CSRF'] !== '1') return {ok: false, status: 403, async json(){ return {error: 'csrf'}; }};
      logoutCalls += 1;
      cookieAuthed = false;
      return {ok: true, status: 200, async json(){ return {authenticated: false}; }};
    }
    if (url === '/api/notifications') fetchCalls += 1;
    if (holdGate && url === '/api/notifications') {
      const g = holdGate;
      holdGate = null;
      await g.promise;
    }
    if (!cookieAuthed) return {ok: false, status: 401, async json(){ return {error: 'unauthorized'}; }};
    if (url === '/api/map') return {ok: true, status: 200, async json(){ return {available: true, width: 100, height: 100}; }};
    if (url === '/api/status') return {ok: true, status: 200, async json(){ return {phase: 'patrolling', connection_state: 'connected', stale: false, display_status: '巡回中'}; }};
    if (url === '/api/notifications') return {ok: true, status: 200, async json(){ return {notifications: JSON.parse(JSON.stringify(currentItems))}; }};
    throw new Error(url);
  }
};
vm.createContext(ctx);
vm.runInContext(scriptSrc, ctx);

(async () => {
  await new Promise(r => setTimeout(r, 10));
  // Legacy localStorage/sessionStorage tokens MUST be purged on startup and never written back.
  if (ls._d.care_token || ss._d.care_token) throw new Error('legacy tokens not purged on init');
  const cardA = els['latest'].children[0];
  const audioA = cardA.querySelector('audio');
  if (!audioA || audioA.getAttribute('src') !== '/api/media/a.wav') throw new Error('unexpected audio src: ' + (audioA && audioA.getAttribute('src')));
  if (cardA.children[2].innerHTML.includes('?token=') || cardA.children[4].innerHTML.includes('?token=')) throw new Error('?token= leaked into media/map src');
  audioA.paused = false;

  // 1. Overlapping pollAll() in same generation must not issue duplicate fetch.
  let rel1;
  holdGate = {promise: new Promise(r => { rel1 = r; })};
  const beforeCalls = fetchCalls;
  const p1 = ctx.pollAll();
  const p2 = ctx.pollAll();
  rel1();
  await Promise.all([p1, p2]);
  if (fetchCalls !== beforeCalls + 1) throw new Error('duplicate pollAll not blocked: ' + (fetchCalls - beforeCalls));

  // 2. Logout while a poll is in-flight: server /api/logout called, DOM/audio cleared, delayed response discarded.
  let rel2;
  holdGate = {promise: new Promise(r => { rel2 = r; })};
  currentItems = [itemB, itemA];
  const pInflight = ctx.pollAll();
  await new Promise(r => setTimeout(r, 5));
  const pOut = ctx.logout();
  if (!audioA.paused || audioA.getAttribute('src') !== null) throw new Error('audio not stopped/cleared on logout');
  if (els['latest'].children.some(c => c.dataset && c.dataset.cardKey)) throw new Error('cards not cleared on logout');
  if (els['robot-status'].textContent !== '状態: 未確認') throw new Error('status not reset on logout');
  await pOut;
  if (logoutCalls !== 1) throw new Error('/api/logout not called');
  rel2();
  await pInflight;
  if (els['latest'].children.some(c => c.dataset && c.dataset.cardKey)) throw new Error('inflight response re-rendered after logout');
  if (vibes.length !== 0) throw new Error('inflight response alerted after logout');

  // 3. Invalid login shows explicit auth error and never stores token.
  els['token-input'].value = 'wrong-tok';
  await ctx.saveToken();
  if (!els['robot-status'].textContent.includes('認証エラー')) throw new Error('401 error not shown: ' + els['robot-status'].textContent);
  if (vm.runInContext('alertBaselineReady', ctx) !== false) throw new Error('baseline set on 401');
  if (ls._d.care_token || ss._d.care_token) throw new Error('token persisted to storage');

  // 4. Valid login sets Cookie session (no storage write), clears input, loads baseline silently, alerts on subsequent arrival.
  validToken = 'tok-B';
  els['token-input'].value = 'tok-B';
  await ctx.saveToken();
  if (els['token-input'].value !== '') throw new Error('token input not cleared after login');
  if (ls._d.care_token || ss._d.care_token) throw new Error('token persisted after login');
  if (vibes.length !== 0) throw new Error('login initial load alerted');
  if (!els['latest'].children[0].className.includes('fall')) throw new Error('login did not load latest');

  const itemC = {id: 12, encounter_id: 'enc-C', notification_type: 'normal', fall_suspect: false, detected_at_iso: '2026-12-25T10:02:00Z', person_count: 1, position: {x: 5, y: 6}, staff_image_url: null, image_status: 'not_applicable', audio_url: '/api/media/c.wav', audio_status: 'ok', map_pixel: null};
  currentItems = [itemC, itemB, itemA];
  await ctx.pollAll();
  if (JSON.stringify(vibes) !== JSON.stringify([[400, 200, 400]])) throw new Error('post-login new item did not alert');

  // 5. Cookie expiry (401 during poll) MUST immediately stop audio & clear sensitive cards/status.
  const audioC = els['latest'].children[0].querySelector('audio');
  audioC.paused = false;
  cookieAuthed = false;
  await ctx.pollAll();
  if (!audioC.paused || audioC.getAttribute('src') !== null) throw new Error('audio not stopped/cleared on 401 expiry');
  if (els['latest'].children.some(c => c.dataset && c.dataset.cardKey)) throw new Error('cards not cleared on 401 expiry');
  if (!els['robot-status'].textContent.includes('認証エラー')) throw new Error('401 expiry message not shown');
})().catch(e => { console.error(e); process.exit(1); });
"""
    res = _subprocess.run([node_bin, '-e', harness, m.group(1)], capture_output=True, text=True, timeout=15)
    assert res.returncode == 0, res.stderr or res.stdout


def test_v18_1_external_mode_startup_validation_and_robot_token_resolution(tmp_path, monkeypatch):
    """External mode MUST fail fast on missing/short/identical tokens; notify.py resolves CARE_ROBOT_TOKEN > CARE_NOTIFY_TOKEN."""
    from corridor.notify import HttpResumePoller, HttpStaffNotifier, HttpStatusPublisher
    from corridor.staff_server import StaffNotificationStore

    staff_ok = 'S' * 40
    robot_ok = 'R' * 40

    # Missing robot token in external mode -> fail fast (no silent fallback)
    monkeypatch.delenv('CARE_ROBOT_TOKEN', raising=False)
    monkeypatch.delenv('CARE_NOTIFY_TOKEN', raising=False)
    with pytest.raises(ValueError, match='CARE_ROBOT_TOKEN'):
        StaffNotificationStore(tmp_path / 'a.db', tmp_path / 'a_m', auth_token=staff_ok, external_mode=True)

    # Short staff or robot token -> fail fast
    with pytest.raises(ValueError, match='CARE_NOTIFY_TOKEN'):
        StaffNotificationStore(tmp_path / 'b.db', tmp_path / 'b_m', auth_token='short', robot_auth_token=robot_ok, external_mode=True)
    with pytest.raises(ValueError, match='CARE_ROBOT_TOKEN'):
        StaffNotificationStore(tmp_path / 'c.db', tmp_path / 'c_m', auth_token=staff_ok, robot_auth_token='short', external_mode=True)

    # Identical staff & robot tokens -> fail fast
    with pytest.raises(ValueError, match='distinct'):
        StaffNotificationStore(tmp_path / 'd.db', tmp_path / 'd_m', auth_token=staff_ok, robot_auth_token=staff_ok, external_mode=True)

    # Valid distinct >=32-char tokens succeed
    st = StaffNotificationStore(tmp_path / 'e.db', tmp_path / 'e_m', auth_token=staff_ok, robot_auth_token=robot_ok, external_mode=True)
    assert st.check_auth(staff_ok) and not st.check_auth(robot_ok)
    assert st.check_robot_auth(robot_ok) and not st.check_robot_auth(staff_ok)

    # Local mode (external_mode=False) keeps fallback when robot token is omitted
    st_local = StaffNotificationStore(tmp_path / 'f.db', tmp_path / 'f_m', auth_token='local-tok', external_mode=False)
    assert st_local.check_auth('local-tok') and st_local.check_robot_auth('local-tok')

    # notify.py resolves CARE_ROBOT_TOKEN before CARE_NOTIFY_TOKEN when auth_token is None or ""
    monkeypatch.setenv('CARE_NOTIFY_TOKEN', staff_ok)
    monkeypatch.setenv('CARE_ROBOT_TOKEN', robot_ok)
    n1 = HttpStaffNotifier('http://127.0.0.1:8080/api/notifications', auth_token=None)
    n2 = HttpStaffNotifier('http://127.0.0.1:8080/api/notifications', auth_token='')
    rp = HttpResumePoller('http://127.0.0.1:8080', auth_token=None)
    sp = HttpStatusPublisher('http://127.0.0.1:8080', auth_token='')
    assert n1._auth_headers()['X-Care-Token'] == robot_ok
    assert n2._auth_headers()['X-Care-Token'] == robot_ok
    assert rp._headers()['X-Care-Token'] == robot_ok
    assert sp._headers()['X-Care-Token'] == robot_ok

    # Falls back to CARE_NOTIFY_TOKEN when CARE_ROBOT_TOKEN is unset
    monkeypatch.delenv('CARE_ROBOT_TOKEN', raising=False)
    assert n1._auth_headers()['X-Care-Token'] == staff_ok
    assert rp._headers()['X-Care-Token'] == staff_ok
    assert sp._headers()['X-Care-Token'] == staff_ok


def test_v18_1_token_separation_cookie_session_csrf_and_restart_revocation(tmp_path):
    """Verify robot/staff separation, HttpOnly Secure Cookie (7d TTL), Range 206 via Cookie, CSRF, logout revocation, and restart/token-change invalidation on both Flask and stdlib WSGI."""
    import http.client as _hc
    import io as _io
    import json as _json
    import threading as _threading
    import time as _time
    import unittest.mock as _mock
    import wave as _wave
    from corridor.notify import HttpStaffNotifier, build_staff_notification
    from corridor.staff_server import (
        DEFAULT_SESSION_TTL_S,
        SESSION_COOKIE_NAME,
        StaffNotificationStore,
        create_threaded_wsgi_server,
        create_wsgi_app,
    )

    staff_tok = 'staff-secret-token-' + 'a' * 24
    robot_tok = 'robot-secret-token-' + 'b' * 24
    wav = tmp_path / 'auth_range.wav'
    buf = _io.BytesIO()
    with _wave.open(buf, 'wb') as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(24000)
        wf.writeframes(b'' * 2000)
    raw_wav = buf.getvalue()
    wav.write_bytes(raw_wav)

    def _run_suite(app_factory, label):
        db = tmp_path / f'{label}.db'
        mdir = tmp_path / f'{label}_media'
        app = app_factory(db, mdir, staff_tok, robot_tok)
        httpd = create_threaded_wsgi_server(app, host='127.0.0.1', port=0)
        port = httpd.server_address[1]
        th = _threading.Thread(target=httpd.serve_forever, daemon=True)
        th.start()
        try:
            def _req(method, path, headers=None, body=None):
                conn = _hc.HTTPConnection('127.0.0.1', port, timeout=5)
                try:
                    conn.request(method, path, body=body, headers=headers or {})
                    r = conn.getresponse()
                    return r.status, dict(r.getheaders()), r.read()
                finally:
                    conn.close()

            # 1. Robot posts notification & status using CARE_ROBOT_TOKEN.
            notifier = HttpStaffNotifier(f'http://127.0.0.1:{port}/api/notifications', auth_token=robot_tok)
            payload, _ = build_staff_notification(
                encounter_id='enc-v181-1', notification_type='normal',
                staff_image_path=None, raw_image_path=None, audio_status='ok', audio_path=str(wav),
            )
            sent = notifier.send(payload, attachments={'audio_path': str(wav)})
            assert sent['accepted'] is True, label

            # Staff token MUST NOT post notifications or status or read pending resumes.
            bad_notifier = HttpStaffNotifier(f'http://127.0.0.1:{port}/api/notifications', auth_token=staff_tok)
            assert bad_notifier.send(payload)['accepted'] is False
            st, _, _ = _req('POST', '/api/status', {'X-Care-Token': staff_tok, 'Content-Type': 'application/json'}, b'{"phase":"patrolling"}')
            assert st == 401
            st, _, _ = _req('POST', '/api/status', {'X-Care-Token': robot_tok, 'Content-Type': 'application/json'}, b'{"phase":"patrolling"}')
            assert st == 200

            # Robot token MUST NOT access staff endpoints or create staff session.
            st, _, _ = _req('GET', '/api/notifications', {'X-Care-Token': robot_tok})
            assert st == 401
            st, _, _ = _req('POST', '/api/session', {
                'Content-Type': 'application/json', 'X-Care-CSRF': '1',
            }, _json.dumps({'token': robot_tok}).encode('utf-8'))
            assert st == 401

            # 2. CSRF checks on /api/session.
            st, _, _ = _req('POST', '/api/session', {'Content-Type': 'application/json'}, _json.dumps({'token': staff_tok}).encode('utf-8'))
            assert st == 403
            st, _, _ = _req('POST', '/api/session', {
                'Content-Type': 'application/json', 'X-Care-CSRF': '1', 'Sec-Fetch-Site': 'cross-site',
            }, _json.dumps({'token': staff_tok}).encode('utf-8'))
            assert st == 403
            st, _, _ = _req('POST', '/api/session', {
                'Content-Type': 'application/json', 'X-Care-CSRF': '1', 'Origin': 'https://evil.example',
            }, _json.dumps({'token': staff_tok}).encode('utf-8'))
            assert st == 403

            # 3. Valid staff login issues HttpOnly + SameSite=Strict + Secure + 7-day Max-Age Cookie.
            st, hdrs, body = _req('POST', '/api/session', {
                'Content-Type': 'application/json', 'X-Care-CSRF': '1', 'Origin': f'http://127.0.0.1:{port}',
            }, _json.dumps({'token': staff_tok}).encode('utf-8'))
            assert st == 200, (label, body)
            hdrs_l = {k.lower(): v for k, v in hdrs.items()}
            assert 'no-store' in hdrs_l.get('cache-control', '').lower()
            sc = hdrs_l.get('set-cookie', '')
            assert f'{SESSION_COOKIE_NAME}=' in sc
            assert 'HttpOnly' in sc and 'SameSite=Strict' in sc and 'Secure' in sc and 'Path=/' in sc
            assert f'Max-Age={DEFAULT_SESSION_TTL_S}' in sc
            cookie_pair = sc.split(';', 1)[0]

            # 4. Staff Cookie accesses notifications & media (incl. 206 Range) without ?token=.
            st, _, body = _req('GET', '/api/notifications', {'Cookie': cookie_pair})
            assert st == 200
            aurl = _json.loads(body.decode('utf-8'))['notifications'][0]['audio_url']
            st, hdrs, part = _req('GET', aurl, {'Cookie': cookie_pair, 'Range': 'bytes=10-59'})
            assert st == 206 and part == raw_wav[10:60]
            assert 'no-store' in {k.lower(): v for k, v in hdrs.items()}.get('cache-control', '').lower()

            # ?token= query auth AND direct staff token headers MUST be rejected in external_mode (Cookie-only contract).
            st, _, _ = _req('GET', f'{aurl}?token={staff_tok}')
            assert st == 401
            st, _, _ = _req('GET', f'/api/notifications?token={staff_tok}')
            assert st == 401
            for hdr_name, hdr_val in [('X-Care-Token', staff_tok), ('Authorization', f'Bearer {staff_tok}')]:
                st, _, _ = _req('GET', '/api/notifications', {hdr_name: hdr_val})
                assert st == 401
                st, _, _ = _req('GET', '/api/status', {hdr_name: hdr_val})
                assert st == 401
                st, _, _ = _req('GET', aurl, {hdr_name: hdr_val})
                assert st == 401
                st, _, _ = _req('GET', '/api/map', {hdr_name: hdr_val})
                assert st == 401
                st, _, _ = _req(
                    'POST', '/api/resume',
                    {hdr_name: hdr_val, 'Content-Type': 'application/json', 'X-Care-CSRF': '1'},
                    _json.dumps({'encounter_id': 'enc-v181-1', 'operator': 'staff'}).encode('utf-8'),
                )
                assert st == 401

            # Staff Cookie MUST NOT access robot-only endpoints.
            st, _, _ = _req('GET', '/api/resume/pending', {'Cookie': cookie_pair})
            assert st == 401
            st, _, _ = _req('POST', '/api/status', {'Cookie': cookie_pair, 'Content-Type': 'application/json'}, b'{"phase":"x"}')
            assert st == 401

            # 5. POST /api/resume via Cookie requires CSRF header, succeeds with it; robot fetches & acks with CARE_ROBOT_TOKEN.
            res_body = _json.dumps({'encounter_id': 'enc-v181-1', 'operator': 'staff'}).encode('utf-8')
            st, _, _ = _req('POST', '/api/resume', {'Cookie': cookie_pair, 'Content-Type': 'application/json'}, res_body)
            assert st == 403
            st, _, body = _req('POST', '/api/resume', {'Cookie': cookie_pair, 'Content-Type': 'application/json', 'X-Care-CSRF': '1'}, res_body)
            assert st == 201
            req_id = _json.loads(body.decode('utf-8'))['id']

            # Staff Cookie MUST NOT ack resume; robot token CAN.
            st, _, _ = _req('POST', f'/api/resume/{req_id}/ack', {'Cookie': cookie_pair, 'Content-Type': 'application/json'}, b'{}')
            assert st == 401
            st, _, body = _req('GET', '/api/resume/pending', {'X-Care-Token': robot_tok})
            assert st == 200 and len(_json.loads(body.decode('utf-8'))['requests']) == 1
            st, _, _ = _req('POST', f'/api/resume/{req_id}/ack', {'X-Care-Token': robot_tok, 'Content-Type': 'application/json'}, b'{"status":"consumed"}')
            assert st == 200

            # 6. Logout requires CSRF, clears Cookie, and revokes sid immediately.
            st, _, _ = _req('POST', '/api/logout', {'Cookie': cookie_pair, 'Content-Type': 'application/json'}, b'{}')
            assert st == 403
            st, hdrs, _ = _req('POST', '/api/logout', {'Cookie': cookie_pair, 'Content-Type': 'application/json', 'X-Care-CSRF': '1'}, b'{}')
            assert st == 200
            assert 'Max-Age=0' in {k.lower(): v for k, v in hdrs.items()}.get('set-cookie', '')
            st, _, _ = _req('GET', '/api/notifications', {'Cookie': cookie_pair})
            assert st == 401

            # 7. Fresh login before restart; restart (new store/app) MUST invalidate old Cookie even with same token.
            st, hdrs, _ = _req('POST', '/api/session', {
                'Content-Type': 'application/json', 'X-Care-CSRF': '1',
            }, _json.dumps({'token': staff_tok}).encode('utf-8'))
            assert st == 200
            live_cookie_pair = {k.lower(): v for k, v in hdrs.items()}['set-cookie'].split(';', 1)[0]
        finally:
            httpd.shutdown()
            httpd.server_close()
            th.join(timeout=2.0)

        # Simulated server restart on same DB & same tokens -> old Cookie rejected!
        app2 = app_factory(db, mdir, staff_tok, robot_tok)
        httpd2 = create_threaded_wsgi_server(app2, host='127.0.0.1', port=0)
        port2 = httpd2.server_address[1]
        th2 = _threading.Thread(target=httpd2.serve_forever, daemon=True)
        th2.start()
        try:
            conn = _hc.HTTPConnection('127.0.0.1', port2, timeout=5)
            try:
                conn.request('GET', '/api/notifications', headers={'Cookie': live_cookie_pair})
                assert conn.getresponse().status == 401
            finally:
                conn.close()
        finally:
            httpd2.shutdown()
            httpd2.server_close()
            th2.join(timeout=2.0)

    # Test stdlib WSGI explicitly
    def _wsgi_factory(db, mdir, s_tok, r_tok):
        with _mock.patch('corridor.staff_server.create_app', side_effect=ImportError('force stdlib wsgi')):
            return create_wsgi_app(db, mdir, auth_token=s_tok, robot_auth_token=r_tok, external_mode=True)

    _run_suite(_wsgi_factory, 'wsgi')

    # Test Flask when installed
    try:
        import flask  # noqa: F401
        has_flask = True
    except ImportError:
        has_flask = False
    if has_flask:
        def _flask_factory(db, mdir, s_tok, r_tok):
            return create_wsgi_app(db, mdir, auth_token=s_tok, robot_auth_token=r_tok, external_mode=True)
        _run_suite(_flask_factory, 'flask')

    # Direct TTL expiry check on StaffNotificationStore
    st_exp = StaffNotificationStore(tmp_path / 'exp.db', tmp_path / 'exp_m', auth_token=staff_tok, robot_auth_token=robot_tok, external_mode=True, session_ttl_s=120)
    t0 = _time.time()
    cval, max_age = st_exp.create_session_cookie(now_s=t0)
    assert max_age == 120
    assert st_exp.verify_session_cookie(cval, now_s=t0 + 60) is True
    assert st_exp.verify_session_cookie(cval, now_s=t0 + 121) is False


def _make_mock_tailscale_env(ts_dir, *, existing_funnel=None, fail_funnel_on=False, bad_prefs=False):
    """Create executable mock tailscaled and tailscale scripts in ts_dir/bin for offline simulation."""
    import json as _json
    import sys as _sys
    bin_dir = ts_dir / 'bin'
    bin_dir.mkdir(parents=True, exist_ok=True)
    state_dir = ts_dir / 'state'
    state_dir.mkdir(parents=True, exist_ok=True)
    run_dir = ts_dir / 'run'
    run_dir.mkdir(parents=True, exist_ok=True)
    meta_file = ts_dir / 'mock_state.json'
    running_file = ts_dir / 'running.flag'
    running_file.unlink(missing_ok=True)
    meta_file.write_text(_json.dumps({
        'funnel': existing_funnel if existing_funnel is not None else {},
        'fail_funnel_on': bool(fail_funnel_on),
        'bad_prefs': bool(bad_prefs),
        'calls': [],
    }), encoding='utf-8')

    tailscaled_sh = bin_dir / 'tailscaled'
    tailscaled_sh.write_text(f"""#!{_sys.executable}
import pathlib, signal, sys, time
run_p = pathlib.Path({str(running_file)!r})
sock_p = None
for a in sys.argv[1:]:
    if a.startswith('--socket='):
        sock_p = pathlib.Path(a.split('=', 1)[1])
if sock_p:
    sock_p.parent.mkdir(parents=True, exist_ok=True)
    sock_p.write_text('mock-sock')
run_p.write_text('1')
stop = False
def _h(*_):
    global stop
    stop = True
signal.signal(signal.SIGTERM, _h)
signal.signal(signal.SIGINT, _h)
while not stop:
    time.sleep(0.05)
run_p.unlink(missing_ok=True)
""", encoding='utf-8')
    tailscaled_sh.chmod(0o755)

    tailscale_sh = bin_dir / 'tailscale'
    tailscale_sh.write_text(f"""#!{_sys.executable}
import json, pathlib, sys
meta_p = pathlib.Path({str(meta_file)!r})
run_p = pathlib.Path({str(running_file)!r})
def _save(obj):
    tmp = meta_p.with_suffix('.cli.tmp')
    tmp.write_text(json.dumps(obj))
    tmp.replace(meta_p)
d = json.loads(meta_p.read_text())
args = [a for a in sys.argv[1:] if not a.startswith('--socket=')]
d['calls'].append(args)
_save(d)
if args[:2] == ['status', '--json']:
    if not run_p.exists():
        print('not running', file=sys.stderr)
        raise SystemExit(1)
    print(json.dumps({{'BackendState': 'Running'}}))
    raise SystemExit(0)
if args[:2] == ['debug', 'prefs']:
    if d.get('bad_prefs'):
        print(json.dumps({{'CorpDNS': True, 'RouteAll': False}}))
    else:
        print(json.dumps({{'CorpDNS': False, 'RouteAll': False}}))
    raise SystemExit(0)
if args[:3] == ['funnel', 'status', '--json']:
    print(json.dumps(d.get('funnel', {{}})))
    raise SystemExit(0)
if args[:2] == ['funnel', '--bg']:
    if d.get('fail_funnel_on'):
        print('mock funnel enable failed', file=sys.stderr)
        raise SystemExit(1)
    target = args[-1]
    d['funnel'] = {{
        'AllowFunnel': {{'koko-care.tail68290e.ts.net:443': True}},
        'Web': {{'koko-care.tail68290e.ts.net:443': {{'Handlers': {{'/': {{'Proxy': target}}}}}}}},
    }}
    _save(d)
    raise SystemExit(0)
if len(args) == 3 and args[0] == 'funnel' and args[2] == 'off':
    d['funnel'] = {{}}
    _save(d)
    raise SystemExit(0)
print('unexpected args: ' + repr(args), file=sys.stderr)
raise SystemExit(1)
""", encoding='utf-8')
    tailscale_sh.chmod(0o755)
    return meta_file


def _free_tcp_port():
    import socket as _socket
    s = _socket.socket(_socket.AF_INET, _socket.SOCK_STREAM)
    try:
        s.bind(('127.0.0.1', 0))
        return int(s.getsockname()[1])
    finally:
        s.close()


def test_v19_staff_notify_ctl_lifecycle_port_override_env_and_data_preservation(tmp_path):
    """Verify full run-app lifecycle with port override, isolated robot env (no staff token), real HTTP notification/status/resume, GUI lock coexistence, and persistent data preservation."""
    import fcntl as _fcntl
    import json as _json
    import os as _os
    from pathlib import Path as _Path
    import sys as _sys
    from tools import staff_notify_ctl as ctl

    port = _free_tcp_port()
    data_dir = tmp_path / 'data'
    ts_dir = data_dir / 'tailscale'
    meta_file = _make_mock_tailscale_env(ts_dir)
    # Seed persistent Tailscale state to confirm it is never deleted on stop.
    ts_state_sentinel = ts_dir / 'state/tailscaled.state'
    ts_state_sentinel.write_text('keep-state', encoding='utf-8')

    staff_tok = 'staff-v19-secret-' + 'a' * 24
    robot_tok = 'robot-v19-secret-' + 'b' * 24
    tok_file = tmp_path / 'notify_tokens.env'
    tok_file.write_text(f'CARE_NOTIFY_TOKEN={staff_tok}\nCARE_ROBOT_TOKEN={robot_tok}\n', encoding='utf-8')
    tok_file.chmod(0o600)

    cfg = ctl.StackConfig(
        host='127.0.0.1', port=port, data_dir=data_dir,
        token_file=tok_file, tailscale_dir=ts_dir,
        repo_root=_Path(__file__).resolve().parents[1],
    )

    # Hold a separate GUI instance.lock simultaneously to prove no lock conflict.
    gui_lock = (tmp_path / 'gui_instance.lock').open('a')
    _fcntl.flock(gui_lock.fileno(), _fcntl.LOCK_EX | _fcntl.LOCK_NB)
    report_path = tmp_path / 'child_report.json'
    child_script = tmp_path / 'mock_gui_app.py'
    child_script.write_text(f"""import json, os, pathlib, sys
sys.path.insert(0, {str(cfg.repo_root)!r})
from corridor.notify import HttpResumePoller, HttpStaffNotifier, HttpStatusPublisher, build_staff_notification

rep = {{
    'has_staff_token': 'CARE_NOTIFY_TOKEN' in os.environ,
    'has_robot_token': bool(os.environ.get('CARE_ROBOT_TOKEN')),
    'external_mode': os.environ.get('CARE_EXTERNAL_MODE'),
    'notify_url': os.environ.get('CARE_NOTIFY_URL'),
}}
notifier = HttpStaffNotifier(os.environ['CARE_NOTIFY_URL'], auth_token='legacy-wrong-override')
payload, _ = build_staff_notification(
    encounter_id='enc-v19-1', notification_type='normal',
    staff_image_path=None, raw_image_path=None, audio_status='not_applicable', audio_path=None,
)
rep['notify_send'] = notifier.send(payload)
sp = HttpStatusPublisher(os.environ['CARE_NOTIFY_URL'], auth_token='legacy-wrong-override')
rep['status_ok'] = sp._do_http_post('patrolling', 'v19')
rp = HttpResumePoller(os.environ['CARE_NOTIFY_URL'], auth_token='legacy-wrong-override')
rep['resume_poll_ok'] = isinstance(rp._do_http_poll(), list)
pathlib.Path({str(report_path)!r}).write_text(json.dumps(rep), encoding='utf-8')
""", encoding='utf-8')

    try:
        rc = ctl.run_app_with_stack(cfg, [_sys.executable, str(child_script)], environ={'PATH': _os.environ.get('PATH', '')})
    finally:
        _fcntl.flock(gui_lock.fileno(), _fcntl.LOCK_UN)
        gui_lock.close()

    assert rc == 0
    rep = _json.loads(report_path.read_text(encoding='utf-8'))
    assert rep['has_staff_token'] is False
    assert rep['has_robot_token'] is True
    assert rep['external_mode'] == '1'
    assert rep['notify_url'] == f'http://127.0.0.1:{port}/api/notifications'
    assert rep['notify_send']['accepted'] is True
    assert rep['status_ok'] is True
    assert rep['resume_poll_ok'] is True

    # After child exit: stack stopped cleanly, ledger removed, Funnel turned off, persistent data preserved.
    assert ctl.status_stack(cfg)['running'] is False
    assert not cfg.ledger_file.exists()
    assert cfg.db_path.exists()
    assert cfg.media_dir.is_dir()
    assert ts_state_sentinel.read_text(encoding='utf-8') == 'keep-state'
    meta = _json.loads(meta_file.read_text(encoding='utf-8'))
    assert not (ts_dir / 'running.flag').exists()
    assert meta['funnel'] == {}
    assert any(c[:2] == ['funnel', '--bg'] and c[-1] == f'http://127.0.0.1:{port}' for c in meta['calls'])


def test_v19_staff_notify_ctl_auth_rejection_double_start_port_conflict_and_rollback(tmp_path):
    """Verify bad permissions/tokens reject before Funnel, port conflict aborts safely, double-start is blocked, and mid-startup/existing-Funnel failures roll back cleanly."""
    import json as _json
    import os as _os
    from pathlib import Path as _Path
    import socket as _socket
    from tools import staff_notify_ctl as ctl

    staff_tok = 'staff-v19-guard-' + 'a' * 24
    robot_tok = 'robot-v19-guard-' + 'b' * 24

    # 1. Bad token file permissions (0644) -> rejected before any Funnel call.
    ts1 = tmp_path / 'd1/tailscale'
    meta1 = _make_mock_tailscale_env(ts1)
    bad_file = tmp_path / 'bad_perm.env'
    bad_file.write_text(f'CARE_NOTIFY_TOKEN={staff_tok}\nCARE_ROBOT_TOKEN={robot_tok}\n', encoding='utf-8')
    bad_file.chmod(0o644)
    cfg1 = ctl.StackConfig(port=_free_tcp_port(), data_dir=tmp_path / 'd1', token_file=bad_file, tailscale_dir=ts1,
                           repo_root=_Path(__file__).resolve().parents[1])
    with pytest.raises(ctl.StackError, match='chmod 600'):
        ctl.start_stack(cfg1, environ={})
    assert _json.loads(meta1.read_text())['calls'] == []

    # 2. Identical tokens -> rejected before Funnel.
    same_file = tmp_path / 'same.env'
    same_file.write_text(f'CARE_NOTIFY_TOKEN={staff_tok}\nCARE_ROBOT_TOKEN={staff_tok}\n', encoding='utf-8')
    same_file.chmod(0o600)
    cfg2 = ctl.StackConfig(port=_free_tcp_port(), data_dir=tmp_path / 'd1', token_file=same_file, tailscale_dir=ts1,
                           repo_root=_Path(__file__).resolve().parents[1])
    with pytest.raises(ctl.StackError, match='同一'):
        ctl.start_stack(cfg2, environ={})
    assert _json.loads(meta1.read_text())['calls'] == []

    # Valid token file for remaining checks
    ok_file = tmp_path / 'ok.env'
    ok_file.write_text(f'CARE_NOTIFY_TOKEN={staff_tok}\nCARE_ROBOT_TOKEN={robot_tok}\n', encoding='utf-8')
    ok_file.chmod(0o600)

    # 3. Port conflict -> safe abort without touching occupant.
    occ = _socket.socket(_socket.AF_INET, _socket.SOCK_STREAM)
    occ.bind(('127.0.0.1', 0))
    occ.listen(1)
    occ_port = int(occ.getsockname()[1])
    try:
        cfg_occ = ctl.StackConfig(port=occ_port, data_dir=tmp_path / 'd_occ', token_file=ok_file,
                                  tailscale_dir=ts1, repo_root=_Path(__file__).resolve().parents[1])
        with pytest.raises(ctl.StackError, match='使用中'):
            ctl.start_stack(cfg_occ, environ={})
    finally:
        occ.close()

    # 4. Existing Funnel config -> refuses overwrite and rolls back own staff_server + tailscaled.
    ts_exist = tmp_path / 'd_exist/tailscale'
    existing_rule = {
        'AllowFunnel': {'koko-care.tail68290e.ts.net:443': True},
        'Web': {'koko-care.tail68290e.ts.net:443': {'Handlers': {'/': {'Proxy': 'http://127.0.0.1:18080'}}}},
    }
    meta_exist = _make_mock_tailscale_env(ts_exist, existing_funnel=existing_rule)
    cfg_exist = ctl.StackConfig(port=_free_tcp_port(), data_dir=tmp_path / 'd_exist', token_file=ok_file,
                                tailscale_dir=ts_exist, repo_root=_Path(__file__).resolve().parents[1])
    with pytest.raises(ctl.StackError, match='既存のFunnel設定'):
        ctl.start_stack(cfg_exist, environ={'PATH': _os.environ.get('PATH', '')})
    m_ex = _json.loads(meta_exist.read_text())
    assert m_ex['funnel'] == existing_rule  # untouched!
    assert not (ts_exist / 'running.flag').exists()  # tailscaled rolled back!
    assert not cfg_exist.ledger_file.exists()

    # 5. Funnel enable failure -> rolls back staff_server + tailscaled cleanly.
    ts_fail = tmp_path / 'd_fail/tailscale'
    meta_fail = _make_mock_tailscale_env(ts_fail, fail_funnel_on=True)
    cfg_fail = ctl.StackConfig(port=_free_tcp_port(), data_dir=tmp_path / 'd_fail', token_file=ok_file,
                               tailscale_dir=ts_fail, repo_root=_Path(__file__).resolve().parents[1])
    with pytest.raises(ctl.StackError, match='Funnel起動に失敗'):
        ctl.start_stack(cfg_fail, environ={'PATH': _os.environ.get('PATH', '')})
    assert not (ts_fail / 'running.flag').exists()
    assert not cfg_fail.ledger_file.exists()

    # 6. Double-start prevention while running.
    ts_dup = tmp_path / 'd_dup/tailscale'
    _make_mock_tailscale_env(ts_dup)
    cfg_dup = ctl.StackConfig(port=_free_tcp_port(), data_dir=tmp_path / 'd_dup', token_file=ok_file,
                              tailscale_dir=ts_dup, repo_root=_Path(__file__).resolve().parents[1])
    ctl.start_stack(cfg_dup, environ={'PATH': _os.environ.get('PATH', '')})
    try:
        with pytest.raises(ctl.StackError, match='すでに起動中'):
            ctl.start_stack(cfg_dup, environ={'PATH': _os.environ.get('PATH', '')})
    finally:
        res_stop = ctl.stop_stack(cfg_dup)
        assert res_stop['ok'] is True


def test_v19_staff_notify_ctl_ownership_pid_reuse_foreign_funnel_and_stop_failure_ledger(tmp_path):
    """Verify PID reuse does not kill foreign processes, foreign Funnel is not stopped, and stop failures preserve stack_pids.json."""
    import json as _json
    import subprocess as _subprocess
    import sys as _sys
    from tools import staff_notify_ctl as ctl

    # 1. PID reuse protection: spawn a benign foreign python process, write a ledger with wrong starttime/cmdline.
    foreign = _subprocess.Popen([_sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        cfg_pid = ctl.StackConfig(port=_free_tcp_port(), data_dir=tmp_path / 'd_pid')
        cfg_pid.run_dir.mkdir(parents=True, exist_ok=True)
        ctl._write_ledger(cfg_pid, {
            'host': '127.0.0.1', 'port': cfg_pid.port, 'notify_url': cfg_pid.notify_url,
            'staff_server': {
                'started_by_us': True, 'pid': foreign.pid, 'starttime': 1,
                'cmdline_tokens': ['corridor.staff_server', str(cfg_pid.port)],
            },
            'tailscaled': {'started_by_us': False},
            'funnel': {'started_by_us': False},
        })
        res = ctl.stop_stack(cfg_pid)
        assert res['ok'] is True
        assert foreign.poll() is None  # Foreign process MUST remain untouched!
    finally:
        foreign.terminate()
        foreign.wait(timeout=5)

    # 2. Foreign Funnel modification: stop MUST NOT turn off modified Funnel AND MUST preserve ledger!
    ts_for = tmp_path / 'd_for/tailscale'
    foreign_rule = {
        'AllowFunnel': {'koko-care.tail68290e.ts.net:443': True},
        'Web': {'koko-care.tail68290e.ts.net:443': {'Handlers': {'/': {'Proxy': 'http://127.0.0.1:19999'}}}},
    }
    meta_for = _make_mock_tailscale_env(ts_for, existing_funnel=foreign_rule)
    cfg_for = ctl.StackConfig(port=8080, data_dir=tmp_path / 'd_for', tailscale_dir=ts_for)
    cfg_for.run_dir.mkdir(parents=True, exist_ok=True)
    ctl._write_ledger(cfg_for, {
        'host': '127.0.0.1', 'port': 8080, 'notify_url': 'http://127.0.0.1:8080/api/notifications',
        'staff_server': {'started_by_us': False},
        'tailscaled': {'started_by_us': False},
        'funnel': {'started_by_us': True, 'target': 'http://127.0.0.1:8080', 'https_port': 443},
    })
    res_for = ctl.stop_stack(cfg_for)
    assert res_for['ok'] is False
    assert cfg_for.ledger_file.exists()  # Ledger preserved on failure!
    assert _json.loads(meta_for.read_text())['funnel'] == foreign_rule  # Foreign Funnel untouched!
    st_for = ctl.status_stack(cfg_for)
    assert st_for['ledger_present'] is True and st_for['last_stop_errors']


def test_v19_external_mode_notify_runtime_contract_and_desktop_icon(tmp_path, monkeypatch):
    """Verify CARE_EXTERNAL_MODE blocks staff-token fallback & notify_auth_token override, propagates CARE_NOTIFY_URL across all 3 robot clients, and desktop install uses single icon without touching safety gates."""
    from corridor.notify import HttpResumePoller, HttpStaffNotifier, HttpStatusPublisher, _resolve_robot_auth_token
    import importlib.util as _ilu
    from pathlib import Path as _Path

    staff_tok = 'staff-v19-contract-' + 'a' * 24
    robot_tok = 'robot-v19-contract-' + 'b' * 24

    # 1. External mode strictly uses CARE_ROBOT_TOKEN only (no fallback to CARE_NOTIFY_TOKEN, no explicit override).
    monkeypatch.setenv('CARE_EXTERNAL_MODE', '1')
    monkeypatch.setenv('CARE_NOTIFY_TOKEN', staff_tok)
    monkeypatch.delenv('CARE_ROBOT_TOKEN', raising=False)
    assert _resolve_robot_auth_token(staff_tok) == ''
    assert _resolve_robot_auth_token(None) == ''

    monkeypatch.setenv('CARE_ROBOT_TOKEN', robot_tok)
    assert _resolve_robot_auth_token(staff_tok) == robot_tok
    n = HttpStaffNotifier('http://127.0.0.1:18089/api/notifications', auth_token=staff_tok)
    rp = HttpResumePoller('http://127.0.0.1:18089/api/notifications', auth_token=staff_tok)
    sp = HttpStatusPublisher('http://127.0.0.1:18089/api/notifications', auth_token=staff_tok)
    assert n._auth_headers()['X-Care-Token'] == robot_tok
    assert rp._headers()['X-Care-Token'] == robot_tok
    assert sp._headers()['X-Care-Token'] == robot_tok
    assert rp.base_url == 'http://127.0.0.1:18089'
    assert sp.base_url == 'http://127.0.0.1:18089'

    # 2. Local mode preserves backward compatibility.
    monkeypatch.delenv('CARE_EXTERNAL_MODE', raising=False)
    assert _resolve_robot_auth_token('explicit-local') == 'explicit-local'
    monkeypatch.delenv('CARE_ROBOT_TOKEN', raising=False)
    assert _resolve_robot_auth_token(None) == staff_tok

    # 2b. Runtime.__init__ propagates CARE_NOTIFY_URL across all 3 clients and ignores cfg['notify_auth_token'] in external mode.
    monkeypatch.setenv('CARE_EXTERNAL_MODE', '1')
    monkeypatch.setenv('CARE_ROBOT_TOKEN', robot_tok)
    monkeypatch.setenv('CARE_NOTIFY_URL', 'http://127.0.0.1:18089/api/notifications')
    rt_ext = runtime.Runtime(tmp_path / 'rt_ext', dict(CFG, notify_auth_token=staff_tok), infer=lambda *a, **kw: {})
    try:
        assert rt_ext.notifier.notifier.notify_url == 'http://127.0.0.1:18089/api/notifications'
        assert rt_ext.notifier.notifier._auth_headers()['X-Care-Token'] == robot_tok
        assert rt_ext.resume_poller is not None and rt_ext.resume_poller.base_url == 'http://127.0.0.1:18089'
        assert rt_ext.resume_poller._headers()['X-Care-Token'] == robot_tok
        assert rt_ext.status_publisher is not None and rt_ext.status_publisher.base_url == 'http://127.0.0.1:18089'
        assert rt_ext.status_publisher._headers()['X-Care-Token'] == robot_tok
    finally:
        rt_ext.close()
    monkeypatch.delenv('CARE_EXTERNAL_MODE', raising=False)
    monkeypatch.delenv('CARE_NOTIFY_URL', raising=False)
    rt_loc = runtime.Runtime(tmp_path / 'rt_loc', dict(CFG), infer=lambda *a, **kw: {})
    try:
        assert rt_loc.notifier.notifier.notify_url is None
        assert rt_loc.resume_poller is None
        assert rt_loc.status_publisher is None
    finally:
        rt_loc.close()

    # 3. desktop/care_patrol_app.py install() updates single care-patrol-thesis.desktop to use staff_notify_ctl.py run-app.
    app_path = _Path(__file__).resolve().parents[1] / 'desktop/care_patrol_app.py'
    spec = _ilu.spec_from_file_location('care_patrol_app_v19_check', app_path)
    mod = _ilu.module_from_spec(spec)
    spec.loader.exec_module(mod)
    monkeypatch.setattr(mod, 'HOME', tmp_path)
    mod.install()
    entries = list((tmp_path / '.local/share/applications').glob('*.desktop'))
    assert len(entries) == 1 and entries[0].name == 'care-patrol-thesis.desktop'
    content = entries[0].read_text(encoding='utf-8')
    assert 'Name=ココ介護' in content
    assert 'staff_notify_ctl.py' in content and 'run-app --' in content and '--external-base' in content


def test_v19_2_invite_fragment_auto_login_scrub_rejection_and_manual_coexistence():
    """Verify #invite= fragment auto-login via POST /api/session, immediate history.replaceState scrub, zero storage/query leakage, invalid & robot token rejection, restart recovery, and manual login coexistence in simulated Node.js browser."""
    import re as _re
    import shutil as _shutil
    import subprocess as _subprocess
    from corridor.staff_server import SMARTPHONE_HTML

    node_bin = _shutil.which('node')
    if not node_bin:
        pytest.skip('node is not installed')
    m = _re.search(r'<script>(.*?)</script>', SMARTPHONE_HTML, _re.S)
    assert m is not None
    assert '?token=' not in SMARTPHONE_HTML
    assert 'history.replaceState' in m.group(1)

    harness = r"""
const vm = require('vm');
const scriptSrc = process.argv[1];
class NodeEl {
  constructor(tag) {
    this.tagName = String(tag || 'div').toUpperCase();
    this.children = []; this.parentNode = null; this.dataset = {};
    this.attrs = {}; this.listeners = {}; this.className = '';
    this._text = ''; this._html = '';
    this.paused = true; this.ended = false; this.currentTime = 0; this.readyState = 1;
    this.classList = {
      add: (c) => { if (!this.className.split(' ').includes(c)) this.className = (this.className + ' ' + c).trim(); },
      toggle: (c, on) => { const s = new Set(this.className.split(' ').filter(Boolean)); on ? s.add(c) : s.delete(c); this.className = Array.from(s).join(' '); },
    };
  }
  get nextSibling() { if (!this.parentNode) return null; const i = this.parentNode.children.indexOf(this); return i >= 0 ? (this.parentNode.children[i + 1] || null) : null; }
  set innerHTML(v) { this._html = String(v); this.children = []; }
  get innerHTML() { return this._html; }
  set textContent(v) { this._text = String(v); }
  get textContent() { return this._text; }
  setAttribute(k, v) { this.attrs[k] = String(v); }
  getAttribute(k) { return Object.prototype.hasOwnProperty.call(this.attrs, k) ? this.attrs[k] : null; }
  removeAttribute(k) { delete this.attrs[k]; }
  pause() { this.paused = true; }
  load() {}
  addEventListener(ev, fn, opts) { (this.listeners[ev] = this.listeners[ev] || []).push({fn, once: Boolean(opts && opts.once)}); }
  appendChild(c) { if (c.parentNode) c.parentNode.removeChild(c); c.parentNode = this; this.children.push(c); return c; }
  append(...ns) { for (const n of ns) this.appendChild(n); }
  insertBefore(c, r) {
    if (c.parentNode) c.parentNode.removeChild(c);
    c.parentNode = this;
    const i = r ? this.children.indexOf(r) : -1;
    if (i < 0) this.children.push(c); else this.children.splice(i, 0, c);
    return c;
  }
  removeChild(c) { const i = this.children.indexOf(c); if (i >= 0) { this.children.splice(i, 1); c.parentNode = null; } return c; }
  querySelector(s) {
    if (s === 'audio') { if (this.tagName === 'AUDIO') return this; for (const c of this.children) { const f = c.querySelector('audio'); if (f) return f; } return null; }
    if (s === ':scope > .empty-placeholder') return this.children.find(c => c.className.includes('empty-placeholder')) || null;
    return null;
  }
}

function makeEnv(initialHash, initialCookieAuthed, validStaffToken) {
  const els = {
    'token-input': Object.assign(new NodeEl('input'), {value: ''}),
    'robot-status': new NodeEl('span'),
    'latest': new NodeEl('div'),
    'history': new NodeEl('div'),
    'alert-status': new NodeEl('span'),
    'alert-enable-btn': new NodeEl('button'),
  };
  const ls = {_d: {}, getItem(k){return this._d[k]||'';}, setItem(k,v){this._d[k]=v;}, removeItem(k){delete this._d[k];}};
  const ss = {_d: {}, getItem(k){return this._d[k]||'';}, setItem(k,v){this._d[k]=v;}, removeItem(k){delete this._d[k];}};
  const loc = {pathname: '/', search: '', hash: initialHash};
  const replacedUrls = [];
  const winListeners = {};
  const sessionCalls = [];
  const fetchUrls = [];
  let cookieAuthed = Boolean(initialCookieAuthed);
  const itemA = {id: 1, encounter_id: 'enc-inv-1', notification_type: 'normal', fall_suspect: false, detected_at_iso: '2026-12-25T10:00:00Z', person_count: 1, position: {x: 1, y: 2}, staff_image_url: null, image_status: 'not_applicable', audio_url: null, audio_status: 'not_applicable', map_pixel: null};

  const hist = {
    replaceState(_st, _title, url) {
      replacedUrls.push(String(url));
      const u = String(url);
      const hIdx = u.indexOf('#');
      loc.hash = hIdx >= 0 ? u.slice(hIdx) : '';
    },
  };
  const ctx = {
    console, Map, Set, Array, Object, String, Number, Boolean, JSON, Promise, encodeURIComponent, decodeURIComponent,
    localStorage: ls, sessionStorage: ss, location: loc, history: hist,
    window: {addEventListener(ev, fn){ (winListeners[ev] = winListeners[ev] || []).push(fn); }},
    document: {getElementById(id){return els[id]||null;}, createElement(t){return new NodeEl(t);}, addEventListener(){}},
    navigator: {vibrate(){ return true; }},
    alert() {}, setInterval() { return 1; },
    async fetch(url, opts) {
      fetchUrls.push(String(url));
      if (url === '/api/session') {
        sessionCalls.push({
          method: opts && opts.method,
          credentials: opts && opts.credentials,
          csrf: opts && opts.headers && opts.headers['X-Care-CSRF'],
          ctype: opts && opts.headers && opts.headers['Content-Type'],
          hashAtFetchTime: loc.hash,
          tokenLen: JSON.parse((opts && opts.body) || '{}').token ? JSON.parse(opts.body).token.length : 0,
        });
        if (!opts || !opts.headers || opts.headers['X-Care-CSRF'] !== '1') {
          return {ok: false, status: 403, async json(){ return {authenticated: false, error: 'csrf'}; }};
        }
        const body = JSON.parse(opts.body || '{}');
        if (body.token === validStaffToken) {
          cookieAuthed = true;
          return {ok: true, status: 200, async json(){ return {authenticated: true}; }};
        }
        return {ok: false, status: 401, async json(){ return {authenticated: false, error: 'unauthorized'}; }};
      }
      if (url === '/api/logout') {
        cookieAuthed = false;
        return {ok: true, status: 200, async json(){ return {authenticated: false}; }};
      }
      if (!cookieAuthed) return {ok: false, status: 401, async json(){ return {error: 'unauthorized'}; }};
      if (url === '/api/map') return {ok: true, status: 200, async json(){ return {available: false}; }};
      if (url === '/api/status') return {ok: true, status: 200, async json(){ return {display_status: '巡回中', stale: false, connection_state: 'connected'}; }};
      if (url === '/api/notifications') return {ok: true, status: 200, async json(){ return {notifications: [itemA]}; }};
      return {ok: false, status: 404, async json(){ return {}; }};
    },
  };
  vm.createContext(ctx);
  vm.runInContext(scriptSrc, ctx);
  return {ctx, els, ls, ss, loc, replacedUrls, winListeners, sessionCalls, fetchUrls, setCookieAuthed(v){ cookieAuthed = v; }};
}

(async () => {
  const staffTok = 'staff-invite-sim-' + 'a'.repeat(48);
  const robotTok = 'robot-invite-sim-' + 'b'.repeat(48);

  // 1. Valid invite URL auto-login: immediate scrub before /api/session, zero storage/query leak, loads notifications.
  const e1 = makeEnv('#invite=' + encodeURIComponent(staffTok), false, staffTok);
  await new Promise(r => setTimeout(r, 30));
  if (e1.replacedUrls.length !== 1 || e1.replacedUrls[0] !== '/') throw new Error('expected clean replaceState / got: ' + JSON.stringify(e1.replacedUrls));
  if (e1.loc.hash !== '') throw new Error('hash not scrubbed: ' + e1.loc.hash);
  if (e1.sessionCalls.length !== 1) throw new Error('expected 1 /api/session call, got ' + e1.sessionCalls.length);
  if (e1.sessionCalls[0].hashAtFetchTime !== '') throw new Error('hash must be scrubbed before /api/session fetch');
  if (e1.sessionCalls[0].csrf !== '1' || e1.sessionCalls[0].credentials !== 'same-origin') throw new Error('CSRF or credentials missing');
  if (Object.keys(e1.ls._d).length !== 0 || Object.keys(e1.ss._d).length !== 0) throw new Error('token leaked to Web Storage');
  if (e1.els['token-input'].value !== '') throw new Error('token leaked into input');
  if (e1.fetchUrls.some(u => u.includes(staffTok) || u.includes('invite='))) throw new Error('token leaked into fetch URL');
  if (e1.els['latest'].children.filter(c => c.dataset && c.dataset.cardKey).length !== 1) throw new Error('notification card did not render after invite auto-login');

  // 2. Server restart invalidates Cookie -> 401 -> reopening valid invite link via hashchange re-authenticates.
  e1.setCookieAuthed(false);
  await e1.ctx.pollAll();
  if (!e1.els['robot-status'].textContent.includes('認証エラー')) throw new Error('401 not shown after restart');
  if (e1.els['latest'].children.some(c => c.dataset && c.dataset.cardKey)) throw new Error('cards not cleared on 401');
  e1.loc.hash = '#invite=' + encodeURIComponent(staffTok) + '&view=keep';
  for (const fn of (e1.winListeners['hashchange'] || [])) fn();
  await new Promise(r => setTimeout(r, 30));
  if (e1.loc.hash !== '#view=keep') throw new Error('expected other hash param preserved, got: ' + e1.loc.hash);
  if (e1.els['latest'].children.filter(c => c.dataset && c.dataset.cardKey).length !== 1) throw new Error('re-login via invite link after restart failed');

  // 3. Normal URL open (no fragment) uses existing Cookie directly without calling /api/session.
  const e2 = makeEnv('', true, staffTok);
  await new Promise(r => setTimeout(r, 30));
  if (e2.sessionCalls.length !== 0) throw new Error('normal Cookie visit should not call /api/session');
  if (e2.els['latest'].children.filter(c => c.dataset && c.dataset.cardKey).length !== 1) throw new Error('existing Cookie visit failed to load cards');

  // 4. Robot token in invite URL is scrubbed AND rejected (401), no cards rendered.
  const e3 = makeEnv('#invite=' + encodeURIComponent(robotTok), false, staffTok);
  await new Promise(r => setTimeout(r, 30));
  if (e3.loc.hash !== '') throw new Error('robot token hash not scrubbed');
  if (!e3.els['robot-status'].textContent.includes('認証エラー')) throw new Error('robot token was not rejected');
  if (e3.els['latest'].children.some(c => c.dataset && c.dataset.cardKey)) throw new Error('cards rendered for robot token');

  // 5. Invalid/revoked invite token is scrubbed AND rejected (401), then manual login still works.
  const e4 = makeEnv('#invite=invalid-old-token-value', false, staffTok);
  await new Promise(r => setTimeout(r, 30));
  if (e4.loc.hash !== '') throw new Error('invalid token hash not scrubbed');
  if (!e4.els['robot-status'].textContent.includes('認証エラー')) throw new Error('invalid token was not rejected');
  e4.els['token-input'].value = staffTok;
  await e4.ctx.saveToken();
  if (e4.els['token-input'].value !== '') throw new Error('manual login did not clear input');
  if (e4.els['latest'].children.filter(c => c.dataset && c.dataset.cardKey).length !== 1) throw new Error('manual fallback login failed');

  console.log('V19_2_NODE_OK');
})().catch(e => { console.error(e); process.exit(1); });
"""
    res = _subprocess.run([node_bin, '-e', harness, m.group(1)], capture_output=True, text=True, timeout=15)
    assert res.returncode == 0, f'node failed:\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}'
    assert 'V19_2_NODE_OK' in res.stdout


def test_v19_2_invite_url_generation_backend_session_and_token_rotation(tmp_path):
    """Verify staff_notify_ctl invite-url generation (staff token only, fragment-only, Funnel auto-detect, strict validation), Flask & stdlib WSGI /api/session Cookie auth, and old invite invalidation on staff token rotation."""
    import json as _json
    from urllib.parse import parse_qs as _parse_qs, urlparse as _urlparse
    from corridor.staff_server import create_app, create_wsgi_app
    from tools import staff_notify_ctl as ctl

    staff_tok_v1 = 'staff-v192-rot1-' + 'a' * 48
    staff_tok_v2 = 'staff-v192-rot2-' + 'c' * 48
    robot_tok = 'robot-v192-only-' + 'b' * 48

    ts_dir = tmp_path / 'tailscale'
    active_funnel = {
        'AllowFunnel': {'koko-care.tail68290e.ts.net:443': True},
        'Web': {'koko-care.tail68290e.ts.net:443': {'Handlers': {'/': {'Proxy': 'http://127.0.0.1:8080'}}}},
    }
    _make_mock_tailscale_env(ts_dir, existing_funnel=active_funnel)

    tok_file = tmp_path / 'notify_tokens.env'
    tok_file.write_text(f'CARE_NOTIFY_TOKEN={staff_tok_v1}\nCARE_ROBOT_TOKEN={robot_tok}\n', encoding='utf-8')
    tok_file.chmod(0o600)

    cfg = ctl.StackConfig(data_dir=tmp_path / 'data', token_file=tok_file, tailscale_dir=ts_dir)

    # 1. Auto-detect Funnel HTTPS host and build fragment-only staff invite URL (never robot token, never query string).
    inv_url = ctl.build_staff_invite_url(cfg, environ={})
    parsed = _urlparse(inv_url)
    assert parsed.scheme == 'https'
    assert parsed.netloc == 'koko-care.tail68290e.ts.net'
    assert parsed.path == '/'
    assert parsed.query == ''
    frag = _parse_qs(parsed.fragment)
    assert frag.get('invite') == [staff_tok_v1]
    assert robot_tok not in inv_url

    # 2. Explicit --base-url validation (https only, no query/fragment) & bad permission rejection.
    inv_explicit = ctl.build_staff_invite_url(cfg, base_url='https://example.ts.net/', environ={})
    assert inv_explicit == f'https://example.ts.net/#invite={staff_tok_v1}'
    with pytest.raises(ctl.StackError, match='https://'):
        ctl.build_staff_invite_url(cfg, base_url='http://example.ts.net', environ={})
    with pytest.raises(ctl.StackError, match='クエリ'):
        ctl.build_staff_invite_url(cfg, base_url='https://example.ts.net/?x=1', environ={})

    bad_perm = tmp_path / 'bad_perm.env'
    bad_perm.write_text(f'CARE_NOTIFY_TOKEN={staff_tok_v1}\nCARE_ROBOT_TOKEN={robot_tok}\n', encoding='utf-8')
    bad_perm.chmod(0o644)
    cfg_bad = ctl.StackConfig(data_dir=tmp_path / 'data', token_file=bad_perm, tailscale_dir=ts_dir)
    with pytest.raises(ctl.StackError, match='chmod 600'):
        ctl.build_staff_invite_url(cfg_bad, base_url='https://example.ts.net', environ={})

    # 3. End-to-end backend check (stdlib WSGI + Flask if installed): fragment token -> POST /api/session -> HttpOnly Secure SameSite=Strict Cookie -> staff API; CSRF/robot/rotated-token rejected.
    def _wsgi_call(app, method, path, body=b'', headers=None):
        import io as _io
        hdrs = dict(headers or {})
        env = {
            'REQUEST_METHOD': method,
            'PATH_INFO': path,
            'QUERY_STRING': '',
            'SERVER_NAME': 'koko-care.tail68290e.ts.net',
            'SERVER_PORT': '443',
            'wsgi.url_scheme': 'https',
            'wsgi.input': _io.BytesIO(body),
            'CONTENT_LENGTH': str(len(body)),
            'HTTP_HOST': 'koko-care.tail68290e.ts.net',
            'HTTP_X_FORWARDED_PROTO': 'https',
        }
        for k, v in hdrs.items():
            lk = k.lower()
            if lk == 'content-type':
                env['CONTENT_TYPE'] = v
            else:
                env['HTTP_' + k.upper().replace('-', '_')] = v
        captured = {}
        def sr(status, resp_headers):
            captured['status'] = int(status.split(' ', 1)[0])
            captured['headers'] = resp_headers
        resp_body = b''.join(app(env, sr))
        return captured['status'], dict(captured['headers']), resp_body

    def _verify_backend(name, call_fn):
        # Extract token from invite URL fragment (client-side only; HTTP path is /api/session).
        extracted_v1 = _parse_qs(_urlparse(inv_url).fragment)['invite'][0]
        csrf_hdrs = {
            'Content-Type': 'application/json',
            'X-Care-CSRF': '1',
            'Origin': 'https://koko-care.tail68290e.ts.net',
            'Sec-Fetch-Site': 'same-origin',
        }
        # Valid staff invite token -> 200 + Secure HttpOnly SameSite=Strict Cookie
        st, hdrs, _ = call_fn('POST', '/api/session', _json.dumps({'token': extracted_v1}).encode(), csrf_hdrs)
        assert st == 200, f'{name}: expected 200, got {st}'
        sc = hdrs.get('Set-Cookie', '')
        assert 'HttpOnly' in sc and 'SameSite=Strict' in sc and 'Secure' in sc and 'Path=/' in sc
        cookie_pair = sc.split(';', 1)[0]

        # Cookie accesses staff API
        st_n, _, _ = call_fn('GET', '/api/notifications', b'', {'Cookie': cookie_pair})
        assert st_n == 200, f'{name}: Cookie failed on /api/notifications'

        # Cross-site Origin rejected (403)
        bad_origin = dict(csrf_hdrs, Origin='https://evil.example')
        st_csrf, _, _ = call_fn('POST', '/api/session', _json.dumps({'token': extracted_v1}).encode(), bad_origin)
        assert st_csrf == 403, f'{name}: cross-site Origin must be 403'

        # Robot token rejected at /api/session (401)
        st_rob, _, _ = call_fn('POST', '/api/session', _json.dumps({'token': robot_tok}).encode(), csrf_hdrs)
        assert st_rob == 401, f'{name}: robot token must be 401'

    wsgi_app1 = create_wsgi_app(
        tmp_path / 's1.db', tmp_path / 'm1',
        auth_token=staff_tok_v1, robot_auth_token=robot_tok, external_mode=True,
    )
    _verify_backend('wsgi_stdlib', lambda m, p, b, h: _wsgi_call(wsgi_app1, m, p, b, h))

    try:
        flask_app1 = create_app(
            tmp_path / 'f1.db', tmp_path / 'fm1',
            auth_token=staff_tok_v1, robot_auth_token=robot_tok, external_mode=True,
        )
    except Exception:
        flask_app1 = None
    if flask_app1 is not None:
        fc = flask_app1.test_client()
        def _flask_call(m, p, b, h):
            r = fc.open(p, method=m, data=b, headers=h, base_url='https://koko-care.tail68290e.ts.net')
            return r.status_code, dict(r.headers), r.get_data()
        _verify_backend('flask', _flask_call)

    # 4. Token rotation invalidates old invite URL while newly generated invite URL works.
    tok_file.write_text(f'CARE_NOTIFY_TOKEN={staff_tok_v2}\nCARE_ROBOT_TOKEN={robot_tok}\n', encoding='utf-8')
    tok_file.chmod(0o600)
    inv_url_v2 = ctl.build_staff_invite_url(cfg, environ={})
    extracted_v1 = _parse_qs(_urlparse(inv_url).fragment)['invite'][0]
    extracted_v2 = _parse_qs(_urlparse(inv_url_v2).fragment)['invite'][0]
    assert extracted_v1 != extracted_v2 and extracted_v2 == staff_tok_v2

    wsgi_app2 = create_wsgi_app(
        tmp_path / 's2.db', tmp_path / 'm2',
        auth_token=staff_tok_v2, robot_auth_token=robot_tok, external_mode=True,
    )
    csrf_hdrs = {
        'Content-Type': 'application/json',
        'X-Care-CSRF': '1',
        'Origin': 'https://koko-care.tail68290e.ts.net',
        'Sec-Fetch-Site': 'same-origin',
    }
    st_old, _, _ = _wsgi_call(wsgi_app2, 'POST', '/api/session', _json.dumps({'token': extracted_v1}).encode(), csrf_hdrs)
    assert st_old == 401
    st_new, _, _ = _wsgi_call(wsgi_app2, 'POST', '/api/session', _json.dumps({'token': extracted_v2}).encode(), csrf_hdrs)
    assert st_new == 200
    if flask_app1 is not None:
        flask_app2 = create_app(
            tmp_path / 'f2.db', tmp_path / 'fm2',
            auth_token=staff_tok_v2, robot_auth_token=robot_tok, external_mode=True,
        )
        fc2 = flask_app2.test_client()
        r_old = fc2.open('/api/session', method='POST', data=_json.dumps({'token': extracted_v1}).encode(), headers=csrf_hdrs, base_url='https://koko-care.tail68290e.ts.net')
        assert r_old.status_code == 401
        r_new = fc2.open('/api/session', method='POST', data=_json.dumps({'token': extracted_v2}).encode(), headers=csrf_hdrs, base_url='https://koko-care.tail68290e.ts.net')
        assert r_new.status_code == 200


def test_v19_3_staff_qr_payload_decode_matches_invite_url_and_blocks_stopped_stack(tmp_path):
    """Verify desktop.staff_qr delegates to staff_notify_ctl invite-url, decodes back to the exact official invite URL without robot token or disk writes, and fails cleanly when stack or Funnel is unavailable."""
    import os as _os
    from pathlib import Path as _Path
    from desktop import staff_qr
    from tools import staff_notify_ctl as ctl

    port = _free_tcp_port()
    data_dir = tmp_path / 'data'
    ts_dir = data_dir / 'tailscale'
    _make_mock_tailscale_env(ts_dir)

    staff_tok = 'staff-v193-qr-' + 'a' * 50
    robot_tok = 'robot-v193-qr-' + 'b' * 50
    tok_file = tmp_path / 'notify_tokens.env'
    tok_file.write_text(f'CARE_NOTIFY_TOKEN={staff_tok}\nCARE_ROBOT_TOKEN={robot_tok}\n', encoding='utf-8')
    tok_file.chmod(0o600)

    repo_root = _Path(__file__).resolve().parents[1]
    ctl_path = repo_root / 'tools' / 'staff_notify_ctl.py'
    cfg = ctl.StackConfig(
        host='127.0.0.1', port=port, data_dir=data_dir,
        token_file=tok_file, tailscale_dir=ts_dir, repo_root=repo_root,
    )
    extra = [
        '--host', '127.0.0.1', '--port', str(port),
        '--data-dir', str(data_dir),
        '--token-file', str(tok_file),
        '--tailscale-dir', str(ts_dir),
    ]

    # 1. Stopped stack -> raises clear StaffQRError, no QR returned.
    with pytest.raises(staff_qr.StaffQRError, match='起動していません'):
        staff_qr.prepare_staff_qr_payload(ctl_path=ctl_path, extra_args=extra)

    # 2. Running stack -> QR payload matches official invite-url byte-for-byte, excludes robot token, decodes cleanly.
    ctl.start_stack(cfg, environ={'PATH': _os.environ.get('PATH', '')})
    try:
        expected_url = ctl.build_staff_invite_url(cfg, environ={})
        before_files = set(tmp_path.rglob('*'))
        url, mat = staff_qr.prepare_staff_qr_payload(ctl_path=ctl_path, extra_args=extra)
        after_files = set(tmp_path.rglob('*'))

        assert url == expected_url
        assert url.startswith('https://') and '#invite=' in url
        assert staff_tok in url
        assert robot_tok not in url
        # No QR image or invite URL file written to disk
        new_files = [f for f in (after_files - before_files) if f.is_file() and f.suffix.lower() in ('.png', '.jpg', '.bmp', '.svg', '.txt', '.url')]
        assert new_files == []

        # Matrix validity: square, odd >= 21, standard 7x7 finder corners dark
        n = len(mat)
        assert n >= 21 and n % 4 == 1 and all(len(row) == n for row in mat)
        assert mat[0][0] is True and mat[0][n - 1] is True and mat[n - 1][0] is True

        # Strict independent ISO/IEC 18004 zero-error QR decode (verifies finders, timing, alignment,
        # both format copies, both version copies, unmasking, RS zero-syndrome on every block, and payload).
        def _decode_qr_strict_iso18004(qmat):
            sz = len(qmat)
            ver = (sz - 17) // 4
            assert sz == ver * 4 + 17 and 1 <= ver <= 14
            # Verify 3 finder patterns (7x7) and separators
            for fr, fc in ((0, 0), (0, sz - 7), (sz - 7, 0)):
                for dr in range(-1, 8):
                    for dc in range(-1, 8):
                        rr, cc = fr + dr, fc + dc
                        if 0 <= rr < sz and 0 <= cc < sz:
                            if 0 <= dr <= 6 and 0 <= dc <= 6:
                                exp = (dr in (0, 6) or dc in (0, 6) or (2 <= dr <= 4 and 2 <= dc <= 4))
                            else:
                                exp = False
                            assert qmat[rr][cc] is exp
            # Timing patterns and fixed dark module
            for i in range(8, sz - 8):
                assert qmat[6][i] is (i % 2 == 0)
                assert qmat[i][6] is (i % 2 == 0)
            assert qmat[sz - 8][8] is True
            # Format info: both copies identical and BCH(15,5) remainder == 0
            f1 = 0
            for i in range(6):
                f1 = (f1 << 1) | int(qmat[8][i])
            f1 = (f1 << 1) | int(qmat[8][7])
            f1 = (f1 << 1) | int(qmat[8][8])
            f1 = (f1 << 1) | int(qmat[7][8])
            for i in range(6):
                f1 = (f1 << 1) | int(qmat[5 - i][8])
            f2 = 0
            for i in range(7):
                f2 = (f2 << 1) | int(qmat[sz - 1 - i][8])
            for i in range(7, -1, -1):
                f2 = (f2 << 1) | int(qmat[8][sz - 1 - i])
            assert f1 == f2
            raw_f = f1 ^ 0x5412
            rem_f = raw_f
            for i in range(14, 9, -1):
                if (rem_f >> i) & 1:
                    rem_f ^= 0x537 << (i - 10)
            assert rem_f == 0
            ec_ind = (raw_f >> 13) & 0b11
            mask_id = (raw_f >> 10) & 0b111
            assert ec_ind == 0  # ECC Level M
            # Version info (V7+): both copies identical and BCH(18,6) remainder == 0
            if ver >= 7:
                v1 = 0
                v2 = 0
                for i in range(18):
                    rr = i // 3
                    cc = sz - 11 + (i % 3)
                    if qmat[rr][cc]:
                        v1 |= (1 << i)
                    if qmat[cc][rr]:
                        v2 |= (1 << i)
                assert v1 == v2 and (v1 >> 12) == ver
                rem_v = v1
                for i in range(17, 11, -1):
                    if (rem_v >> i) & 1:
                        rem_v ^= 0x1F25 << (i - 12)
                assert rem_v == 0
            # Build independent function-module mask (not calling encoder internals)
            is_fn = [[False] * sz for _ in range(sz)]
            for fr, fc in ((0, 0), (0, sz - 7), (sz - 7, 0)):
                for dr in range(-1, 8):
                    for dc in range(-1, 8):
                        rr, cc = fr + dr, fc + dc
                        if 0 <= rr < sz and 0 <= cc < sz:
                            is_fn[rr][cc] = True
            for i in range(8, sz - 8):
                is_fn[6][i] = True
                is_fn[i][6] = True
            for i in range(9):
                is_fn[8][i] = True
                is_fn[i][8] = True
            for i in range(8):
                is_fn[8][sz - 1 - i] = True
                is_fn[sz - 1 - i][8] = True
            is_fn[sz - 8][8] = True
            if ver >= 7:
                for i in range(18):
                    rr = i // 3
                    cc = sz - 11 + (i % 3)
                    is_fn[rr][cc] = True
                    is_fn[cc][rr] = True
            align_tbl = {
                1: [], 2: [6, 18], 3: [6, 22], 4: [6, 26], 5: [6, 30], 6: [6, 34],
                7: [6, 22, 38], 8: [6, 24, 42], 9: [6, 26, 46], 10: [6, 28, 50],
                11: [6, 30, 54], 12: [6, 32, 58], 13: [6, 34, 62], 14: [6, 26, 46, 66],
            }
            coords = align_tbl[ver]
            last_c = coords[-1] if coords else -1
            for r0 in coords:
                for c0 in coords:
                    if (r0 == 6 and c0 == 6) or (r0 == 6 and c0 == last_c) or (r0 == last_c and c0 == 6):
                        continue
                    for dr in range(-2, 3):
                        for dc in range(-2, 3):
                            assert qmat[r0 + dr][c0 + dc] is (max(abs(dr), abs(dc)) != 1)
                            is_fn[r0 + dr][c0 + dc] = True
            # Unmask and read codewords
            def _mcond(m, r, c):
                if m == 0: return (r + c) % 2 == 0
                if m == 1: return r % 2 == 0
                if m == 2: return c % 3 == 0
                if m == 3: return (r + c) % 3 == 0
                if m == 4: return (r // 2 + c // 3) % 2 == 0
                if m == 5: return (r * c) % 2 + (r * c) % 3 == 0
                if m == 6: return ((r * c) % 2 + (r * c) % 3) % 2 == 0
                return ((r + c) % 2 + (r * c) % 3) % 2 == 0
            bits = []
            upward = True
            col = sz - 1
            while col > 0:
                if col == 6:
                    col -= 1
                rows = range(sz - 1, -1, -1) if upward else range(sz)
                for r in rows:
                    for dc in (0, -1):
                        c = col + dc
                        if not is_fn[r][c]:
                            b = qmat[r][c]
                            if _mcond(mask_id, r, c):
                                b = not b
                            bits.append(int(b))
                col -= 2
                upward = not upward
            ecc_tbl = {
                1: (26, 10, 1, 16, 0, 0), 2: (44, 16, 1, 28, 0, 0), 3: (70, 26, 1, 44, 0, 0),
                4: (100, 18, 2, 32, 0, 0), 5: (134, 24, 2, 43, 0, 0), 6: (172, 16, 4, 27, 0, 0),
                7: (196, 18, 4, 31, 0, 0), 8: (242, 22, 2, 38, 2, 39), 9: (292, 22, 3, 36, 2, 37),
                10: (346, 26, 4, 43, 1, 44), 11: (404, 30, 1, 50, 4, 51), 12: (466, 22, 6, 36, 2, 37),
                13: (532, 22, 8, 37, 1, 38), 14: (581, 24, 4, 40, 5, 41),
            }
            tot_cw, ec_len, g1b, g1d, g2b, g2d = ecc_tbl[ver]
            cws = []
            for i in range(0, tot_cw * 8, 8):
                val = 0
                for j in range(8):
                    val = (val << 1) | bits[i + j]
                cws.append(val)
            blens = [g1d] * g1b + [g2d] * g2b
            blocks = [[] for _ in blens]
            idx = 0
            for pos in range(max(blens)):
                for b_i, bl in enumerate(blens):
                    if pos < bl:
                        blocks[b_i].append(cws[idx])
                        idx += 1
            eccs = [[] for _ in blens]
            for pos in range(ec_len):
                for b_i in range(len(blens)):
                    eccs[b_i].append(cws[idx])
                    idx += 1
            # Verify RS syndrome == 0 at all roots alpha^0..alpha^(ec_len-1) in GF(256)
            def _gf_m(a, b):
                res = 0
                for _ in range(8):
                    if b & 1:
                        res ^= a
                    hi = a & 0x80
                    a = (a << 1) & 0xFF
                    if hi:
                        a ^= 0x1D
                    b >>= 1
                return res
            for blk, ec in zip(blocks, eccs):
                full_cw = blk + ec
                root = 1
                for _ in range(ec_len):
                    acc = 0
                    for byte in full_cw:
                        acc = _gf_m(acc, root) ^ byte
                    assert acc == 0  # Zero RS syndrome (0 bit errors)
                    root = _gf_m(root, 2)
            # Decode Byte-mode payload
            dbits = []
            for blk in blocks:
                for byte in blk:
                    for j in range(7, -1, -1):
                        dbits.append((byte >> j) & 1)
            mode = 0
            for j in range(4):
                mode = (mode << 1) | dbits[j]
            assert mode == 0b0100
            cc_len = 8 if ver <= 9 else 16
            cnt = 0
            for j in range(4, 4 + cc_len):
                cnt = (cnt << 1) | dbits[j]
            raw_out = bytearray()
            pos = 4 + cc_len
            for _ in range(cnt):
                val = 0
                for j in range(8):
                    val = (val << 1) | dbits[pos + j]
                pos += 8
                raw_out.append(val)
            return raw_out.decode('utf-8')

        # 1) Mandatory strict ISO/IEC 18004 zero-error decode on official invite URL + realistic 64-char random tokens
        assert _decode_qr_strict_iso18004(mat) == expected_url
        import secrets as _secrets
        for _sample_tok in (_secrets.token_hex(32), _secrets.token_urlsafe(48)[:64]):
            _sample_url = f'https://koko-care.tail68290e.ts.net/#invite={_sample_tok}'
            assert _decode_qr_strict_iso18004(staff_qr.encode_qr_matrix(_sample_url)) == _sample_url

        # 2) External image decoder checks (pyzbar when available; OpenCV detect + quirc-aware decode)
        try:
            import numpy as _np
            def _render_qr(qmat, *, quiet=4, scale=8):
                qn = len(qmat)
                dim = (qn + 2 * quiet) * scale
                arr = _np.full((dim, dim), 255, dtype=_np.uint8)
                for rr in range(qn):
                    for cc in range(qn):
                        if qmat[rr][cc]:
                            y0 = (rr + quiet) * scale
                            x0 = (cc + quiet) * scale
                            arr[y0:y0 + scale, x0:x0 + scale] = 0
                return arr
            img = _render_qr(mat, quiet=4, scale=8)
            try:
                from pyzbar.pyzbar import decode as _zbar_decode
                zres = _zbar_decode(img)
                assert len(zres) == 1 and zres[0].data.decode('utf-8') == expected_url
            except ImportError:
                pass
            try:
                import cv2 as _cv2
                det = _cv2.QRCodeDetector()
                det_ok, det_pts = det.detect(img)
                assert det_ok and det_pts is not None
                # Probe whether this OpenCV build has quirc decoding linked (Debian/Ubuntu 22.04 libopencv omits quirc)
                probe_img = _render_qr(staff_qr.encode_qr_matrix('HELLO'), quiet=4, scale=8)
                probe_txt, _, _ = det.detectAndDecode(probe_img)
                if probe_txt == 'HELLO':
                    cv_txt, _, _ = det.detectAndDecode(img)
                    assert cv_txt == expected_url
            except ImportError:
                pass
        except ImportError:
            pass

        # 3. Funnel disabled while stack is still running -> fails cleanly without leaking tokens.
        meta_p = ts_dir / 'mock_state.json'
        import json as _json
        mdata = _json.loads(meta_p.read_text(encoding='utf-8'))
        saved_funnel = mdata.get('funnel', {})
        mdata['funnel'] = {}
        meta_p.write_text(_json.dumps(mdata), encoding='utf-8')
        try:
            with pytest.raises(staff_qr.StaffQRError) as exc_info:
                staff_qr.prepare_staff_qr_payload(ctl_path=ctl_path, extra_args=extra)
            assert staff_tok not in str(exc_info.value)
            assert robot_tok not in str(exc_info.value)
        finally:
            mdata['funnel'] = saved_funnel
            meta_p.write_text(_json.dumps(mdata), encoding='utf-8')
    finally:
        res_stop = ctl.stop_stack(cfg)
        assert res_stop['ok'] is True

    # 4. After stop -> again rejected cleanly.
    with pytest.raises(staff_qr.StaffQRError, match='起動していません'):
        staff_qr.prepare_staff_qr_payload(ctl_path=ctl_path, extra_args=extra)


def test_v19_3_gui_staff_qr_dialog_copy_close_and_non_interference(tmp_path, monkeypatch):
    """Verify care_patrol_app.main() routes --external-base to ExternalApp, ExternalApp displays the staff QR button/dialog with explicit-only clipboard copy and error handling, and QR open/close/parent-close never interfere with patrol or stop state."""
    import importlib.util as _ilu
    from pathlib import Path as _Path
    import sys as _sys
    import types as _types
    from desktop.staff_qr import StaffQRError, encode_qr_matrix

    repo_root = _Path(__file__).resolve().parents[1]
    desktop_dir = repo_root / 'desktop'
    monkeypatch.syspath_prepend(str(desktop_dir))

    # Headless mock Tk/Ttk harness (works with or without X11 / real tkinter)
    created_wins = []
    errors_shown = []
    root_widgets = []

    class _FakeVar:
        def __init__(self, value=''):
            self.v = value
        def set(self, v):
            self.v = v
        def get(self):
            return self.v
        def trace_add(self, *_a, **_kw):
            pass

    class _FakeWidget:
        def __init__(self, kind, parent=None, **kw):
            self.kind = kind
            self.parent = parent
            self.kw = dict(kw)
            self.packed = False
            self.grid_kw = None
            self.rects = []
        def pack(self, **_kw):
            self.packed = True
            return self
        def grid(self, **kw):
            self.grid_kw = dict(kw)
            return self
        def columnconfigure(self, *_a, **_kw):
            pass
        def configure(self, **kw):
            self.kw.update(kw)
        def create_rectangle(self, x0, y0, x1, y1, **kw):
            self.rects.append((x0, y0, x1, y1, kw))

    class _FakeRoot(_FakeWidget):
        def __init__(self):
            super().__init__('Tk', None)
            self.title_text = ''
            self.destroyed = False
            self.protocols = {}
            self.after_calls = []
            self.mainloop_called = False
        def title(self, t): self.title_text = t
        def protocol(self, name, fn): self.protocols[name] = fn
        def after(self, ms, fn): self.after_calls.append((ms, fn))
        def mainloop(self): self.mainloop_called = True
        def destroy(self): self.destroyed = True

    class _FakeToplevel(_FakeWidget):
        def __init__(self, parent=None):
            super().__init__('Toplevel', parent)
            self.title_text = ''
            self.clipboard = []
            self.destroyed = False
            self.protocols = {}
            self.widgets = []
            created_wins.append(self)
        def title(self, t): self.title_text = t
        def resizable(self, *_a): pass
        def protocol(self, name, fn): self.protocols[name] = fn
        def clipboard_clear(self): self.clipboard.clear()
        def clipboard_append(self, s): self.clipboard.append(s)
        def update(self): pass
        def winfo_exists(self): return not self.destroyed
        def lift(self): pass
        def focus_force(self): pass
        def destroy(self): self.destroyed = True

    def _rec(kind):
        def _factory(parent=None, **kw):
            w = _FakeWidget(kind, parent, **kw)
            if created_wins and not created_wins[-1].destroyed:
                created_wins[-1].widgets.append(w)
            else:
                root_widgets.append(w)
            return w
        return _factory

    fake_ttk = _types.ModuleType('tkinter.ttk')
    for _k in ('Frame', 'Label', 'Button', 'Entry', 'Radiobutton', 'Spinbox'):
        setattr(fake_ttk, _k, _rec(_k))
    fake_fd = _types.ModuleType('tkinter.filedialog')
    fake_fd.askopenfilename = lambda **_kw: ''
    fake_mb = _types.ModuleType('tkinter.messagebox')
    fake_mb.showerror = lambda title, msg, **_kw: errors_shown.append((title, msg))
    fake_mb.askyesno = lambda *_a, **_kw: False
    fake_mb.showinfo = lambda *_a, **_kw: None

    fake_tk = _types.ModuleType('tkinter')
    fake_tk.Tk = _FakeRoot
    fake_tk.Toplevel = _FakeToplevel
    fake_tk.Canvas = _rec('Canvas')
    fake_tk.StringVar = _FakeVar
    fake_tk.BooleanVar = _FakeVar
    fake_tk.DoubleVar = _FakeVar
    fake_tk.ttk = fake_ttk
    fake_tk.filedialog = fake_fd
    fake_tk.messagebox = fake_mb

    monkeypatch.setitem(_sys.modules, 'tkinter', fake_tk)
    monkeypatch.setitem(_sys.modules, 'tkinter.ttk', fake_ttk)
    monkeypatch.setitem(_sys.modules, 'tkinter.filedialog', fake_fd)
    monkeypatch.setitem(_sys.modules, 'tkinter.messagebox', fake_mb)

    # Load real care_patrol_app and external_patrol fresh against headless tkinter
    monkeypatch.delitem(_sys.modules, 'care_patrol_app', raising=False)
    monkeypatch.delitem(_sys.modules, 'external_patrol', raising=False)

    app_spec = _ilu.spec_from_file_location('care_patrol_app', desktop_dir / 'care_patrol_app.py')
    app_mod = _ilu.module_from_spec(app_spec)
    _sys.modules['care_patrol_app'] = app_mod
    app_spec.loader.exec_module(app_mod)
    assert not hasattr(app_mod, 'App')

    ext_spec = _ilu.spec_from_file_location('external_patrol', desktop_dir / 'external_patrol.py')
    ext_mod = _ilu.module_from_spec(ext_spec)
    _sys.modules['external_patrol'] = ext_mod
    ext_spec.loader.exec_module(ext_mod)

    # Safety gates in external_patrol must remain strictly closed
    assert ext_mod.APPROVED == frozenset()
    assert ext_mod.NORMAL_SPEED_REVIEWED is False

    # 1. Verify care_patrol_app.main() routes --external-base (and default) to ExternalApp, NOT old App.
    launched = []
    monkeypatch.setattr(app_mod, 'STATE', tmp_path / 'state')
    orig_ext_cls = ext_mod.ExternalApp
    def _spy_ext(root):
        inst = orig_ext_cls(root)
        launched.append(inst)
        return inst
    monkeypatch.setattr(ext_mod, 'ExternalApp', _spy_ext)
    for argv in (['care_patrol_app.py'], ['care_patrol_app.py', '--external-base']):
        monkeypatch.setattr(_sys, 'argv', argv)
        assert app_mod.main() == 0
    assert len(launched) == 2
    monkeypatch.setattr(_sys, 'argv', ['care_patrol_app.py', '--legacy-trial'])
    with pytest.raises(SystemExit) as exc_legacy:
        app_mod.main()
    assert exc_legacy.value.code == 2

    # 2. Verify ExternalApp layout: QR button added in row 10 without altering existing 6 buttons.
    app = launched[-1]
    assert set(app.buttons.keys()) == {'audit', 'run', 'logs', 'p', 'resume', 'q'}
    assert app.qrbtn.kw.get('text') == '職員用QRコード'
    assert app.qrbtn.packed is True

    # 3. Error path -> shows error dialog, does NOT open QR window, re-enables button.
    app._qr_loading = True
    app._on_staff_qr_ready(None, None, StaffQRError('通知スタックが起動していません。'))
    assert app._qr_loading is False
    assert app.qrbtn.kw.get('state') == 'normal'
    assert len(created_wins) == 0
    assert len(errors_shown) == 1 and '起動していません' in errors_shown[0][1]

    # 4. Success path -> opens QR window on ExternalApp with required labels, high-contrast canvas, explicit-only copy.
    invite_url = 'https://koko-care.tail68290e.ts.net/#invite=' + 'a' * 64
    mat = encode_qr_matrix(invite_url)
    app._on_staff_qr_ready(invite_url, mat, None)
    assert len(created_wins) == 1
    win = created_wins[0]
    assert win.title_text == '職員用QRコード'
    assert win.clipboard == []  # Never copied automatically!

    labels = [w.kw.get('text') for w in win.widgets if w.kind == 'Label' and 'text' in w.kw]
    assert 'スマートフォンのカメラで読み取ってください' in labels
    canvases = [w for w in win.widgets if w.kind == 'Canvas']
    assert len(canvases) == 1 and canvases[0].kw.get('bg') == '#FFFFFF'
    dark_count = sum(1 for row in mat for v in row if v)
    assert len(canvases[0].rects) == dark_count
    assert all(r[4].get('fill') == '#000000' for r in canvases[0].rects)

    buttons = {w.kw.get('text'): w.kw.get('command') for w in win.widgets if w.kind == 'Button'}
    assert '招待リンクをコピー' in buttons and '閉じる' in buttons

    # 5. Explicit copy button copies exact invite URL.
    buttons['招待リンクをコピー']()
    assert win.clipboard == [invite_url]

    # 6. Closing QR window destroys only QR window and does NOT affect patrol job or parent GUI.
    app.job = 'mock-running-patrol'
    buttons['閉じる']()
    assert win.destroyed is True
    assert app._qr_win is None
    assert app.job == 'mock-running-patrol'
    assert app.root.destroyed is False

    # 7. Closing parent ExternalApp when idle destroys root cleanly (allowing staff_notify_ctl auto-stop).
    app.job = None
    app.close()
    assert app.root.destroyed is True


def test_v19_4_2_sanitized_wsgi_access_log_stderr_flush_and_allowlist(tmp_path, monkeypatch):
    """Verify SanitizedWSGIRequestHandler logs to sys.stderr with immediate flush, preserves explicit log_stream, strips entire queries, allowlists paths, and never leaks secrets even on malformed HTTP requests."""
    import io as _io
    import json as _json
    import socket as _socket
    import sys as _sys
    import urllib.error as _uerr
    import urllib.request as _ureq
    from corridor.staff_server import (
        SESSION_COOKIE_NAME,
        SanitizedWSGIRequestHandler,
        create_wsgi_app,
    )

    class _TrackingStream(_io.StringIO):
        def __init__(self):
            super().__init__()
            self.flush_calls = 0

        def flush(self):
            self.flush_calls += 1
            super().flush()

    staff_tok = 'v1942-staff-secret-' + ('a' * 45)
    robot_tok = 'v1942-robot-secret-' + ('b' * 45)
    app = create_wsgi_app(
        tmp_path / 'staff.db',
        tmp_path / 'media',
        auth_token=staff_tok,
        robot_auth_token=robot_tok,
        external_mode=True,
    )

    # 1. Default behavior: log_stream unset -> writes to sys.stderr with immediate flush.
    stderr_stream = _TrackingStream()
    monkeypatch.setattr(_sys, 'stderr', stderr_stream)
    srv, th, base_url = _start_threaded_wsgi_test_server(app, handler_cls=SanitizedWSGIRequestHandler)
    port = srv.server_address[1]
    try:
        with _ureq.urlopen(f'{base_url}/', timeout=3.0) as r:
            assert r.status == 200
        # Query keys AND values must be completely excluded.
        with _ureq.urlopen(f'{base_url}/api/health?secret_qkey={staff_tok}&raw_qsecret', timeout=3.0) as r:
            assert r.status == 200

        login_req = _ureq.Request(
            f'{base_url}/api/session',
            data=_json.dumps({'token': staff_tok}).encode('utf-8'),
            method='POST',
            headers={
                'Content-Type': 'application/json',
                'X-Care-CSRF': '1',
                'Origin': base_url,
                'Sec-Fetch-Site': 'same-origin',
            },
        )
        with _ureq.urlopen(login_req, timeout=3.0) as r:
            assert r.status == 200
            sc = r.headers.get('Set-Cookie', '')
        assert sc.startswith(f'{SESSION_COOKIE_NAME}=')
        cookie_pair = sc.split(';', 1)[0]
        cookie_val = cookie_pair.split('=', 1)[1]

        notif_req = _ureq.Request(f'{base_url}/api/notifications', headers={'Cookie': cookie_pair})
        with _ureq.urlopen(notif_req, timeout=3.0) as r:
            assert r.status == 200

        # Unknown path containing a secret must be logged as <other>.
        unknown_req = _ureq.Request(f'{base_url}/secret-path-leak-999', headers={'Cookie': cookie_pair})
        try:
            _ureq.urlopen(unknown_req, timeout=3.0)
            raise AssertionError('Expected 404 for unknown path')
        except _uerr.HTTPError as exc:
            assert exc.code == 404

        # Media path must be redacted to /api/media/<redacted>.
        media_req = _ureq.Request(f'{base_url}/api/media/secretfilename123.jpg', headers={'Cookie': cookie_pair})
        try:
            _ureq.urlopen(media_req, timeout=3.0)
            raise AssertionError('Expected 400/404 for unknown media')
        except _uerr.HTTPError as exc:
            assert exc.code in (400, 404)

        # Robot token rejected on staff endpoint (401).
        bad_req = _ureq.Request(f'{base_url}/api/status', headers={'X-Care-Token': robot_tok})
        try:
            _ureq.urlopen(bad_req, timeout=3.0)
            raise AssertionError('Expected 401 for robot token on staff endpoint')
        except _uerr.HTTPError as exc:
            assert exc.code == 401

        # Malformed raw HTTP request containing secrets & control characters must not leak into error/access logs.
        with _socket.create_connection(('127.0.0.1', port), timeout=3.0) as sock:
            sock.sendall(b'MALFORMED_SECRET_CMD /raw_secret_path?raw_q=raw_secret_val\r\n\r\n')
            sock.recv(1024)
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(timeout=3.0)

    stderr_logs = stderr_stream.getvalue()
    assert stderr_stream.flush_calls >= 8
    assert '"GET /" 200' in stderr_logs
    assert '"GET /api/health" 200' in stderr_logs
    assert '"POST /api/session" 200' in stderr_logs
    assert '"GET /api/notifications" 200' in stderr_logs
    assert '"GET <other>" 404' in stderr_logs
    assert '"GET /api/media/<redacted>"' in stderr_logs
    assert '"GET /api/status" 401' in stderr_logs
    assert 'http_error code=400' in stderr_logs
    for secret in (
        staff_tok, robot_tok, cookie_val, SESSION_COOKIE_NAME,
        'secret_qkey', 'raw_qsecret', 'secret-path-leak-999', 'secretfilename123',
        'MALFORMED_SECRET_CMD', 'raw_secret_path', 'raw_q', 'raw_secret_val', '?',
    ):
        assert secret not in stderr_logs
    for line in [ln for ln in stderr_logs.splitlines() if ln.strip()]:
        assert line.startswith('[') and '] ' in line

    # 2. Explicit log_stream on subclass preserves isolated stream behavior without writing to stderr.
    custom_stream = _TrackingStream()

    class _CustomLogHandler(SanitizedWSGIRequestHandler):
        log_stream = custom_stream

    stderr_before = stderr_stream.getvalue()
    srv2, th2, base_url2 = _start_threaded_wsgi_test_server(app, handler_cls=_CustomLogHandler)
    try:
        with _ureq.urlopen(f'{base_url2}/api/health?token={staff_tok}', timeout=3.0) as r:
            assert r.status == 200
    finally:
        srv2.shutdown()
        srv2.server_close()
        th2.join(timeout=3.0)

    custom_logs = custom_stream.getvalue()
    assert custom_stream.flush_calls >= 1
    assert '"GET /api/health" 200' in custom_logs
    assert staff_tok not in custom_logs
    assert 'token=' not in custom_logs
    assert stderr_stream.getvalue() == stderr_before

    # 3. Direct log_message() call never outputs raw secrets or control characters.
    direct_stream = _TrackingStream()
    dummy = object.__new__(SanitizedWSGIRequestHandler)
    dummy.log_stream = direct_stream
    dummy.log_message('raw %s', f'DIRECT_SECRET\r\n{staff_tok}\x1b[31m')
    direct_logs = direct_stream.getvalue()
    assert direct_stream.flush_calls == 1
    assert 'http_event' in direct_logs
    assert 'DIRECT_SECRET' not in direct_logs
    assert staff_tok not in direct_logs
    assert '\x1b' not in direct_logs
