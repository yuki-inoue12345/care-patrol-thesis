"""Reuse Renya person_area stop/search for YOLO-triggered patrol interruptions."""

import argparse
from dataclasses import replace
import hashlib
import os
from pathlib import Path
import signal
from time import monotonic, time_ns
from uuid import uuid4

from action_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robotbase_waypoint import waypoint_follow as renya
from std_msgs.msg import Bool, String

from .person_stop_guard import StopConfirmationTracker
from .real_drive_evidence import parse_drive_status
from .thesis_protocol import (
    decode, encode, FRAME_AGE, fresh, GAP, isolated_args, norm, ODOM_AGE,
    RECOVERY_TIMEOUT, require_isolated, require_supervised, supervised_args,
    RESULT_TIMEOUT, SAMPLES, stamp_ns, STOP_AGE, token,
)


# Enable only after a separate review of the actual ROS graph and physical stop.
SUPERVISED_RELEASE_REVIEWED = False

RENYA_SHA256 = '259989ea5765f88379dbe3780549ebcfdc1be5d9329704601cf58fad6f0466a8'
RENYA_NEW_BLOB = '0b27cff321b73270ea45813c924ab8f0683ae9c7'
RENYA_NEW_MODULES = {
    'navigation_guard.py': 'f5c899f6415c02e9989a981a8cac1646a86fda36',
    'waypoint_io.py': 'a079036c79636bbeae475942c77391c3856c6cc6',
    'elevator_task.py': '655390c20632b891a94b369d51aa438838c30e6b',
    'waypoint_visualize.py': '8b23eb411e34255c5cb38734456ebc1077ead1f9',
    'hokuyo_voice.py': 'fbf98401bc14a7d9108dc6a397bd67588f3493a5',
    'map_switch_keepout.py': 'ff431460fafa613323878c0ffa5645042c7433e5',
}
RENYA_NUC_20261224_BLOB = 'ff121ccf026f2320be4fa2c39f70dc2e631fb81d'
RENYA_REVIEWED_PROFILES = {
    'd70f22d': {
        'waypoint_follow.py': RENYA_NEW_BLOB,
        **RENYA_NEW_MODULES,
    },
    'd70f22d-nuc-20261224': {
        'waypoint_follow.py': RENYA_NUC_20261224_BLOB,
        **RENYA_NEW_MODULES,
        'navigation_guard.py': 'f8c9e4ff51842a62cf1d1e976f0e5d0109371591',
        'waypoint_io.py': '0adb52f7d4bbc082bc7b54ab5d979d861f8ff6ca',
    },
}
REVIEWED_SUPERVISED_PARENTS = frozenset(RENYA_REVIEWED_PROFILES)


def _git_blob(data):
    return hashlib.sha1(f'blob {len(data)}\0'.encode() + data).hexdigest()


def verify_reviewed_parent_dir(parent_file, *, v4_opt_in=False):
    parent_path = Path(parent_file).resolve()
    data = parent_path.read_bytes()
    if hashlib.sha256(data).hexdigest() == RENYA_SHA256:
        return 'legacy'
    if not v4_opt_in:
        raise RuntimeError('unreviewed Renya Follower or missing isolated v4 opt-in')
    wf_blob = _git_blob(data)
    directory = parent_path.parent
    for profile_name, expected_blobs in RENYA_REVIEWED_PROFILES.items():
        if wf_blob != expected_blobs['waypoint_follow.py']:
            continue
        for filename, expected in expected_blobs.items():
            if filename == 'waypoint_follow.py':
                continue
            mod_path = directory / filename
            if not mod_path.is_file() or _git_blob(mod_path.read_bytes()) != expected:
                raise RuntimeError(f'unreviewed latest Renya module: {filename}')
        return profile_name
    raise RuntimeError('unreviewed Renya Follower or missing isolated v4 opt-in')


def reviewed_parent():
    return verify_reviewed_parent_dir(
        renya.__file__,
        v4_opt_in=(os.environ.get('CARE_PATROL_RENYA_V4') == '1'),
    )


class CarePatrolFollower(renya.WaypointFollower):
    """Keep all movement and stop reasons in the single Follower executor."""

    def __init__(self, namespace, *, shutdown_request=None, supervised=False,
                 ignore_terminal_map_change=False):
        # A real run is a separate, explicitly authorised mode, not a weakened
        # isolated test. The normal Renya motor/velocity path is untouched.
        if supervised:
            require_supervised(namespace)
            if not SUPERVISED_RELEASE_REVIEWED:
                raise RuntimeError('real deployment review not completed; no hardware node created')
        else:
            require_isolated(namespace)
        self.supervised = supervised
        self.area_index = None
        self.area_stage = None
        self.drive_sample = None
        self.external_stop = False
        self.pending_event = ''
        self.start_dispatched = False
        self.own_lock = False
        self.nav_active = {}
        self.nav_status_invalid = False
        if rclpy.get_default_context().get_domain_id() != int(os.environ['ROS_DOMAIN_ID']):
            raise RuntimeError('ROS context domain differs from isolated environment')
        self.parent_version = reviewed_parent()
        if supervised and self.parent_version not in REVIEWED_SUPERVISED_PARENTS:
            raise RuntimeError('supervised mode requires pinned actual Renya')
        self.tf_stable_since = None
        self.tf_readiness_reason = ""
        self.phase = 'waiting'
        super().__init__(shutdown_request=shutdown_request)
        actual_ns = '/' if supervised else namespace
        actual_stop = '/stop' if supervised else namespace + '/stop'
        actual_zero = '/cmd_vel_direct' if supervised else namespace + '/unused_zero'
        if (self.get_namespace() != actual_ns or self.get_name() != 'care_patrol_follower'
                or self.stop_publisher.topic_name != actual_stop
                or self.safety_cmd_vel_publisher.topic_name != actual_zero):
            raise RuntimeError('unexpected Follower endpoint mapping')
        self._prepare_single_floor_route(ignore_terminal_map_change)
        self._validate_route_tasks()
        self.protocol_namespace = namespace
        self.generation = uuid4().hex
        self.camera = None
        self.event = ''
        self.window = ''
        self.last_seq = 0
        self.last_capture = -1.0
        self.last_valid = None
        self.latest_present = None
        self.present = self.absent = self.recovery_samples = 0
        self.recovery_deadline = None
        self.stop_cutoff = self.stop_stamp = 0
        self.resume_serial = None
        self.resume_deadline = None
        self.wait_deadline = None
        self.manual_hold = False
        self.reason = ''
        self.stops_confirmed = self.resumes_confirmed = 0
        self.held_since = None
        self.completion_ack = None
        self.operator_ended = False
        self.event_timing = {}
        self._status = self.create_publisher(String, namespace + '/person/status', 10)
        self.create_subscription(String, namespace + '/person/input', self._on_camera, 10)
        self.create_subscription(Bool, actual_stop, self._on_stop, 10)
        self.create_subscription(Odometry, '/odom' if supervised else 'odom',
                                 self._on_odom, qos_profile_sensor_data)
        if supervised:
            self.create_subscription(DiagnosticArray, '/roboteq/drive_diagnostics',
                                     self._on_drive, qos_profile_sensor_data)
            self.create_subscription(Bool, '/elevator_safety_stop', self._on_external_stop,
                                     qos_profile_sensor_data)
            status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for action in ('navigate_to_pose', 'navigate_through_poses'):
                self.create_subscription(GoalStatusArray, f'/{action}/_action/status',
                                         lambda msg, name=action: self._on_nav_status(msg, name),
                                         status_qos)

        self.tracker = StopConfirmationTracker(
            require_odometry=True, stationary_samples=SAMPLES, linear_threshold=0.03,
            angular_threshold=0.05, stop_observation_timeout_sec=STOP_AGE,
            odometry_observation_timeout_sec=ODOM_AGE,
        )

    def _state(self, phase, reason=''):
        if phase != self.phase or reason != self.reason:
            self.get_logger().info(f'{self.phase} -> {phase}: {reason}')
        if self.phase == 'stopping' and phase == 'held':
            self.stops_confirmed += 1
            self.held_since = monotonic()
        elif self.phase == 'resuming' and phase == 'running':
            self.resumes_confirmed += 1
            self.held_since = None
        self.phase, self.reason = phase, reason
        self._report()

    def _report(self):
        held = self.phase == 'held' and not self._is_shutting_down()
        blocker = self._release_blocker() if held else None
        self._status.publish(encode(
            generation=self.generation, event=self.event, phase=self.phase,
            window=self.window, sequence=self.last_seq, absent=self.absent,
            index=self.index + 1, waypoint=self.waypoints[self.index].number,
            manual_hold=self.manual_hold, reason=self.reason,
            completion_blocker=blocker,
            interaction_safe=bool(held and self.supervised and blocker in (None, 'absence')
                                  and fresh(self.last_capture, FRAME_AGE)),
            shutdown=self.shutdown_state, cleanup_confirmed=self.cleanup_confirmed,
            sent=monotonic(), stops_confirmed=self.stops_confirmed,
            resumes_confirmed=self.resumes_confirmed, held_since=self.held_since,
            completion_ack=self.completion_ack, operator_ended=self.operator_ended,
            trial_mode='supervised' if self.supervised else 'mock',
            timing=self.event_timing, parent_version=self.parent_version,
            area_session=self.person_search_session_id if self.area_index is not None else None,
            area_ack=self.person_search_arrival_acknowledged,
            area_stage=self.area_stage,

        ))

    def _prepare_single_floor_route(self, ignore_terminal_map_change):
        """Keep the source YAML intact; only ignore an explicitly selected end marker."""
        switches = [i for i, wp in enumerate(self.waypoints) if wp.change_map]
        if not switches:
            return
        if switches != [len(self.waypoints) - 1] or not ignore_terminal_map_change:
            raise ValueError('single-floor patrol: map change not allowed; only an '
                             'explicitly ignored terminal marker is supported')
        end = self.waypoints[-1]
        self.waypoints = [*self.waypoints[:-1], replace(end, change_map='')]
        self.get_logger().info(f'Single-floor patrol: ignored terminal map marker '
                               f'at WP:{end.number} ({end.change_map}); original YAML unchanged')

    def _validate_route_tasks(self):
        # Do not rewrite, mark, truncate or renumber the operator's route.
        if any(w.change_map for w in self.waypoints):
            raise ValueError('single-floor patrol: map change not allowed')
        if any(w.person_area for w in self.waypoints) and not self.navigation_only:
            raise ValueError('legacy person_area tasks need their own Camera; '
                             'use explicit navigation_only only if intended')
        if any(w.elevator or getattr(w, 'hokuyo_disable_for', 0) for w in self.waypoints):
            raise ValueError('elevator/Hokuyo-disable tasks not commissioned for care patrol')

    def _start_map_switch(self):
        # Defence in depth: no native map service dispatch in this adapter.
        self._fault('map switching is outside single-floor patrol scope')

    def _native_busy(self):
        return bool(self.waiting_until is not None or self.transition_in_progress
                    or self.manual_paused or self.holding_stop
                    or self.person_area_stop_pending or self.person_search_waiting
                    or self.person_search_faulted or self.finished
                    or getattr(self, 'map_switch', None) is not None
                    or getattr(self, 'elevator_task', None) is not None
                    or getattr(self, 'tf_retry', None) is not None)

    def _owns_stop(self):
        publishers = self.get_publishers_info_by_topic(self.stop_publisher.topic_name)
        others = self.get_node_names_and_namespaces()
        namespace = self.get_namespace()
        root = '' if namespace == '/' else namespace
        servers = self.get_publishers_info_by_topic(f'{root}/{self.action_name}/_action/status')
        expected = 'bt_navigator' if self.supervised else 'care_patrol_mock_nav2'
        if not (len(servers) == 1 and servers[0].node_name == expected
                and servers[0].node_namespace == namespace
                and len(publishers) == 1 and publishers[0].node_name == self.get_name()
                and publishers[0].node_namespace == namespace
                and sum(name == self.get_name() and ns == namespace for name, ns in others) == 1
                and not any(name == 'koko_waypoint_follower' for name, _ in others)):
            return False
        if not self.supervised:
            return True
        # Diagnostic graph check only: DDS graph discovery is not a safety PLC
        # or authentication mechanism. Require a closed, supervised test graph.
        def sole(topic, name):
            endpoints = self.get_publishers_info_by_topic(topic)
            return (len(endpoints) == 1 and endpoints[0].node_name == name
                    and endpoints[0].node_namespace == '/')
        return (sole('/navigate_to_pose/_action/status', 'bt_navigator')
                and sole('/navigate_through_poses/_action/status', 'bt_navigator')
                and sole('/cmd_vel', 'twist_mux')
                and sole('/cmd_vel_direct', self.get_name())
                and not self.get_publishers_info_by_topic('/cmd_vel_teleop')
                and sole('/roboteq/drive_diagnostics', 'roboteq_ros2_driver')
                and sole('/odom', 'roboteq_ros2_driver'))

    def _on_nav_status(self, message, action):
        active = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                  GoalStatus.STATUS_CANCELING)
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED)
        if any(item.status not in active + terminal for item in message.status_list):
            self.nav_status_invalid = True
        self.nav_active[action] = {bytes(item.goal_info.goal_id.uuid)
                                   for item in message.status_list if item.status in active}
        if self.phase not in ('waiting', 'fault') and self._foreign_goal():
            self._fault('unowned navigation goal observed')

    def _nav_status_ready(self):
        # A fresh Follower must observe both action streams itself; an earlier
        # audit or a missing status message is not evidence of idle.
        return (not self.supervised or
                (set(self.nav_active) == {'navigate_to_pose', 'navigate_through_poses'}
                 and not self._foreign_goal()))

    def _foreign_goal(self):
        if not self.supervised:
            return False
        if self.nav_status_invalid:
            return True
        owned = {bytes(item.goal_id.uuid) for item in self.goal_records.values()}
        return any(ids - owned for ids in self.nav_active.values())

    def _on_external_stop(self, message):
        if message.data:
            self.external_stop = True  # never clear from a competing false
            if self.phase != 'waiting':
                self._fault('external stop observed; restart required')

    def _on_drive(self, message):
        stamp = stamp_ns(message.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        matches = [status for status in message.status if status.name == 'roboteq/drive']
        if not 0 <= age <= ODOM_AGE or stamp <= 0 or len(matches) != 1:
            self.drive_sample = None
            return
        if self.drive_sample and stamp <= self.drive_sample['stamp']:
            return
        status = matches[0]
        self.drive_sample = dict(parse_drive_status(status.level,
                                 ((v.key, v.value) for v in status.values)),
                                 stamp=stamp, receipt=monotonic() - age)

    def _drive_ready(self, *, stationary=False, stopped=False):
        if not self.supervised:
            return True
        sample = self.drive_sample
        if (self.external_stop or self._foreign_goal() or not sample or not sample['valid']
                or not fresh(sample['receipt'], STOP_AGE)
                or (stationary and not (sample['near_zero_wheel_sample']
                                        and sample['zero_driver_command_sample']))):
            return False
        if not stopped:
            return True
        # A fresh DiagnosticArray can still describe a previous stop/encoder sample.
        # Compare both measurements against the start of this interruption, rather
        # than requiring a new encoder sample for each repeated /stop=true.
        stop_age = sample['stop_request_age_sec']
        since_cutoff = (sample['stamp'] - self.stop_cutoff) / 1e9
        return (sample['last_stop_request'] == 'true' and stop_age is not None
                and since_cutoff > max(stop_age, sample['encoder_age_sec']))

    def _publish_stop(self, value):
        if value:
            sent = super()._publish_stop(True)
            if sent:
                self.own_lock = True
            return sent
        # Native person_area sends false while settling zero. For a dynamic
        # interruption the existing run was already enabled; never send a new
        # unlock during cancellation/settle, startup, fault or cleanup.
        if (self.area_index is not None or self.phase != 'running'
                or self._is_shutting_down()):
            return False
        if not self.own_lock:
            return False  # never release an unowned stop lock
        # Ordinary native tasks (wait/TF retry) use the original release
        # API, with the same graph and observation checks. No direct override
        # of the motor driver or mux configuration.
        if (not self._owns_stop() or not self._drive_ready(stationary=True)
                or not fresh(self.last_capture, FRAME_AGE) or self.latest_present is not False):
            return False
        sent = super()._publish_stop(False)
        if sent:
            self.own_lock = False
        return sent

    def _publish_person_area_arrival(self, arrived):
        if self.area_index is not None:
            # Reuse the native session state, not the legacy Camera A/B Bool
            # transport. The event/generation/session protocol carries ACK.
            self.get_logger().info(f'care person_area session {self.person_search_session_id}: '
                                   f'arrived={bool(arrived)}')
            return
        return super()._publish_person_area_arrival(arrived)

    def _check_person_search_timeout(self):
        # A manual-only hold is not a Camera task until a person event exists.
        if self.area_index is not None and not self.event:
            return False
        return super()._check_person_search_timeout()

    def _finish_person_search(self, safe_to_advance, *, timeout=False, fault_reason=''):
        if self.area_index is None:
            return super()._finish_person_search(safe_to_advance, timeout=timeout,
                                                 fault_reason=fault_reason)
        # The native success branch advances an already-reached waypoint.
        # Dynamic success is accepted exclusively via _complete, below.
        if safe_to_advance:
            self._fault('unscoped native completion during care event')
            return
        super()._finish_person_search(False, timeout=timeout, fault_reason=fault_reason)
        self._fault(self.person_search_fault_reason or fault_reason or 'person search failed')

    def _send_current_goal(self, *, extend_after=None):
        # Fail closed if an unsupported task is introduced before dispatch.
        try:
            self._validate_route_tasks()
        except ValueError as exc:
            self._fault(str(exc))
            return False
        if (self.phase == 'running' and self.area_index is None
                and not self._native_busy() and self.pending_event
                and self.present >= SAMPLES and fresh(self.last_capture, FRAME_AGE)):
            self.event, self.pending_event = self.pending_event, ''
            self._begin_stop()
            return False
        if self.phase not in ('waiting', 'running', 'resuming'):
            return False
        return super()._send_current_goal(extend_after=extend_after)

    def _set_paused(self, request, response):
        """Set or clear the operator's reason independently of the camera."""
        if self._is_shutting_down() or self.phase in ('waiting', 'fault'):
            response.message = 'Follower is not accepting manual changes'
            return response
        if request.data:
            if not self.manual_hold and self.window:
                self.window = uuid4().hex
            self.manual_hold = True
            if self.phase == 'resuming':
                self._fault('manual stop during resume')
            elif self.phase == 'running':
                if self._native_busy():
                    self.manual_hold = False
                    response.message = 'Native task is already active'
                    return response
                self._begin_stop()
            response.success = True
        elif self.manual_hold:
            if self.phase != 'held':
                response.message = 'Wait for confirmed standstill'
                return response
            if not self.event:
                # Manual-only stop: bind the actual clear observation to the
                # same evidence/ACK protocol. Never fabricate a person detection.
                if (not self.camera or self.latest_present is not False or self.absent < SAMPLES
                        or not fresh(self.last_capture, FRAME_AGE) or not self.tracker.confirmed
                        or not self._owns_stop() or not self._drive_ready(stationary=True, stopped=True)):
                    response.message = 'Manual hold retained: stop or absence not confirmed'
                    return response
                self.event = f'manual_{self.camera}_{self.last_seq}'
                self.event_timing['event_id'] = self.event
                self.person_search_started_at = self.get_clock().now()
                self.absent = 0
            self.manual_hold = False
            if self.window:
                self.window = uuid4().hex
            response.success = True
        response.message = 'Manual reason updated; no release was performed'
        self._report()
        return response

    def _begin_stop(self):
        """YOLO replaces the arrival edge, never the existing stop mechanism."""
        if self._is_shutting_down() or self.phase != 'running' or self._native_busy():
            return False
        self.event_timing = {
            'event_id': self.event, 'stop_requested': monotonic(),
            'stop_requested_unix_ns': time_ns(), 'nav2_terminal': None,
            'stationary_confirmed': None, 'resume_requested': None, 'goal_accepted': None,
        }
        # Preserve exactly the next unpassed waypoint (including the final WP).
        # As in _arrive_at_waypoint, invalidate all older action callbacks
        # before canceling. Unlike arrival, do not mark this waypoint reached.
        if not self._commit_state(area_index=self.index, area_stage='cancel',
                                  goal_serial=self.goal_serial + 1, holding_stop=True):
            return False
        self.stop_cutoff = time_ns()
        self.stop_stamp = 0
        self.tracker.mark_request_dispatched()
        self.tracker.mark_service_accepted()
        self.wait_deadline = monotonic() + self.person_area_cancel_timeout_sec
        self.window = ''
        self.absent = 0
        self._publish_safety_zero()
        for record in list(self.goal_records.values()):
            self._ensure_cancel_requested(record)
        self._state('stopping', 'waiting for Nav2 terminal result and measured standstill')
        return True

    def _continue_area_stop(self, now):
        if self.index != self.area_index:
            self._fault('unpassed waypoint changed during care interruption')
            return
        if self.area_stage == 'cancel':
            self._publish_safety_zero()
            for record in list(self.goal_records.values()):
                self._ensure_cancel_requested(record)
            if self._cancellation_safe():
                # Actual existing person_area code, not a copy of it:
                # start -> zero-settle -> /stop=true -> native session.
                self.goal_handle = self.goal_result_future = None
                self.area_stage = 'settle'
                if self.event_timing['nav2_terminal'] is None:
                    self.event_timing['nav2_terminal'] = now
                self.wait_deadline = now + self.person_area_zero_settle_sec + ODOM_AGE + STOP_AGE
                super()._start_person_search()
            elif now >= self.wait_deadline:
                self._fault('Nav2 cancellation or standstill unconfirmed')
                return
        if self.area_stage == 'settle':
            super()._continue_person_area_stop()
            if self.person_search_waiting:
                self.area_stage = 'search'
            elif now >= self.wait_deadline:
                self._fault('native person_area stop did not activate')
        if self.area_stage == 'search':
            self._publish_safety_zero()
            self._publish_stop(True)
            if self.tracker.confirmed and self._drive_ready(stationary=True, stopped=True):
                self.window = uuid4().hex
                self._state('held')
            elif now >= self.wait_deadline:
                self._fault('Nav2 cancellation or standstill unconfirmed')

    def _fault(self, reason):
        if self.phase == 'fault':
            return
        self.window = ''
        self.pending_event = ''
        if self.area_index is not None:
            self._invalidate_person_area_stop()
        if not self.manual_paused:
            # If a waypoint transition or a new goal blocks normal admission,
            # latch the upstream hold loop and invalidate its active callbacks.
            self._invalidate_cancel_transition()
            self._commit_state(
                manual_paused=True, manual_pause_started_at=monotonic(),
                goal_serial=self.goal_serial + 1, holding_stop=True,
            )
        self._publish_safety_zero()
        self._publish_stop(True)
        for record in self.goal_records.values():
            self._ensure_cancel_requested(record)
        self._state('fault', reason)

    def _on_stop(self, message, info):
        if (self._is_shutting_down()
                or self.phase not in ('stopping', 'held', 'vision_wait', 'resuming')):
            return
        stamp = info.get('source_timestamp')
        if type(stamp) is not int:
            return
        age = (time_ns() - stamp) / 1e9
        if stamp <= max(self.stop_cutoff, self.stop_stamp) or not 0 <= age <= STOP_AGE:
            return
        if not self._owns_stop():
            self._fault('stop publisher ownership changed')
            return
        self.stop_stamp = stamp
        now = monotonic()
        if self.phase != 'stopping' and (
            not message.data or self.tracker.safety_issue(now=now)
        ):
            self._fault('stop hold released or observation continuity lost')
            return
        self.tracker.observe_stop_hold(message.data, observed_at=now - age)

    def _on_odom(self, message):
        if (self._is_shutting_down()
                or self.phase not in ('stopping', 'held', 'vision_wait', 'resuming')):
            return
        stamp = stamp_ns(message.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= self.stop_cutoff or not 0 <= age <= ODOM_AGE:
            return
        now = monotonic()
        if self.phase != 'stopping' and self.tracker.safety_issue(now=now):
            self._fault('stop/odometry evidence expired before this sample')
            return
        twist = message.twist.twist
        accepted = self.tracker.observe_odometry(
            norm(twist.linear), norm(twist.angular), observed_at=now - age,
            source_timestamp_ns=stamp, stop_checked_at=now,
        )
        if accepted and self.phase == 'stopping':
            if not self.tracker.confirmed:
                self.event_timing['stationary_confirmed'] = None
            elif self.event_timing.get('stationary_confirmed') is None:
                self.event_timing['stationary_confirmed'] = now
        elif accepted and self.phase != 'stopping' and not self.tracker.confirmed:
            self.get_logger().error(
                f"standstill evidence: linear={norm(twist.linear):.6f} "
                f"angular={norm(twist.angular):.6f} odom_age={age:.6f} "
                f"count={self.tracker.stationary_count} "
                f"stop_at={self.tracker.last_stop_observed_at} "
                f"odom_at={self.tracker.last_odometry_observed_at} "
                f"receipt_at={now} issue={self.tracker.safety_issue()}"
            )
            self._fault('motion or loss of consecutive stationary odometry')

    def _observe_goal_result(self, future, record):
        super()._observe_goal_result(future, record)
        if (
            self.phase == 'stopping' and record.terminal_status in renya.TERMINAL_STATUSES
            and self.event_timing.get('nav2_terminal') is None
            and all(item.resolved for item in self.goal_records.values())
        ):
            self.event_timing['nav2_terminal'] = monotonic()

    def _break_sequence(self):
        self.present = self.absent = self.recovery_samples = 0
        self.pending_event = ''
        if self.phase == 'resuming':
            self._fault('vision continuity lost during resume')
        elif self.phase == 'held':
            self.window = uuid4().hex

    def _on_camera(self, message):
        data = decode(message)
        if (
            data.get('generation') != self.generation or self.phase == 'fault'
            or self._is_shutting_down()
        ):
            return
        camera = data.get('camera')
        if not token(camera):
            return
        if not fresh(data.get('sent'), FRAME_AGE):
            if self.camera == camera and data.get('kind') == 'observation':
                self._break_sequence()
            return
        if self.camera is not None and self.camera != camera:
            self._fault('camera generation changed')
            return
        kind = data.get('kind')
        if kind == 'fault':
            if self.camera == camera:
                self._fault('camera stopped: ' + str(data.get('reason', ''))[:160])
        elif kind == 'operator_exit':
            if self.camera == camera:
                self.operator_ended = True
                self._fault('operator ended the camera trial')
        elif kind == 'arrival_ack':
            if (self.phase in ('held', 'vision_wait') and self.event
                    and camera == self.camera and data.get('event') == self.event
                    and type(data.get('session')) is int
                    and data['session'] == self.person_search_session_id
                    and self.person_search_waiting and not self._check_person_search_timeout()):
                super()._person_search_ack_callback(Bool(data=True))
        elif kind == 'complete':
            self._complete(data)
        elif kind == 'observation':
            self._observe(data, camera)

    def _observe(self, data, camera):
        seq, capture, present = data.get('sequence'), data.get('capture'), data.get('present')
        if type(seq) is not int or seq <= self.last_seq or type(present) is not bool:
            return
        if data.get('event') != f'{camera}_{seq}':
            return
        now = monotonic()
        previous, self.last_seq = self.last_seq, seq
        if (
            previous and seq != previous + 1
            or self.last_valid is not None and now - self.last_valid > GAP
        ):
            self._break_sequence()
        if not fresh(capture, FRAME_AGE, now) or capture <= self.last_capture:
            self._break_sequence()
            return
        if self.phase == 'fault':
            return
        self._check_vision(now)
        if self.phase == 'fault':
            return
        self.camera = camera
        self.last_capture, self.last_valid, self.latest_present = capture, now, present
        self.present = self.present + 1 if present else 0
        threshold = getattr(self, 'corridor_threshold', None)
        immediate = False
        if threshold is not None and self.phase == 'running':
            from corridor.policy import response
            hold_mode = getattr(self, 'corridor_hold_mode', 'fault')
            decision = response(data.get('corridor'), present, threshold, now-capture,
                                hold_mode=hold_mode)
            if decision == 'fault' or (decision == 'stop' and self._native_busy()):
                self._fault('corridor tracking or ranging evidence lost')
                return
            if decision == 'continue':
                return
            immediate = True
        if self.phase == 'vision_wait':
            self.recovery_samples += 1
            if self.recovery_samples >= SAMPLES:
                self.recovery_deadline = None
                self.window = uuid4().hex
                self._state('held', 'vision restored; obtain new absence and completion')
            return
        if self.phase in ('waiting', 'held'):
            self.absent = self.absent + 1 if not present else 0
        if not present:
            self.pending_event = ''
            return
        if self.phase == 'resuming':
            self._fault('person observed while a resume goal was pending')
        elif self.phase == 'held' and self.event.startswith('manual_') and self.present >= SAMPLES:
            # A later detection must have its own evidence and fresh arrival ACK.
            self.event = data['event']
            self.event_timing['event_id'] = self.event
            self.person_search_arrival_acknowledged = False
            self.person_search_ack_received_at = None
            self.person_search_started_at = self.get_clock().now()
            self.window = uuid4().hex
            self._report()
        elif not self.event and (immediate or self.present >= SAMPLES) and self.phase in (
            'running', 'stopping', 'held',
        ):
            if self.phase == 'running' and self._native_busy():
                # Never treat a real task waypoint as passed or interfere
                # with its native handoff. Re-evaluate before next dispatch.
                self.pending_event = data['event']
                return
            self.event = data['event']
            if self.phase == 'running':
                self._begin_stop()
            else:
                if self.person_search_waiting and not self.person_search_arrival_acknowledged:
                    self.person_search_started_at = self.get_clock().now()
                self.event_timing['event_id'] = self.event
                self.window = uuid4().hex if self.phase == 'held' else ''
                self._report()

    def _check_vision(self, now):
        if self.phase == 'vision_wait':
            if now >= self.recovery_deadline:
                self._fault('vision recovery deadline expired')
            return
        if self.last_valid is None or now - self.last_valid < RESULT_TIMEOUT:
            return
        if self.phase == 'held' and self.event and self.tracker.confirmed:
            self._break_sequence()
            self.window = ''
            self.recovery_deadline = now + RECOVERY_TIMEOUT
            self._state('vision_wait', 'fresh inference progress lost; stop retained')
        elif self.phase == 'waiting':
            self._break_sequence()
        elif self.phase != 'fault':
            self._fault('fresh inference progress lost outside confirmed person hold')

    def _release_ready(self):
        return self._release_blocker() is None

    def _parent_tf_ready(self, now, *, stable=False):
        if self.parent_version == 'legacy':
            return True
        healthy, reason = self._sample_tf_health()
        if not healthy:
            self.tf_readiness_reason = reason
            self.tf_stable_since = None
            return False
        if self.tf_stable_since is None:
            self.tf_stable_since = now
        ready = not stable or now - self.tf_stable_since >= self.tf_recovery_stable_sec
        self.tf_readiness_reason = '' if ready else 'TF recovery stability not yet established'
        return ready

    def _release_blocker(self):
        if not self._parent_tf_ready(monotonic(), stable=True):
            return 'tf_unhealthy'
        if (not self.tracker.confirmed
                or not self._drive_ready(stationary=True, stopped=True)):
            return 'stop_unconfirmed'
        if self.phase == 'held' and (not self.person_search_waiting
                                    or not self.person_search_arrival_acknowledged):
            return 'arrival_ack_pending'
        if self.manual_hold:
            return 'manual_hold'
        if not self.own_lock or not self._owns_stop():
            return 'stop_owner'
        if self.latest_present is not False or self.absent < SAMPLES:
            return 'absence'
        if not fresh(self.last_capture, FRAME_AGE):
            return 'stale_inference'
        return None

    def _complete(self, data):
        if self.phase != 'held' or self._check_person_search_timeout():
            reason = 'not_held'
        elif (
            data.get('camera') != self.camera or not self.event or data.get('event') != self.event
        ):
            reason = 'event_changed'
        elif not self.window or data.get('window') != self.window:
            reason = 'window_changed'
        elif data.get('sequence') != self.last_seq:
            reason = 'sequence_changed'
        elif type(data.get('session')) is not int or data['session'] != self.person_search_session_id:
            reason = 'event_changed'
        else:
            reason = self._release_blocker()
        if reason is None:
            self._request_resume()
            reason = 'accepted' if self.phase == 'resuming' else 'dispatch_failed'
        attempt = data.get('attempt')
        if token(attempt):
            self.completion_ack = {'attempt': attempt, 'result': reason}
            self._report()

    def _request_resume(self):
        if (self.index != self.area_index or not self.person_search_waiting
                or not self.person_search_arrival_acknowledged or not self._cancellation_safe()):
            self._fault('care person_area completion has no matching canceled goal/session')
            return
        self.window = ''
        self.event_timing['resume_requested'] = monotonic()
        self.resume_deadline = monotonic() + FRAME_AGE
        # Reuse native person_area session invalidation. Do NOT call native
        # success _finish_person_search: it advances an already-passed WP and
        # at the last WP ends/loops. The saved index is still unpassed here.
        self._invalidate_person_search_session()
        self.area_stage = 'resume'
        self.resume_serial = self.goal_serial + 1
        self._state('resuming', 'awaiting matching Nav2 goal acceptance while locked')
        try:
            if not self._commit_state(
                manual_paused=False, manual_pause_started_at=None, goal_handle=None,
                goal_result_future=None, single_goal_recovery=False, holding_stop=True,
            ) or not self._send_current_goal():
                self._fault('resume goal dispatch failed')
        except Exception as exc:
            self._fault(f'resume goal dispatch failed: {exc}')

    def _handle_failure(self, message, serial, *, unconfirmed=False):
        if not self._is_shutting_down() and self.phase in ('running', 'resuming') and serial == self.goal_serial:
            self._fault(message)
        else:
            super()._handle_failure(message, serial, unconfirmed=unconfirmed)

    def _goal_response(self, future, serial):
        super()._goal_response(future, serial)
        record = self.goal_records.get(serial)
        if record is None:
            return
        if self.phase in ('stopping', 'fault') or self._is_shutting_down():
            self._ensure_cancel_requested(record)  # also a late accepted Goal
            return
        if self.phase != 'resuming' or serial != self.resume_serial:
            return
        if record.accepted:
            self.event_timing['goal_accepted'] = monotonic()
        if (not record.accepted or record.result_future is None or record.resolved
                or record.error or self.index != self.area_index
                or any(not item.resolved for key, item in self.goal_records.items() if key != serial)
                or monotonic() >= self.resume_deadline or not self._release_ready()):
            self._fault('resume goal acceptance or release evidence unconfirmed')
            return
        # The one NEW goal is accepted while the existing lock is still held.
        # Parent _publish_stop(False) rejects any unresolved record, including
        # this intended new goal. Reuse its same publisher/commit, with a
        # stricter matching-new-goal check above; never a generic unlock.
        if self.supervised and not self._drive_ready(stationary=True, stopped=True):
            self._fault('drive evidence unavailable at release')
            return
        if not self._commit_mission(self.stop_publisher.publish, Bool(data=False)):
            self._fault('matched resume release was not dispatched')
            return
        self.holding_stop = False
        self.own_lock = False
        self.area_index = self.area_stage = None
        self.event = self.pending_event = ''
        self.present = self.absent = 0
        self._state('running', 'Nav2 accepted the saved waypoint and stop lock released')

    def _goal_result(self, future, serial):
        if self.phase == 'resuming' and serial == self.resume_serial:
            record = self.goal_records.get(serial)
            if record is not None:
                self._observe_goal_result(future, record)
            self._fault('resume goal terminated before release')
            return
        super()._goal_result(future, serial)

    def _cancellation_safe(self):
        return all(
            r.resolved and (not r.cancel_attempted or r.cancel_confirmed)
            for r in self.goal_records.values()
        )

    def _timer_callback(self):
        if self._is_shutting_down():
            return
        now = monotonic()
        tf_ready = self._parent_tf_ready(now, stable=True)
        if self.phase not in ('waiting', 'fault') and not tf_ready:
            self._fault('new parent TF/scan guard not healthy: ' + self.tf_readiness_reason[:300])
        if self.phase not in ('waiting', 'fault') and not self._drive_ready():
            self._fault('drive diagnostics or external stop unavailable')
        if self.phase == 'waiting':
            self._check_vision(now)
            if (self.absent >= SAMPLES and fresh(self.last_capture, FRAME_AGE, now)
                    and tf_ready and self._owns_stop() and self.action_client.server_is_ready()
                    and self._nav_status_ready()
                    and self._drive_ready(stationary=True)
                    and (not self.supervised or self.drive_sample['last_stop_request'] != 'true')):
                if self._send_current_goal():
                    self.start_dispatched = True
                    self._state('running', 'fresh camera and existing Nav2 ready')
        elif self.phase == 'stopping':
            if not self._owns_stop():
                self._fault('stop publisher ownership changed')
            else:
                self._continue_area_stop(now)
            self._check_vision(now)
        elif self.phase in ('held', 'vision_wait', 'resuming'):
            if not self.tracker.confirmed or not self._owns_stop():
                self._fault(self.tracker.safety_issue() or 'stop evidence or ownership lost')
            elif self.phase == 'resuming' and now >= self.resume_deadline:
                self._fault('resume goal response timed out')
            self._check_vision(now)
        elif self.phase == 'running':
            if not self._owns_stop():
                self._fault('stop publisher ownership changed during patrol')
            self._check_vision(now)

        if self.phase in ('held', 'vision_wait'):
            # Parent already renews zero/stop and enforces its search timeout.
            super()._timer_callback()
        elif self.phase == 'resuming':
            self._publish_safety_zero()
            self._publish_stop(True)
        elif self.phase == 'fault':
            self._publish_safety_zero()
            self._publish_stop(True)
            for record in list(self.goal_records.values()):
                self._ensure_cancel_requested(record)
        elif self.phase == 'running':
            super()._timer_callback()
            if self.phase == 'running' and getattr(self, 'map_switch', None) is not None:
                self._fault('unexpected map switching state')
        self._report()

    def release_stop(self, *, executor):
        """Drain the private mock trial with the lock held throughout shutdown."""
        if self.shutdown_state != 'RUNNING':
            return self.cleanup_confirmed is True
        self.request_shutdown('cleanup')
        self.shutdown_state = 'STOPPING'
        self.finished = True
        self.holding_stop = True
        self.goal_serial += 1
        self._invalidate_cancel_transition()
        self._invalidate_person_search_session()
        deadline = self.shutdown_request.started_at + renya.SHUTDOWN_TIMEOUT_SEC
        confirmed = False
        try:
            self.timer.cancel()
            self._cleanup_publish(self._publish_safety_zero)
            holding = self._cleanup_publish(self._publish_stop, True)
            settle_until = monotonic() + renya.SHUTDOWN_ZERO_SETTLE_SEC
            while rclpy.ok() and monotonic() < deadline:
                now = monotonic()
                if holding and now >= settle_until and all(
                    record.resolved for record in self.goal_records.values()
                ):
                    confirmed = True
                    break
                for record in self.goal_records.values():
                    self._ensure_cancel_requested(record)
                self._cleanup_publish(self._publish_safety_zero)
                self._cleanup_publish(self._publish_stop, True)
                self._cleanup_publish(self._report)
                executor.spin_once(timeout_sec=max(
                    0.0, min(renya.SHUTDOWN_SPIN_SEC, deadline - monotonic()),
                ))
        except (Exception, KeyboardInterrupt) as error:
            self.get_logger().warning(f'trial cleanup interrupted: {error}')
        finally:
            self._cleanup_publish(self._publish_safety_zero)
            self._cleanup_publish(self._publish_stop, True)
            self.shutdown_state = 'CLOSED'
            self.cleanup_confirmed = confirmed and not self.cleanup_io_failed
            self._cleanup_publish(self._report)
            self.cleanup_confirmed &= not self.cleanup_io_failed
        trigger = self.shutdown_request.reason
        if self.operator_ended:
            trigger = 'operator_exit'
        elif self.phase == 'fault':
            trigger = 'fault: ' + self.reason
        message = f'trial shutdown: trigger={trigger}'
        if self.cleanup_confirmed:
            self.get_logger().info(message + '; all owned goals drained; stop lock retained')
        else:
            unresolved = [str(r.goal_id) for r in self.goal_records.values() if not r.resolved]
            self.get_logger().error(
                f'{message}; shutdown unconfirmed; unresolved goals={unresolved}; no unlock',
            )
        return self.cleanup_confirmed


def main():
    """Run the area adapter in an isolated or explicitly supervised trial."""
    parser = argparse.ArgumentParser(description=main.__doc__)
    parser.add_argument('--namespace', required=True)
    parser.add_argument('--waypoints', required=True)
    parser.add_argument('--mode', choices=('to_pose', 'through_poses'), default='to_pose')
    parser.add_argument('--loop', action='store_true')
    parser.add_argument('--start-index', type=int)
    parser.add_argument('--switch-distance', type=float)
    parser.add_argument('--base-frame')
    parser.add_argument('--navigation-only', action='store_true',
                        help='explicitly ignore legacy target A/B markers (parent behavior)')
    parser.add_argument('--ignore-terminal-map-change', action='store_true',
                        help='single-floor trial only: ignore last WP map marker in memory')
    parser.add_argument('--supervised', action='store_true')
    parser.add_argument('--approve-existing-drive', action='store_true')
    parser.add_argument('--corridor-config')
    parser.add_argument('--selection-json')
    args = parser.parse_args()
    threshold = None
    if args.corridor_config:
        if not args.supervised:
            parser.error('corridor requires supervised release')
        from corridor.bridge import config_with_selection, limit
        corridor_cfg = config_with_selection(args.corridor_config, args.selection_json)
        threshold = limit(corridor_cfg)
        corridor_hold_mode = corridor_cfg.get('hold_mode', 'fault')
    options = dict(start_index=args.start_index, switch_distance=args.switch_distance,
                   base_frame=args.base_frame)
    if args.supervised:
        require_supervised(args.namespace)
        if not SUPERVISED_RELEASE_REVIEWED:
            parser.error('real deployment review not completed; no ROS initialization')
        # Not a software safety certificate. This is a local operator
        # acknowledgement for an already authorised closed trial, not a test
        # of the physical stop circuit or a substitute for supervision.
        import sys
        if not args.approve_existing_drive or not sys.stdin.isatty():
            parser.error('supervised mode requires local trial approval and a terminal')
        if input('Independent stop, approved speed/route, no other motion clients '
                 'confirmed by supervisor? Type APPROVED: ') != 'APPROVED':
            parser.error('trial not approved')
        ros_args = supervised_args(args.namespace, args.waypoints, args.mode, args.loop,
                                   args.navigation_only, **options)
    else:
        require_isolated(args.namespace)
        if args.approve_existing_drive:
            parser.error('approval is not an isolated trial argument')
        ros_args = isolated_args(args.namespace, args.waypoints, args.mode, args.loop,
                                 args.navigation_only, **options)
    request = renya.ShutdownRequest()
    handlers = {}
    node = None
    executor = None

    def signal_received(signum, _frame):
        request.request(signal.Signals(signum).name, signum)

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, signal_received)
        rclpy.init(
            args=ros_args,
            signal_handler_options=SignalHandlerOptions.NO,
        )
        node = CarePatrolFollower(
            args.namespace, shutdown_request=request, supervised=args.supervised,
            ignore_terminal_map_change=args.ignore_terminal_map_change,
        )
        node.corridor_threshold = threshold
        node.corridor_hold_mode = corridor_hold_mode if threshold is not None else 'fault'
        if threshold is not None:
            min_hold_timeout = max(
                float(corridor_cfg.get('corridor_hold_timeout_s', 150.0)),
                float(corridor_cfg.get('resume_wait_s', 60.0)) + 60.0,
            )
            if hasattr(node, 'person_search_timeout_sec'):
                node.person_search_timeout_sec = max(float(node.person_search_timeout_sec), min_hold_timeout)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok() and not node._is_shutting_down():
            executor.spin_once(timeout_sec=renya.SHUTDOWN_SPIN_SEC)
        faulted = not node.operator_ended and (
            node.phase == 'fault'
            or (request.requested and request.reason not in ('SIGINT', 'SIGTERM', 'route completed'))
        )
    finally:
        try:
            if node is not None:
                try:
                    drained = executor is not None and node.release_stop(executor=executor)
                finally:
                    if executor is not None:
                        executor.shutdown()
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
            for signum, previous in handlers.items():
                signal.signal(signum, previous)
    return 2 if faulted or not drained else 0
