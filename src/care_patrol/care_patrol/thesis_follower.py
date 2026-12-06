"""Use the pinned Renya Follower with a scoped person-response transaction."""

import argparse
import hashlib
from pathlib import Path
import signal
from time import monotonic, time_ns
from uuid import uuid4

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robotbase_waypoint import waypoint_follow as renya
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .person_stop_guard import StopConfirmationTracker
from .thesis_protocol import (
    decode, encode, FRAME_AGE, fresh, GAP, isolated_args, norm, ODOM_AGE,
    RECOVERY_TIMEOUT, require_isolated, RESULT_TIMEOUT, SAMPLES, stamp_ns, STOP_AGE, token,
)


RENYA_SHA256 = '259989ea5765f88379dbe3780549ebcfdc1be5d9329704601cf58fad6f0466a8'


class CarePatrolFollower(renya.WaypointFollower):
    """Keep all movement and stop reasons in the single Follower executor."""

    def __init__(self, namespace, *, shutdown_request=None):
        require_isolated(namespace)
        if hashlib.sha256(Path(renya.__file__).read_bytes()).hexdigest() != RENYA_SHA256:
            raise RuntimeError('Renya waypoint_follow.py does not match the reviewed SHA-256')
        self.phase = 'waiting'
        super().__init__(shutdown_request=shutdown_request)
        if (
            self.get_namespace() != namespace
            or self.get_name() != 'care_patrol_follower'
            or self.stop_publisher.topic_name != namespace + '/stop'
            or self.safety_cmd_vel_publisher.topic_name != namespace + '/unused_zero'
        ):
            raise RuntimeError('Follower must have the isolated topic and node mappings')
        if any(w.person_area or w.elevator or w.change_map for w in self.waypoints):
            raise ValueError(
                'isolated patrol routes must omit person_area, elevator or map changes',
            )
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
        self._status = self.create_publisher(String, 'person/status', 10)
        self.create_subscription(String, 'person/input', self._on_camera, 10)
        self.create_subscription(Bool, 'stop', self._on_stop, 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, qos_profile_sensor_data)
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
        self._status.publish(encode(
            generation=self.generation, event=self.event, phase=self.phase,
            window=self.window, sequence=self.last_seq, absent=self.absent,
            index=self.index + 1, waypoint=self.waypoints[self.index].number,
            manual_hold=self.manual_hold, reason=self.reason,
            completion_blocker=self._release_blocker() if self.phase == 'held' else None,
            sent=monotonic(), stops_confirmed=self.stops_confirmed,
            resumes_confirmed=self.resumes_confirmed, held_since=self.held_since,
            completion_ack=self.completion_ack, operator_ended=self.operator_ended,
        ))

    def _owns_stop(self):
        # Graph checks are diagnostic in production. This release authorization
        # is usable only on a private localhost topic with an isolated mock.
        publishers = self.get_publishers_info_by_topic(self.stop_publisher.topic_name)
        others = self.get_node_names_and_namespaces()
        namespace = self.get_namespace()
        servers = self.get_publishers_info_by_topic(
            f'{namespace}/{self.action_name}/_action/status',
        )
        return (
            len(servers) == 1 and servers[0].node_name == 'care_patrol_mock_nav2'
            and servers[0].node_namespace == namespace
            and len(publishers) == 1
            and publishers[0].node_name == self.get_name()
            and publishers[0].node_namespace == self.get_namespace()
            and not any(name == 'koko_waypoint_follower' for name, _ in others)
        )

    def _publish_stop(self, value):
        if value:
            return super()._publish_stop(True)
        # Suppress the upstream constructor and cleanup's unconditional false.
        return False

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
            elif not self.manual_paused:
                self._begin_stop()
            response.success = True
        elif self.manual_hold:
            self.manual_hold = False
            if self.window:
                self.window = uuid4().hex
            response.success = True
        response.message = 'Manual reason updated; no release was performed'
        self._report()
        return response

    def _begin_stop(self):
        # _set_paused(True) retains the current index, invalidates the old
        # Goal generation, publishes zero and cancels owned remote Goals.
        response = super()._set_paused(SetBool.Request(data=True), SetBool.Response())
        if not response.success:
            self._fault('pause rejected: ' + response.message)
            return
        self.stop_cutoff = time_ns()
        self.stop_stamp = 0
        self.tracker.mark_request_dispatched()
        self.tracker.mark_service_accepted()
        self.wait_deadline = monotonic() + self.person_area_cancel_timeout_sec
        self.window = ''
        self.absent = 0
        self._state('stopping', 'waiting for Nav2 terminal result and measured standstill')

    def _fault(self, reason):
        if self.phase == 'fault':
            return
        self.window = ''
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
        if self.phase not in ('stopping', 'held', 'vision_wait', 'resuming'):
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
        if self.phase not in ('stopping', 'held', 'vision_wait', 'resuming'):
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
            source_timestamp_ns=stamp,
        )
        if accepted and self.phase != 'stopping' and not self.tracker.confirmed:
            self._fault('motion or loss of consecutive stationary odometry')

    def _break_sequence(self):
        self.present = self.absent = self.recovery_samples = 0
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
            return
        if self.phase == 'resuming':
            self._fault('person observed while a resume goal was pending')
        elif not self.event and self.present >= SAMPLES and self.phase in (
            'running', 'stopping', 'held',
        ):
            self.event = data['event']
            if self.phase == 'running':
                self._begin_stop()
            else:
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

    def _release_blocker(self):
        if not self.tracker.confirmed:
            return 'stop_unconfirmed'
        if self.manual_hold:
            return 'manual_hold'
        if not self._owns_stop():
            return 'stop_owner'
        if self.latest_present is not False or self.absent < SAMPLES:
            return 'absence'
        if not fresh(self.last_capture, FRAME_AGE):
            return 'stale_inference'
        return None

    def _complete(self, data):
        if self.phase != 'held':
            reason = 'not_held'
        elif (
            data.get('camera') != self.camera or not self.event or data.get('event') != self.event
        ):
            reason = 'event_changed'
        elif not self.window or data.get('window') != self.window:
            reason = 'window_changed'
        elif data.get('sequence') != self.last_seq:
            reason = 'sequence_changed'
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
        self.window = ''
        self.resume_deadline = monotonic() + FRAME_AGE
        # Reuse the same index and dispatch as manual resume, but retain the
        # stop lock until this particular Goal is accepted by mock Nav2.
        try:
            if not self._commit_state(
                manual_paused=False, manual_pause_started_at=None, goal_handle=None,
                goal_result_future=None, single_goal_recovery=False,
            ) or not self._send_current_goal():
                self._fault('resume goal dispatch failed')
                return
        except Exception as exc:
            self._fault(f'resume goal dispatch failed: {exc}')
            return
        self.resume_serial = self.goal_serial
        self._state('resuming', 'awaiting matching Nav2 goal acceptance while locked')

    def _handle_failure(self, message, serial, *, unconfirmed=False):
        if self.phase == 'resuming' and serial == self.resume_serial:
            self._fault(message)
        else:
            super()._handle_failure(message, serial, unconfirmed=unconfirmed)

    def _goal_response(self, future, serial):
        super()._goal_response(future, serial)
        if self.phase != 'resuming' or serial != self.resume_serial:
            return
        record = self.goal_records[serial]
        if (
            not record.accepted or record.result_future is None or self._is_shutting_down()
            or monotonic() >= self.resume_deadline or not self._release_ready()
        ):
            self._fault('resume goal acceptance or release evidence unconfirmed')
            return
        # The base check would reject false while the NEW Goal is active.
        # This private lock remains asserted until the matched Goal accepts.
        released = self._commit_mission(self.stop_publisher.publish, Bool(data=False))
        if not released:
            self._fault('isolated release was not dispatched')
            return
        self.holding_stop = False
        self.event = ''
        self.present = self.absent = 0
        self._state('running', 'Nav2 accepted the saved waypoint and private lock released')

    def _cancellation_safe(self):
        return all(
            r.resolved and (not r.cancel_attempted or r.cancel_confirmed)
            for r in self.goal_records.values()
        )

    def _timer_callback(self):
        if self._is_shutting_down():
            return
        now = monotonic()
        if self.phase == 'waiting':
            self._check_vision(now)
            if (
                self.absent >= SAMPLES and fresh(self.last_capture, FRAME_AGE, now)
                and self._owns_stop() and self.action_client.server_is_ready()
            ):
                if self._send_current_goal():
                    self._state('running', 'fresh camera and mock Nav2 ready')
        elif self.phase == 'stopping':
            if not self._owns_stop():
                self._fault('stop publisher ownership changed')
            elif self.tracker.confirmed and self._cancellation_safe():
                self.window = uuid4().hex
                self._state('held')
            elif now >= self.wait_deadline:
                self._fault('Nav2 cancellation or standstill unconfirmed')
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

        if self.phase == 'resuming':
            # Renya's ordinary timer would advance the route during this window.
            self._publish_safety_zero()
            self._publish_stop(True)
        elif self.phase == 'fault':
            self._publish_safety_zero()
            self._publish_stop(True)
            for record in self.goal_records.values():
                self._ensure_cancel_requested(record)
        elif self.phase != 'waiting':
            super()._timer_callback()
        self._report()

    def release_stop(self):
        """Run the upstream shutdown drain without releasing the private lock."""
        super().release_stop()
        drained = (
            all(r.resolved for r in self.goal_records.values()) and not self.cleanup_io_failed
        )
        trigger = self.shutdown_request.reason
        if self.operator_ended:
            trigger = 'operator_exit'
        elif self.phase == 'fault':
            trigger = 'fault: ' + self.reason
        message = f'trial shutdown: trigger={trigger}'
        if drained:
            self.get_logger().info(
                message + '; all owned goals drained; private stop lock retained',
            )
        else:
            self.get_logger().error(message + '; goal drain or cleanup I/O unconfirmed; no unlock')
        return drained


def main():
    """Run only a localhost trial; hardware release is unavailable here."""
    parser = argparse.ArgumentParser(description=main.__doc__)
    parser.add_argument('--namespace', required=True)
    parser.add_argument('--waypoints', required=True)
    parser.add_argument('--mode', choices=('to_pose', 'through_poses'), default='to_pose')
    parser.add_argument('--loop', action='store_true')
    args = parser.parse_args()
    require_isolated(args.namespace)
    request = renya.ShutdownRequest()
    handlers = {}
    node = None

    def signal_received(signum, _frame):
        request.request(signal.Signals(signum).name, signum)

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, signal_received)
        rclpy.init(
            args=isolated_args(args.namespace, args.waypoints, args.mode, args.loop),
            signal_handler_options=SignalHandlerOptions.NO,
        )
        node = CarePatrolFollower(args.namespace, shutdown_request=request)
        while rclpy.ok() and not node._is_shutting_down():
            rclpy.spin_once(node, timeout_sec=renya.SHUTDOWN_SPIN_SEC)
        faulted = node.phase == 'fault' and not node.operator_ended
    finally:
        try:
            if node is not None:
                try:
                    drained = node.release_stop()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
            for signum, previous in handlers.items():
                signal.signal(signum, previous)
    return 2 if faulted or not drained else 0
