"""Isolated mock Nav2 actions and Odometry for the real Renya-based Follower."""

import argparse
import os
import signal
from threading import Event, RLock, Thread
from time import monotonic, sleep
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from care_patrol.thesis_protocol import STOP_AGE, decode, fresh, require_isolated, stamp_ns, token
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import Bool, String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


class MockNav2(Node):
    """Record real action traffic and derive synthetic Odometry from a private lock."""

    def __init__(self, namespace, mode, *, dynamic_map_tf=False):
        require_isolated(namespace)
        super().__init__(
            'care_patrol_mock_nav2', namespace=namespace, use_global_arguments=False,
            cli_args=['--ros-args', '-r', f'/tf_static:={namespace}/tf_static',
                      '-r', f'/tf:={namespace}/tf'],
        )
        self.mode = mode
        self.action_type = NavigateToPose if mode == 'to_pose' else NavigateThroughPoses
        self.goals = []
        self.locks = []
        self.remaining = None
        self.arrive = False
        self.odom_enabled = True
        self.motion = False
        self.locked = False
        self.accept_cancel = True
        self.accept_goal = True
        self.goal_delay = 0.0
        self.cancel_delay = 0.0
        self.cancels = 0
        self.canceled_results = 0
        self.heartbeat_at = None
        self.follower_generation = None
        self.first_goal_admitted = False
        self.follower_shutdown = False
        self.follower_drained = False
        self.watchdog_latched = Event()
        self.closing = Event()
        self._evidence_stop = Event()
        self._evidence_thread = None
        self._lock_state = RLock()
        self.evidence_count = 0
        self.evidence_max_gap = 0.0
        self.evidence_gap_count = 0
        self.evidence_error = None
        group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, self.action_type, f'navigate_{mode}',
            execute_callback=self._execute, goal_callback=self._goal,
            cancel_callback=self._cancel, callback_group=group,
        )
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Bool, 'stop', self._stop, 10)
        self.create_subscription(String, 'person/status', self._heartbeat, 10)
        self.new_parent = os.environ.get('CARE_PATROL_RENYA_V4') == '1'
        self.dynamic_map_tf = dynamic_map_tf
        # Lead in the deployment-pinned params/real/nav2.yaml (AMCL).
        self.map_stamp_offset = 1.0
        self.map_tf_enabled = True
        self.tf_enabled = True
        self.scan_enabled = True
        self.position = (0.0, 0.0)
        self.prefix = os.environ.get('ROBOTBASE_TF_PREFIX', 'robot')
        if self.new_parent:
            self.dynamic_tf = TransformBroadcaster(self)
            self.scan = self.create_publisher(LaserScan, 'scan3', qos_profile_sensor_data)
            if not dynamic_map_tf:
                # The ordinary fixture models a fixed map-to-odom alignment.
                # Keep odom-to-base and scans dynamic for freshness checks.
                self.tf = StaticTransformBroadcaster(self)
                self.tf.sendTransform(self._map_transform(self.get_clock().now()))
            self._start_evidence()
            return
        self.tf = StaticTransformBroadcaster(self)
        pose = TransformStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        base_prefix = os.environ.get('ROBOTBASE_TF_PREFIX', 'robot')
        pose.child_frame_id = f'{base_prefix}/base_footprint'
        pose.transform.rotation.w = 1.0
        self.tf.sendTransform(pose)
        self._start_evidence()

    def _start_evidence(self):
        # The original timers shared the action executor with blocking goal
        # acceptance/cancel callbacks. Publish synthetic evidence independently.
        # ROS time and all freshness limits stay unchanged. Never backfill.
        self._evidence_thread = Thread(target=self._evidence_loop,
                                       name='mock-evidence', daemon=True)
        self._evidence_thread.start()

    def _evidence_loop(self):
        last = None
        try:
            while not self._evidence_stop.is_set():
                started = monotonic()
                if last is not None:
                    gap = started - last
                    self.evidence_max_gap = max(self.evidence_max_gap, gap)
                    self.evidence_gap_count += int(gap > 0.2)
                last = started
                if self.new_parent:
                    self._navigation_evidence()
                self._odom()
                self.evidence_count += 1
                self._evidence_stop.wait(max(0.0, 0.05 - (monotonic() - started)))
        except Exception as error:
            self.evidence_error = repr(error)
            self._watchdog_hold()
            self.get_logger().error('mock evidence publisher failed: ' + self.evidence_error)

    def stop_evidence(self):
        self._evidence_stop.set()
        if self._evidence_thread is not None:
            self._evidence_thread.join(3.0)
            if self._evidence_thread.is_alive():
                raise RuntimeError('mock evidence thread did not terminate')
        print('MOCK_EVIDENCE:', self.evidence_count,
              'max_gap_sec=', round(self.evidence_max_gap, 6),
              'gaps_over_200ms=', self.evidence_gap_count,
              'error=', self.evidence_error, flush=True)
        if self.evidence_error is not None:
            raise RuntimeError(self.evidence_error)

    def _map_transform(self, stamp):
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = self.prefix + '/odom'
        transform.header.stamp = stamp.to_msg()
        transform.transform.rotation.w = 1.0
        return transform

    def _navigation_evidence(self):
        now = self.get_clock().now()
        transforms = []
        if self.dynamic_map_tf and self.map_tf_enabled:
            transforms.append(self._map_transform(now + Duration(seconds=self.map_stamp_offset)))
        if self.tf_enabled:
            base = TransformStamped()
            base.header.frame_id = self.prefix + '/odom'
            base.child_frame_id = self.prefix + '/base_footprint'
            base.header.stamp = now.to_msg()
            base.transform.translation.x, base.transform.translation.y = self.position
            base.transform.rotation.w = 1.0
            transforms.append(base)
        if transforms:
            self.dynamic_tf.sendTransform(transforms)
        if self.scan_enabled:
            scan = LaserScan()
            scan.header.frame_id = self.prefix + '/base_footprint'
            scan.header.stamp = (now - Duration(seconds=0.1)).to_msg()
            scan.angle_min, scan.angle_max, scan.angle_increment = -0.1, 0.1, 0.1
            scan.range_min, scan.range_max = 0.05, 10.0
            scan.ranges = [5.0, 5.0, 5.0]
            self.scan.publish(scan)

    def _goal(self, message):
        poses = [message.pose] if self.mode == 'to_pose' else message.poses
        self.goals.append(tuple(item.pose.position.x for item in poses))
        self.get_logger().info(f'mock Nav2 goal {self.goals[-1]}')
        if self.goal_delay:
            sleep(self.goal_delay)
        with self._lock_state:
            if (
                self.accept_goal and not self.closing.is_set() and not self.follower_shutdown
                and not self.watchdog_latched.is_set() and fresh(self.heartbeat_at, STOP_AGE)
            ):
                self.first_goal_admitted = True
                return GoalResponse.ACCEPT
            return GoalResponse.REJECT

    def _cancel(self, _):
        self.cancels += 1
        self.get_logger().info('mock Nav2 received a cancel request')
        return CancelResponse.ACCEPT if self.accept_cancel else CancelResponse.REJECT

    def _execute(self, handle):
        while not self.closing.is_set():
            if self.watchdog_latched.is_set():
                handle.abort()
                break
            if handle.is_cancel_requested:
                self.closing.wait(self.cancel_delay)
                handle.canceled()
                self.canceled_results += 1
                break
            if self.arrive:
                self.arrive = False
                if self.new_parent:
                    endpoint = (handle.request.pose if self.mode == 'to_pose'
                                else handle.request.poses[-1])
                    self.position = (endpoint.pose.position.x, endpoint.pose.position.y)
                    self.closing.wait(0.15)
                    if handle.is_cancel_requested:
                        handle.canceled()
                        self.canceled_results += 1
                        break
                handle.succeed()
                break
            if self.remaining is not None and self.mode == 'through_poses':
                feedback = self.action_type.Feedback()
                feedback.number_of_poses_remaining = self.remaining
                handle.publish_feedback(feedback)
            self.closing.wait(0.02)
        else:
            if handle.is_active:
                handle.abort()
        return self.action_type.Result()

    def _heartbeat(self, message):
        with self._lock_state:
            status = decode(message)
            generation, sent = status.get('generation'), status.get('sent')
            if not token(generation) or not fresh(sent, STOP_AGE):
                return
            if self.first_goal_admitted and (
                self.follower_generation != generation
                or sent - self.heartbeat_at > STOP_AGE
            ):
                self._watchdog_hold()
                return
            if self.heartbeat_at is None or sent > self.heartbeat_at:
                self.follower_generation = generation
                self.heartbeat_at = sent
                # During a drain, inhibit further Goals while existing cancel
                # and result callbacks remain available.
                self.follower_shutdown |= status.get('shutdown') in ('STOPPING', 'CLOSED')
                if status.get('shutdown') == 'CLOSED' and status.get('cleanup_confirmed') is True:
                    if self.locked and not self.watchdog_latched.is_set():
                        self.get_logger().info('mock Nav2 retained private lock after Follower drain')
                        self.follower_drained = True

    def _watchdog_hold(self):
        with self._lock_state:
            if not self.watchdog_latched.is_set():
                self.get_logger().error('mock Nav2 latched stop after Follower heartbeat loss')
            self.watchdog_latched.set()
            self.locked = True

    def _stop(self, message):
        with self._lock_state:
            if (self.watchdog_latched.is_set() or self.follower_shutdown) and not message.data:
                return
            if not self.locks or self.locks[-1] != message.data:
                self.locks.append(message.data)
                self.get_logger().info(f'private stop lock: {message.data}')
            self.locked = message.data

    def _odom(self):
        with self._lock_state:
            if (self.first_goal_admitted and not self.follower_drained
                    and not fresh(self.heartbeat_at, STOP_AGE)):
                self._watchdog_hold()
            if not self.odom_enabled:
                return
            message = Odometry()
            message.header.stamp = self.get_clock().now().to_msg()
            moving = self.motion or (self.first_goal_admitted and not self.locked)
            message.twist.twist.linear.x = 0.1 if moving else 0.0
            self.odom.publish(message)


class MockExecutor(MultiThreadedExecutor):
    """Finish Jazzy action workers before destroying their ROS handles."""

    def spin_mock(self, node):
        while not node.closing.is_set() and self.context.ok():
            self.spin_once(timeout_sec=0.05)

    def close_mock(self, node, spin_thread=None):
        node.closing.set()
        if spin_thread is not None:
            spin_thread.join(3)
            if spin_thread.is_alive():
                raise RuntimeError('mock Nav2 spin thread still alive')
        try:
            node.stop_evidence()
        finally:
            # Jazzy's inherited Executor.shutdown destroys its guard condition
            # without waiting for the MultiThreadedExecutor worker pool.
            self._executor.shutdown(wait=True)
            try:
                for task in self._futures:
                    if task.done():
                        task.result()
            finally:
                self.shutdown()
                node.server.destroy()
                node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', required=True)
    parser.add_argument('--mode', choices=('to_pose', 'through_poses'), default='to_pose')
    args = parser.parse_args()
    require_isolated(args.namespace)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = MockNav2(args.namespace, args.mode)
    executor = MockExecutor(num_threads=4)
    executor.add_node(node)

    def close_signal(_signum, _frame):
        node.closing.set()

    previous = {signum: signal.signal(signum, close_signal)
                for signum in (signal.SIGINT, signal.SIGTERM)}
    try:
        executor.spin_mock(node)
    finally:
        try:
            executor.close_mock(node)
        finally:
            rclpy.try_shutdown()
            for signum, handler in previous.items():
                signal.signal(signum, handler)


if __name__ == '__main__':
    main()
