"""Isolated mock Nav2 actions and Odometry for the real Renya-based Follower."""

import argparse
import os
from threading import Event
from time import sleep

from care_patrol.thesis_protocol import decode, fresh, require_isolated, STOP_AGE, token
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


class MockNav2(Node):
    """Record real action traffic and derive synthetic Odometry from a private lock."""

    def __init__(self, namespace, mode):
        require_isolated(namespace)
        super().__init__(
            'care_patrol_mock_nav2', namespace=namespace, use_global_arguments=False,
            cli_args=['--ros-args', '-r', f'/tf_static:={namespace}/tf_static'],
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
        self.watchdog_latched = Event()
        self.closing = Event()
        group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, self.action_type, f'navigate_{mode}',
            execute_callback=self._execute, goal_callback=self._goal,
            cancel_callback=self._cancel, callback_group=group,
        )
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.create_timer(0.05, self._odom)
        self.create_subscription(Bool, 'stop', self._stop, 10)
        self.create_subscription(String, 'person/status', self._heartbeat, 10)
        self.tf = StaticTransformBroadcaster(self)
        pose = TransformStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        base_prefix = os.environ.get('ROBOTBASE_TF_PREFIX', 'robot')
        pose.child_frame_id = f'{base_prefix}/base_footprint'
        pose.transform.rotation.w = 1.0
        self.tf.sendTransform(pose)

    def _goal(self, message):
        poses = [message.pose] if self.mode == 'to_pose' else message.poses
        self.goals.append(tuple(item.pose.position.x for item in poses))
        self.get_logger().info(f'mock Nav2 goal {self.goals[-1]}')
        if self.goal_delay:
            sleep(self.goal_delay)
        if (
            self.accept_goal and not self.watchdog_latched.is_set()
            and fresh(self.heartbeat_at, STOP_AGE)
        ):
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
        status = decode(message)
        generation, sent = status.get('generation'), status.get('sent')
        if not token(generation) or not fresh(sent, STOP_AGE):
            return
        if self.follower_generation is not None and self.follower_generation != generation:
            self._watchdog_hold()
            return
        if self.heartbeat_at is not None and sent - self.heartbeat_at > STOP_AGE:
            self._watchdog_hold()
            return
        self.follower_generation = generation
        if self.heartbeat_at is None or sent > self.heartbeat_at:
            self.heartbeat_at = sent

    def _watchdog_hold(self):
        if not self.watchdog_latched.is_set():
            self.get_logger().error('mock Nav2 latched stop after Follower heartbeat loss')
        self.watchdog_latched.set()
        self.locked = True

    def _stop(self, message):
        if self.watchdog_latched.is_set() and not message.data:
            return
        if not self.locks or self.locks[-1] != message.data:
            self.locks.append(message.data)
            self.get_logger().info(f'private stop lock: {message.data}')
        self.locked = message.data

    def _odom(self):
        if self.heartbeat_at is not None and not fresh(self.heartbeat_at, STOP_AGE):
            self._watchdog_hold()
        if not self.odom_enabled:
            return
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.twist.linear.x = 0.1 if self.motion or not self.locked else 0.0
        self.odom.publish(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', required=True)
    parser.add_argument('--mode', choices=('to_pose', 'through_poses'), default='to_pose')
    args = parser.parse_args()
    require_isolated(args.namespace)
    rclpy.init(args=[])
    node = MockNav2(args.namespace, args.mode)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.closing.set()
        executor.shutdown(timeout_sec=2.0)
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
