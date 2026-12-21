"""Jazzy subscriber and synchronous bag writer. No robot commands."""

import csv
import threading
import time
from collections import deque

import rosbag2_py as bag
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage

TYPES = {k: LaserScan for k in ("/hokuyo_scan", "/hokuyo_scan_filtered", "/scan", "/scan3")}
TYPES.update({"/velodyne_points": PointCloud2, "/tf": TFMessage, "/tf_static": TFMessage})
PRIMARY = {"/hokuyo_scan": "robot/hokuyo_link", "/velodyne_points": "robot/lidar_link"}
BASE = "robot/base_footprint"


def typename(cls):
    return cls.__module__.split(".")[0] + "/msg/" + cls.__name__


def static_ok(edges):
    return all((BASE, x) in edges for x in PRIMARY.values())


class Sensors:
    def __init__(self):
        self.lock = threading.Lock()
        self.recent = {k: deque(maxlen=200) for k in TYPES}
        self.frames = {}
        self.invalid = set()
        self.static = {}
        self.writer = None
        self.file = None
        self.failure = ""
        self.node = Node(
            "care_experiment_recorder", enable_rosout=False, start_parameter_services=False
        )
        for topic, cls in TYPES.items():
            qos = QoSProfile(depth=100)
            if topic == "/tf_static":
                qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            else:
                qos.reliability = ReliabilityPolicy.BEST_EFFORT
            self.node.create_subscription(cls, topic, self.callback(topic), qos)
        self.done = threading.Event()
        self.worker = threading.Thread(target=self.spin, daemon=True)
        self.worker.start()

    def spin(self):
        try:
            while not self.done.is_set():
                rclpy.spin_once(self.node, timeout_sec=0.1)
        except Exception as exc:
            self.failure = str(exc)

    def callback(self, topic):
        def receive(msg):
            now = self.node.get_clock().now().nanoseconds
            with self.lock:
                self.recent[topic].append(time.monotonic())
                if topic == "/tf_static":
                    for t in msg.transforms:
                        self.static[(t.header.frame_id, t.child_frame_id)] = t
                elif topic in PRIMARY or TYPES[topic] is LaserScan:
                    self.frames[topic] = msg.header.frame_id
                    if topic in PRIMARY:
                        payload = msg.data if topic == "/velodyne_points" else msg.ranges
                        if not len(payload):
                            self.invalid.add(topic)
                        else:
                            self.invalid.discard(topic)
                if self.writer is not None and topic in self.invalid:
                    self.failure = "空の測距メッセージ " + topic
                if self.writer is not None and not self.failure:
                    try:
                        self.write(topic, msg, now)
                    except Exception as exc:
                        self.failure = str(exc)

        return receive

    def write(self, topic, msg, now):
        self.writer.write(topic, serialize_message(msg), now)
        entries = msg.transforms if TYPES[topic] is TFMessage else [msg]
        for entry in entries:
            h = entry.header
            self.index.writerow(
                [
                    topic,
                    typename(TYPES[topic]),
                    h.frame_id,
                    getattr(entry, "child_frame_id", ""),
                    h.stamp.sec * 10**9 + h.stamp.nanosec,
                    now,
                ]
            )

    def status(self, details=False):
        result = {}
        with self.lock:
            for topic, times in self.recent.items():
                fresh = bool(
                    topic not in self.invalid and times and time.monotonic() - times[-1] < 1
                )
                result[topic] = dict(
                    fresh=fresh,
                    frame_id=self.frames.get(topic),
                    hz=(
                        round((len(times) - 1) / max(times[-1] - times[0], 1e-6), 2)
                        if fresh and len(times) > 1
                        else 0
                    ),
                )
            result["tf_edges"] = list(self.static)
            result["tf_ok"] = static_ok(self.static)
            result["error"] = self.failure
        if details:
            for topic in TYPES:
                result[topic]["publishers"] = [
                    dict(type=p.topic_type, node=p.node_name, qos=str(p.qos_profile))
                    for p in self.node.get_publishers_info_by_topic(topic)
                ]
        return result

    def begin(self, folder):
        with self.lock:
            if self.failure:
                raise RuntimeError(self.failure)
            self.file = (folder / "sensors.csv").open("x", newline="")
            self.index = csv.writer(self.file)
            self.index.writerow(["topic", "type", "frame_id", "child", "header_ns", "record_ns"])
            w = bag.SequentialWriter()
            w.open(
                bag.StorageOptions(uri=str(folder / "rosbag"), storage_id="sqlite3"),
                bag.ConverterOptions("cdr", "cdr"),
            )
            for i, (topic, cls) in enumerate(TYPES.items()):
                q = bag._storage.QoS(100)
                if topic == "/tf_static":
                    q.reliable().transient_local()
                else:
                    q.best_effort()
                w.create_topic(
                    bag.TopicMetadata(
                        id=i,
                        name=topic,
                        type=typename(cls),
                        serialization_format="cdr",
                        offered_qos_profiles=[q],
                    )
                )
            self.writer = w
            if self.static:
                self.write(
                    "/tf_static",
                    TFMessage(transforms=list(self.static.values())),
                    self.node.get_clock().now().nanoseconds,
                )

    def end(self):
        with self.lock:
            w, self.writer = self.writer, None
            try:
                if w is not None:
                    w.close()
            finally:
                if self.file:
                    self.file.close()
                self.file = None

    def close(self):
        self.done.set()
        self.worker.join()
        self.end()
        self.node.destroy_node()
