"""Passive ground-truth logger: subscribes to simulator TF/pose topics and records them.

Evaluation only. The training program never reads these topics; nothing here feeds control.
Records one JSONL line per TF message with receive monotonic time (same CLOCK_MONOTONIC base
as the C++ steady_clock) plus the ROS header stamp, so logs can be joined to aim.jsonl.
"""
import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseStamped

ARMOR_PREFIX = "armor_"
KEEP = {"gimbal_link", "muzzle_link", "camera_optical_frame", "camera_link", "odom", "base_link"}


class GtLogger(Node):
    def __init__(self, out):
        super().__init__("gt_logger")
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.out = out
        self.tf_sub = self.create_subscription(TFMessage, "/tf", self.on_tf, qos)
        self.pose_subs = {}
        for topic in ("/gimbal_pose", "/odom_pose", "/muzzle_pose", "/camera_pose"):
            self.pose_subs[topic] = self.create_subscription(
                PoseStamped, topic, lambda msg, t=topic: self.on_pose(t, msg), qos)
        self.count = 0

    def on_tf(self, msg):
        recv = time.monotonic()
        stamp = msg.transforms[0].header.stamp if msg.transforms else None
        frames = {}
        for tr in msg.transforms:
            child = tr.child_frame_id
            if not (child.startswith(ARMOR_PREFIX) or child in KEEP):
                continue
            t = tr.transform.translation
            q = tr.transform.rotation
            frames[child] = [round(t.x, 6), round(t.y, 6), round(t.z, 6),
                             round(q.x, 7), round(q.y, 7), round(q.z, 7), round(q.w, 7)]
        if not frames:
            return
        row = {"recv": round(recv, 6),
               "stamp": None if stamp is None else round(stamp.sec + stamp.nanosec * 1e-9, 9),
               "tf": frames}
        self.out.write(json.dumps(row, separators=(",", ":")) + "\n")
        self.count += 1
        if self.count % 120 == 0:
            self.out.flush()

    def on_pose(self, topic, msg):
        t = msg.pose.position
        q = msg.pose.orientation
        st = msg.header.stamp
        row = {"recv": round(time.monotonic(), 6),
               "stamp": round(st.sec + st.nanosec * 1e-9, 9),
               "pose": [topic, round(t.x, 6), round(t.y, 6), round(t.z, 6),
                        round(q.x, 7), round(q.y, 7), round(q.z, 7), round(q.w, 7)]}
        self.out.write(json.dumps(row, separators=(",", ":")) + "\n")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    p.add_argument("--seconds", type=float, default=180.0)
    args = p.parse_args()
    rclpy.init()
    node = None
    try:
        with args.output.open("w") as out:
            node = GtLogger(out)
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
