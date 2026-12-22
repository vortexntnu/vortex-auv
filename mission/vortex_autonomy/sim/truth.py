#!/usr/bin/env python3
"""truth.py <out dir>: saves where every landmark really is (the sim's landmarks_true) to truth_landmarks.json."""

import json
import sys

import rclpy
from rclpy.node import Node
from vortex_msgs.msg import LandmarkArray

out = sys.argv[1]
rclpy.init()
n = Node("truth")


def on_true(m):
    rows = [
        {
            "type": l.type.value,
            "subtype": l.subtype.value,
            "position": [
                l.pose.pose.position.x,
                l.pose.pose.position.y,
                l.pose.pose.position.z,
            ],
        }
        for l in m.landmarks
    ]
    json.dump(
        {"frame": m.header.frame_id, "landmarks": rows},
        open(out + "/truth_landmarks.json", "w"),
        indent=1,
    )
    n.get_logger().info(f"{len(rows)} true landmarks saved")
    raise SystemExit


n.create_subscription(LandmarkArray, "landmarks_true", on_true, 10)
try:
    rclpy.spin(n)
except SystemExit:
    pass
