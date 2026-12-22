#!/usr/bin/env python3
"""ev.py <out dir>: logs the true path, the raw detections' first sample and frames for the run."""

import json
import math
import re
import sys
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, UInt8
from tf2_ros import Buffer, TransformListener
from vortex_msgs.msg import LandmarkArray, ReferenceFilterQuat, ThrusterForces

out = sys.argv[1]
rclpy.init()
n = Node("ev")
pipes_t = []
path = []
det = {}
pipes = []
gate = []
other = []
fires = []
nav = []
ctl = []
last_tilt = [(0.0, 0.0)]
last_thr = [[]]
last_ref = [(0.0, 0.0, 0.0, 0.0)]
last_wrench = [(0.0, 0.0, 0.0, 0.0)]
last_true = [None]
last_odom = [None]
buf = Buffer()
TransformListener(buf, n)
stop = []


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def on_true(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    path.append((time.time(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    last_true[0] = (p.x, p.y, yaw(q))
    last_tilt[0] = (
        math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
        math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))),
    )


n.create_subscription(Odometry, "odom/stonefish", on_true, 10)


def on_odom(m):
    p = m.pose.pose.position
    last_odom[0] = (p.x, p.y, yaw(m.pose.pose.orientation))


n.create_subscription(Odometry, "odom", on_odom, qos_profile_sensor_data)


def sample():
    if last_true[0] is None or last_odom[0] is None:
        return
    try:
        t = buf.lookup_transform(
            "nautilus/map", "nautilus/odom", rclpy.time.Time()
        ).transform
    except Exception:
        return
    nav.append(
        (
            time.time(),
            *last_true[0],
            *last_odom[0],
            t.translation.x,
            t.translation.y,
            yaw(t.rotation),
        )
    )
    ctl.append(
        (
            time.time(),
            *last_ref[0],
            *last_wrench[0],
            *last_tilt[0],
            max(last_thr[0] or [0.0]),
            min(last_thr[0] or [0.0]),
        )
    )


def on_ref(m):
    q = type("Q", (), {"w": m.qw, "x": m.qx, "y": m.qy, "z": m.qz})
    last_ref[0] = (m.x, m.y, m.z, yaw(q))


n.create_subscription(
    ReferenceFilterQuat, "guidance/dp_quat", on_ref, qos_profile_sensor_data
)


def on_wrench(m):
    w = m.wrench
    last_wrench[0] = (w.force.x, w.force.y, w.force.z, w.torque.z)


n.create_subscription(WrenchStamped, "wrench_input", on_wrench, qos_profile_sensor_data)
n.create_subscription(
    ThrusterForces,
    "thruster_forces",
    lambda m: last_thr.__setitem__(0, list(m.thrust)),
    qos_profile_sensor_data,
)


def on_fire(m):
    tool = None
    try:
        t = buf.lookup_transform(
            "nautilus/base_link", "nautilus/grip_point", rclpy.time.Time()
        ).transform.translation
        tool = (t.x, t.y, t.z)
    except Exception:
        pass
    fires.append(
        (time.time(), m.data, *last_true[0], *(path[-1][3:4] if path else (0.0,)), tool)
    )


n.create_subscription(UInt8, "torpedo_launch", on_fire, 10)
n.create_timer(0.5, sample)
measured = []
last_measured = {}


def sample_measured():
    # each */measured frame, when it changes
    for name in re.findall(
        r"Frame (\S*measured\S*) exists", buf.all_frames_as_string()
    ):
        try:
            t = buf.lookup_transform(
                "nautilus/odom", name, rclpy.time.Time()
            ).transform.translation
        except Exception:
            continue
        p = (t.x, t.y, t.z)
        if (
            name not in last_measured
            or max(abs(a - b) for a, b in zip(p, last_measured[name])) > 1e-3
        ):
            last_measured[name] = p
            measured.append((time.time(), name, *p))


n.create_timer(0.5, sample_measured)


def on_det(m):
    det["frame"] = m.header.frame_id
    for l in m.landmarks:
        k = (l.type.value, l.subtype.value)
        det.setdefault("n", {})
        det["n"][str(k)] = det["n"].get(str(k), 0) + 1
        p = l.pose.pose.position
        if l.type.value == 7:
            pipes.append((l.subtype.value, p.x, p.y, p.z))
            pipes_t.append((time.time(), l.subtype.value, p.x, p.y))
        if l.type.value == 6:
            gate.append((l.subtype.value, p.x, p.y, p.z))
        if l.type.value in (8, 9):
            other.append((l.type.value, l.subtype.value, p.x, p.y, p.z))


n.create_subscription(LandmarkArray, "landmarks", on_det, 10)
n.create_subscription(Empty, "ev_stop", lambda m: stop.append(1), 1)


def save():
    json.dump(
        {
            "path": path,
            "det": det,
            "pipes": pipes[::2],
            "pipes_t": pipes_t,
            "gate": gate,
            "other": other[::2],
            "fires": fires,
            "measured": measured,
            "nav": nav,
            "ctl": ctl,
        },
        open(out + "/ev.json", "w"),
    )


t0 = last = time.time()
try:
    while rclpy.ok() and not stop and time.time() - t0 < 1500:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() - last > 5.0:
            save()
            last = time.time()
except KeyboardInterrupt:
    pass
save()
