#!/usr/bin/env python3
"""crash_live.py <out dir> <course>: crash.py while the run goes, from the true pose. One line per
contact to <out dir>/crash_live.log as it happens, with the tree step running.
"""

import os
import re
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from crash import HERE, HULL, props, step_at, steps

out, course = sys.argv[1], sys.argv[2]
trees = {k: (cKDTree(p), p) for k, p in props(course).items()}
reach = float(np.linalg.norm(HULL))
log = open(f"{out}/crash_live.log", "a", buffering=1)
log.write(f"watching {len(trees)} props of {course}\n")
t0 = time.time()
last = {}  # prop -> time of the last contact
state = {"t": 0.0}


def on_true(m):
    now = time.time()
    if now - state["t"] < 0.1:
        return
    state["t"] = now
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    at = np.array([p.x, p.y, p.z])
    for k, (tree, pts) in trees.items():
        pos = (
            at - moved if k == "slalom_triple" else at
        )  # a swaying slalom: the points stay, the vehicle shifts
        idx = tree.query_ball_point(pos, reach)
        if not idx:
            continue
        b = np.abs((pts[idx] - pos) @ R)
        inside = np.all(b <= HULL, axis=1)
        if not inside.any():
            continue
        depth = np.min(HULL - b[inside], axis=1).max()
        # One line per contact: a new one after 3 s clear of that prop.
        if now - last.get(k, -9.0) > 3.0:
            st = steps(out) if os.path.exists(f"{out}/bt.log") else []
            log.write(
                f"CRASH {k} t={now - t0:.0f}s in by {depth:.2f} m at ({p.x:.2f},{p.y:.2f},{p.z:.2f}) "
                f"in '{step_at(st, now)}'\n"
            )
        last[k] = now


rest = re.search(
    r'<animated name="slalom_triple__blackmat".*?<world_transform xyz="([^"]+)"',
    open(f"{HERE}/courses/{course}/robosub_course.scn").read(),
    re.S,
)
moved, sway = np.zeros(3), open(f"{out}/sway.log", "w", buffering=1) if rest else None


def on_sway(m):
    p = m.pose.pose.position
    moved[:] = np.array([p.x, p.y, p.z]) - np.array([float(a) for a in rest[1].split()])
    sway.write(f"{time.time():.2f} {moved[0]:.3f} {moved[1]:.3f} {moved[2]:.3f}\n")


rclpy.init()
n = Node("crash_live")
if rest:
    n.create_subscription(Odometry, "slalom_sway", on_sway, 10)
n.create_subscription(Odometry, "odom/stonefish", on_true, 10)
rclpy.spin(n)
