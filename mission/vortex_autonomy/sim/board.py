"""The openings of a course's torpedo board in the world, and where a shot crosses the board."""

import math
import os
import re

import numpy as np

SIM = os.path.dirname(os.path.abspath(__file__))
OBJ = os.path.expanduser(
    os.environ.get("SIM_WS", "~/ros2_ws")
    + "/src/vortex-stonefish-sim/stonefish_sim/objects/robosub_landmarks.scn"
)


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def openings(course):
    """Name -> (centre, normal toward the shooter, R of the board, radius)"""
    scn = open(f"{SIM}/courses/{course}/robosub_course.scn").read()
    out = {}
    for obj, sub, pt, size in re.findall(
        r'<landmark object="([^"]+)" type="TORPEDO_BOARD" subtype="TORPEDO_OPENING_([^"]+)" point="([^"]+)"[^>]*?size="([^"]+)"',
        open(OBJ).read(),
    ):
        m = re.search(
            rf'<static name="{re.escape(obj)}".*?<world_transform xyz="([^"]+)" rpy="([^"]+)"',
            scn,
            re.S,
        )
        if m:
            R = rpy(*map(float, m[2].split()))
            c = R @ np.array(list(map(float, pt.split()))) + np.array(
                list(map(float, m[1].split()))
            )
            out[sub] = (c, R[:, 0], R, float(size) / 2)
    return out


def miss(course, start, direction):
    """Nearest opening: (miss m, name, side m, vertical m, flight m, radius)"""
    best = None
    for name, (c, n, R, rad) in openings(course).items():
        k = ((c - start) @ n) / (direction @ n)
        v = R.T @ (start + k * direction - c)
        q = (
            float(math.hypot(v[1], v[2])),
            name,
            float(v[1]),
            float(v[2]),
            float(k),
            rad,
        )
        best = min(best, q) if best else q
    return best
