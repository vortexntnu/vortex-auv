#!/usr/bin/env python3
"""crash.py <label> [...]: did the vehicle hit a prop? The true path from out/<label>/ev.json against
the props' collision meshes where the course put them (courses/<c>/robosub_course.scn). The hull is
the vehicle's box, HULL_M=length,width,height (default the next vehicle, 0.5 x 0.3 x 0.3 m;
nautilus is 0.9,0.725,0.5). A contact is any prop surface point inside the
hull; a near miss is one within NEAR_M of it. Pool walls, floor and floor decals are left out.
"""

import glob
import json
import math
import os
import re
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.expanduser(
    os.environ.get("SIM_WS", "~/ros2_ws") + "/src/vortex-stonefish-sim/stonefish_sim"
)
HULL = (
    np.array([float(a) for a in os.environ.get("HULL_M", "0.5,0.3,0.3").split(",")]) / 2
)
NEAR_M = float(os.environ.get("NEAR_M", "0.10"))
SPACING_M = 0.02
SKIP = ("25x50pool", "lane_marker")


def rot(r, p, y):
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


def surface_points(obj):
    v, f = [], []
    for line in open(obj):
        if line.startswith("v "):
            v.append([float(a) for a in line.split()[1:4]])
        elif line.startswith("f "):
            idx = [int(a.split("/")[0]) - 1 for a in line.split()[1:]]
            f += [(idx[0], idx[i], idx[i + 1]) for i in range(1, len(idx) - 1)]
    v, f = np.array(v), np.array(f)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    pts = [v]
    # Enough points per triangle that a thin pipe through the hull is not missed between its vertices.
    n = np.ceil(
        np.maximum(np.linalg.norm(b - a, axis=1), np.linalg.norm(c - a, axis=1))
        / SPACING_M
    ).astype(int)
    for k in np.unique(n):
        if k < 2:
            continue
        sel = n == k
        u, w = np.meshgrid(np.linspace(0, 1, k + 1), np.linspace(0, 1, k + 1))
        keep = u + w <= 1
        u, w = u[keep], w[keep]
        A, B, C = a[sel], b[sel], c[sel]
        pts.append(
            (
                A[:, None]
                + u[None, :, None] * (B - A)[:, None]
                + w[None, :, None] * (C - A)[:, None]
            ).reshape(-1, 3)
        )
    return np.vstack(pts)


def props(course):
    scn = open(f"{HERE}/courses/{course}/robosub_course.scn").read()
    out = {}
    for m in re.finditer(
        r'<(?:static|dynamic|animated) name="([^"]+)".*?<physical>\s*<mesh filename="([^"]+)".*?'
        r'<world_transform xyz="([^"]+)" rpy="([^"]+)"',
        scn,
        re.S,
    ):
        name, mesh, xyz, rpy = m.groups()
        if name.startswith(SKIP):
            continue
        p = surface_points(f"{SIM}/data/{mesh}")
        p = p @ rot(*map(float, rpy.split())).T + np.array(
            [float(a) for a in xyz.split()]
        )
        out.setdefault(name.split("__")[0], []).append(p)
    return {k: np.vstack(v) for k, v in out.items()}


def course_of(out_dir):
    t = open(f"{out_dir}/truth.json").read()
    for c in glob.glob(f"{HERE}/courses/*/truth.json"):
        if open(c).read() == t:
            return os.path.basename(os.path.dirname(c))
    sys.exit(f"{out_dir}: no course with this truth.json")


def poses(r):
    P = np.array([p[:8] if len(p) >= 8 else p[:4] for p in r["path"]], dtype=float)
    if P.shape[1] == 8:
        x, y, z, w = P[:, 4], P[:, 5], P[:, 6], P[:, 7]
        roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    else:
        # Older runs: attitude from the 2 Hz samples.
        N, C = np.array(r["nav"]), np.array(r["ctl"])
        yaw = np.interp(P[:, 0], N[:, 0], np.unwrap(N[:, 3]))
        roll = np.interp(P[:, 0], C[:, 0], C[:, 9])
        pitch = np.interp(P[:, 0], C[:, 0], C[:, 10])
    return P[:, 0], P[:, 1:4], roll, pitch, yaw


CONTROL = (
    "Sequence",
    "Fallback",
    "Parallel",
    "Retry",
    "Force",
    "Reactive",
    "SubTree",
    "Inverter",
    "Script",
    "Wait",
)


def steps(out_dir):
    """(time, name) of each BT node that started running, leaves only."""
    out = []
    for line in open(f"{out_dir}/bt.log", errors="ignore"):
        m = re.match(
            r"\[(\d+\.\d+)\]: (.+?)\s+\S*IDLE\S* -> \S*RUNNING",
            re.sub(r"\x1b\[[0-9;]*m", "", line),
        )
        if m and not m.group(2).startswith(CONTROL):
            out.append((float(m.group(1)), m.group(2).strip()))
    return out


def step_at(st, t):
    name = "-"
    for ts, n in st:
        if ts > t:
            break
        name = n
    return name


def check(label):
    out_dir = f"{HERE}/out/{label}"
    r = json.load(open(f"{out_dir}/ev.json"))
    course = course_of(out_dir)
    trees = {k: (cKDTree(p), p) for k, p in props(course).items()}
    t, pos, roll, pitch, yaw = poses(r)
    reach = np.linalg.norm(HULL) + NEAR_M
    events = []  # (prop, t, clearance, position)
    closest = {}
    for i in range(len(t)):
        R = rot(roll[i], pitch[i], yaw[i])
        for k, (tree, p) in trees.items():
            idx = tree.query_ball_point(pos[i], reach)
            if not idx:
                continue
            b = np.abs((p[idx] - pos[i]) @ R)  # in the hull's frame
            out = np.linalg.norm(np.maximum(b - HULL, 0), axis=1)
            inside = np.all(b <= HULL, axis=1)
            depth = np.min(HULL - b[inside], axis=1).max() if inside.any() else 0.0
            clear = -depth if inside.any() else out.min()
            closest[k] = min(closest.get(k, 9.0), clear)
            if clear < NEAR_M:
                events.append((k, t[i], clear, pos[i]))
    t0 = t[0]
    st = steps(out_dir) if os.path.exists(f"{out_dir}/bt.log") else []
    print(f"--- {label} (course {course}): hull against the props, {len(t)} poses")
    eps = []
    for k in {e[0] for e in events}:
        ev = [e for e in events if e[0] == k]
        # One episode per stretch with under 3 s between samples.
        cur = [ev[0]]
        for e in ev[1:]:
            if e[1] - cur[-1][1] > 3.0:
                eps.append(cur)
                cur = []
            cur.append(e)
        eps.append(cur)
    n_hits = 0
    for ep in sorted(eps, key=lambda ep: ep[0][1]):
        worst = min(ep, key=lambda e: e[2])
        hit = worst[2] < 0
        n_hits += hit
        x, y, z = ep[0][3]
        print(
            f"  {'CRASH' if hit else 'near '} {ep[0][0]:14s} t={ep[0][1] - t0:4.0f}-{ep[-1][1] - t0:4.0f}s "
            f"{'in by' if hit else 'clear'} {abs(worst[2]):.2f} m, from ({x:.2f},{y:.2f},{z:.2f}) in '{step_at(st, ep[0][1])}'"
        )
    print(
        f"  crashes {n_hits}; closest "
        + ", ".join(
            f"{k} {v:+.2f}"
            for k, v in sorted(closest.items(), key=lambda kv: kv[1])[:4]
        )
    )


if __name__ == "__main__":
    for lab in sys.argv[1:]:
        check(lab)
