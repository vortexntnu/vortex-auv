#!/usr/bin/env python3
"""A course file (vortex_autonomy/config/courses/*.yaml) as a Stonefish course of plain boxes and cylinders.

  new_course.py build <course.yaml> [map seed]   -> courses/<name>/ for run.sh, prints the settings to run it with
  new_course.py judge <course.yaml> <label>      -> what the run in out/<label>/ really did, from the true path

The detector's names are only numbers here: each element borrows a landmark type with enough subtypes.
"""

import json
import math
import os
import re
import sys

import numpy as np
import yaml

H = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(H)
sys.path.insert(0, PKG)
from vortex_autonomy.geometry import Pose
from vortex_autonomy.mock import elements as el
from vortex_autonomy.mock.run import DEFAULT_CFG, load
from vortex_autonomy.mock.sim import Course, Judge, drawn_map

SUBTYPES = {
    "GATE": (6, ["GATE_SEARCH_RESCUE", "GATE_SURVEY_REPAIR"]),
    "ARUCO_BOARD": (
        2,
        ["ARUCO_BOARD_CAMERA", "ARUCO_BOARD_SONAR", "ARUCO_BOARD_DETECTION"],
    ),
    "SLALOM_PIPE": (7, ["SLALOM_PIPE_WHITE", "SLALOM_PIPE_RED"]),
    "VALVE": (5, ["VALVE_VERTICAL", "VALVE_HORIZONTAL"]),
    "BIN": (9, ["BIN_SEARCH_RESCUE", "BIN_SURVEY_REPAIR", "BIN_UNCLASSIFIED"]),
    "TORPEDO_BOARD": (
        8,
        [
            "TORPEDO_BOARD_WHOLE",
            "TORPEDO_OPENING_LARGE_LEFT",
            "TORPEDO_OPENING_LARGE_RIGHT",
            "TORPEDO_OPENING_SMALL_TOP",
            "TORPEDO_OPENING_SMALL_BOTTOM",
        ],
    ),
    "OCTAGON": (
        12,
        [
            "OCTAGON_WHOLE",
            "OCTAGON_IMAGE_REPAIR",
            "OCTAGON_IMAGE_RESCUE",
            "OCTAGON_IMAGE_SEARCH",
            "OCTAGON_IMAGE_SURVEY",
        ],
    ),
}
BORROW = {
    "opening": ["GATE", "ARUCO_BOARD"],
    "rows": ["SLALOM_PIPE", "VALVE"],
    "targets": ["BIN"],
    "board": ["TORPEDO_BOARD"],
    "zone": ["OCTAGON"],
}
HULL = np.array([0.90, 0.725, 0.50]) / 2


def course(path):
    d = el.from_file(path, 0)
    for e in d["elements"]:
        if e.kind == "zone":
            e.sway = (0.0, 0.0, 60.0)  # the ring stands still here
    return d


def solids(e, floor):
    """[(name, centre pose, half sizes, look)] and [(class, solid index, world pose, attributes)]"""
    S, L = [], []
    add = lambda p, half, look: (
        S.append((f"{e.name}_{len(S)}", p, half, look)),
        len(S) - 1,
    )[1]
    for (x, y, r, top, bottom, name), o in zip(
        e.posts, e.objs if e.kind == "rows" else e.posts
    ):
        i = add(
            Pose(x, y, (top + bottom) / 2, 0),
            (r, r, (bottom - top) / 2),
            "Red" if " mid " in name else "White",
        )
        if e.kind == "rows":
            L.append((o.cls, i, o.pose, 'size="0.15" extent="0.06 0.06 0.9"'))
    if e.kind == "opening":
        add(e.pose.with_(z=e.top), (0.03, sum(e.widths) / 2, 0.03), "White")
        for o, (c, _, _) in zip(
            e.objs, e.open
        ):  # a sign hanging from the beam, no direction given
            p = e.pose.compose(Pose(0, c, e.top + 0.18, 0)).with_(yaw=e.pose.yaw)
            L.append(
                (
                    o.cls,
                    add(p, (0.01, 0.15, 0.15), "Yellow"),
                    p,
                    'size="0.3" extent="0.02 0.3 0.3"',
                )
            )
    if e.kind == "targets":
        for tg, o in zip(e.targets, e.objs):
            p = tg["pose"]
            i = add(p.with_(z=floor - 0.225), (*e.half, 0.225), "Green")
            up = p.with_(z=p.z - 0.02)
            L += [
                (o.cls, i, up, 'camera="down" size="0.4"'),
                (e.unknown, i, up, 'size="0.4"'),
            ]
    if e.kind == "board":
        hs = [
            (e.pose.to_local(h["pose"]).y, h["pose"].z - e.pose.z, h["r"])
            for h in e.holes
        ]
        ys = sorted({-0.5, 0.5} | {y + s * r for y, _, r in hs for s in (-1, 1)})
        zs = sorted({-0.6, 0.6} | {z + s * r for _, z, r in hs for s in (-1, 1)})
        for y0, y1 in zip(ys, ys[1:]):
            for z0, z1 in zip(zs, zs[1:]):  # the board in pieces around its holes
                y, z = (y0 + y1) / 2, (z0 + z1) / 2
                if not any(abs(y - a) < r and abs(z - b) < r for a, b, r in hs):
                    add(
                        e.pose.compose(Pose(0, y, z, 0)).with_(yaw=e.pose.yaw),
                        (0.02, (y1 - y0) / 2, (z1 - z0) / 2),
                        "Blue",
                    )
        front = lambda p: p.compose(Pose(-0.03, 0, 0, 0)).with_(yaw=e.pose.yaw)
        L.append(
            (
                e.board_cls,
                0,
                front(e.pose),
                'normal="-1 0 0" max_range="10" max_view_angle="75" min_range="1.5" size="1.0"',
            )
        )
        L += [
            (
                h["cls"],
                0,
                front(h["pose"].with_(yaw=e.pose.yaw)),
                f'normal="-1 0 0" max_range="4" max_view_angle="45" size="{2 * h["r"]}"',
            )
            for h in e.holes
        ]
    if e.kind == "zone":
        for k in range(8):
            a = k * math.pi / 4
            p = e.c.compose(Pose(e.r * math.cos(a), e.r * math.sin(a), 0, 0)).with_(
                yaw=e.c.yaw + a
            )
            add(p, (0.05, e.r * math.tan(math.pi / 8), 0.05), "Orange")
        L.append((e.zone_cls, 0, e.c.with_(z=0.0), f'size="{2 * e.r}"'))
        for cls, (p, _) in e.images.items():
            p = p.with_(yaw=math.atan2(p.y - e.c.y, p.x - e.c.x))
            L.append((cls, add(p, (0.01, 0.2, 0.2), "Yellow"), p, 'size="0.4"'))
    return S, L


def build(path, seed):
    d, name = course(path), "n_" + os.path.basename(path)[:-5]
    out = f"{H}/courses/{name}"
    os.makedirs(out, exist_ok=True)
    cfg = el.mission_cfg(d, load(DEFAULT_CFG))
    cfg["moves"]["motion"] = "path"
    box = lambda n, p, h, look: (
        f'  <static name="{n}" type="box">\n    <dimensions xyz="{2 * h[0]:.4f} {2 * h[1]:.4f} {2 * h[2]:.4f}"/>\n'
        f'    <origin xyz="0 0 0" rpy="0 0 0"/>\n    <material name="Concrete"/>\n    <look name="{look}"/>\n'
        f'    <world_transform xyz="{p.x:.4f} {p.y:.4f} {p.z:.4f}" rpy="0 0 {p.yaw:.5f}"/>\n  </static>'
    )
    body, marks, free = (
        [box("floor", Pose(8, 5, d["pool_depth"] + 0.1, 0), (25, 25, 0.1), "Gray")],
        [],
        {k: list(v) for k, v in BORROW.items()},
    )
    for e in d["elements"]:
        S, L = solids(e, d["pool_depth"])
        body += [box(*s) for s in S]
        names = list(dict.fromkeys(c for c, *_ in L))
        t = next(t for t in free[e.kind] if len(SUBTYPES[t][1]) >= len(names))
        free[e.kind].remove(t)
        for cls, i, p, more in L:
            k = names.index(cls)
            q = S[i][1].to_local(p)
            cfg["classes"][cls].update(type=SUBTYPES[t][0], subtype=[k + 1])
            marks.append(
                f'  <landmark object="{S[i][0]}" type="{t}" subtype="{SUBTYPES[t][1][k]}" point="{q.x:.4f} {q.y:.4f} {p.z - S[i][1].z:.4f}" {more}/>'
            )
    open(f"{out}/robosub_course.scn", "w").write(
        '<?xml version="1.0"?>\n<scenario>\n'
        + "\n".join(body + marks)
        + "\n</scenario>\n"
    )
    scn = open(f"{H}/courses/robosub.scn").read()
    scn = re.sub(r'.*objects/robosub_landmarks.scn.*\n', '', scn)
    open(f"{out}/robosub.scn", "w").write(
        re.sub(
            r"<!-- RoboSub 2026.*?-->",
            f"<!-- Built from {os.path.basename(path)} by new_course.py -->",
            scn,
            count=1,
            flags=re.S,
        )
    )
    open(f"{out}/truth.json", "w").write("{}")
    yaml.safe_dump(cfg, open(f"{out}/mission.yaml", "w"), sort_keys=False)
    c = Course(d, seed, decoys=False)
    m = drawn_map(c, seed, sigma=0.7, rot_deg=3.0)
    s = Pose(0, 0, 0, math.radians(m["start"]["yaw_deg"]))
    obj = {}
    for k, a in m["areas"].items():
        q = s.to_local(Pose(a["x"], a["y"], a["z"], math.radians(a["yaw_deg"])))
        obj[k] = {
            "position": [round(q.x, 3), round(q.y, 3), round(a["z"], 3)],
            "orientation": [0.0, 0.0, math.sin(q.yaw / 2), math.cos(q.yaw / 2)],
        }
        t = c.start.to_local(c.areas[k])
        print(
            f"  map {k}: {math.hypot(q.x - t.x, q.y - t.y):.1f} m off", file=sys.stderr
        )
    yaml.safe_dump(
        {"reference_frame": "start", "objects": obj}, open(f"{out}/premap.yaml", "w")
    )
    print(
        f'COURSE={name} START="0 0 {math.degrees(c.start.yaw):.1f}" CONFIG={out}/mission.yaml DRAWN={out}/premap.yaml'
    )


def judge(path, label):
    d, o = course(path), f"{H}/out/{label}"
    J = Judge(
        Course(d, 0, decoys=False),
        d["roles"][0],
        type("R", (), {"rng": np.random.default_rng(0), "cfg": load(DEFAULT_CFG)}),
    )
    P = np.array(json.load(open(f"{o}/ev.json"))["path"])
    text = lambda f: re.sub(r"\x1b\[[0-9;]*m", "", open(f"{o}/{f}").read())
    steps = [
        (float(a), b)
        for a, b in re.findall(r"\[(\d{9,}\.\d+)\][^:\n]*: (.*)", text("bt.log"))
    ]
    t0 = next(a for a, b in steps if b.startswith("==="))
    pts = []
    for e in d["elements"]:
        for n, p, h, _ in solids(e, d["pool_depth"])[0]:
            g = np.stack(
                np.meshgrid(
                    *[np.linspace(-a, a, max(2, int(2 * a / 0.04) + 1)) for a in h]
                ),
                -1,
            ).reshape(-1, 3)
            g = g[(np.abs(np.abs(g) - h) < 1e-9).any(1)]
            c, s = math.cos(p.yaw), math.sin(p.yaw)
            pts.append(
                (n, g @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + [p.x, p.y, p.z])
            )
    hits, last = [], {}
    for q in P[P[:, 0] >= t0][::3]:
        x, y, z, w = q[4:8]
        t = q[0] - t0
        Rm = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        J.update(Pose(*q[1:4], math.atan2(Rm[1, 0], Rm[0, 0])), t)
        for n, g in pts:
            if np.all(np.abs((g - q[1:4]) @ Rm) <= HULL, axis=1).any():
                if t - last.get(n, -9) > 3:
                    hits.append(f"{n} at {t:.0f} s")
                last[n] = t
    print(f"{label}: {steps[-1][0] - t0:.0f} s, {steps[-1][1][:160]}")
    for a, b, _ in J.points:
        print(f"  {a:4.0f} s  {b}")
    print("  contacts:", hits or "none")
    log, V = text("sim.log"), lambda s: np.array([float(a) for a in s.split(",")])
    for s, e in zip(
        re.findall(r"fire_torpedo: fired from \(([^)]+)\)", log),
        re.findall(r"fire_torpedo: 2 s after the shot at \(([^)]+)\)", log),
    ):
        s, e = V(s), V(e)
        best = None
        for b in (b for b in d["elements"] if b.kind == "board"):
            a, c = b.pose.to_local(Pose(*s, 0)), b.pose.to_local(Pose(*e, 0))
            f = (
                a.x / (a.x - c.x) if c.x > 0.05 > a.x else 1.0
            )  # went through, or stopped by the board
            z = (
                s[2] + 0.06 * a.x**2
            )  # it sinks on the way, far more in the 2 s than up to the board
            for h in b.holes:
                q = b.pose.to_local(h["pose"])
                m = math.hypot(a.y + f * (c.y - a.y) - q.y, z - h["pose"].z)
                if best is None or m < best[0]:
                    best = m, h["cls"], h["r"], c.x > 0.05
        print(
            f"  torpedo {'THROUGH' if best[3] and best[0] < best[2] * 1.42 else 'missed'}: {best[0] * 100:.1f} cm from the middle of {best[1]} (radius {best[2] * 100:.0f})"
        )
    for e in re.findall(r"drop_marker: 2 s after the shot at \(([^)]+)\)", log):
        e = V(e)
        T = [tg for b in d["elements"] if b.kind == "targets" for tg in b.targets]
        half = (0.17, 0.24)
        tg = min(T, key=lambda q: q["pose"].dist_xy(Pose(e[0], e[1])))
        q = tg["pose"].to_local(Pose(e[0], e[1], 0, 0))
        print(
            f"  marker {'in' if abs(q.x) < half[0] and abs(q.y) < half[1] else 'MISSED'} {tg['label']}: {math.hypot(q.x, q.y) * 100:.0f} cm from the middle"
        )


if __name__ == "__main__":
    if sys.argv[1] == "build":
        build(sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 1)
    else:
        judge(sys.argv[2], sys.argv[3])
