"""report.py <label> <course>: time and standstill per task, slalom rows, contacts and shots of a run in out/<label>/"""

import json
import os
import re
import sys

import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, H)
import board

lab, course = sys.argv[1:3]
o = f"{H}/out/{lab}"
strip = lambda f: re.sub(r"\x1b\[[0-9;]*m", "", open(f).read())
ev = json.load(open(o + "/ev.json"))
P = np.array([q[:4] for q in ev["path"]])
t = np.arange(P[0, 0], P[-1, 0], 0.25)
X = np.array([np.interp(t, P[:, 0], P[:, i]) for i in (1, 2, 3)]).T
v = np.r_[0, 0, np.linalg.norm(X[4:] - X[:-4], axis=1), 0, 0]  # over 1 s
L = [
    (float(m[1]), m[2])
    for m in re.finditer(r"\[(\d{9,}\.\d+)\][^:\n]*: (.*)", strip(o + "/bt.log"))
]
t0 = next((a for a, m in L if m.startswith("===")), L[0][0])
marks = [(a, m) for a, m in L if m.startswith("===") and "start" in m] + [L[-1]]
print(f"{lab}: {L[-1][0] - t0:.0f} s, {L[-1][1][:150]}")
for (a, m), (b, _) in zip(marks, marks[1:]):
    k = (t >= a) & (t < b)
    if k.any():
        print(
            f"  {m[4:].split(':')[0]:9} {b - a:4.0f} s  slower than 0.1 m/s {(v[k] < 0.1).mean() * 100:3.0f} %  {np.linalg.norm(np.diff(X[k], axis=0), axis=1).sum():5.1f} m"
        )
# the posts where the course puts them; a swaying slalom (sway.log) is taken off the vehicle's track below
SCN = open(f"{board.SIM}/courses/{course}/robosub_course.scn").read()
V = lambda s: np.array(list(map(float, s.replace(",", " ").split())))
w = re.search(
    r'name="slalom_triple__blackmat".*?<world_transform xyz="([^"]+)" rpy="([^"]+)"',
    SCN,
    re.S,
)
poles = [
    {
        "subtype": 1 if q == "WHITE" else 2,
        "position": board.rpy(*V(w[2])) @ V(pt) + V(w[1]),
    }
    for q, pt in re.findall(
        r'type="SLALOM_PIPE" subtype="SLALOM_PIPE_(\w+)" point="([^"]+)"',
        open(board.OBJ).read(),
    )
]
S = X[:, :2]
if os.path.exists(o + "/sway.log"):
    q = np.loadtxt(o + "/sway.log")
    S = S - np.stack([np.interp(t, q[:, 0], q[:, i]) for i in (1, 2)], 1)
    print(f"  slalom swings {np.ptp(q[:, 1:3], axis=0).max() / 2:.2f} m to each side")
after = next(
    (a for a, m in L if m.startswith('=== slalom: ') and 'start' not in m), t[-1]
)  # not the way home over it
wh = [np.array(l["position"][:2]) for l in poles if l["subtype"] == 1]
side = []
for r in sorted(
    (np.array(l["position"][:2]) for l in poles if l["subtype"] == 2),
    key=lambda p: p[0],
):
    a, b = min(
        ((a, b) for a in wh for b in wh if a is not b),
        key=lambda q: np.linalg.norm(q[0] + q[1] - 2 * r)
        + abs(np.linalg.norm(q[0] - r) - 1.5),
    )
    u = (a - b) / np.linalg.norm(a - b)
    n = np.array([u[1], -u[0]])
    n = n if n[0] > 0 else -n
    al, la = (S - r) @ n, (S - r) @ np.array([-n[1], n[0]])
    k = [
        i
        for i in range(len(al) - 1)
        if al[i] < 0 <= al[i + 1] and abs(la[i]) < 1.5 and t[i] < after
    ]
    side.append(round(float(la[k[-1]]), 2) if k else None)
print("  rows crossed at (gap middle 0.75, same sign = same side):", side)
print(
    "  contacts:",
    [l.strip()[:90] for l in open(o + "/crash_live.log") if l.startswith("CRASH")],
)
log = strip(o + "/sim.log")
V = lambda s: np.array(list(map(float, s.split(","))))
S = [V(x) for x in re.findall(r"fire_torpedo: fired from \(([^)]+)\)", log)]
E = [V(x) for x in re.findall(r"fire_torpedo: 2 s after the shot at \(([^)]+)\)", log)]
for s, e in zip(S, E):
    name, (c, n, R, rad) = min(
        board.openings(course).items(),
        key=lambda q: np.hypot(*(q[1][2].T @ (s - q[1][0]))[1:]),
    )
    d = R.T @ (s - c)
    print(
        f"  torpedo at {name}: side {d[1] * 100:+.1f} cm, height {-d[2] * 100 if R[2, 2] > 0 else d[2] * 100:+.1f} cm, {'THROUGH' if (e - c) @ n < 0 else 'blocked'}"
    )
bins = []
for obj, sub, pt in re.findall(
    r'<landmark object="([^"]+)" type="BIN" subtype="([^"]+)" point="([^"]+)"[^>]*camera="down"',
    open(board.OBJ).read(),
):
    m = re.search(
        rf'<static name="{re.escape(obj)}".*?<world_transform xyz="([^"]+)" rpy="([^"]+)"',
        open(f"{board.SIM}/courses/{course}/robosub_course.scn").read(),
        re.S,
    )
    if m and sub != "BIN_STRUCTURE":
        bins.append(
            (
                sub,
                board.rpy(*map(float, m[2].split())) @ V(",".join(pt.split()))
                + V(",".join(m[1].split())),
            )
        )
for e in [
    V(x) for x in re.findall(r"drop_marker: 2 s after the shot at \(([^)]+)\)", log)
]:
    sub, c = min(bins, key=lambda q: np.hypot(*(e - q[1])[:2]))
    print(f"  marker {np.hypot(*(e - c)[:2]) * 100:.0f} cm from the middle of {sub}")
for a, m in L:
    if re.search(r"aimed|cm off|locked|move failed|not through|not found|FAILED", m):
        print(f"   {a - t0:4.0f} {m[:130]}")
