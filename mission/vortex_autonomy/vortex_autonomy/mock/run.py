"""Run the mission on mock courses.

    python3 -m vortex_autonomy.mock.run --seeds 0-39 -j 8           # batch summary
    python3 -m vortex_autonomy.mock.run --seeds 3 -v --plot out.png # one run, log + picture
Options: --profile robosub|random (random: courses built from the same
elements in other counts, sizes, labels and orders, with a mission file
written for each), --no-map (no drawn course map), --map-sigma 1.0,
--difficulty 1.0 (noise/drift/false-hit scale), --config <yaml>.
"""

from __future__ import annotations

import argparse
import json
import os
import random
from collections import Counter
from multiprocessing import Pool

import yaml

from ..bt import Status
from ..mission import Mission, load
from .elements import mission_cfg
from .sim import MockRobot, drawn_map, make_course

DEFAULT_CFG = os.path.join(
    os.path.dirname(__file__), "..", "..", "config", "robosub.yaml"
)


def apply_sets(cfg, sets):
    """--set world.estimator=cluster -> cfg["world"]["estimator"] = "cluster" (YAML value)."""
    for kv in sets or []:
        k, v = kv.split("=", 1)
        d = cfg
        *path, last = k.split(".")
        for p in path:
            d = d[p]
        d[last] = yaml.safe_load(v)


def run_one(
    seed,
    cfg_path=DEFAULT_CFG,
    no_map=False,
    map_sigma=1.0,
    difficulty=1.0,
    verbose=False,
    trace=False,
    sets=None,
    profile="robosub",
):
    cfg = load(cfg_path)
    drift, decoys = 1.0, True
    for kv in list(sets or []):  # mock.* settings belong to the mock, not the config
        if kv.startswith("mock."):
            k, v = kv[5:].split("=", 1)
            if k == "map_sigma":
                map_sigma = float(v)
            elif k == "drift":
                drift = float(v)
            elif k == "decoys":
                decoys = v.lower() == "true"
            elif k == "profile":
                profile = v
            elif k == "no_map":
                no_map = v.lower() == "true"
    course = make_course(seed, profile, decoys)
    if (
        profile != "robosub" and cfg_path == DEFAULT_CFG
    ):  # no mission file of its own: write one
        cfg = mission_cfg(
            {"elements": course.elements, "gate": course.gate, "roles": course.roles},
            cfg,
        )
    apply_sets(cfg, [kv for kv in sets or [] if not kv.startswith("mock.")])
    cfg["mock"] = {
        k[5:]: yaml.safe_load(v)
        for k, v in (kv.split("=", 1) for kv in sets or [])
        if k.startswith("mock.")
    }
    if (
        "rows" in cfg["mock"]
    ):  # another way through the slalom, only the start opening and the rows
        from . import slalom_methods  # noqa: F401 (registers them)

        ts = [t for t in cfg["mission"]["tasks"] if t["template"] == "rows"]
        for t in ts:
            t["method"] = cfg["mock"]["rows"]
        cfg["mission"]["tasks"] = cfg["mission"]["tasks"][:1] + ts
    role = random.Random(seed + 99).choice(course.roles)
    cfg["mission"]["role"] = role
    robot = MockRobot(course, seed, cfg, role, difficulty, drift)
    robot.verbose = verbose
    cmap = drawn_map(course, seed, sigma=map_sigma, none=no_map)
    m = Mission(robot, cfg, cmap)
    robot.mission = m
    limit = cfg["mission"]["time_limit_s"]
    path = []
    st = Status.RUNNING
    while robot.t < limit and st is Status.RUNNING and not robot.judge.breached_outside:
        st = m.step()
        robot.step()
        if trace and int(robot.t * 10) % 5 == 0:
            path.append(
                (
                    robot.true.x,
                    robot.true.y,
                    robot.true.z,
                    robot.pose().x,
                    robot.pose().y,
                )
            )
    j = robot.judge
    res = {
        "seed": seed,
        "profile": profile,
        "role": role,
        "flip": course.flip,
        "score": j.score(robot.t, limit),
        "share": j.score(limit, limit)
        / max(1, j.max_points()),  # without the time bonus
        "max": j.max_points(),
        "time": round(robot.t),
        "finished": st is Status.SUCCESS,
        "points": [(round(t), w, p) for t, w, p in j.points],
        "collisions": [(round(t), n, w) for t, n, w in j.collisions],
        "tasks": m.ctx.bb.get("results", {}),
        "drift": round(robot.pose().dist_xy(robot.true), 2),
        "lost": _lost(course, j),
        "shot_err": j.shot_err,
        "drop_err": j.drop_err,
        "est_err": j.est_err,
        "row_cross": j.row_cross,
        "coll_info": j.coll_info,
    }
    if trace:
        res["path"], res["course"], res["robot"], res["mission"] = (
            path,
            course,
            robot,
            m,
        )
    return res


def _lost(course, j):
    out = Counter()
    for e in course.elements:
        out[e.kind] += e.max_points() - sum(
            p for _, w, p in j.points if w.startswith(e.name + ":")
        )
    return dict(out)


def _job(a):
    try:
        return run_one(*a)
    except Exception as e:  # a crash is a result too: show it, count it as 0
        import traceback

        traceback.print_exc()
        return {
            "seed": a[0],
            "score": 0,
            "max": 1,
            "share": 0.0,
            "time": 0,
            "finished": False,
            "points": [],
            "collisions": [],
            "tasks": {},
            "drift": 0.0,
            "crash": repr(e),
        }


def parse_seeds(s):
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += range(int(a), int(b) + 1)
        else:
            out.append(int(part))
    return out


def plot(res, fname):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    c, path = res["course"], res["path"]
    fig, ax = plt.subplots(figsize=(10, 10))
    ax.plot([p[1] for p in path], [p[0] for p in path], "b-", lw=1, label="true path")
    ax.plot([p[4] for p in path], [p[3] for p in path], "c:", lw=1, label="odometry")
    for x, y, _r, *_rest, name in c.posts:
        ax.plot(
            y, x, "o", color="red" if "mid" in name or "red" in name else "0.4", ms=4
        )
    for o in c.objs:
        if o.cam == "down":
            ax.plot(o.pose.y, o.pose.x, "s", color="orange", ms=7)
        elif o in c.decoys:
            ax.plot(o.pose.y, o.pose.x, ".", color="0.7", ms=4)
    for e in c.elements:
        ax.annotate(e.name, (e.centre.y, e.centre.x), fontsize=8)
    for tr in res["mission"].world.tracks:
        if tr.confirmed:
            ax.plot(tr.pos[1], tr.pos[0], "x", color="purple", ms=6)
    for _k, p in res["mission"].world.prior.items():
        q = res["mission"].world.fit.compose(p)
        ax.plot(q.y, q.x, "^", color="0.5", ms=8)
    x0, x1, y0, y1 = c.walls
    ax.plot([y0, y1, y1, y0, y0], [x0, x0, x1, x1, x0], "k-", lw=0.5)
    ax.set_aspect("equal")
    ax.set_xlabel("y east [m]")
    ax.set_ylabel("x north [m]")
    ax.set_title(
        f"{res['profile']} seed {res['seed']}  score {res['score']}  time {res['time']} s  flip {res['flip']}"
    )
    ax.legend(loc="best", fontsize=8)
    fig.savefig(fname, dpi=110)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="0-19")
    ap.add_argument("-j", type=int, default=8)
    ap.add_argument("--config", default=DEFAULT_CFG)
    ap.add_argument("--no-map", action="store_true")
    ap.add_argument("--map-sigma", type=float, default=1.0)
    ap.add_argument("--difficulty", type=float, default=1.0)
    ap.add_argument(
        "--profile", default="robosub", help="robosub, random, or a course file (.yaml)"
    )
    ap.add_argument(
        "--write-config",
        metavar="FILE",
        help="write a first mission file for the course and stop",
    )
    ap.add_argument("-v", action="store_true")
    ap.add_argument("--plot")
    ap.add_argument("--json")
    ap.add_argument(
        "--set", action="append", help="config override, e.g. world.estimator=cluster"
    )
    a = ap.parse_args()
    seeds = parse_seeds(a.seeds)
    if a.write_config:
        c = make_course(seeds[0], a.profile)
        with open(a.write_config, "x") as f:  # never over an edited one
            f.write(
                "# Written from the course by mock/run.py: change it as you like. Every class still needs the\n"
                "# type and subtype the detector sends, see config/robosub.yaml.\n"
            )
            yaml.safe_dump(
                mission_cfg(
                    {"elements": c.elements, "gate": c.gate, "roles": c.roles},
                    load(DEFAULT_CFG),
                ),
                f,
                sort_keys=False,
            )
        print(f"wrote {a.write_config}")
        return
    if len(seeds) == 1:
        r = run_one(
            seeds[0],
            a.config,
            a.no_map,
            a.map_sigma,
            a.difficulty,
            a.v,
            trace=bool(a.plot),
            sets=a.set,
            profile=a.profile,
        )
        if a.plot:
            plot(r, a.plot)
        for p in r["points"]:
            print(f"  +{p[2]:5.0f}  {p[0]:4.0f} s  {p[1]}")
        print("collisions:", r["collisions"])
        print("tasks:", r["tasks"])
        print(
            f"score {r['score']}  time {r['time']} s  finished {r['finished']}  drift {r['drift']} m"
        )
        return
    args = [
        (
            s,
            a.config,
            a.no_map,
            a.map_sigma,
            a.difficulty,
            False,
            False,
            a.set,
            a.profile,
        )
        for s in seeds
    ]
    with Pool(a.j) as p:
        rs = p.map(_job, args)
    summarize(rs)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rs, f)


def summarize(rs):
    import re

    n = len(rs)
    scores = sorted(r["score"] for r in rs)
    got = Counter()
    for r in rs:
        for key in {
            re.sub(r"\d+", "#", w.split(" (")[0])
            for _, w, p in r["points"]
            if p or "BREACH" in w
        }:
            got[key] += 1
    fails = Counter(k for r in rs for k, v in r["tasks"].items() if not v)
    col = Counter(re.sub(r"\d+", "#", n_) for r in rs for _, n_, _w in r["collisions"])
    where = Counter(
        " > ".join(w.split(" > ")[-2:]) for r in rs for _, _n, w in r["collisions"]
    )
    crashes = [r["seed"] for r in rs if r.get("crash")]
    share = sorted(r["share"] for r in rs)
    print(
        f"runs {n}  mean score {sum(scores) / n:.0f}  median {scores[n // 2]}  min {scores[0]}  max {scores[-1]}"
        f"  | share of possible: mean {100 * sum(share) / n:.0f}%  worst {100 * share[0]:.0f}%"
    )
    print(
        f"finished {sum(r['finished'] for r in rs)}/{n}  mean time {sum(r['time'] for r in rs) / n:.0f} s"
        f"  mean drift {sum(r['drift'] for r in rs) / n:.2f} m"
        + (f"  CRASHED {crashes}" if crashes else "")
    )
    print("runs that scored:")
    for k, v in sorted(got.items()):
        print(f"  {v:4d}  {k}")
    lost = Counter()
    for r in rs:
        for k, v in r.get("lost", {}).items():
            lost[k] += v / n
    print("points lost per run, by kind:", {k: round(v) for k, v in lost.most_common()})
    print("task failures:", dict(fails))
    print("collisions:", dict(col))
    print("collisions during:", where.most_common(6))
    worst = sorted(rs, key=lambda r: r["score"])[:5]
    print("worst seeds:", [(r["seed"], r["score"]) for r in worst])


if __name__ == "__main__":
    main()
