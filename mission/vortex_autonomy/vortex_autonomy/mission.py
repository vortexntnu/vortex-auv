"""Builds the mission tree from the config and runs it.

Each task gets the same wrapper: it only starts if there is time for it
before the reserve kept for the final tasks, it gets a time budget, and a
failed task never stops the mission (the next task runs).
"""

from __future__ import annotations

import math

import yaml

from .bt import Action, ForceSuccess, Retry, Selector, Sequence, Status, Timeout, render
from .check import check
from .estimators import ESTIMATORS
from .geometry import Pose
from .skills import Ctx, Depth
from .tasks import TEMPLATES


def load(path: str) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def task_node(t: dict, m: dict):
    name = t["name"]
    body = TEMPLATES[t["template"]](name, t)
    if t.get("attempts", 1) > 1:
        body = Retry(f"{name} (retry)", body, t["attempts"])

    start = {}

    def pace(ctx):
        """How much slower than planned moves really are (GoTo measures it)."""
        return ctx.bb.get("pace", 1.0)

    def left(ctx):
        """Time left for this task: without what the final tasks need."""
        keep = 0.0 if t.get("final") else m["reserve_s"] * pace(ctx)
        return m["time_limit_s"] - (ctx.robot.now() - ctx.bb["t0"]) - keep

    def travel(ctx):
        """Time to get there: budget_s is for the task itself, not the trip."""
        g = ctx.world.area_guess(t.get("area", ""))
        return (
            0.0
            if g is None
            else 1.3 * ctx.robot.pose().dist_xy(g) / ctx.vehicle["speed"]
        )

    def begin(ctx):
        start.update(t=ctx.robot.now(), travel=travel(ctx))
        ctx.log(f"=== {name}: start")
        return True

    def budget(ctx):
        used = ctx.robot.now() - start["t"]
        return min((t["budget_s"] + start["travel"]) * pace(ctx), used + left(ctx))

    def worth_starting(ctx):
        ok = left(ctx) >= (t.get("min_s", 20) + travel(ctx)) * pace(ctx)
        if not ok:
            ctx.log(f"{name}: skipped, {left(ctx):.0f} s left")
        return ok

    def report(ok):
        def f(ctx):
            ctx.bb.setdefault("results", {})[name] = ok
            ctx.log(
                f"=== {name}: {'done' if ok else 'FAILED'} at {ctx.robot.now() - ctx.bb['t0']:.0f} s"
            )
            return True

        return f

    return Selector(
        name,
        [
            Sequence(
                f"{name} run",
                [
                    Action(f"{name}: time?", worth_starting),
                    Action(f"{name}: begin", begin),
                    Timeout(f"{name} budget", body, seconds_fn=budget),
                    Action(f"{name}: ok", report(True)),
                ],
            ),
            Action(f"{name}: failed", report(False)),
        ],
    )


def build(cfg: dict):
    m = cfg["mission"]
    tasks = [task_node(t, m) for t in m["tasks"]]
    return Sequence(
        "mission",
        [
            ForceSuccess("dive", Depth("dive", m["start_depth"])),
            *tasks,
        ],
    )


def course_prior(course: dict, start_odom: Pose) -> dict[str, Pose]:
    """Course map (course frame, start pose given) -> poses in odom."""
    s = course["start"]
    start_c = Pose(s["x"], s["y"], 0.0, math.radians(s.get("yaw_deg", 0.0)))
    out = {}
    for area, a in course.get("areas", {}).items():
        p = Pose(a["x"], a["y"], a.get("z", 1.0), math.radians(a.get("yaw_deg", 0.0)))
        loc = start_c.to_local(p)
        o = start_odom.compose(loc)
        o.z = p.z
        out[area] = o
    return out


class Mission:
    def __init__(self, robot, cfg: dict, course: dict | None = None):
        if errors := check(cfg)[0]:
            raise ValueError("mission file:\n  " + "\n  ".join(errors))
        self.robot, self.cfg = robot, cfg
        self.world = ESTIMATORS[cfg["world"].get("estimator", "kalman")](cfg)
        self.ctx = Ctx(robot, self.world, cfg)
        self.ctx.bb["role"] = cfg["mission"]["role"]
        self.tree = build(cfg)
        self.course = course
        self.started = False
        self.next_fit = 0.0
        self.status = Status.RUNNING

    def step(self) -> Status:
        r = self.robot
        if not self.started:
            self.started = True
            self.ctx.bb["t0"] = r.now()
            self.ctx.bb["start"] = r.pose()
            if self.course:
                self.world.set_prior(course_prior(self.course, r.pose()), r.pose())
        for t, dets in r.poll_detections():
            self.world.add(dets, t)
        if r.now() >= self.next_fit:
            self.world.refit_prior()
            self.next_fit = r.now() + 1.0
        if self.status is Status.RUNNING:
            self.status = self.tree.tick(self.ctx)
        return self.status

    def render(self) -> str:
        return render(self.tree)
