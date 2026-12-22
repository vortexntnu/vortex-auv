"""Other ways to drive a slalom row, to compare with ours in the mock.

Only the driving differs: every method gets the same row geometry from the
same world model. Each returns the steps for one row. Test code, not used by
the mission (python3 -m vortex_autonomy.mock.slalom).
"""

import math

import numpy as np

from ..bt import Node, Sequence, Status, Wait
from ..geometry import Pose
from ..skills import GoTo, Measure, Turn, WaitUntil
from ..tasks import ROW_MOVES, right_of


def _at(c, n, along, z, yaw=0.0):
    return Pose(
        c[0] + n[0] * along, c[1] + n[1] * along, z, math.atan2(n[1], n[0]) + yaw
    )


def _z(p, ctx):
    return p.get("depth", ctx.robot.pose().z)


def _keep(name, plane):
    """The plan as it was when first asked for (map locked while passing)."""

    def f(ctx):
        k = f"{name}_locked{ctx.bb[f'{name}_count']}"
        if k not in ctx.bb and (got := plane(ctx)) is not None:
            ctx.bb[k] = got
        return ctx.bb.get(k)

    return f


def _views(name, plane, p, back, sides):
    """Look at the row from points beside each other."""

    def at(side):
        def f(ctx):
            got = plane(ctx)
            if got is None:
                return None
            r, (c, n) = ctx.robot.pose(), got
            d = min(back, max(0.6, float(np.dot(c[:2] - np.array(r.xy()), n))))
            q = _at(c, n, -d, _z(p, ctx))
            s = right_of(n) * side
            return Pose(q.x + s[0], q.y + s[1], q.z, q.yaw - math.atan2(side, 3.0))

        return f

    return [
        Sequence(
            f"{name}: view {s:+.1f}",
            [
                GoTo(f"{name}: to view", at(s), tol=0.3, yaw_tol=0.2),
                Wait(f"{name}: look", 3.0),
            ],
        )
        for s in sides
    ]


def three_points(name, p, current, plane):
    """Before, in and after the row, the map locked, 2 s stop at each."""
    lock = _keep(name, plane)
    out = [Measure(f"{name}: measure row", current, seconds=3.0, stay_m=3.5)]
    for a in (-0.75, 0.0, 0.375):
        out += [
            GoTo(
                f"{name}: point {a}",
                lambda c, a=a: (g := lock(c)) and _at(*g, a, _z(p, c)),
                tol=0.25,
                yaw_tol=0.15,
                avoid=False,
            ),
            Wait(f"{name}: stop", 2.0),
        ]
    return out


def midpoint_slow(name, p, current, plane):
    """Views from both sides, turn to the gap's midpoint, drive to it, stop 1 s."""
    lock = _keep(name, plane)

    def face(ctx):
        c, _ = lock(ctx)
        r = ctx.robot.pose()
        return math.atan2(c[1] - r.y, c[0] - r.x)

    return [
        *_views(name, plane, p, 2.0, (-1.0, 1.0)),
        Turn(f"{name}: face gap", face),
        GoTo(
            f"{name}: midpoint",
            lambda c: c.robot.pose() and _with_yaw(lock(c), c, p, face),
            tol=0.1,
            yaw_tol=0.1,
            hold=1.0,
            avoid=False,
        ),
    ]


def _with_yaw(g, ctx, p, face):
    r = ctx.robot.pose()
    c = g[0]
    yaw = face(ctx) if math.hypot(c[0] - r.x, c[1] - r.y) > 0.6 else r.yaw
    return Pose(c[0], c[1], _z(p, ctx), yaw)


def midpoint_direct(name, p, current, plane):
    """Straight to the midpoint of the gap, loose tolerance, turned 10 deg inward."""

    def f(ctx):
        g = plane(ctx)
        if g is None:
            return None
        inward = math.radians(10) * (
            1 if ctx.bb.get("divider_side", "right") == "right" else -1
        )
        return _at(*g, 0.0, _z(p, ctx), inward)

    return [GoTo(f"{name}: midpoint", f, tol=0.3, yaw_tol=0.2, hold=0.5, avoid=False)]


def midpoint_precise(name, p, current, plane):
    """Three views, then the midpoint with a tight tolerance and a 5 s stop."""
    lock = _keep(name, plane)
    return [
        *_views(name, plane, p, 2.0, (0.0, -0.6, 0.6)),
        GoTo(
            f"{name}: midpoint",
            lambda c: (g := lock(c)) and _at(*g, 0.0, _z(p, c)),
            tol=0.1,
            yaw_tol=0.1,
            hold=5.0,
            avoid=False,
        ),
    ]


def stop_measure_freeze(name, p, current, plane):
    """Look 3 s from 2 m, then 0.5 m before / centre / 0.5 m after; the plan
    is only changed for a shift over 0.15 m and never within 0.8 m.
    """

    def f(ctx):
        k = f"{name}_plan{ctx.bb[f'{name}_count']}"
        old, new, r = ctx.bb.get(k), plane(ctx), np.array(ctx.robot.pose().xy())
        if old is None or (
            new is not None
            and np.linalg.norm(new[0][:2] - old[0][:2]) > 0.15
            and np.linalg.norm(old[0][:2] - r) > 0.8
        ):
            ctx.bb[k] = new
        g = ctx.bb[k]
        return g and [_at(*g, a, _z(p, ctx)) for a in (-0.5, 0.0, 0.5)]

    return [
        Measure(f"{name}: measure row", current, max_std=0.01, seconds=3.0, stay_m=2.0),
        GoTo(f"{name}: through", f, tol=0.2, avoid=False),
    ]


def short_line(name, p, current, plane):
    """Line up well 0.4 m before the gap, then 0.4 m past it."""
    lock = _keep(name, plane)
    return [
        Measure(f"{name}: measure row", current, seconds=3.0, stay_m=3.5),
        GoTo(
            f"{name}: line up",
            lambda c: (g := lock(c)) and _at(*g, -0.4, _z(p, c)),
            tol=0.1,
            yaw_tol=0.1,
            avoid=False,
        ),
        GoTo(
            f"{name}: through",
            lambda c: (g := lock(c)) and _at(*g, 0.4, _z(p, c)),
            tol=0.2,
            avoid=False,
        ),
    ]


class PushAway(Node):
    """To a point past the gap in 1 m steps, pushed away from every post
    closer than 0.69 m (potential field).
    """

    def __init__(self, name, p, plane):
        super().__init__(name)
        self.p, self.plane = p, plane

    def on_start(self, ctx):
        self.next, self.end = 0.0, ctx.robot.now() + 60.0

    def update(self, ctx):
        g = self.plane(ctx)
        if g is None or ctx.robot.now() > self.end:
            return Status.FAILURE
        c, n = g
        r = np.array(ctx.robot.pose().xy())
        along = float(np.dot(r - c[:2], n))
        if along > 0.4:
            return Status.SUCCESS
        if ctx.robot.now() >= self.next:
            self.next = ctx.robot.now() + 0.5
            lateral = abs(np.dot(r - c[:2], right_of(n)))
            aim = c[:2] + n * (0.6 if lateral < 0.25 or along > -0.3 else -0.5)
            d = aim - r
            step = d * min(1.0, 1.0 / max(np.linalg.norm(d), 1e-6))
            for cls in (self.p["centre"], self.p["side"]):
                for tr in ctx.world.get(cls):
                    away = r - tr.pos[:2]
                    q = max(np.linalg.norm(away), 0.05)
                    if q < 0.69:
                        step = step + away / q * 5.0 * 0.1 * (1 / q - 1 / 0.69)
            t = _at((r + step), n, 0.0, _z(self.p, ctx))
            ctx.robot.goto([t], 0.02, 0.1, 0.0)
        return Status.RUNNING


def push_away(name, p, current, plane):
    return [
        Measure(f"{name}: measure row", current, seconds=3.0, stay_m=3.5),
        PushAway(f"{name}: field", p, plane),
    ]


def dead_reckoning(name, p, current, plane):
    """Line up with the first row, then straight on for all rows, no looking."""
    lock = _keep(name, plane)

    def done(ctx):
        ctx.bb[f"{name}_count"] = p["max_rows"]
        return True

    n = p["max_rows"]
    return [
        Measure(f"{name}: measure row", current, seconds=3.0, stay_m=3.5),
        GoTo(
            f"{name}: blind",
            lambda c: (g := lock(c))
            and [_at(*g, a, _z(p, c)) for a in (-1.0, 0.6 + 2.5 * (n - 1))],
            avoid=False,
        ),
        WaitUntil(f"{name}: all rows", done, 1.0),
    ]


def live_gap(name, p, current, plane):
    """Steer on the gap as seen now, all the way through (visual servoing on
    the map's latest estimate), without lining up first.
    """
    return [
        GoTo(
            f"{name}: servo",
            lambda c: (g := plane(c)) and _at(*g, 0.5, _z(p, c)),
            tol=0.2,
            retarget_m=0.03,
            avoid=False,
        )
    ]


ROW_MOVES.update(
    {
        f.__name__: f
        for f in (
            three_points,
            midpoint_slow,
            midpoint_direct,
            midpoint_precise,
            stop_measure_freeze,
            short_line,
            push_away,
            dead_reckoning,
            live_gap,
        )
    }
)
