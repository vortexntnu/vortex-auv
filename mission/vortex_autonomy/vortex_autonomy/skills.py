"""Skills: the lego blocks every task is built from.

A skill only knows classes, geometry from the config (camera, tools, object
sizes) and what the world model has seen. Nothing here knows about a
specific task or course.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from .bt import ForceSuccess, Node, Sequence, Status, Wait
from .geometry import Pose, wrap
from .route import obstacles, route
from .world import Track


class Ctx:
    """Everything a node may use."""

    def __init__(self, robot, world, cfg):
        self.robot, self.world, self.cfg = robot, world, cfg
        self.bb: dict = {}  # blackboard: mission state shared between tasks
        self.events: list[tuple[float, str]] = []

    def log(self, msg: str):
        self.events.append((self.robot.now(), msg))
        self.robot.log(msg)

    @property
    def vehicle(self):
        return self.cfg["vehicle"]


def with_role(ctx, items) -> list[str]:
    """Class names may contain {role}: filled in with the role chosen now."""
    role = ctx.bb.get("role", ctx.cfg["mission"]["role"])
    return [s.format(role=role) for s in items]


# ------------------------------------------------------------------ geometry
def facing(frm: Pose, to: Pose) -> float:
    return math.atan2(to.y - frm.y, to.x - frm.x)


def normal_toward(tr: Track, ctx) -> np.ndarray:
    """Unit xy normal of a flat object, pointing from the robot's side through it."""
    robot = ctx.robot.pose()
    yaw = ctx.world.direction(tr, robot)
    n = np.array([math.cos(yaw), math.sin(yaw)])
    if np.dot(n, tr.pos[:2] - np.array(robot.xy())) < 0:
        n = -n
    return n


def tool_pose(target: np.ndarray, yaw: float, tool: str, cfg) -> Pose:
    """Vehicle pose that puts ``tool`` (body offset) on ``target`` with heading yaw."""
    off = cfg["vehicle"]["tools"][tool]["offset"]
    return Pose(*target, yaw).compose(Pose(-off[0], -off[1], -off[2], 0.0))


SURFACE = -1.0  # asks for the surface; every other depth is kept inside the limits


def clamp_depth(z: float, cfg) -> float:
    lim = cfg["vehicle"]
    if z == SURFACE:
        return 0.0
    return min(max(z, lim["min_depth"]), lim["max_depth"])


# --------------------------------------------------------------------- moves
class GoTo(Node):
    """Drive through poses from target_fn(ctx) -> Pose | [Pose] | None.

    The target is re-read every second while driving, so a target that is
    still being refined by new detections is followed live (the waypoint
    manager retargets without stopping). Legs are routed around props
    already seen (route.py); ``free_last`` leaves the last leg straight
    (crossing between poles is the point of that leg).
    """

    def __init__(
        self,
        name,
        target_fn,
        tol=None,
        yaw_tol=None,
        hold=0.0,
        retarget_m=0.25,
        avoid=True,
        free_last=False,
        enough=None,
    ):
        super().__init__(name)
        self.enough = enough  # done early, still moving, when this holds: the next move takes over
        self.target_fn = target_fn
        self.tol, self.yaw_tol, self.hold, self.retarget_m = (
            tol,
            yaw_tol,
            hold,
            retarget_m,
        )
        self.avoid, self.free_last = avoid, free_last
        self.legs: list[Pose] = []  # what target_fn asked for
        self.leg_of: list[int] = []  # for each pose sent: which leg it belongs to
        self.next_check = 0.0

    def _legs(self, ctx):
        t = self.target_fn(ctx)
        if t is None:
            return None
        legs = t if isinstance(t, list) else [t]
        for p in legs:
            p.z = clamp_depth(p.z, ctx.cfg)
        return legs

    def _send(self, ctx, legs, first=0):
        """Send legs[first:], routed around obstacles from where we are."""
        obs = obstacles(ctx) if self.avoid else []
        at, sent, leg_of = ctx.robot.pose(), [], []
        for i in range(first, len(legs)):
            last = i == len(legs) - 1
            seg = (
                [legs[i]]
                if (not obs or (self.free_last and last))
                else route(at, legs[i], obs)
            )
            sent += seg
            leg_of += [i] * len(seg)
            at = legs[i]
        self.legs, self.leg_of = legs, leg_of
        v = ctx.vehicle
        ctx.robot.goto(
            sent,
            self.tol or v["pos_tol"],
            self.yaw_tol or v["yaw_tol"],
            self.hold,
            ctx.cfg["moves"].get("pass_tol_m", 0.35),
        )
        return sent

    def on_start(self, ctx):
        self.legs, self.backing = [], 0.0
        legs = self._legs(ctx)
        if not legs:
            return
        sent = self._send(ctx, legs)
        self.t0, self.nominal = (
            ctx.robot.now(),
            self._left(ctx, sent)[0] / ctx.vehicle["speed"] + 5.0,
        )
        self.sent, self.best, self.t_best = sent, None, self.t0
        self.next_check = self.t0 + 1.0

    @staticmethod
    def _left(ctx, sent):
        """What is left of the move: metres along the legs, and heading [rad]."""
        at = ctx.robot.pose()
        turn, path = abs(wrap(sent[0].yaw - at.yaw)), 0.0
        for p in sent:
            path, at = path + at.dist(p), p
        return path, turn

    def _stuck(self, ctx):
        """No progress for a while. Not a guessed duration: a slow vehicle that
        still gets closer is fine, a fast one that stands still is not.
        """
        left = (
            ctx.robot.nav_index(),
            *self._left(
                ctx, self.sent[min(ctx.robot.nav_index(), len(self.sent) - 1) :]
            ),
        )
        b = self.best
        if (
            b is None
            or left[0] != b[0]
            or left[1] < 0.95 * b[1] - 0.005
            or left[2] < 0.95 * b[2] - 0.005
        ):
            self.best = (
                left
                if b is None or left[0] != b[0]
                else (left[0], min(left[1], b[1]), min(left[2], b[2]))
            )
            self.t_best = ctx.robot.now()
        return ctx.robot.now() - self.t_best > ctx.vehicle["stuck_s"] + self.hold

    def update(self, ctx):
        if not self.legs:
            ctx.log(f"{self.name}: no target")
            return Status.FAILURE
        if self.backing:  # out the way we came, then this move has failed
            over = ctx.robot.nav_state() != "running" or ctx.robot.now() > self.backing
            return Status.FAILURE if over else Status.RUNNING
        if self.enough and self.enough(ctx):
            return Status.SUCCESS
        trail, at = ctx.bb.setdefault("trail", []), ctx.robot.pose()
        if not trail or trail[-1].dist(at) > 0.1:
            trail.append(at)
            del trail[:-50]
        st = ctx.robot.nav_state()
        if st == "succeeded":
            # how much slower than its cruise speed the vehicle really moves; task budgets use it
            k = (ctx.robot.now() - self.t0 - self.hold) / self.nominal
            ctx.bb["pace"] = max(
                1.0, k if "pace" not in ctx.bb else 0.7 * ctx.bb["pace"] + 0.3 * k
            )
            return self._verify(ctx)
        if st == "failed" or self._stuck(ctx):
            ctx.log(
                f"{self.name}: move failed ({'no progress' if st == 'running' else st})"
            )
            return self._back_out(ctx, trail, at) if st == "running" else Status.FAILURE
        if ctx.robot.now() >= self.next_check and ctx.cfg["moves"].get(
            "live_retarget", True
        ):
            self.next_check = ctx.robot.now() + 1.0
            new = self._legs(ctx)
            if new and len(new) == len(self.legs):
                i = self.leg_of[min(ctx.robot.nav_index(), len(self.leg_of) - 1)]
                if any(
                    a.dist(b) > self.retarget_m or abs(wrap(a.yaw - b.yaw)) > 0.15
                    for a, b in zip(new[i:], self.legs[i:])
                ):
                    self.sent, self.best = self._send(ctx, new, i), None
                    self.legs = new
        return Status.RUNNING

    def _back_out(self, ctx, trail, at):
        """Something may hold us: the way we came was free, so go 0.8 m back along it."""
        way = [at]
        while trail and at.dist(way[-1]) < 0.8:
            way.append(trail.pop())
        way = [p.with_(yaw=at.yaw) for p in way[1:]]
        if not way:
            return Status.FAILURE
        ctx.robot.goto(way[::3] + [way[-1]], 0.2, 0.3, 0.0, 0.2)
        self.backing = ctx.robot.now() + 10.0
        return Status.RUNNING

    def _verify(self, ctx) -> Status:
        """The move is done; is what it was for?"""
        return Status.SUCCESS

    def on_stop(self, ctx, status):
        if status is None:
            ctx.robot.cancel()


def Depth(name, z, **kw):
    return GoTo(name, lambda ctx: ctx.robot.pose().with_(z=z), **kw)


def Turn(name, yaw_fn):
    return GoTo(name, lambda ctx: ctx.robot.pose().with_(yaw=yaw_fn(ctx)))


class Spin(Node):
    """Full turns in place, in 120 degree steps."""

    def __init__(self, name, turns_fn):
        super().__init__(name)
        self.turns_fn, self.steps, self.done, self.mv = turns_fn, 0, 0, None

    def on_start(self, ctx):
        self.steps, self.done = int(round(self.turns_fn(ctx) * 3)), 0
        self.mv = None

    def update(self, ctx):
        while self.done < self.steps:
            if self.mv is None:
                yaw = wrap(ctx.robot.pose().yaw + math.radians(120))
                self.mv = Turn(f"{self.name} step", lambda c, y=yaw: y)
            s = self.mv.tick(ctx)
            if s is Status.RUNNING:
                return s
            self.mv = None
            if s is Status.FAILURE:
                return s
            self.done += 1
        return Status.SUCCESS

    def on_stop(self, ctx, status):
        if self.mv:
            self.mv.halt(ctx)


# -------------------------------------------------------------------- search
def view_pose(tr_pose: Pose, robot: Pose, cls_cfg: dict, cfg, yaw_known: bool) -> Pose:
    """Where to look at an object from: in front of it (front camera) or above it."""
    if cls_cfg.get("camera", "front") == "down":
        alt = cfg["vehicle"]["cameras"]["down"]["view_altitude"]
        return Pose(tr_pose.x, tr_pose.y, tr_pose.z - alt, robot.yaw)
    d = cls_cfg.get("view_distance", 2.5)
    if yaw_known:
        n = np.array([math.cos(tr_pose.yaw), math.sin(tr_pose.yaw)])
        if np.dot(n, [tr_pose.x - robot.x, tr_pose.y - robot.y]) < 0:
            n = -n
        p = np.array([tr_pose.x, tr_pose.y]) - n * d
    else:
        b = facing(robot, tr_pose)
        p = np.array([tr_pose.x - d * math.cos(b), tr_pose.y - d * math.sin(b)])
    v = Pose(p[0], p[1], tr_pose.z, 0.0)
    v.yaw = facing(v, tr_pose)
    return v


class Find(Node):
    """Succeeds as soon as ``found(ctx)``; otherwise searches where the area
    most likely is: look from a view point, sweep the heading, then circle it
    (front camera) or fly a square spiral over it (down camera).
    """

    def __init__(self, name, area, classes, found=None, search_depth=None):
        super().__init__(name)
        self.area, self.classes = area, classes
        self.found = found or (
            lambda ctx: bool(ctx.world.get_any(with_role(ctx, classes)))
        )
        self.search_depth = search_depth
        self.points: list[Pose] = []
        self.mv = None

    def _plan(self, ctx) -> list[Pose]:
        r = ctx.robot.pose()
        cc = ctx.world.classes[with_role(ctx, self.classes)[0]]
        cam = cc.get("camera", "front")
        guess = ctx.world.area_guess(self.area)
        if guess is None:  # no map: look ahead
            guess = r.compose(Pose(ctx.cfg["search"]["no_map_ahead_m"], 0, 0, 0)).with_(
                z=r.z
            )
        z = (
            self.search_depth
            if self.search_depth is not None
            else (
                guess.z
                if cam == "front"
                else guess.z - ctx.vehicle["cameras"]["down"]["view_altitude"]
            )
        )
        pts = []
        if cam == "down":
            step = ctx.cfg["search"]["down_spacing_m"]
            yaw = facing(r, guess) if r.dist_xy(guess) > 0.5 else r.yaw
            x = y = 0.0
            legs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
            pts.append(Pose(guess.x, guess.y, z, yaw))
            n = 1
            k = 0
            while len(pts) < ctx.cfg["search"]["down_points"]:
                for _ in range(2):
                    dx, dy = legs[k % 4]
                    x, y = x + dx * n * step, y + dy * n * step
                    pts.append(
                        Pose(guess.x, guess.y, z, yaw)
                        .compose(Pose(x, y, 0, 0))
                        .with_(yaw=yaw)
                    )
                    k += 1
                n += 1
            return pts
        d = cc.get("view_distance", 2.5) + ctx.cfg["search"]["front_extra_m"]
        b = facing(r, guess) if r.dist_xy(guess) > 0.5 else r.yaw
        base = Pose(guess.x - d * math.cos(b), guess.y - d * math.sin(b), z, b)
        if r.dist_xy(guess) < d:  # already close: look from here
            base = r.with_(z=z, yaw=b)
        pts.append(base)
        for a in ctx.cfg["search"]["sweep_deg"]:
            pts.append(base.with_(yaw=wrap(b + math.radians(a))))
        for k in ctx.cfg["search"]["circle_deg"]:  # circle the guess, nearer side first
            a = b + math.pi + math.radians(k)
            p = Pose(guess.x + d * math.cos(a), guess.y + d * math.sin(a), z, 0)
            p.yaw = facing(p, guess)
            pts.append(p)
        return pts

    def on_start(self, ctx):
        self.points = [] if self.found(ctx) else self._plan(ctx)
        # looked at the spot itself first, only then around it
        self.far = (
            len(ctx.cfg["search"]["circle_deg"])
            if len(self.points) > len(ctx.cfg["search"]["circle_deg"])
            else 0
        )
        self.mv = None

    def update(self, ctx):
        if self.found(ctx):
            return Status.SUCCESS
        while True:
            if self.mv is None:
                if (
                    len(self.points) in (0, self.far)
                    and self.area not in ctx.world.map_wrong
                ):
                    if ctx.world.distrust_map(self.area):
                        ctx.log(
                            f"{self.name}: not where the map says, using what was seen elsewhere"
                        )
                    if self.found(ctx):
                        return Status.SUCCESS
                if not self.points:
                    ctx.log(f"{self.name}: not found")
                    return Status.FAILURE
                p = self.points.pop(0)
                self.mv = GoTo(
                    f"{self.name} look",
                    lambda c, p=p: p,
                    tol=0.5,
                    yaw_tol=0.3,
                    hold=1.0,
                )
            s = self.mv.tick(ctx)
            if s is Status.RUNNING:
                return s
            self.mv = None  # reached or failed: next look point

    def on_stop(self, ctx, status):
        if self.mv:
            self.mv.halt(ctx)
            self.mv = None


class WaitUntil(Node):
    def __init__(self, name, cond, seconds):
        super().__init__(name)
        self.cond, self.seconds, self.end = cond, seconds, 0.0

    def on_start(self, ctx):
        self.end = ctx.robot.now() + self.seconds

    def update(self, ctx):
        if self.cond(ctx):
            return Status.SUCCESS
        return Status.FAILURE if ctx.robot.now() > self.end else Status.RUNNING


def Measure(name, pick, max_std=None, seconds=8.0, stay_m=0.0, flow=False):
    """Look at an object from a good view point until its estimate settles.
    Never fails just because it stays a bit noisy: the next move uses the
    best estimate anyway. stay_m: already closer than this, only turn to it
    (backing off to the view point could lead into props just passed).
    flow: do not stop for an object that is measured well already. Only when its
    position is all that matters: what hangs next to it may not be seen yet.
    """

    def target(ctx):
        tr = pick(ctx)
        if tr is None:
            return None
        cc = ctx.world.classes[tr.cls]
        r = ctx.robot.pose()
        if r.dist_xy(tr.pose) < stay_m:
            return r.with_(z=tr.pose.z, yaw=facing(r, tr.pose))
        return view_pose(tr.pose, ctx.robot.pose(), cc, ctx.cfg, tr.yaw is not None)

    def settled(ctx):
        tr = pick(ctx)
        lim = max_std or ctx.cfg["world"]["measure_std_m"]
        return tr is not None and tr.std() < lim

    def settle(ctx):
        fixed = ctx.cfg["moves"].get(
            "stabilize_s"
        )  # a fixed wait instead of "until settled"
        return ForceSuccess(
            f"{name}: settle",
            Wait(f"{name}: stabilize", fixed)
            if fixed
            else WaitUntil(f"{name}: std", settled, seconds),
        )

    def seen_well(ctx):
        """Settled already, seen just now and from no further than the view point."""
        tr, r = pick(ctx), ctx.robot.pose()
        near = (
            max(ctx.world.classes[tr.cls].get("view_distance", 2.5), stay_m) + 0.4
            if tr
            else 0.0
        )
        return (
            settled(ctx)
            and r.dist_xy(tr.pose) < near
            and any(ctx.robot.now() - q[0] < 1.0 for q in tr.recent)
        )

    from .bt import Lazy

    return Sequence(
        name,
        [
            GoTo(
                f"{name}: view",
                target,
                tol=0.4,
                yaw_tol=0.2,
                enough=seen_well if flow else None,
            ),
            Lazy(f"{name}: settle", settle),
        ],
    )


# ---------------------------------------------------------------- task moves
def run_out(ctx):
    """How much further to aim so the waypoint manager does not brake at the
    plane. The smooth path needs none, and it would end too near the next row.
    """
    m = ctx.cfg["moves"]
    return 0.0 if m.get("motion") == "path" else m.get("run_out_m", 0.0)


class PassThrough(GoTo):
    """Cross a plane (gate half, slalom row) along its normal: line up in front
    of it first, then drive straight through. pick(ctx) -> (centre xyz, unit
    normal xy) or None. The crossing direction is fixed when the move starts,
    so it never turns back once the vehicle is past the plane.

    toward_fn(ctx) -> Pose: cross in the direction of this point (return home
    through the gate). If the vehicle starts on the wrong side, it first goes
    around the end of the obstacle (half width ``span``), in straight legs.
    """

    def __init__(
        self,
        name,
        pick,
        depth_fn=None,
        lateral_fn=None,
        before=None,
        after=None,
        toward_fn=None,
        span=3.0,
    ):
        # tol: done means the hull is clear of the plane, not just near the last point
        super().__init__(
            name,
            self._legs_for,
            tol=0.1,
            retarget_m=0.2,
            free_last=True,
            enough=self._through,
        )
        self.pick, self.depth_fn, self.lateral_fn = pick, depth_fn, lateral_fn
        self.before, self.after = before, after
        self.toward_fn, self.span = toward_fn, span
        self.dir = None
        self.around = (
            0.0  # 0: no detour, else side (+1 right / -1 left of the crossing)
        )

    def on_start(self, ctx):
        self.dir, self.around, self.end = None, 0.0, None
        super().on_start(ctx)

    def _through(self, ctx):
        """Far enough past the plane. The last point lies ``run_out_m`` further
        on, so the vehicle does not brake for it: the next move takes over.
        """
        i = self.leg_of[min(ctx.robot.nav_index(), len(self.leg_of) - 1)]
        return (
            i == len(self.legs) - 1
            and np.dot(np.array(ctx.robot.pose().xy()) - self.end, self.dir) > -0.1
        )

    def _verify(self, ctx):
        got = self.pick(ctx)
        if got is None:
            return Status.SUCCESS
        n = got[1] if np.dot(got[1], self.dir) > 0 else -np.array(got[1])
        if np.dot(np.array(ctx.robot.pose().xy()) - np.array(got[0])[:2], n) > 0.0:
            return Status.SUCCESS
        ctx.log(
            f"{self.name}: not through"
        )  # the plane turned out to be somewhere else
        return Status.FAILURE

    def _legs_for(self, ctx):
        got = self.pick(ctx)
        if got is None:
            return None
        c, n = got
        c, n = np.array(c, dtype=float), np.array(n, dtype=float)
        r = np.array(ctx.robot.pose().xy())
        if self.dir is None:
            if self.toward_fn:
                tw = self.toward_fn(ctx)
                if np.dot(n, np.array(tw.xy()) - c[:2]) < 0:
                    n = -n
                if np.dot(r - c[:2], n) > 0:  # already past the plane: go around
                    self.around = 1.0 if np.dot(r - c[:2], [-n[1], n[0]]) > 0 else -1.0
            elif np.dot(n, c[:2] - r) < 0:
                n = -n
            self.dir = n
        elif np.dot(n, self.dir) < 0:
            n = -n
        if self.lateral_fn:
            c[:2] += np.array([-n[1], n[0]]) * self.lateral_fn(ctx)
        z = self.depth_fn(ctx) if self.depth_fn else c[2]
        b = self.before if self.before is not None else ctx.cfg["moves"]["line_up_m"]
        a = self.after if self.after is not None else ctx.cfg["moves"]["pass_after_m"]
        yaw = math.atan2(n[1], n[0])
        self.end = c[:2] + n * a
        a += run_out(ctx)
        legs = [
            Pose(c[0] - n[0] * b, c[1] - n[1] * b, z, yaw),
            Pose(c[0] + n[0] * a, c[1] + n[1] * a, z, yaw),
        ]
        if self.around:
            side = np.array([-n[1], n[0]]) * self.around * (self.span + 1.0)
            back = math.atan2(-n[1], -n[0])
            v1 = c[:2] + side + n * a
            v2 = c[:2] + side - n * b
            legs = [Pose(v1[0], v1[1], z, back), Pose(v2[0], v2[1], z, back), *legs]
        return legs


class Actuate(Node):
    def __init__(self, name, actuator):
        super().__init__(name)
        self.actuator = actuator

    def update(self, ctx):
        ok = ctx.robot.actuate(self.actuator)
        ctx.log(f"{self.name}: {self.actuator} {'ok' if ok else 'FAILED'}")
        return Status.SUCCESS if ok else Status.FAILURE


class Aim(Node):
    """Stand still, look, follow, act.

    1. ``aim_look_s`` of new detections from right here. Their median is the
       target: older views from further away no longer count. They also say
       what it is: something else than asked for, and the aim fails. From then
       on the target is the median of the last ``aim_look_s``, because the
       odometry drifts while the vehicle aims. Out of view, the last one stays.
    2. Go where that puts the tool, plus the error the controller settles with
       (its reference minus the vehicle, averaged). The reference is compared,
       not the goal, so a slow reference filter is not mistaken for an error.
    3. Act when the tool points at the target and the vehicle is nearly still.
       What counts as "at" starts at ``aim_miss_m`` and opens up to what the
       target has room for. Not there after ``aim_max_s``: fail, so the caller
       can back off and line up again.
    """

    AVERAGE_S = 3.0  # the vehicle sways, only the mean is a steady error

    def __init__(self, name, pick, tool, target_fn):
        super().__init__(name)
        self.pick, self.tool, self.target_fn = pick, tool, target_fn

    def on_start(self, ctx):
        self.t0 = ctx.robot.now()
        self.at = None  # the locked target
        self.err = []  # (t, reference - vehicle)
        self.last = None

    def _lock(self, ctx, tr) -> bool:
        """False when, seen from here, it is not the target after all."""
        m, wait = ctx.cfg["moves"], ctx.robot.now() - self.t0
        near = [q for q in tr.recent if q[0] >= self.t0]
        seen = [q[1] for q in near]
        if wait < m["aim_look_s"] or (len(seen) < 8 and wait < 3 * m["aim_look_s"]):
            return True
        if len(seen) >= 8:
            was = tr.cls
            ctx.world.recount(tr, [q[2] for q in near])
            if self.pick(ctx) is not tr:
                ctx.log(f"{self.name}: from here it is a {tr.cls}, not a {was}")
                return False
        self.at = np.median(seen, axis=0) if len(seen) >= 8 else tr.pos.copy()
        self.final = tool_goal(ctx, tr, self.at, self.tool, self.target_fn)
        ctx.bb["aim"] = (
            self.tool,
            self.at,
            tr.cls,
        )  # for logs and the mock's error split
        ctx.log(
            f"{self.name}: locked on ({self.at[0]:.3f},{self.at[1]:.3f},{self.at[2]:.3f}) from {len(seen)} detections"
        )
        self.t0 = self.t_sent = ctx.robot.now()
        self._send(ctx, np.zeros(3))
        return True

    def _follow(self, ctx, tr):
        now, look = ctx.robot.now(), ctx.cfg["moves"]["aim_look_s"]
        seen = [q[1] for q in tr.recent if now - q[0] < look] if tr else []
        if len(seen) < 8:
            return
        at = np.median(seen, axis=0)
        d = at - self.at
        g = self.final
        self.at, self.final = at, g.with_(x=g.x + d[0], y=g.y + d[1], z=g.z + d[2])
        ctx.bb["aim"] = (self.tool, self.at, tr.cls)
        self.moved = (
            np.linalg.norm(
                np.array([self.final.x, self.final.y, self.final.z]) - self.asked
            )
            > 0.01
        )

    def _send(self, ctx, e):
        self.sent, self.moved, self.t_moved = e, False, ctx.robot.now()
        g = self.final
        self.asked = np.array([g.x, g.y, g.z])
        ctx.robot.goto(
            [Pose(g.x + e[0], g.y + e[1], g.z + e[2], g.yaw)],
            0.03,
            0.05,
            ctx.cfg["moves"]["aim_max_s"],
        )

    def _miss(self, ctx, r):
        """How far beside the target the tool would hit, acting from pose r."""
        t = ctx.vehicle["tools"][self.tool]
        axis = -np.array(t["line_up"]) / np.linalg.norm(
            t["line_up"]
        )  # the way it acts, in the body
        b = r.to_local(Pose(*self.at, 0.0))
        d = np.array([b.x, b.y, b.z]) - np.array(t["offset"])
        d[2] -= t.get("sink", 0.0) * (d @ axis) ** 2
        return float(np.linalg.norm(d - axis * (d @ axis)))

    def update(self, ctx):
        tr, m, now, r = (
            self.pick(ctx),
            ctx.cfg["moves"],
            ctx.robot.now(),
            ctx.robot.pose(),
        )
        if self.at is None:
            if tr is None:
                return Status.FAILURE
            if not self._lock(ctx, tr):
                return Status.FAILURE
            self.last = (now, r)
            return Status.RUNNING
        self._follow(ctx, tr)
        ref = ctx.robot.reference()
        if ref is not None:
            self.err = [q for q in self.err if now - q[0] < self.AVERAGE_S] + [
                (now, np.array([ref.x - r.x, ref.y - r.y, ref.z - r.z]))
            ]
        if now - self.t_sent > self.AVERAGE_S and self.err:
            e = np.mean([q[1] for q in self.err], axis=0)
            self.t_sent = now
            if np.linalg.norm(e - self.sent) > 0.005 or self.moved:
                self._send(ctx, np.clip(e, -0.1, 0.1))
        elif self.moved and now - self.t_moved > 1.0:
            self._send(ctx, self.sent)
        dt = now - self.last[0]
        speed = r.dist(self.last[1]) / dt if dt > 0 else 1.0
        if dt > 0.4:
            self.last = (now, r)
        cls_r = ctx.world.classes[tr.cls].get("radius") if tr else None
        room = (
            cls_r - ctx.vehicle["tools"][self.tool].get("radius", 0.0) - 0.01
            if cls_r
            else 0.05
        )
        k = min(1.0, (now - self.t0) / m["aim_max_s"])
        off = self._miss(ctx, r)
        if speed < 0.05 and off < m["aim_miss_m"] + k * max(
            0.0, room - m["aim_miss_m"]
        ):
            ctx.log(
                f"{self.name}: aimed {off * 100:.1f} cm off after {now - self.t0:.0f} s, vehicle at"
                f" ({r.x:.3f},{r.y:.3f},{r.z:.3f},{math.degrees(r.yaw):.1f})"
            )
            return Status.SUCCESS
        if k >= 1.0:
            ctx.log(f"{self.name}: still {off * 100:.1f} cm off")
            return Status.FAILURE
        return Status.RUNNING


def tool_goal(ctx, tr, at, tool, target_fn):
    """Vehicle pose for using the tool on a target at ``at``."""
    xyz, yaw = target_fn(ctx, replace(tr, pos=np.array(at)))
    xyz = np.array(xyz, dtype=float)
    xyz[2] -= (
        ctx.vehicle["tools"][tool].get("sink", 0.0) * np.linalg.norm(xyz - at) ** 2
    )  # it sinks on the way
    return tool_pose(xyz, yaw, tool, ctx.cfg)


def UseTool(name, pick, tool, target_fn, settle_s=None):
    """Put a tool on a point given by target_fn(ctx, track) -> (xyz, yaw), hold
    still, then fire the tool's actuator. Lined up from a little way off first
    so the last move is short and straight.
    """

    def legs(ctx):
        tr = pick(ctx)
        if tr is None:
            return None
        final = tool_goal(ctx, tr, tr.pos, tool, target_fn)
        back = ctx.cfg["vehicle"]["tools"][tool].get("line_up", [0.0, 0.0, 0.0])
        return [final.compose(Pose(*back, 0.0)), final]

    return Sequence(
        name,
        [
            GoTo(f"{name}: line up", legs, tol=0.1, yaw_tol=0.08, retarget_m=0.05),
            Wait(f"{name}: settle", 2.0 if settle_s is None else settle_s),
            Aim(f"{name}: aim", pick, tool, target_fn),
            Actuate(f"{name}: fire", tool),  # the tool name is the actuator name
        ],
    )
