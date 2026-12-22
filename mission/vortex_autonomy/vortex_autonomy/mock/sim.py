"""Mock RoboSub: random courses, a vehicle with odometry drift, noisy cameras
and a judge that scores the run with the handbook's point table.

It runs the real mission tree in simulated time, ~100x faster than real
time, so a batch of courses answers "is this change better?" in a minute.
Everything uncertain is random per run: layout, start (coin flip), course
map error, detection noise/bias/misses/false hits, drift, role.
"""

from __future__ import annotations

import math
import random

import numpy as np

from ..geometry import Pose, wrap
from ..path_reference import PathReference
from ..world import Detection
from .elements import HULL_H, from_file, random_course, robosub


# ------------------------------------------------------------------- course
class Course:
    """Elements (mock/elements.py), plus what the run needs around them:
    start pose (coin flip), pool walls, decoys (props of a neighbouring
    course: visible and solid, never scored).
    """

    def __init__(self, d: dict, seed: int, decoys: bool = True):
        rng = random.Random(seed + 31337)
        self.elements = d["elements"]
        self.profile, self.flip, self.roles, self.gate = (
            d["profile"],
            d["flip"],
            d["roles"],
            d["gate"],
        )
        self.pool_depth = d["pool_depth"]
        g = self.gate.pose
        face_gate = g.yaw + rng.uniform(-0.1, 0.1)
        syaw = {
            "none": face_gate,
            "heads": face_gate + rng.choice([-1, 1]) * math.pi / 2,
            "tails": face_gate + math.pi,
        }[self.flip]
        self.start = Pose(0.0, 0.0, 0.0, wrap(syaw))
        self.decoys = []
        own = [o.pose for e in self.elements for o in e.objs if o.cam != "acoustic"]
        if decoys and rng.random() < 0.5:
            other = (robosub if self.profile == "robosub" else random_course)(
                seed + 100003
            )
            theirs = [
                o for e in other["elements"] for o in e.objs if o.cam != "acoustic"
            ]
            side = rng.choice([-1, 1])
            along = rng.uniform(-3, 3)
            for lat in np.arange(
                8.0, 60.0, 0.5
            ):  # the next lane over: 6 m clear of our props
                off = Pose(0, 0, 0, g.yaw).compose(Pose(along, side * lat, 0, 0))
                if (
                    min(
                        math.hypot(o.pose.x + off.x - p.x, o.pose.y + off.y - p.y)
                        for o in theirs
                        for p in own
                    )
                    > 6.0
                ):
                    break
            for o in theirs:
                o.pose = o.pose.with_(x=o.pose.x + off.x, y=o.pose.y + off.y)
                self.decoys.append(o)
        self.objs = [o for e in self.elements for o in e.objs] + self.decoys
        self.posts = [p for e in self.elements for p in e.posts]
        self.boxes = [b for e in self.elements for b in e.boxes]
        self.areas = {e.name: e.centre for e in self.elements}
        # pool walls 3 m around everything of this course
        xs = (
            [e.centre.x for e in self.elements]
            + [o.pose.x for o in self.decoys]
            + [0.0]
        )
        ys = (
            [e.centre.y for e in self.elements]
            + [o.pose.y for o in self.decoys]
            + [0.0]
        )
        pad = 3.0 + max(e.radius for e in self.elements)
        self.walls = (min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad)
        # class confusions: a label swapped for another of the same element
        self.confuse = {}
        for e in self.elements:
            cls = sorted({o.cls for o in e.objs if o.cam != "acoustic"})
            for c in cls:
                alt = [x for x in cls if x != c and x.split("_")[0] == c.split("_")[0]]
                if e.kind == "rows":
                    alt = [x for x in cls if x != c]
                if alt:
                    self.confuse[c] = alt


def make_course(seed: int, profile: str = "robosub", decoys: bool = True) -> Course:
    """profile: robosub, random, or a course file (.yaml)."""
    if profile.endswith(".yaml"):
        return Course(from_file(profile, seed), seed, decoys=False)
    return Course(
        (robosub if profile == "robosub" else random_course)(seed), seed, decoys
    )


def drawn_map(
    course: Course, seed: int, sigma=1.0, rot_deg=5.0, none=False
) -> dict | None:
    """The map a team member would sketch from the deck: right order, each
    area off by ~sigma, the whole sketch a little rotated.
    """
    if none:
        return None
    rng = random.Random(seed + 7777)
    th = math.radians(rng.gauss(0, rot_deg))
    c, s = math.cos(th), math.sin(th)
    areas = {}
    for k, p in course.areas.items():
        x, y = (
            c * p.x - s * p.y + rng.gauss(0, sigma),
            s * p.x + c * p.y + rng.gauss(0, sigma),
        )
        areas[k] = {"x": x, "y": y, "z": p.z, "yaw_deg": math.degrees(p.yaw)}
    st = course.start
    return {
        "start": {
            "x": st.x,
            "y": st.y,
            "yaw_deg": math.degrees(st.yaw + rng.gauss(0, math.radians(4))),
        },
        "areas": areas,
    }


# ------------------------------------------------------------------ vehicle
class MockRobot:
    """Implements the Robot interface the mission uses (see ros_robot.py)."""

    def __init__(
        self,
        course: Course,
        seed: int,
        cfg: dict,
        role: str,
        difficulty: float = 1.0,
        drift: float = 1.0,
    ):
        self.c, self.cfg, self.role = course, cfg, role
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.dt = 0.1
        self.true = course.start.with_()
        self.vel = np.zeros(4)  # x y z yaw rates (world)
        self.k = difficulty
        # motion: omega 0.8 is the sim config of the reference filter, 0.1 the vehicle's
        m = cfg.get("mock", {})
        # path: a point gliding along the legs, with a fast filter behind it
        self.sway_rng = np.random.default_rng(
            seed + 7
        )  # its own, so the rest of the run stays the same
        self.path = PathReference() if cfg["moves"].get("motion") == "path" else None
        self.omega, self.lag = (
            m.get("omega", 3.0 if self.path else 0.8),
            m.get("lag_s", 0.8),
        )
        # faults: props the camera never sees, all cameras out now and then, fewer hits, tools that fail
        self.unseen, self.miss, self.tool_fail = (
            set(),
            m.get("miss", 0.0),
            m.get("tool_fail", 0.0),
        )
        for cls in m.get("unseen", []):
            self.unseen |= {
                id(o)
                for o in [
                    o for o in course.objs if o.cls == cls and o not in course.decoys
                ][:1]
            }
        self.blackout_s = m.get("blackout_s", 0.0)  # this long in every minute
        xy = m.get("track_std_m", 0.04)
        self.track_std = np.array(
            [xy, xy, 0.5 * xy, math.radians(m.get("track_std_deg", 1.5))]
        )
        self.track_err = np.zeros(4)
        # the controller settles beside its reference: 2-3 cm aside and 2 cm deep, as measured in Stonefish
        a, e = self.rng.uniform(0, 2 * math.pi), m.get("steady_m", 0.025)
        self.steady = np.array([e * math.cos(a), e * math.sin(a), 0.8 * e, 0.0])
        self.ref_goal = np.array([self.true.x, self.true.y, self.true.z, self.true.yaw])
        self.ref = np.zeros((3, 4))  # position, velocity, acceleration of x y z yaw
        self.ref[0] = self.ref_goal
        # odometry error: odom = D o true
        self.D = Pose()
        self.yaw_rate_bias = self.rng.normal(0, math.radians(0.4) / 60) * self.k * drift
        self.drift_per_m = 0.01 * self.k * drift
        self.range_scale = 1.0 + self.rng.normal(0, 0.04) * self.k
        # correlated errors: every prop has its own fixed bias this run (lighting,
        # its look to the detector), as a fraction of range; glare blinds a prop
        # for a while now and then
        self.bias = {id(o): self.rng.normal(0, 0.02, 3) * self.k for o in course.objs}
        self.blind_until = {id(o): 0.0 for o in course.objs}
        self.dvl_ok = True
        self.goal: list[Pose] = []
        self.goal_i = 0
        self.leg_from = (0.0, 0.0)
        self.tol = self.yaw_tol = 0.2
        self.pass_tol = 0.35
        self.hold = 0.0
        self.held = 0.0
        self.state = "idle"
        self.frames: list = []
        self.next_cam = 0.0
        self.next_ping = 0.0
        self.log_lines: list[str] = []
        self.judge = Judge(course, role, self)
        self.verbose = False

    # --- Robot interface
    def now(self):
        return self.t

    def pose(self) -> Pose:
        return self.D.compose(self.true)

    def reference(self) -> Pose:
        return Pose(*self.ref[0])

    def goto(self, legs, tol, yaw_tol, hold, pass_tol=0.35):
        self.goal, self.goal_i = [p.with_() for p in legs], 0
        self.leg_from = self.pose().xy()
        self.tol, self.yaw_tol, self.hold, self.held = tol, yaw_tol, hold, 0.0
        self.pass_tol = pass_tol
        self.state = "running"
        if self.path:
            self.path.start([(p.x, p.y, p.z) for p in legs], self.ref[0, :3])

    def nav_state(self):
        return self.state

    def nav_index(self):
        return self.goal_i

    def cancel(self):
        self.goal, self.state = [], "idle"

    def actuate(self, name):
        m = getattr(self, "mission", None)
        aim = m.ctx.bb.get("aim") if m else None
        if (
            aim and aim[0] == name
        ):  # where the mission thought the target was, in the true world
            x, y, _, _ = _inv_compose(
                self.D, Pose(aim[1][0], aim[1][1], aim[1][2], 0.0)
            )
            self.judge.aimed = (Pose(x, y, aim[1][2], 0.0), aim[2])
        if self.rng.random() < self.tool_fail:
            return False
        return self.judge.actuate(name, self.true, self.vel)

    def poll_detections(self):
        f, self.frames = self.frames, []
        return f

    def log(self, msg):
        self.log_lines.append(f"{self.t:7.1f} {msg}")
        if self.verbose:
            print(f"{self.t:7.1f} {msg}")

    # --- simulation
    def step(self):
        self._move()
        self.t += self.dt
        amp = self.cfg.get("mock", {}).get("sway_m", 0.0)
        if amp:
            for e in self.c.elements:
                if hasattr(e, "swing"):
                    e.swing(
                        self.t, amp, self.cfg["mock"].get("sway_s", 8.0), self.sway_rng
                    )
            self.c.posts = [p for e in self.c.elements for p in e.posts]
        self.judge.update(self.true, self.t)
        if self.t >= self.next_cam:
            self.next_cam = self.t + 0.2
            self.frames.append((self.t, self._sense()))
        if self.t >= self.next_ping:
            self.next_ping = self.t + 2.0
            d = self._ping()
            if d:
                self.frames.append((self.t, d))

    def _move(self):
        dt = self.dt
        cur = self.true
        if self.goal and self.state in ("running", "succeeded"):
            g = self.goal[self.goal_i]  # after the last goal the DP keeps holding it
            at = g
            if self.path:
                o = self.pose()
                q = self.path.step(dt, np.array([o.x, o.y, o.z]))
                self.goal_i = max(self.goal_i, self.path.i)
                at = Pose(*q, self.goal[self.goal_i].yaw)
            elif self.goal_i + 1 < len(
                self.goal
            ):  # the waypoint manager's carrot: a point ahead on the path
                o, nx = self.pose(), self.goal[self.goal_i + 1]
                d, leg = o.dist(g), max(g.dist(nx), 1e-6)
                a, b, k = (
                    (o, g, self.lookahead() / d)
                    if d >= self.lookahead()
                    else (g, nx, min(1.0, (self.lookahead() - d) / leg))
                )
                at = Pose(
                    a.x + k * (b.x - a.x),
                    a.y + k * (b.y - a.y),
                    a.z + k * (b.z - a.z),
                    b.yaw,
                )
            self.ref_goal = np.array([at.x, at.y, at.z, at.yaw])
        self._reference(dt)
        # the vehicle follows the reference on its odometry, with a lag and a
        # tracking error that lasts a few seconds
        o = self.pose()
        phi = math.exp(-dt / 3.0)
        self.track_err = phi * self.track_err + math.sqrt(
            1 - phi * phi
        ) * self.rng.normal(0, self.track_std)
        r = self.ref
        v = (
            r[1, :3]
            + (
                r[0, :3]
                + self.track_err[:3]
                + self.steady[:3]
                - np.array([o.x, o.y, o.z])
            )
            / self.lag
        )
        v *= min(1.0, 0.6 / max(np.linalg.norm(v), 1e-9))
        w = r[1, 3] + wrap(r[0, 3] + self.track_err[3] - o.yaw) / self.lag
        w = max(-0.6, min(0.6, w))
        c, s = math.cos(self.D.yaw), math.sin(self.D.yaw)
        self.vel = np.array(
            [c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2], w]
        )  # odom -> true world
        self.true = Pose(
            cur.x + self.vel[0] * dt,
            cur.y + self.vel[1] * dt,
            max(0.0, cur.z + self.vel[2] * dt),
            wrap(cur.yaw + w * dt),
        )
        moved = math.hypot(self.vel[0], self.vel[1]) * dt
        # the DVL loses lock close to the floor or a wall: dead reckoning on the IMU
        x0, x1, y0, y1 = self.c.walls
        wall = min(
            self.true.x - x0, x1 - self.true.x, self.true.y - y0, y1 - self.true.y
        )
        self.dvl_ok = self.c.pool_depth - self.true.z > 0.45 and wall > 0.7
        k = 1.0 if self.dvl_ok else 10.0
        # drift: heading bias plus a random walk that grows with distance
        if w := self.cfg.get("mock", {}).get(
            "drift_m_per_sqrt_s", 0.0
        ):  # wanders while standing still too
            dx, dy = self.sway_rng.normal(0, w * math.sqrt(dt), 2)
            self.D = self.D.with_(x=self.D.x + dx, y=self.D.y + dy)
        self.D = Pose(
            self.D.x
            + self.rng.normal(0, k * self.drift_per_m * math.sqrt(max(moved, 1e-9))),
            self.D.y
            + self.rng.normal(0, k * self.drift_per_m * math.sqrt(max(moved, 1e-9))),
            0.0,
            self.D.yaw + self.yaw_rate_bias * dt,
        )
        if self.state == "running" and self.goal:
            o = self.pose()
            g = self.goal[self.goal_i]
            last = self.goal_i == len(self.goal) - 1
            tol = self.tol if last else self.pass_tol  # pass-through legs need not stop
            if last:
                there = o.dist(g) < tol and abs(wrap(g.yaw - o.yaw)) < self.yaw_tol
            else:  # as the waypoint manager: near it, or already beyond it
                nx = self.goal[self.goal_i + 1]
                beyond = (o.x - g.x) * (nx.x - g.x) + (o.y - g.y) * (nx.y - g.y) + (
                    o.z - g.z
                ) * (nx.z - g.z) > 0
                there = o.dist(g) < tol or (o.dist(g) < self.lookahead() and beyond)
            if there and (last or not self.path):
                if last:
                    self.held += dt
                    if self.held >= self.hold:
                        self.state = "succeeded"
                else:
                    self.goal_i += 1
                    self.leg_from = o.xy()

    def lookahead(self):
        return min(max(self.pass_tol / 0.3, 0.3), 1.5)

    def _reference(self, dt):
        """The vehicle's own third order reference filter (reference_filter_dp_quat):
        same poles on every axis, speed and acceleration limited as vectors.
        """
        w, r, n = self.omega, self.ref, 4
        h = dt / n
        for _ in range(n):
            e = self.ref_goal - r[0]
            e[3] = wrap(e[3])
            jerk = w**3 * e - 3 * w**2 * r[1] - 3 * w * r[2]
            r[0], r[1], r[2] = r[0] + h * r[1], r[1] + h * r[2], r[2] + h * jerk
            for k, lim_xyz, lim_yaw in ((1, 0.3, 0.35), (2, 0.15, 0.2)):
                r[k, :3] *= min(1.0, lim_xyz / max(np.linalg.norm(r[k, :3]), 1e-9))
                r[k, 3] = max(-lim_yaw, min(lim_yaw, r[k, 3]))

    def _sense(self) -> list[Detection]:
        out = []
        cams = self.cfg["vehicle"]["cameras"]
        odom = self.pose()
        if self.t % 60.0 < self.blackout_s:
            return out
        for o in self.c.objs:
            if (
                o.cam == "acoustic"
                or id(o) in self.unseen
                or self.rng.random() < self.miss
            ):
                continue
            c = np.array(cams[o.cam].get("offset", [0.0, 0.0, 0.0]))
            rel = self.true.to_local(o.pose)  # body frame (x fwd, y right, z down)
            rel = Pose(rel.x - c[0], rel.y - c[1], rel.z - c[2])  # seen from the camera
            r = math.sqrt(rel.x**2 + rel.y**2 + rel.z**2)
            if r > o.max_range or r < 0.3:
                continue
            if o.cam == "front":
                if rel.x <= 0.2:
                    continue
                az, el = (
                    math.atan2(rel.y, rel.x),
                    math.atan2(rel.z, math.hypot(rel.x, rel.y)),
                )
                if (
                    abs(az) > math.radians(cams["front"]["hfov_deg"]) / 2
                    or abs(el) > math.radians(cams["front"]["vfov_deg"]) / 2
                ):
                    continue
                if self.true.z < 0.15:  # on the surface the camera sees little
                    continue
            else:
                if rel.z <= 0.3:
                    continue
                if (
                    abs(math.atan2(rel.x, rel.z))
                    > math.radians(cams["down"]["vfov_deg"]) / 2
                    or abs(math.atan2(rel.y, rel.z))
                    > math.radians(cams["down"]["hfov_deg"]) / 2
                ):
                    continue
            if self.t < self.blind_until[id(o)]:
                continue
            if self.rng.random() < 0.2 * 0.2 / 60 * self.k:  # ~once per 5 min in view
                self.blind_until[id(o)] = self.t + self.rng.uniform(3, 12)
            p_det = 0.85 * (1 - (r / o.max_range) ** 2)
            if self.rng.random() > p_det:
                continue
            cls = o.cls
            if o.read_m and r > o.read_m:  # labels can only be read up close
                cls = o.cls_far
            elif self.rng.random() < 0.03 * self.k and cls in self.c.confuse:
                cls = str(self.rng.choice(self.c.confuse[cls]))
            sr, sl = 0.05 + 0.06 * r, 0.02 + 0.015 * r
            u = np.array([rel.x, rel.y, rel.z]) / r
            meas_r = r * self.range_scale + self.rng.normal(0, sr * self.k)
            lat = self.rng.normal(0, sl * self.k, 3)
            lat -= u * np.dot(lat, u)
            m = u * meas_r + lat + self.bias[id(o)] * r
            body = Pose(*(m + c), 0.0)
            w = odom.compose(body)  # expressed with the (drifted) odometry
            cov = (sl**2) * np.eye(3) + (sr**2 - sl**2) * np.outer(
                *([self._uw(u, odom)] * 2)
            )
            yaw = None
            if o.yaw:
                yaw = wrap(
                    odom.yaw
                    + (o.pose.yaw - self.true.yaw)
                    + self.rng.normal(0, math.radians(6))
                )
            out.append(Detection(cls, self.t, np.array([w.x, w.y, w.z]), cov, yaw))
        if self.rng.random() < 0.04 * self.k:  # a false hit somewhere in view
            cls = str(self.rng.choice([o.cls for o in self.c.objs if o.cam == "front"]))
            b = odom.compose(
                Pose(
                    self.rng.uniform(1, 7),
                    self.rng.uniform(-2, 2),
                    self.rng.uniform(-1, 1),
                    0,
                )
            )
            out.append(
                Detection(cls, self.t, np.array([b.x, b.y, b.z]), np.eye(3) * 0.1)
            )
        return out

    def _uw(self, u, odom):
        c, s = math.cos(odom.yaw), math.sin(odom.yaw)
        return np.array([c * u[0] - s * u[1], s * u[0] + c * u[1], u[2]])

    def _ping(self):
        out = []
        for o in self.c.objs:
            if o.cam != "acoustic":
                continue
            # a bearing-only sensor gives a poor position: noise grows with range
            r = self.true.dist_xy(o.pose)
            sd = 0.8 + 0.15 * r
            tp = Pose(
                o.pose.x + self.rng.normal(0, sd),
                o.pose.y + self.rng.normal(0, sd),
                1.5,
                0,
            )
            w = self.D.compose(tp)
            out.append(
                Detection(
                    o.cls,
                    self.t,
                    np.array([w.x, w.y, 1.5]),
                    np.diag([sd**2, sd**2, 1.0]),
                )
            )
        return out


def _inv_compose(D: Pose, p: Pose):
    """D^-1 o p (odom pose -> true world pose)."""
    loc = D.to_local(p)
    return loc.x, loc.y, p.z, loc.yaw


# -------------------------------------------------------------------- judge
class Judge:
    """Scores the run: each element scores itself (elements.py), the judge
    keeps the shared state (role, markers, torpedoes, collisions, surfacing,
    time bonus) with the RoboSub 2026 rules.
    """

    def __init__(self, c: Course, role: str, robot):
        self.c, self.role, self.robot = c, role, robot
        self.rng = robot.rng
        self.t = 0.0
        self.prev: Pose | None = None
        self.points: list[tuple[float, str, int]] = []
        self.collisions: list[tuple[float, str, str]] = []
        self.markers = self.torpedoes = 0
        self.scored_tool = False
        self.shot_err, self.drop_err = [], []
        self.row_cross = []
        self.coll_info = []
        self.est_err = []  # (tool, class, estimate - truth xyz, tool - estimate xyz) per shot/drop
        self.aimed = (
            None  # (lateral, vertical, range, radius) / (x, y) to the aimed target
        )
        self.breached_outside = False
        self._touching = set()

    @property
    def gate_passed(self):
        return self.c.gate.passed

    @property
    def divider_right(self):
        """Was the divider between the openings on the vehicle's right at the
        start opening? (vehicle passed left of the opening centre)
        """
        g = self.c.gate
        if g.side is None or len(g.widths) < 2:
            return None
        return bool(g.side < 0)

    def add(self, t, what, pts):
        self.points.append((t, what, pts))

    def touched(self, e) -> bool:
        names = e.hit_bodies()
        return any(c[1] in names for c in self.collisions)

    def update(self, p: Pose, t):
        self.t = t
        for e in self.c.elements:
            e.tick(t)
        if self.prev is not None:
            for e in self.c.elements:
                e.update(self, self.prev, p, t)
        self._collide(p, t)
        if p.z < 0.12 and t > 5.0:
            zone = next((e for e in self.c.elements if e.inside(p)), None)
            if zone is not None:
                zone.on_surface(self, p, t)
            elif self.gate_passed and not self.breached_outside:
                self.breached_outside = True
                self.add(t, "BREACH outside a surface area (run over)", 0)
        self.prev = p

    def _collide(self, p, t):
        now = set()
        hl, hw, _ = (x / 2 for x in self.robot.cfg["vehicle"]["size"])

        def gap(x, y):  # from the hull box to a point
            l = p.to_local(Pose(x, y, 0, 0))
            return math.hypot(max(abs(l.x) - hl, 0.0), max(abs(l.y) - hw, 0.0))

        for x, y, r, zt, zb, name in self.c.posts:
            if gap(x, y) < r and zt - HULL_H < p.z < zb + HULL_H:
                now.add(name)
        for b, hx, hy, hz, name in self.c.boxes:
            if abs(p.z - b.z) < hz + HULL_H:
                if any(
                    gap(q.x, q.y) < hx
                    for q in (
                        b.compose(Pose(0, f * hy, 0, 0)) for f in np.linspace(-1, 1, 9)
                    )
                ):
                    now.add(name)
        for o in self.c.decoys:  # neighbour course props, as small solid bodies
            if gap(o.pose.x, o.pose.y) < 0.1 and abs(p.z - o.pose.z) < 0.5 + HULL_H:
                now.add("neighbour course prop")
        x0, x1, y0, y1 = self.c.walls
        c, s = abs(math.cos(p.yaw)), abs(math.sin(p.yaw))
        ex, ey = hl * c + hw * s, hl * s + hw * c
        if not (x0 + ex < p.x < x1 - ex and y0 + ey < p.y < y1 - ey):
            now.add("pool wall")
        if p.z > self.c.pool_depth - HULL_H:
            now.add("pool floor")
        for n in now - self._touching:
            m = getattr(self.robot, "mission", None)
            where = m.tree.running_path() if m else ""
            self.collisions.append((t, n, where))
            if m:  # was the thing hit known as an obstacle then?
                from ..route import obstacles

                hit = next(
                    ((x, y) for (x, y, *_r, nm) in self.c.posts if nm == n), None
                )
                obs = obstacles(m.ctx)
                o = self.robot.D.compose(Pose(*hit, 0, 0)) if hit else None
                err = (
                    min(
                        (math.hypot(c[0] - o.x, c[1] - o.y) for c, _ in obs),
                        default=9.0,
                    )
                    if o
                    else 9.0
                )
                # planned clearance: closest the commanded leg comes to where we think the thing is
                plan = 9.0
                if o and self.robot.goal and obs:
                    c = min(
                        (c for c, _ in obs),
                        key=lambda c: math.hypot(c[0] - o.x, c[1] - o.y),
                    )
                    g = self.robot.goal[self.robot.goal_i]
                    a, b = np.array(self.robot.leg_from), np.array(g.xy())
                    f = np.clip(
                        np.dot(c - a, b - a) / max(1e-9, np.dot(b - a, b - a)), 0, 1
                    )
                    plan = float(np.linalg.norm(a + f * (b - a) - c))
                self.coll_info.append(
                    (
                        n,
                        err < 0.4,
                        self.robot.state,
                        len(self.robot.goal),
                        self.robot.goal_i,
                        round(float(np.hypot(*self.robot.vel[:2])), 2),
                        round(err, 2),
                        round(plan, 2),
                    )
                )
        self._touching = now

    def actuate(self, name, true: Pose, vel):
        tools = self.robot.cfg["vehicle"]["tools"]
        off = tools.get(name, {}).get("offset", [0, 0, 0])
        tp = true.compose(Pose(*off, 0))
        # the element the tool is nearest to decides what happened
        for e in sorted(self.c.elements, key=lambda e: tp.dist_xy(e.centre)):
            r = e.actuate(self, name, tp, true, vel)
            if r is not None:
                return r
        if name == "dropper" and self.markers < 2:
            self.markers += 1
            self.add(self.t, "marker dropped on nothing", 0)
        if name == "torpedo" and self.torpedoes < 2:
            self.torpedoes += 1
            self.add(self.t, "torpedo fired at nothing", 0)
        return True

    def max_points(self) -> int:
        """What a perfect run could score here (no time bonus)."""
        return sum(e.max_points() for e in self.c.elements)

    def score(self, end_t: float, time_limit: float) -> int:
        if self.breached_outside:
            tb = next(q[0] for q in self.points if "BREACH" in q[1])
            pts = [p for p in self.points if p[0] <= tb]
        else:
            pts = self.points
        total = sum(p[2] for p in pts)
        rows = any(
            getattr(e, "done", None) for e in self.c.elements if e.kind == "rows"
        )
        zone = any(getattr(e, "surfaced", False) for e in self.c.elements)
        if rows and self.scored_tool and zone and not self.breached_outside:
            total += int(max(0.0, time_limit - end_t) / 60 * 100)
        return total
