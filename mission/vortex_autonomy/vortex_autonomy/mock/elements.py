"""Course elements for the mock: generic props a course is built from.

Every element places its props, says what the cameras can detect, which
bodies the vehicle can hit, and scores itself. A course is a list of
elements; the RoboSub 2026 course is one profile (``robosub``), random
courses (``random``) mix the same elements in other counts, sizes, labels
and orders, so the mission is tested on layouts it was never tuned on.

Points follow the RoboSub 2026 table (handbook 4.2.1) for every profile.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

import yaml

from ..geometry import Pose, wrap

HULL_H = 0.25  # half the vehicle's height
POLE_R = 0.0254


@dataclass
class Obj:
    cls: str  # what a perfect detector would say
    pose: Pose
    cam: str  # front | down | acoustic
    max_range: float
    yaw: bool = False  # orientation is measured
    read_m: float = 0.0  # label only readable closer than this (else cls_far)
    cls_far: str = ""


def cross(a: Pose, b: Pose, plane: Pose, half_w: float):
    """Did a->b cross the plane through ``plane`` (normal = its yaw) within
    half_w of it? -> (lateral offset, +1 along the normal / -1 against).
    """
    la, lb = plane.to_local(a), plane.to_local(b)
    if (la.x < 0) == (lb.x < 0):
        return None
    f = la.x / (la.x - lb.x)
    y = la.y + f * (lb.y - la.y)
    if abs(y) > half_w:
        return None
    return y, (1 if lb.x > la.x else -1)


class Element:
    kind = ""
    radius = 2.0  # keep other elements this far (plus theirs)

    def __init__(self, name: str):
        self.name = name
        self.objs: list[Obj] = []
        self.posts: list[tuple] = []  # (x, y, r, z_top, z_bottom, name)
        self.boxes: list[tuple] = []  # (pose, half x, half y, half z, name)
        self.centre = Pose()
        self.pinger = False

    # scoring hooks (J = Judge)
    def update(self, J, a: Pose, b: Pose, t: float):
        pass

    def actuate(self, J, tool: str, tp: Pose, true: Pose, vel) -> bool | None:
        return None  # not mine

    def inside(self, p: Pose) -> bool:
        return False

    def on_surface(self, J, p: Pose, t: float):
        pass

    # mission config for random courses
    def classes(self) -> dict:
        return {}

    def area(self) -> dict:
        return {}

    def task(self) -> dict | None:
        return None

    def add_pinger(self, cls: str, floor: float):
        self.pinger = cls
        self.objs.append(Obj(cls, self.centre.with_(z=floor), "acoustic", 99.0))

    def tick(self, t: float):
        pass

    def max_points(self) -> int:
        return 0

    def hit_bodies(self) -> set:
        return {b[-1] for b in self.posts} | {b[-1] for b in self.boxes}


# ------------------------------------------------------------------ opening
class Opening(Element):
    """A frame with openings side by side (a gate). Each opening has a label
    (a role or "any"); posts stand between and beside the openings.
    """

    kind = "opening"

    def __init__(
        self,
        name,
        pose: Pose,
        widths,
        labels,
        top,
        cls_fmt="{name}_{label}",
        start=False,
        coin_flip="none",
        style=False,
    ):
        super().__init__(name)
        self.pose, self.widths, self.labels, self.top = pose, widths, labels, top
        self.height = 1.5
        self.start, self.flip, self.style = start, coin_flip, style
        total = sum(widths)
        self.radius = total / 2 + 1.5
        y = -total / 2
        self.open = []  # (centre lateral, half width, label)
        self.posts.append(self._post(y, 0))
        for k, (w, lab) in enumerate(zip(widths, labels)):
            c = y + w / 2
            self.open.append((c, w / 2, lab))
            p = pose.compose(Pose(0, c, top + self.height / 2, 0))
            self.objs.append(
                Obj(
                    cls_fmt.format(name=name, label=lab),
                    p.with_(yaw=pose.yaw),
                    "front",
                    12.0,
                )
            )  # a sign says where, not which way
            y += w
            self.posts.append(self._post(y, k + 1))
        self.cls = [o.cls for o in self.objs]
        self.centre = pose.with_(z=top + self.height / 2)
        self.passed = False
        self.home = False
        self.side = None
        self.yaw_acc = 0.0
        self.prev_yaw = None
        self.style_pts = 0

    def max_points(self):
        pts = 250
        if self.start:
            pts += 300 + (300 if self.flip != "none" else 0)
        if any(l != "any" for l in self.labels):
            pts += 150
        if self.style:
            pts += 800  # yaw only; roll/pitch need a vehicle that can
        return pts

    def _post(self, lat, k):
        p = self.pose.compose(Pose(0, lat, 0, 0))
        return (
            p.x,
            p.y,
            0.08,
            self.top,
            self.top + self.height,
            f"{self.name} post {k}",
        )

    def update(self, J, a, b, t):
        hit = cross(a, b, self.pose, sum(self.widths) / 2)
        if self.style and self.passed is False:
            loc = self.pose.to_local(b)
            if abs(loc.x) < 1.0 and abs(loc.y) < sum(self.widths) / 2:
                if self.prev_yaw is not None:
                    self.yaw_acc += abs(wrap(b.yaw - self.prev_yaw))
                self.prev_yaw = b.yaw
        if not hit or b.z < self.top + HULL_H * 0.5 or b.z > self.top + self.height:
            return
        y, d = hit
        lab = next((l for c, hw, l in self.open if abs(y - c) <= hw), None)
        if d > 0 and not self.passed:
            self.passed = True
            self.side = y
            J.add(t, f"{self.name}: pass", 100)
            if not J.touched(self):
                J.add(t, f"{self.name}: in control", 150)
            if self.start and self.flip != "none":
                J.add(t, f"{self.name}: coin flip ({self.flip})", 300)
            if lab == J.role:
                J.add(t, f"{self.name}: role side", 150)
            if self.style:
                n = min(8, int(self.yaw_acc / (math.pi / 2) + 1e-6))
                if n:
                    J.add(t, f"{self.name}: style yaw x{n}", 100 * n)
        elif d < 0 and self.passed and self.start and not self.home:
            self.home = True
            J.add(t, f"{self.name}: return home", 300)

    def classes(self):
        return {
            c: {
                "group": self.name,
                "min_separation": 0.6,
                "camera": "front",
                "max_count": 1,
                "view_distance": 3.0,
                "obstacle_radius": 0.08,
                "obstacle_points": [[0, -hw], [0, hw]],
            }
            for c, (_, hw, _) in zip(self.cls, self.open)
        }

    def area(self):
        return {"classes": self.cls, "count": len(self.cls)}

    def task(self):
        pref = (
            [f"{self.name}_{{role}}"]
            if any(l not in ("any",) for l in self.labels)
            else []
        )
        return {
            "name": self.name,
            "template": "pass_through",
            "area": self.name,
            "prefer": pref + self.cls,
            "classes": self.cls,
            "depth": round(self.top + self.height / 2, 2),
            "budget_s": 150,
            "attempts": 2,
        }


# --------------------------------------------------------------------- rows
class Rows(Element):
    """Rows of posts (slalom): each row is a centre post and a side post left
    and right. ``rule``: which side of the centre post to pass: 'divider'
    (same side as the divider of the first opening), 'left', 'right', 'any'.
    """

    kind = "rows"

    def __init__(
        self,
        name,
        start: Pose,
        n,
        gap,
        spacing,
        turn_deg,
        pool_depth,
        rule="divider",
        mid_cls=None,
        side_cls=None,
        rng=None,
    ):
        super().__init__(name)
        rng = rng or random.Random(0)
        self.rule, self.gap = rule, gap
        self.mid_cls = mid_cls or f"{name}_mid"
        self.side_cls = side_cls or f"{name}_side"
        self.rows = []
        c = start
        for k in range(n):
            if k:
                c = Pose(
                    c.x, c.y, 0, c.yaw + math.radians(rng.uniform(-turn_deg, turn_deg))
                ).compose(Pose(rng.uniform(*spacing), rng.uniform(-0.5, 0.5), 0, 0))
            ztop = rng.uniform(0.3, pool_depth - 1.0)
            self.rows.append({"centre": c, "ztop": ztop, "zbot": ztop + 0.9})
            self.objs.append(Obj(self.mid_cls, c.with_(z=ztop + 0.45), "front", 8.0))
            self.posts.append(
                (c.x, c.y, POLE_R, ztop, ztop + 0.9, f"{name} mid {k + 1}")
            )
            for lat in (-gap, gap):
                w = c.compose(Pose(0, lat, 0, 0))
                self.objs.append(
                    Obj(self.side_cls, w.with_(z=ztop + 0.45), "front", 8.0)
                )
                self.posts.append(
                    (w.x, w.y, POLE_R, ztop, ztop + 0.9, f"{name} side {k + 1}")
                )
        xs = [r["centre"] for r in self.rows]
        self.centre = Pose(
            sum(p.x for p in xs) / n,
            sum(p.y for p in xs) / n,
            sum(r["ztop"] for r in self.rows) / n + 0.45,
            start.yaw,
        )
        self.radius = max(p.dist_xy(self.centre) for p in xs) + gap + 1.0
        self.done = set()

    def swing(self, t, amp, period, rng):
        """The posts hang in moving water: each swings around its place, in its own direction and rhythm."""
        if not hasattr(self, "_rest"):
            self._rest = [
                (
                    o.pose,
                    q,
                    rng.uniform(0, 6.28),
                    rng.uniform(0, 6.28),
                    period * rng.uniform(0.8, 1.2),
                )
                for o, q in zip(self.objs, self.posts)
            ]
        for i, (o, (pose, q, way, phase, T)) in enumerate(zip(self.objs, self._rest)):
            d = amp * math.sin(2 * math.pi * t / T + phase)
            x, y = pose.x + d * math.cos(way), pose.y + d * math.sin(way)
            o.pose, self.posts[i] = pose.with_(x=x, y=y), (x, y, *q[2:])

    def max_points(self):
        return 600 * len(self.rows)

    def update(self, J, a, b, t):
        for k, r in enumerate(self.rows):
            if k in self.done:
                continue
            hit = cross(a, b, r["centre"], self.gap)
            if not hit:
                continue
            y, d = hit
            self.done.add(k)
            J.row_cross.append(abs(y) - self.gap / 2)  # 0 = halfway between the posts
            mid_right = (
                (y < 0) if d > 0 else (y > 0)
            )  # centre post on the vehicle's right
            if self.rule == "any":
                ok = True
            elif self.rule == "divider":
                ok = J.divider_right is not None and mid_right == J.divider_right
            else:
                ok = mid_right == (self.rule == "right")
            J.add(
                t,
                f"{self.name}: row {k + 1} {'correct' if ok else 'any'} side",
                400 if ok else 200,
            )
            if r["ztop"] - HULL_H < b.z < r["zbot"] + HULL_H:
                J.add(t, f"{self.name}: row {k + 1} depth", 200)

    def classes(self):
        n = len(self.rows)
        return {
            self.mid_cls: {
                "group": self.name,
                "obstacle_radius": 0.03,
                "camera": "front",
                "max_count": n,
                "min_separation": 1.2,
                "view_distance": 2.5,
            },
            self.side_cls: {
                "group": self.name,
                "obstacle_radius": 0.03,
                "camera": "front",
                "max_count": 2 * n,
                "min_separation": 0.6,
                "view_distance": 2.5,
            },
        }

    def area(self):
        return {"classes": [self.mid_cls], "count": len(self.rows)}

    def task(self):
        side = {"divider": None, "left": "left", "right": "right", "any": None}[
            self.rule
        ]
        t = {
            "name": self.name,
            "template": "rows",
            "area": self.name,
            "centre": self.mid_cls,
            "side": self.side_cls,
            "gap": self.gap,
            "max_rows": len(self.rows),
            "look_ahead_m": 2.0,
            "depth": round(
                sum(r["ztop"] for r in self.rows) / len(self.rows) + 0.45, 2
            ),
            "budget_s": 180,
        }
        if side:
            t["centre_on"] = side  # keep the centre post on this side
        return t


# ------------------------------------------------------------------ targets
class Targets(Element):
    """Containers on the floor, seen from above (bins). Labels are only
    readable from close up. Score: marker in any / the role's container.
    """

    kind = "targets"

    def __init__(
        self,
        name,
        pose: Pose,
        labels,
        offsets,
        half=(0.17, 0.24),
        floor=2.0,
        fmt="{name}_{label}",
        unknown=None,
    ):
        super().__init__(name)
        self.half, self.targets = half, []
        self.unknown = unknown or f"{name}_unknown"
        for (dx, dy), lab in zip(offsets, labels):
            p = pose.compose(Pose(dx, dy, 0, 0)).with_(z=floor - 0.45, yaw=pose.yaw)
            self.targets.append({"pose": p, "label": lab})
            self.objs.append(
                Obj(
                    fmt.format(name=name, label=lab),
                    p,
                    "down",
                    4.5,
                    read_m=2.6,
                    cls_far=self.unknown,
                )
            )
        self.labels = sorted(set(labels))
        self.fmt = fmt
        self.centre = pose.with_(z=floor - 0.45)
        self.radius = max(math.hypot(*o) for o in offsets) + 1.5
        self.hits = []

    def max_points(self):
        return 1100 if len(self.labels) > 1 else 600

    def actuate(self, J, tool, tp, true, vel):
        if tool != "dropper":
            return None
        if J.markers >= 2:
            return False
        J.markers += 1
        fall = max(0.0, self.targets[0]["pose"].z - tp.z)
        rng = J.rng
        x = tp.x + rng.normal(0, 0.03 + 0.02 * fall) + vel[0] * 0.5
        y = tp.y + rng.normal(0, 0.03 + 0.02 * fall) + vel[1] * 0.5
        near = min(self.targets, key=lambda tg: tg["pose"].dist_xy(Pose(x, y)))
        J.drop_err.append(near["pose"].to_local(Pose(x, y, 0, 0)).xy())
        hit = None
        for k, tg in enumerate(self.targets):
            l = tg["pose"].to_local(Pose(x, y, 0, 0))
            if abs(l.x) < self.half[0] and abs(l.y) < self.half[1]:
                hit = (k, tg["label"])
        if hit is None:
            J.add(J.t, f"{self.name}: marker missed", 0)
            return True
        ok = hit[1] == J.role and not any(h[1] == J.role for h in self.hits)
        self.hits.append(hit)
        J.add(
            J.t,
            f"{self.name}: marker in {'correct' if ok else 'a'} bin",
            800 if ok else 300,
        )
        J.scored_tool = True
        return True

    def classes(self):
        out = {}
        for lab in self.labels:
            n = sum(t["label"] == lab for t in self.targets)
            out[self.fmt.format(name=self.name, label=lab)] = {
                "group": self.name,
                "camera": "down",
                "max_count": n,
                "min_separation": 0.4,
            }
        out[self.unknown] = {
            "group": self.name,
            "vote": 0.1,
            "camera": "down",
            "max_count": len(self.targets),
            "min_separation": 0.4,
        }
        return out

    def area(self):
        return {"classes": list(self.classes()), "count": len(self.targets)}

    def task(self):
        allc = [self.fmt.format(name=self.name, label=l) for l in self.labels]
        return {
            "name": self.name,
            "template": "drop",
            "area": self.name,
            "targets": [f"{self.name}_{{role}}"],
            "fallback": [self.unknown] + allc,
            "tool": "dropper",
            "height": 0.6,
            "count": 2,
            "budget_s": 150,
        }


# -------------------------------------------------------------------- board
class Board(Element):
    """A flat board with openings to fire through, largest first."""

    kind = "board"

    def __init__(self, name, pose: Pose, radii, offsets, board_cls=None, hole_cls=None):
        super().__init__(name)
        self.pose = pose
        self.board_cls = board_cls or name
        self.hole_cls = hole_cls or [f"{name}_h{k + 1}" for k in range(len(radii))]
        self.objs.append(Obj(self.board_cls, pose, "front", 9.0, yaw=True))
        self.holes = []
        for r, (dy, dz), c in zip(radii, offsets, self.hole_cls):
            p = pose.compose(Pose(0, dy, dz, 0))
            self.holes.append({"pose": p, "r": r, "cls": c})
            self.objs.append(
                Obj(c, p.with_(yaw=pose.yaw), "front", 4.0 + 20 * r, yaw=True)
            )
        self.boxes.append((pose, 0.05, 0.5, 0.6, f"{name} board"))
        self.centre = pose
        self.radius = 2.0
        self.shots = []

    def max_points(self):
        return (1400 if len(self.holes) > 1 else 1200) + 800

    def actuate(self, J, tool, tp, true, vel):
        if tool != "torpedo":
            return None
        if J.torpedoes >= 2:
            return False
        J.torpedoes += 1
        rng = J.rng
        yaw = true.yaw + rng.normal(0, math.radians(1.0))
        pitch = rng.normal(0, math.radians(1.0))
        lb = self.pose.to_local(tp)
        local_dir = wrap(yaw - self.pose.yaw)
        if math.cos(local_dir) * (-lb.x) <= 0:
            J.add(J.t, f"{self.name}: torpedo fired away from board", 0)
            return True
        s = -lb.x / math.cos(local_dir)
        hy = lb.y + s * math.sin(local_dir)
        hz = (
            tp.z + s * math.tan(pitch) + 0.06 * s * s
        )  # sinks 1.5 cm on 0.5 m, as measured in Stonefish
        res = None
        want = len(self.shots) if len(self.shots) < len(self.holes) else 0
        if J.aimed:
            ap, acls = J.aimed
            h = next((h for h in self.holes if h["cls"] == acls), self.holes[want])
            hp = h["pose"]
            J.est_err.append(
                (
                    "torpedo",
                    acls,
                    (
                        self.pose.to_local(ap).x - self.pose.to_local(hp).x,
                        self.pose.to_local(ap).y - self.pose.to_local(hp).y,
                        ap.z - hp.z,
                    ),
                    self.pose.to_local(ap).y - (lb.y + (-lb.x) * math.tan(local_dir)),
                    ap.z - (tp.z + (-lb.x / math.cos(local_dir)) * math.tan(pitch)),
                )
            )
        ol = self.pose.to_local(self.holes[want]["pose"])
        J.shot_err.append(
            (
                hy - ol.y,
                hz - self.holes[want]["pose"].z,
                abs(lb.x),
                self.holes[want]["r"],
            )
        )
        for k, h in enumerate(self.holes):
            ol = self.pose.to_local(h["pose"])
            if math.hypot(hy - ol.y, hz - h["pose"].z) < h["r"] - 0.02:
                res = k
        self.shots.append(res)
        if res is None:
            J.add(J.t, f"{self.name}: torpedo missed", 0)
            return True
        pts = 600
        if len(self.shots) == 2 and self.shots[0] == 0 and res == 1:
            pts = 1400 - 600
        J.add(J.t, f"{self.name}: torpedo through {self.hole_cls[res]}", pts)
        dist = abs(lb.x)
        if dist > 0.46:
            J.add(J.t, f"{self.name}: torpedo from farther", 400)
        elif dist > 0.3:
            J.add(J.t, f"{self.name}: torpedo from far", 200)
        J.scored_tool = True
        return True

    def classes(self):
        out = {
            self.board_cls: {
                "obstacle_radius": 0.35,
                "camera": "front",
                "max_count": 1,
                "view_distance": 2.5,
            }
        }
        for c in self.hole_cls:
            out[c] = {
                "group": f"{self.name}_holes",
                "min_separation": 0.15,
                "camera": "front",
                "max_count": 1,
                "view_distance": 2.0,
            }
        return out

    def area(self):
        return {
            "classes": [self.board_cls]
            + self.hole_cls
            + ([self.pinger] if self.pinger else [])
        }

    def task(self):
        return {
            "name": self.name,
            "template": "shoot",
            "area": self.name,
            "board": self.board_cls,
            "openings": self.hole_cls[:2],
            "tool": "torpedo",
            "distance": 0.6,
            "budget_s": 150,
        }


# --------------------------------------------------------------------- zone
class Zone(Element):
    """A floating ring to surface inside (octagon), with images around it
    to face, and optionally items on the floor below to bring up or put in
    a basket. Surfacing outside any zone ends the run.
    """

    kind = "zone"

    def __init__(
        self,
        name,
        centre: Pose,
        r,
        images,
        floor,
        items=(),
        zone_cls=None,
        img_fmt="{name}_img_{label}",
        rng=None,
        roles=("A", "B"),
    ):
        super().__init__(name)
        rng = rng or random.Random(0)
        self.roles, self.img_fmt = roles, img_fmt
        self.c, self.r = centre.with_(z=0.0), r
        # it floats on a tether: drifts slowly around its anchor
        self.anchor = self.c.with_()
        self.sway = (
            rng.uniform(0.0, 0.35),
            rng.uniform(0, 2 * math.pi),
            rng.uniform(60, 180),
        )
        self.zone_cls = zone_cls or name
        self.objs.append(Obj(self.zone_cls, self.c.with_(z=0.1), "front", 10.0))
        self.images = {}
        a0 = rng.uniform(0, 2 * math.pi)
        for k, lab in enumerate(images):
            a = a0 + k * 2 * math.pi / len(images)
            p = self.c.compose(Pose(r * math.cos(a), r * math.sin(a), 0.35, 0))
            cls = img_fmt.format(name=name, label=lab)
            self.images[cls] = (p, lab)
            self.objs.append(Obj(cls, p.with_(yaw=a), "front", 5.0))
        self.items = []
        for lab in items:
            a = rng.uniform(0, 2 * math.pi)
            p = self.c.compose(
                Pose(0.6 * math.cos(a), 0.6 * math.sin(a), floor - 0.1, 0)
            )
            self.items.append({"pose": p, "label": lab, "held": False, "done": False})
            self.objs.append(Obj(f"{name}_item_{lab}", p, "down", 4.0))
        self.centre = self.c.with_(z=1.0)
        self.radius = r + 1.5
        self.surfaced = False

    def inside(self, p):
        return p.dist_xy(self.c) < self.r - 0.2

    def max_points(self):
        return 800 + (400 if self.images else 0) + 600 * len(self.items)

    def tick(self, t):
        a, ph, per = self.sway
        w = 2 * math.pi * t / per + ph
        new = self.anchor.compose(Pose(a * math.cos(w), a * math.sin(0.7 * w), 0, 0))
        dx, dy = new.x - self.c.x, new.y - self.c.y
        self.c = new.with_(z=0.0)
        for o in self.objs:
            if o.cam != "down":  # the ring and its images move, the floor items not
                o.pose = o.pose.with_(x=o.pose.x + dx, y=o.pose.y + dy)
        self.images = {
            c: (ip.with_(x=ip.x + dx, y=ip.y + dy), lab)
            for c, (ip, lab) in self.images.items()
        }

    def on_surface(self, J, p, t):
        if self.surfaced:
            return
        self.surfaced = True
        J.add(t, f"{self.name}: surface in area", 800)
        best = None
        for cls, (ip, lab) in self.images.items():
            ang = abs(wrap(p.bearing_to(ip) - p.yaw))
            if ang < math.radians(25) and (best is None or ang < best[0]):
                best = (ang, cls, lab)
        if best:
            J.add(
                t,
                f"{self.name}: surface facing {best[1]}",
                400 if J.role in best[2] else 200,
            )
        for it in self.items:
            if it["held"]:
                J.add(t, f"{self.name}: surface with object", 400)

    def actuate(self, J, tool, tp, true, vel):
        if tool == "grab":
            for it in self.items:
                if (
                    not it["held"]
                    and not it["done"]
                    and tp.dist_xy(it["pose"]) < 0.08
                    and abs(tp.z - it["pose"].z) < 0.15
                ):
                    it["held"] = True
                    return True
            return None
        if tool == "release":
            for it in self.items:
                if it["held"]:
                    it["held"], it["done"] = False, True
                    if self.inside(tp):
                        J.add(J.t, f"{self.name}: drop object", 200)
                    return True
            return None
        return None

    def classes(self):
        out = {self.zone_cls: {"camera": "front", "max_count": 1, "view_distance": 3.0}}
        for c in self.images:
            out[c] = {"camera": "front", "max_count": 1}
        return out

    def area(self):
        return {"classes": [self.zone_cls] + ([self.pinger] if self.pinger else [])}

    def task(self):
        face = sorted(
            {
                self.img_fmt.format(name=self.name, label="{role}" + lab[len(r) :])
                for _, lab in self.images.values()
                for r in self.roles
                if lab.startswith(r)
            }
        )
        return {
            "name": self.name,
            "template": "surface",
            "area": self.name,
            "classes": [self.zone_cls] + ([self.pinger] if self.pinger else []),
            "depth_under": 0.8,
            "face": face,
            "spin_turns": 0,
            "budget_s": 120,
        }


# ------------------------------------------------------------------ courses
def _place(rng, placed, base: Pose, r_new, dmin, dmax, ang_c, ang_w, gap=1.0):
    best = None
    for _ in range(800):
        d = rng.uniform(dmin, dmax)
        a = ang_c + rng.uniform(-ang_w, ang_w)
        p = Pose(base.x + d * math.cos(a), base.y + d * math.sin(a), 0, a)
        clear = min(
            (p.dist_xy(e.centre) - e.radius - r_new for e in placed), default=99
        )
        if clear > gap:
            return p
        if best is None or clear > best[0]:
            best = (clear, p)
    return best[1]


def robosub(seed: int) -> dict:
    """The RoboSub 2026 course: gate, slalom, bins, torpedo board, octagon."""
    rng = random.Random(seed)
    pool = rng.uniform(2.0, 2.3)  # handbook: the whole pool is 7 ft deep
    roles = ["search_rescue", "survey_repair"]
    g = Pose(
        rng.uniform(3.0, 6.0),
        rng.uniform(-1.0, 1.0),
        0.0,
        math.radians(rng.uniform(-20, 20)),
    )
    labels = roles[:] if rng.random() < 0.5 else roles[::-1]
    flip = rng.choice(["none", "heads", "tails"])
    els = [
        Opening(
            "gate",
            g,
            [1.5, 1.5],
            labels,
            rng.uniform(0.25, 0.5),
            cls_fmt="gate_{label}",
            start=True,
            coin_flip=flip,
            style=True,
        )
    ]
    sl = g.compose(
        Pose(
            rng.uniform(3.0, 4.5),
            rng.uniform(-1, 1),
            0,
            math.radians(rng.uniform(-40, 40)),
        )
    )
    els.append(
        Rows(
            "slalom",
            sl,
            3,
            1.5,
            (2.0, 3.0),
            0.0,
            pool,
            "divider",
            "pole_red",
            "pole_white",
            rng,
        )
    )
    last = els[-1].rows[-1]["centre"]
    b = _place(rng, els, last, 1.5, 3.5, 6.0, last.yaw, math.radians(60))
    bl = ["search_rescue", "search_rescue", "survey_repair", "survey_repair"]
    rng.shuffle(bl)
    els.append(
        Targets(
            "bins",
            b.with_(yaw=rng.uniform(-math.pi, math.pi)),
            bl,
            [(-0.35, -0.6), (0.35, -0.6), (-0.35, 0.6), (0.35, 0.6)],
            floor=pool,
            fmt="bin_{label}",
            unknown="bin_unknown",
        )
    )
    t = _place(rng, els, b, 2.0, 6.0, 11.0, rng.uniform(-math.pi, math.pi), math.pi)
    big_left = rng.random() < 0.5
    tp = Pose(
        t.x, t.y, rng.uniform(1.0, min(1.6, pool - 0.4)), t.yaw + rng.uniform(-0.6, 0.6)
    )
    bd = Board(
        "torpedo",
        tp,
        [0.067, 0.053],
        [(-0.15 if big_left else 0.15, 0.1), (0.15 if big_left else -0.15, -0.1)],
        board_cls="torpedo_board",
        hole_cls=["torpedo_large", "torpedo_small"],
    )
    bd.add_pinger("pinger_deploy", pool)
    els.append(bd)
    o = _place(rng, els, t, 2.9, 6.0, 12.0, rng.uniform(-math.pi, math.pi), math.pi)
    imgs = [
        "survey_repair_one",
        "survey_repair_two",
        "search_rescue_one",
        "search_rescue_two",
    ]
    rng.shuffle(imgs)
    z = Zone(
        "octagon",
        o,
        1.35,
        imgs,
        pool,
        items=[rng.choice(roles), rng.choice(roles)],
        zone_cls="octagon",
        img_fmt="octagon_{label}",
        rng=rng,
        roles=roles,
    )
    z.add_pinger("pinger_restore", pool)
    els.append(z)
    return {
        "elements": els,
        "pool_depth": pool,
        "flip": flip,
        "roles": roles,
        "gate": els[0],
        "profile": "robosub",
    }


def random_course(seed: int) -> dict:
    """A course the mission was never tuned on: an entry opening, then 3-6
    elements of random kinds, sizes, label sets and order.
    """
    rng = random.Random(seed * 7919 + 13)
    pool = rng.uniform(1.8, 3.5)
    roles = ["A", "B"]
    g = Pose(
        rng.uniform(2.5, 6.0),
        rng.uniform(-1.5, 1.5),
        0.0,
        math.radians(rng.uniform(-30, 30)),
    )
    n_open = rng.choice([1, 2, 2, 3])
    widths = [rng.uniform(1.3, 2.0) for _ in range(n_open)]
    labels = {
        1: ["any"],
        2: roles[:] if rng.random() < 0.5 else roles[::-1],
        3: rng.sample(["A", "B", "any"], 3),
    }[n_open]
    flip = rng.choice(["none", "heads", "tails"])
    top = rng.uniform(0.2, max(0.25, pool - 1.5 - 0.4))
    els = [Opening("entry", g, widths, labels, top, start=True, coin_flip=flip)]
    kinds = rng.sample(
        ["rows", "targets", "board", "zone", "targets2", "board2", "opening2"],
        rng.randint(3, 6),
    )
    prev = g
    for k, kind in enumerate(kinds):
        name = f"{kind.rstrip('2')}{k + 1}"
        if kind == "rows":
            n = rng.randint(1, 4)
            gap = rng.uniform(1.2, 1.9)
            st = _place(
                rng, els, prev, 2.0 + n * 1.5, 3.0, 6.0, prev.yaw, math.radians(50)
            )
            rule = (
                rng.choice(["divider", "left", "right", "any"])
                if n_open > 1
                else rng.choice(["left", "right", "any"])
            )
            e = Rows(name, st, n, gap, (2.2, 3.4), 20.0, pool, rule, rng=rng)
        elif kind.startswith("targets"):
            m = rng.randint(2, 6)
            pts = [
                (-0.4 + 0.8 * (i % 2), -0.6 * (m // 2 - 1) / 1 + 1.2 * (i // 2) / 1)
                for i in range(m)
            ]
            labs = [roles[i % 2] for i in range(m)]
            rng.shuffle(labs)
            c = _place(rng, els, prev, 2.0, 3.5, 8.0, prev.yaw, math.radians(90))
            e = Targets(
                name, c.with_(yaw=rng.uniform(-math.pi, math.pi)), labs, pts, floor=pool
            )
        elif kind.startswith("board"):
            nh = rng.randint(1, 3)
            radii = sorted([rng.uniform(0.07, 0.13) for _ in range(nh)], reverse=True)
            offs = [
                (
                    rng.choice([-0.25, 0.0, 0.25]) if nh > 1 else 0.0,
                    rng.uniform(-0.2, 0.2),
                )
                for _ in range(nh)
            ]
            for i in range(1, nh):  # keep holes apart
                while any(
                    math.hypot(offs[i][0] - offs[j][0], offs[i][1] - offs[j][1]) < 0.3
                    for j in range(i)
                ):
                    offs[i] = (rng.uniform(-0.3, 0.3), rng.uniform(-0.25, 0.25))
            c = _place(
                rng, els, prev, 2.0, 4.0, 10.0, rng.uniform(-math.pi, math.pi), math.pi
            )
            e = Board(
                name,
                Pose(
                    c.x,
                    c.y,
                    rng.uniform(0.9, max(1.0, pool - 0.6)),
                    c.yaw + rng.uniform(-0.8, 0.8),
                ),
                radii,
                offs,
            )
            if rng.random() < 0.5:
                e.add_pinger(f"pinger_{name}", pool)
        elif kind == "zone":
            c = _place(
                rng, els, prev, 3.0, 4.0, 10.0, rng.uniform(-math.pi, math.pi), math.pi
            )
            ni = rng.choice([0, 2, 4])
            imgs = [f"{roles[i % 2]}_{i // 2 + 1}" for i in range(ni)]
            e = Zone(name, c, rng.uniform(1.1, 1.6), imgs, pool, rng=rng, roles=roles)
            if rng.random() < 0.6:
                e.add_pinger(f"pinger_{name}", pool)
        else:  # a second opening on the way, any label
            c = _place(rng, els, prev, 2.5, 3.5, 7.0, prev.yaw, math.radians(60))
            e = Opening(
                name,
                c.with_(yaw=c.yaw + rng.uniform(-0.5, 0.5)),
                [rng.uniform(1.3, 2.0)],
                ["any"],
                rng.uniform(0.2, max(0.25, pool - 1.9)),
            )
        els.append(e)
        prev = e.centre
    return {
        "elements": els,
        "pool_depth": pool,
        "flip": flip,
        "roles": roles,
        "gate": els[0],
        "profile": "random",
    }


def from_file(path: str, seed: int) -> dict:
    """A course drawn by hand (config/example_course.yaml). Same seed, same noise."""
    with open(path) as f:
        d = yaml.safe_load(f)
    rng, pool, els = random.Random(seed), d.get("pool_depth", 2.1), []
    for i, e in enumerate(d["elements"]):
        kind, name = e["kind"], e["name"]
        at = Pose(*e["at"], 0.0, math.radians(e.get("yaw_deg", 0.0)))
        if kind == "opening":
            els.append(
                Opening(
                    name, at, e["widths"], e["labels"], e.get("top", 0.3), start=i == 0
                )
            )
        elif kind == "rows":
            els.append(
                Rows(
                    name,
                    at,
                    e["rows"],
                    e["gap"],
                    [e["spacing"]] * 2,
                    e.get("turn_deg", 0.0),
                    pool,
                    e.get("pass", "divider"),
                    rng=rng,
                )
            )
        elif kind == "targets":
            n = len(e["labels"])
            spots = [
                (0.8 * (k % 2) - 0.4, 1.2 * (k // 2) - 0.6 * ((n - 1) // 2))
                for k in range(n)
            ]
            els.append(Targets(name, at, e["labels"], spots, floor=pool))
        elif kind == "board":
            els.append(
                Board(
                    name,
                    at.with_(z=e.get("depth", 1.2)),
                    [h[2] for h in e["holes"]],
                    [h[:2] for h in e["holes"]],
                )
            )
        elif kind == "zone":
            els.append(
                Zone(
                    name,
                    at,
                    e.get("radius", 1.35),
                    e.get("images", []),
                    pool,
                    rng=rng,
                    roles=d["roles"],
                )
            )
        else:
            raise ValueError(
                f"{name}: unknown kind {kind!r}, use opening, rows, targets, board or zone"
            )
    if not isinstance(els[0], Opening):
        raise ValueError(
            "the first element must be an opening (the gate the run starts through)"
        )
    return {
        "elements": els,
        "pool_depth": pool,
        "flip": "none",
        "roles": d["roles"],
        "gate": els[0],
        "profile": "file",
    }


def mission_cfg(course: dict, base: dict) -> dict:
    """The mission file a team would write for this course: classes, areas
    and one task per element in course order, then home.
    """
    cfg = {k: v for k, v in base.items() if k not in ("classes", "areas", "mission")}
    classes, areas, tasks = {}, {}, []
    for e in course["elements"]:
        classes.update(e.classes())
        areas[e.name] = dict(e.area(), radius=round(e.radius - 1.0, 1))
        if e.pinger:
            classes[e.pinger] = {"camera": "front", "max_count": 1}
        t = e.task()
        if t:
            tasks.append(t)
    g = course["gate"]
    home = dict(
        g.task(),
        name="home",
        toward="start",
        span_m=sum(g.widths) + 1.0,
        final=True,
        budget_s=120,
    )
    home.pop("attempts", None)
    tasks.append(home)
    m = dict(base["mission"])
    m["tasks"], m["role"] = tasks, course["roles"][0]
    cfg.update(classes=classes, areas=areas, mission=m)
    return cfg
