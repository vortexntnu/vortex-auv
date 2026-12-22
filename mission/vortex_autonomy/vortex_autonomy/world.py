"""World model: turns noisy landmark detections into a few stable objects.

Every prop is static, so each object is a Kalman filter with a constant
position and a little process noise (odometry drift). Per class and camera
frame, detections are matched to objects by Mahalanobis distance (global
nearest neighbour, Hungarian). An object is trusted ("confirmed") after
``min_hits`` matches; unconfirmed objects that stop getting matches are
dropped, so single false detections never reach the mission.

The rough course map (eyeballed from the pool deck) only says where to look.
Once objects are found, the map is shifted/rotated onto them (2D rigid fit),
so the next task is searched for in the right place.
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

from .geometry import Pose, wrap

CHI2_3D_99 = 11.34


@dataclass
class Detection:
    cls: str
    t: float
    pos: np.ndarray  # odom, 3
    cov: np.ndarray  # 3x3
    yaw: float | None = None


@dataclass(eq=False)  # a track is itself, never "equal" to another
class Track:
    id: int
    cls: str
    pos: np.ndarray
    cov: np.ndarray
    t_first: float
    t_last: float
    hits: int = 1
    confirmed: bool = False
    yaw: float | None = None
    _yaw_c: float = (
        0.0  # running mean of (cos 2yaw, sin 2yaw): yaw is a direction mod 180 deg
    )
    _yaw_s: float = 0.0
    tags: set = field(default_factory=set)  # mission marks, e.g. "passed", "used"
    votes: Counter = field(default_factory=Counter)  # class votes inside the group
    recent: list = field(default_factory=list)  # (t, xyz, class) of the last detections

    @property
    def pose(self) -> Pose:
        return Pose(*self.pos, self.yaw or 0.0)

    def std(self) -> float:
        return float(math.sqrt(max(np.linalg.eigvalsh(self.cov))))


class World:
    def __init__(self, config: dict):
        self.cfg = config
        self.classes = config["classes"]
        self.tracks: list[Track] = []
        self._next_id = 1
        self._t = 0.0
        w = config.get("world", {})
        self.min_hits = w.get("min_hits", 3)
        self.tentative_timeout = w.get("tentative_timeout_s", 3.0)
        self.q = w.get("process_noise_m2_per_s", 0.0004)
        # course map error model: each area off by map_sigma_m on its own, the
        # whole map shifted by the start error and turned by the heading error
        self.map_sigma = w.get("map_sigma_m", 1.0)
        self.map_start_sigma = w.get("map_start_sigma_m", 0.5)
        self.map_rot_sigma = math.radians(w.get("map_rot_sigma_deg", 5.0))
        self.map_gate = w.get("map_gate", False)
        self.map_wrong: set[str] = set()  # areas that were not where the map said
        self.prior: dict[str, Pose] = {}  # area -> pose in odom
        self.fit = Pose()  # odom correction applied to the prior
        self.area_of = {
            c: a
            for a, v in config.get("areas", {}).items()
            for c in v.get("classes", [])
        }

    # ---------------------------------------------------------------- intake
    def add(self, dets: list[Detection], t: float):
        """One camera frame of detections."""
        self._predict(t)
        by_grp: dict[str, list[Detection]] = {}
        for d in dets:
            if d.cls in self.classes:
                by_grp.setdefault(self.group(d.cls), []).append(d)
        for grp, ds in by_grp.items():
            self._associate(grp, ds, t)
        self._housekeeping(t)

    def _predict(self, t):
        dt = max(0.0, t - self._t)
        self._t = t
        if dt:
            for tr in self.tracks:
                tr.cov = tr.cov + np.eye(3) * self.q * dt

    def group(self, cls: str) -> str:
        """Classes of one group are the same kind of thing with different labels
        (gate halves, red/white poles, bin images): they share objects, and an
        object's class is the majority vote of its detections.
        """
        return self.classes[cls].get("group", cls)

    def _vote(self, tr: Track, cls: str):
        tr.votes[cls] += self.classes[cls].get("vote", 1.0)
        tr.cls = tr.votes.most_common(1)[0][0]

    def recount(self, tr: Track, classes: list[str]):
        """Let these detections alone say what an object is: a look from close up
        counts more than all the votes from far away. A detection that could not
        read the label (vote below 1) says nothing about it.
        """
        read = [c for c in classes if self.classes[c].get("vote", 1.0) >= 1.0]
        if not read:
            return
        tr.votes.clear()
        for c in read:
            self._vote(tr, c)

    def _associate(self, grp, dets, t):
        trs = [tr for tr in self.tracks if self.group(tr.cls) == grp]
        matched = set()
        if trs:
            cost = np.full((len(dets), len(trs)), 1e6)
            for i, d in enumerate(dets):
                for j, tr in enumerate(trs):
                    r = d.pos - tr.pos
                    d2 = float(r @ np.linalg.solve(tr.cov + d.cov, r))
                    if d2 < CHI2_3D_99:
                        cost[i, j] = d2
            for i, j in zip(*linear_sum_assignment(cost)):
                if cost[i, j] < 1e6:
                    self._update(trs[j], dets[i], t)
                    matched.add(i)
        for i, d in enumerate(dets):
            if i not in matched:
                self._spawn(d, t)

    def _update(self, tr: Track, d: Detection, t):
        k = tr.cov @ np.linalg.inv(tr.cov + d.cov)
        tr.pos = tr.pos + k @ (d.pos - tr.pos)
        tr.cov = (np.eye(3) - k) @ tr.cov
        tr.hits += 1
        tr.t_last = t
        tr.recent = [q for q in tr.recent if t - q[0] < 20.0] + [
            (t, d.pos.copy(), d.cls)
        ]
        self._vote(tr, d.cls)
        if d.yaw is not None:
            w = 0.2  # recent views count more (drift)
            tr._yaw_c = (1 - w) * tr._yaw_c + w * math.cos(2 * d.yaw)
            tr._yaw_s = (1 - w) * tr._yaw_s + w * math.sin(2 * d.yaw)
            tr.yaw = 0.5 * math.atan2(tr._yaw_s, tr._yaw_c)
        if tr.hits >= self.min_hits:
            tr.confirmed = True

    def _spawn(self, d: Detection, t):
        tr = Track(self._next_id, d.cls, d.pos.copy(), d.cov.copy(), t, t)
        self._vote(tr, d.cls)
        if d.yaw is not None:
            tr.yaw = wrap(d.yaw)
            tr._yaw_c, tr._yaw_s = math.cos(2 * d.yaw), math.sin(2 * d.yaw)
        self._next_id += 1
        self.tracks.append(tr)

    def _housekeeping(self, t):
        self.tracks = [
            tr
            for tr in self.tracks
            if tr.confirmed or t - tr.t_last < self.tentative_timeout
        ]
        # two confirmed objects of one class closer than the class allows are one object
        for grp in {self.group(tr.cls) for tr in self.tracks}:
            trs = [
                tr for tr in self.tracks if self.group(tr.cls) == grp and tr.confirmed
            ]
            for a in trs:
                for b in trs:
                    if a is b or a not in self.tracks or b not in self.tracks:
                        continue
                    sep = min(
                        self.classes[a.cls].get("min_separation", 0.5),
                        self.classes[b.cls].get("min_separation", 0.5),
                    )
                    if np.linalg.norm(a.pos[:2] - b.pos[:2]) < sep:
                        keep, drop = (a, b) if a.hits >= b.hits else (b, a)
                        keep.hits += drop.hits
                        keep.tags |= drop.tags
                        keep.votes += drop.votes
                        keep.cls = keep.votes.most_common(1)[0][0]
                        self.tracks.remove(drop)

    # --------------------------------------------------------------- queries
    def get(self, cls: str) -> list[Track]:
        """Confirmed objects of a class, most seen first, at most max_count."""
        trs = sorted(
            (
                tr
                for tr in self.tracks
                if tr.cls == cls and tr.confirmed and self._in_area(tr)
            ),
            key=lambda tr: -tr.hits,
        )
        return trs[: self.classes[cls].get("max_count", 1)]

    def _in_area(self, tr: Track) -> bool:
        a = self.area_of.get(tr.cls)
        # map gate: an object only counts if it is where the map allows (area
        # radius + 3 map sigma), so props of a neighbouring course never do
        if not self.map_gate or a not in self.prior or a in self.map_wrong:
            return True
        c = self.fit.compose(self.prior[a])
        r = self.cfg["areas"][a].get("radius", 2.0) + 3.0 * self.map_sigma
        return math.hypot(tr.pos[0] - c.x, tr.pos[1] - c.y) < r

    def distrust_map(self, area: str) -> bool:
        """Nothing where the map puts this area: from now on count what was seen
        elsewhere too. True if that gives something.
        """
        self.map_wrong.add(area)
        return bool(self.get_any(self.area_classes(area)))

    def get_any(self, classes: list[str]) -> list[Track]:
        return [tr for c in classes for tr in self.get(c)]

    def nearest(
        self, classes, to: Pose, exclude_tag: str | None = None
    ) -> Track | None:
        trs = [
            tr
            for tr in self.get_any(classes)
            if not (exclude_tag and exclude_tag in tr.tags)
        ]
        return min(trs, key=lambda tr: to.dist_xy(tr.pose), default=None)

    # ------------------------------------------------------------ course map
    def set_prior(self, areas: dict[str, Pose], start: Pose | None = None):
        self.prior = dict(areas)
        self.prior_about = (
            np.array(start.xy()) if start else np.zeros(2)
        )  # the map turns about the start

    def area_classes(self, area: str) -> list[str]:
        return self.cfg["areas"].get(area, {}).get("classes", [])

    def area_seen(self, area: str, complete: bool = False) -> Pose | None:
        """Centre of what we saw of an area, weighted by certainty (a rough
        pinger fix counts for little once the prop itself is seen). With
        complete=True only when all ``count`` objects of the area are seen,
        so the centre means the same thing as on the map.
        """
        trs = self.get_any(self.area_classes(area))
        if not trs or (complete and len(trs) < self.cfg["areas"][area].get("count", 1)):
            return None
        w = np.array([1.0 / np.trace(tr.cov) for tr in trs])
        p = (np.array([tr.pos for tr in trs]) * w[:, None]).sum(0) / w.sum()
        yaws = [tr.yaw for tr in trs if tr.yaw is not None]
        return Pose(*p, yaws[0] if yaws else 0.0)

    def direction(self, tr: Track, robot: Pose) -> float:
        """Which way a flat object faces (mod 180 deg). Measured if the detector says
        so, else across the line through the signs beside it, else as on the map,
        else the way we look at it.
        """
        if tr.yaw is not None:
            return tr.yaw
        area = next(
            (a for a in self.cfg["areas"] if tr.cls in self.area_classes(a)), None
        )
        if area and "obstacle_points" in self.classes[tr.cls]:
            d = max(
                (o.pos[:2] - tr.pos[:2] for o in self.get_any(self.area_classes(area))),
                key=np.linalg.norm,
                default=np.zeros(2),
            )
            if np.linalg.norm(d) > 0.8:
                return math.atan2(d[0], -d[1])
        if area in self.prior and area not in self.map_wrong:
            return self.fit.compose(self.prior[area]).yaw
        return math.atan2(tr.pos[1] - robot.y, tr.pos[0] - robot.x)

    def area_guess(self, area: str) -> Pose | None:
        """Where an area most likely is: what we saw, else the fitted map."""
        seen = self.area_seen(area)
        if seen is not None:
            return seen
        p = self.prior.get(area)
        return self.fit.compose(p) if p is not None else None

    def refit_prior(self):
        """Fit the map onto areas already seen: the most likely shift and turn
        of the whole map given the error model (map_*_sigma). One area seen
        moves the map only part of the way, since that area has its own
        error; each further area adds evidence. Rough fixes (a pinger) count
        for little, as their own uncertainty is added.
        """
        A, b, W = [], [], []
        for a, p in self.prior.items():
            s = self.area_seen(a, complete=True)
            if s is None:
                continue
            trs = self.get_any(self.area_classes(a))
            var = self.map_sigma**2 + min(np.trace(tr.cov[:2, :2]) / 2 for tr in trs)
            # q = p + t + th * (-dy, dx), (dx, dy) = p - start: a small turn about the start
            dx, dy = p.x - self.prior_about[0], p.y - self.prior_about[1]
            for row, rhs in (([1, 0, -dy], s.x - p.x), ([0, 1, dx], s.y - p.y)):
                A.append(row)
                b.append(rhs)
                W.append(1.0 / var)
        if not A:
            return
        A, b, W = np.array(A, float), np.array(b, float), np.array(W)
        H = A.T @ (A * W[:, None]) + np.diag(
            [1 / self.map_start_sigma**2] * 2 + [1 / self.map_rot_sigma**2]
        )
        x = np.linalg.solve(H, A.T @ (W * b))
        c, th = self.prior_about, x[2]
        rc = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]) @ c
        self.fit = Pose(x[0] + c[0] - rc[0], x[1] + c[1] - rc[1], 0.0, th)
