"""Other ways to turn detections into objects, for A/B tests in the mock.

Same queries as World (tracks with pos/cov/cls/yaw/hits/tags), different
estimate:
- ClusterWorld: HDBSCAN over the last 15 s of detections, clusters with at
  least 4 members become frames, replaced by newer clusters nearby.
- KdeWorld: per class, all detections with a 25 s half-life weight; peaks are
  weighted centroids of the remaining points, 0.5 m suppressed around each;
  points > 5 m from the map guess are ignored.
- HeatmapWorld: the Kalman world, but poles come from a blurred 2D histogram
  of all pole detections (peaks + suppression, colour by majority).
"""

from __future__ import annotations

import math
from collections import Counter

import numpy as np
from scipy.ndimage import gaussian_filter
from sklearn.cluster import HDBSCAN

from .world import Track, World


def _axial_mean(yaws):
    yaws = [y for y in yaws if y is not None]
    if not yaws:
        return None
    return 0.5 * math.atan2(
        sum(math.sin(2 * y) for y in yaws), sum(math.cos(2 * y) for y in yaws)
    )


class _PointWorld(World):
    """Keeps raw detections per group; subclasses rebuild objects from them."""

    rebuild_every = 1.0

    def __init__(self, cfg):
        super().__init__(cfg)
        self.pts: dict[str, list] = {}  # group -> [(t, xyz, cls, yaw)]
        self._next_build = 0.0

    def add(self, dets, t):
        self._t = t
        for d in dets:
            if d.cls in self.classes:
                self.pts.setdefault(self.group(d.cls), []).append(
                    (t, d.pos, d.cls, d.yaw)
                )
        if t >= self._next_build:
            self._next_build = t + self.rebuild_every
            for g in list(self.pts):
                self._rebuild(g, t)

    def _make(self, g, centre, members, t, weight=None):
        """Object from a set of member points; keeps id/tags of the nearest old object."""
        xyz = np.array([m[1] for m in members])
        cls = Counter()
        for m in members:
            cls[m[2]] += self.classes[m[2]].get("vote", 1.0)
        c = cls.most_common(1)[0][0]
        cov = np.cov(xyz.T) / max(len(xyz), 1) if len(xyz) > 2 else np.eye(3) * 0.25
        cov = cov + np.eye(3) * 0.003
        return {
            "pos": np.array(centre, dtype=float),
            "cov": cov,
            "cls": c,
            "yaw": _axial_mean([m[3] for m in members]),
            "hits": len(members),
            "t_last": max(m[0] for m in members),
        }

    def _replace(self, g, objs, t, match_m=1.0, keep_old=True):
        old = [tr for tr in self.tracks if self.group(tr.cls) == g]
        new = []
        for o in objs:
            near = min(
                old,
                key=lambda tr: np.linalg.norm(tr.pos[:2] - o["pos"][:2]),
                default=None,
            )
            if (
                near is not None
                and np.linalg.norm(near.pos[:2] - o["pos"][:2]) < match_m
            ):
                old.remove(near)
                tr = near
            else:
                tr = Track(self._next_id, o["cls"], o["pos"], o["cov"], t, t)
                self._next_id += 1
            tr.pos, tr.cov, tr.cls, tr.yaw = o["pos"], o["cov"], o["cls"], o["yaw"]
            tr.hits, tr.t_last, tr.confirmed = o["hits"], o["t_last"], True
            new.append(tr)
        keep = old if keep_old else []
        self.tracks = [tr for tr in self.tracks if self.group(tr.cls) != g] + new + keep


class ClusterWorld(_PointWorld):
    window_s, min_poses = 15.0, 4

    def _rebuild(self, g, t):
        self.window_s = self.cfg["world"].get("cluster_window_s", self.window_s)
        recent = [p for p in self.pts[g] if t - p[0] <= self.window_s]
        self.pts[g] = recent
        if len(recent) < self.min_poses:
            return
        xyz = np.array([p[1] for p in recent])
        labels = HDBSCAN(min_cluster_size=self.min_poses).fit_predict(xyz)
        objs = []
        for k in set(labels) - {-1}:
            mem = [p for p, l in zip(recent, labels) if l == k]
            objs.append(self._make(g, np.median([m[1] for m in mem], axis=0), mem, t))
        # frames persist until a new cluster replaces them
        self._replace(g, objs, t, keep_old=True)


class KdeWorld(_PointWorld):
    half_life, suppression, max_peaks, min_points, gate_m = 25.0, 0.5, 5, 5, 5.0

    def add(self, dets, t):
        keep = []
        for d in dets:
            if d.cls not in self.classes:
                continue
            area = next(
                (a for a in self.cfg["areas"] if d.cls in self.area_classes(a)), None
            )
            guess = self.fit.compose(self.prior[area]) if area in self.prior else None
            if (
                guess is not None
                and math.hypot(d.pos[0] - guess.x, d.pos[1] - guess.y) > self.gate_m
            ):
                continue
            keep.append(d)
        super().add(keep, t)

    def _rebuild(self, g, t):
        objs = []
        for cls in {p[2] for p in self.pts[g]}:  # per class, as the original
            pts = [p for p in self.pts[g] if p[2] == cls][-2000:]
            if len(pts) < self.min_points:
                continue
            xy = np.array([p[1][:2] for p in pts])
            w = np.exp(
                -math.log(2)
                * np.maximum(t - np.array([p[0] for p in pts]), 0)
                / self.half_life
            )
            w = w / w.sum()
            rem = np.ones(len(xy), bool)
            for _ in range(min(self.max_peaks, self.classes[cls].get("max_count", 1))):
                if not rem.any() or w[rem].sum() < 0.01:
                    break
                c = (xy[rem] * w[rem, None]).sum(0) / w[rem].sum()
                near = np.linalg.norm(xy - c, axis=1) < self.suppression
                mem = [p for p, m in zip(pts, near & rem) if m] or [
                    pts[int(np.argmin(np.linalg.norm(xy - c, axis=1)))]
                ]
                z = float(np.median([m[1][2] for m in mem]))
                objs.append(self._make(g, [c[0], c[1], z], mem, t))
                rem &= ~near
        self._replace(g, objs, t, keep_old=False)


class HeatmapWorld(World):
    """Kalman world; the pole group comes from a 2D detection heatmap."""

    res, sigma_m, suppress_m, peak_frac = 0.05, 0.1, 0.5, 0.15

    def __init__(self, cfg):
        super().__init__(cfg)
        self.pole_pts = []
        self._next_build = 0.0
        self._poles: list[Track] = []

    def add(self, dets, t):
        poles = [
            d for d in dets if d.cls in self.classes and self.group(d.cls) == "pole"
        ]
        self.tracks = [tr for tr in self.tracks if self.group(tr.cls) != "pole"]
        super().add([d for d in dets if not any(d is q for q in poles)], t)
        self.tracks += self._poles
        self.pole_pts += [(t, d.pos, d.cls) for d in poles]
        if t >= self._next_build and self.pole_pts:
            self._next_build = t + 1.0
            self._build(t)

    def _build(self, t):
        xy = np.array([p[1][:2] for p in self.pole_pts])
        lo = xy.min(0) - 1.0
        n = np.ceil((xy.max(0) + 1.0 - lo) / self.res).astype(int) + 1
        img = np.zeros(n)
        idx = ((xy - lo) / self.res).astype(int)
        np.add.at(img, (idx[:, 0], idx[:, 1]), 1.0)
        img = gaussian_filter(img, self.sigma_m / self.res)
        peaks = []
        work = img.copy()
        for _ in range(9):
            i = np.unravel_index(np.argmax(work), work.shape)
            if work[i] < self.peak_frac * img.max():
                break
            peaks.append(np.array(i) * self.res + lo)
            r = int(self.suppress_m / self.res)
            work[max(0, i[0] - r) : i[0] + r + 1, max(0, i[1] - r) : i[1] + r + 1] = 0
        old = list(self._poles)
        new = []
        for c in peaks:
            near = np.linalg.norm(xy - c, axis=1) < self.suppress_m / 2
            mem = [p for p, m in zip(self.pole_pts, near) if m]
            if len(mem) < 3:
                continue
            votes = Counter(m[2] for m in mem)
            z = float(np.median([m[1][2] for m in mem]))
            pos = np.array([c[0], c[1], z])
            cov = np.cov(np.array([m[1] for m in mem]).T) / len(mem) + np.eye(3) * 0.003
            tr = min(old, key=lambda o: np.linalg.norm(o.pos[:2] - c), default=None)
            if tr is not None and np.linalg.norm(tr.pos[:2] - c) < 0.5:
                old.remove(tr)
            else:
                tr = Track(self._next_id, "pole_red", pos, cov, t, t)
                self._next_id += 1
            tr.pos, tr.cov, tr.cls, tr.hits, tr.confirmed = (
                pos,
                cov,
                votes.most_common(1)[0][0],
                len(mem),
                True,
            )
            tr.t_last = max(m[0] for m in mem)
            new.append(tr)
        self._poles = new
        self.tracks = [tr for tr in self.tracks if self.group(tr.cls) != "pole"] + new


ESTIMATORS = {
    "kalman": World,
    "cluster": ClusterWorld,
    "kde": KdeWorld,
    "heatmap": HeatmapWorld,
}
