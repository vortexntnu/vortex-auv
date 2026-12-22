"""Keeps moves clear of props already seen.

Every confirmed object of a class with ``obstacle_radius`` is a vertical
cylinder; ``obstacle_points`` puts the cylinders at offsets in the object's
frame instead (x along its normal, y to the side), for parts that are not
detected themselves, e.g. the posts of a gate beside each opening.

A leg that passes too close to a cylinder becomes the shortest path around
all of them: points on a ring around each cylinder are the nodes of a
visibility graph, and the shortest clear path through them is taken.
"""

from __future__ import annotations

import math

import numpy as np
from scipy.sparse.csgraph import shortest_path

from .geometry import Pose


def obstacles(ctx) -> list[tuple[np.ndarray, float]]:
    # half the diagonal: the vehicle may turn on the way
    hull = math.hypot(*ctx.vehicle["size"][:2]) / 2 + ctx.vehicle["clearance"]
    out = []
    for cls, cc in ctx.world.classes.items():
        r = cc.get("obstacle_radius")
        if not r:
            continue
        for tr in ctx.world.get(cls):
            pts = cc.get("obstacle_points")
            if not pts:
                out.append((tr.pos[:2].copy(), r + hull))
                continue
            yaw = ctx.world.direction(tr, ctx.robot.pose())
            c, s = math.cos(yaw), math.sin(yaw)
            for dx, dy in pts:
                out.append(
                    (
                        tr.pos[:2] + np.array([c * dx - s * dy, s * dx + c * dy]),
                        r + hull,
                    )
                )
    return out


def _blocked(P, Q, C, R):
    """blocked[i, k]: segment P[i]-Q[i] passes inside obstacle k. Starting
    inside one is fine as long as the move does not go closer to it.
    """
    ab = Q - P
    L = np.maximum((ab * ab).sum(1), 1e-9)
    t = np.clip(((C[None] - P[:, None]) * ab[:, None]).sum(2) / L[:, None], 0.0, 1.0)
    d = np.linalg.norm(P[:, None] + t[..., None] * ab[:, None] - C[None], axis=2)
    dp = np.linalg.norm(P[:, None] - C[None], axis=2)
    dq = np.linalg.norm(Q[:, None] - C[None], axis=2)
    return d < np.minimum(R[None], np.minimum(dp, dq) - 0.02)


def route(start: Pose, goal: Pose, obs) -> list[Pose]:
    """Poses to drive from start to goal (goal included)."""
    a, b = np.array(start.xy()), np.array(goal.xy())
    if not obs:
        return [goal]
    C = np.array([c for c, _ in obs])
    R = np.array([r for _, r in obs])
    ring = 1.0 / math.cos(math.pi / 8) + 0.05  # octagon around the circle
    ang = np.arange(8) * math.pi / 4
    pts = (
        C[:, None]
        + (R[:, None, None] * ring) * np.stack([np.cos(ang), np.sin(ang)], 1)[None]
    ).reshape(-1, 2)
    inside = (np.linalg.norm(pts[:, None] - C[None], axis=2) < R[None]).any(1)
    # a goal too close to a prop moves straight out of its space
    for _ in range(4):
        d = np.linalg.norm(b - C, axis=1)
        k = int(np.argmin(d - R))
        if d[k] >= R[k]:
            break
        out = (
            (b - C[k]) / d[k]
            if d[k] > 1e-6
            else (a - C[k]) / max(np.linalg.norm(a - C[k]), 1e-6)
        )
        b = C[k] + out * (R[k] + 0.02)
    goal = Pose(b[0], b[1], goal.z, goal.yaw)
    if not _blocked(a[None], b[None], C, R).any():
        return [goal]
    nodes = np.vstack([a, b, pts[~inside]])
    n = len(nodes)
    i, j = np.triu_indices(n, 1)
    ok = ~_blocked(nodes[i], nodes[j], C, R).any(1)
    w = np.zeros((n, n))
    dist = np.linalg.norm(nodes[i] - nodes[j], axis=1)
    w[i[ok], j[ok]] = dist[ok]
    w[j[ok], i[ok]] = dist[ok]
    _, pred = shortest_path(w, directed=False, indices=0, return_predecessors=True)
    if pred[1] < 0:
        return [goal]  # boxed in: go straight
    path, k = [], pred[1]
    while k != 0:
        path.append(nodes[k])
        k = pred[k]
    return [Pose(p[0], p[1], goal.z, goal.yaw) for p in reversed(path)] + [goal]


if __name__ == "__main__":  # self-check: a wall of posts across the way is gone around
    obs = [(np.array([5.0, y]), 0.5) for y in np.arange(-2.0, 2.1, 0.8)]
    p = route(Pose(0, 0, 1, 0), Pose(10, 0, 1, 0), obs)
    pts = [np.zeros(2)] + [np.array(q.xy()) for q in p]
    C, R = np.array([c for c, _ in obs]), np.array([r for _, r in obs])
    assert not _blocked(np.array(pts[:-1]), np.array(pts[1:]), C, R).any(), p
    assert len(p) > 1
    q = route(Pose(0, 0, 1, 0), Pose(4.9, 0, 1, 0), [(np.array([5.0, 0.0]), 0.5)])[-1]
    assert abs(q.x - 5.0) >= 0.5, q  # a goal inside a prop's space is moved out
    print("ok", [(round(q.x, 2), round(q.y, 2)) for q in p])
