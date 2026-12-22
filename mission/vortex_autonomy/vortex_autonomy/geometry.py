"""Poses in the odom frame (NED: x north, y east, z down = depth)."""

from __future__ import annotations

import math
from dataclasses import dataclass


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0

    def xy(self):
        return (self.x, self.y)

    def dist_xy(self, o: Pose) -> float:
        return math.hypot(o.x - self.x, o.y - self.y)

    def dist(self, o: Pose) -> float:
        return math.sqrt(
            (o.x - self.x) ** 2 + (o.y - self.y) ** 2 + (o.z - self.z) ** 2
        )

    def compose(self, local: Pose) -> Pose:
        """Local is expressed in this pose's frame (x forward, y right)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose(
            self.x + c * local.x - s * local.y,
            self.y + s * local.x + c * local.y,
            self.z + local.z,
            wrap(self.yaw + local.yaw),
        )

    def to_local(self, p: Pose) -> Pose:
        """P expressed in this pose's frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = p.x - self.x, p.y - self.y
        return Pose(
            c * dx + s * dy, -s * dx + c * dy, p.z - self.z, wrap(p.yaw - self.yaw)
        )

    def bearing_to(self, o: Pose) -> float:
        return math.atan2(o.y - self.y, o.x - self.x)

    def with_(self, **kw) -> Pose:
        d = {"x": self.x, "y": self.y, "z": self.z, "yaw": self.yaw}
        d.update(kw)
        return Pose(**d)
