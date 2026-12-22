"""A point that glides along straight legs: cruises at ``speed``, slows for sharp
corners, for a vehicle that falls behind, and to a stop at the last point.
A new path starts from where the point is and keeps the speed it has.
"""

import math

import numpy as np

from .geometry import wrap


class PathReference:
    def __init__(self, speed=0.3, accel=0.15, behind_m=0.6, beside_m=0.15):
        self.speed, self.accel, self.behind, self.beside = (
            speed,
            accel,
            behind_m,
            beside_m,
        )
        self.at, self.v, self.legs, self.i = None, 0.0, [], 0
        self.dir = np.zeros(3)

    def start(self, points, at):
        """points: [xyz]; at: where the reference is, for the first path."""
        self.at = np.array(at if self.at is None or not self.legs else self.at, float)
        self.legs, self.i = [np.array(p, float) for p in points], 0
        d = self.legs[0] - self.at
        n = np.linalg.norm(d)
        self.v *= (
            max(0.0, float(self.dir @ d) / n) if n > 1e-6 else 0.0
        )  # what of the speed points the new way

    def _corner_speed(self, i):
        """Speed to pass point i with: full straight on, slow around a sharp corner."""
        if i >= len(self.legs) - 1:
            return 0.0
        a, b = (
            self.legs[i] - (self.legs[i - 1] if i else self.at),
            self.legs[i + 1] - self.legs[i],
        )
        n = np.linalg.norm(a) * np.linalg.norm(b)
        return self.speed * max(0.3, float(a @ b) / n) if n > 1e-9 else self.speed

    def step(self, dt, vehicle):
        """Move on by dt [s], given where the vehicle is. Returns the point."""
        left, allowed = 0.0, self.speed
        p = self.at
        for i in range(self.i, len(self.legs)):  # able to brake for everything ahead
            left += np.linalg.norm(self.legs[i] - p)
            p = self.legs[i]
            allowed = min(
                allowed, math.sqrt(self._corner_speed(i) ** 2 + 2 * self.accel * left)
            )
        away = self.at - vehicle
        allowed *= min(1.0, max(0.0, 2.0 - np.linalg.norm(away) / self.behind))
        # beside the line it slows down, so the vehicle is on it before it goes
        # far along it. Never to a stop: a steady current may hold it off.
        beside = np.linalg.norm(away - (away @ self.dir) * self.dir)
        allowed *= min(1.0, max(0.15, 2.0 - beside / self.beside))
        self.v += max(-2 * self.accel * dt, min(self.accel * dt, allowed - self.v))
        move = self.v * dt
        while move > 0:
            d = self.legs[self.i] - self.at
            n = np.linalg.norm(d)
            if n > move:
                self.dir = d / n
                self.at = self.at + self.dir * move
                break
            self.at, move = self.legs[self.i].copy(), move - n
            if self.i == len(self.legs) - 1:
                self.v = 0.0
                break
            self.i += 1
        return self.at


class SmoothReference:
    """PathReference through a fast third order filter: pose, and the velocity
    that belongs to it, without jumps. This is what the controller follows.
    """

    def __init__(self, omega=3.0, turn_rate=0.35, turn_accel=0.2):
        self.path, self.w = PathReference(), omega
        self.turn_rate, self.turn_accel = turn_rate, turn_accel
        self.p = self.vel = self.acc = None
        self.yaw, self.yaw_vel, self.yaw_goals = 0.0, 0.0, []

    def start(self, legs, here):
        """legs, here: Pose. here is where the vehicle is, for the first path."""
        if self.p is None:
            self.p, self.vel, self.acc = (
                np.array([here.x, here.y, here.z]),
                np.zeros(3),
                np.zeros(3),
            )
            self.yaw = here.yaw
        self.path.start([(q.x, q.y, q.z) for q in legs], self.p)
        self.yaw_goals = [q.yaw for q in legs]

    def stop(self):
        """Brake along the way it moves."""
        if self.p is not None:
            d = self.path.dir * self.path.v**2 / (2 * self.path.accel)
            yaw = self.yaw
            self.path.start([self.path.at + d], self.p)
            self.yaw_goals = [yaw]

    def step(self, dt, vehicle):
        """vehicle: xyz. Moves the reference on by dt."""
        goal = self.path.step(dt, vehicle)
        n = max(1, math.ceil(dt / 0.02))
        h, w = dt / n, self.w
        for _ in range(n):
            jerk = w**3 * (goal - self.p) - 3 * w**2 * self.vel - 3 * w * self.acc
            self.p, self.vel, self.acc = (
                self.p + h * self.vel,
                self.vel + h * self.acc,
                self.acc + h * jerk,
            )
            e = wrap(self.yaw_goals[self.path.i] - self.yaw)
            # as fast as still lets it brake for the goal
            want = math.copysign(
                min(
                    self.turn_rate,
                    math.sqrt(2 * 0.7 * self.turn_accel * abs(e)),
                    2.0 * abs(e),
                ),
                e,
            )
            self.yaw_vel += max(
                -self.turn_accel * h, min(self.turn_accel * h, want - self.yaw_vel)
            )
            self.yaw = wrap(self.yaw + h * self.yaw_vel)
