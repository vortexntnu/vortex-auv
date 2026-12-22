"""Constant push without a controller: how fast does the simulated vehicle go? Holds depth and heading."""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q

rclpy.init()
n = Node("push_test")
s = {}
pub = n.create_publisher(WrenchStamped, "/nautilus/wrench_input", Q)
n.create_subscription(
    Odometry,
    "/nautilus/odom/stonefish",
    lambda m: s.update(m=m, new=True, t=time.time()),
    Q,
)


def state():
    p, q = s["m"].pose.pose.position, s["m"].pose.pose.orientation
    return (
        p.x,
        p.y,
        p.z,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)),
    )


def push(fx, fy, secs, y0, log=None):
    t0 = time.time()
    last = t0
    zp = state()[2]
    yp = state()[3]
    iz = push.iz
    while time.time() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.02)
        if time.time() - last < 0.05:
            continue
        dt = time.time() - last
        last = time.time()
        x, y, z, a = state()
        iz += 40 * (z - 1.0) * dt
        e = math.atan2(math.sin(a - y0), math.cos(a - y0))
        w = WrenchStamped()
        w.header.stamp = n.get_clock().now().to_msg()
        w.header.frame_id = "nautilus/base_link"
        w.wrench.force.x, w.wrench.force.y = float(fx), float(fy)
        w.wrench.force.z = max(
            -90.0, min(90.0, -iz - 120 * (z - 1.0) - 60 * (z - zp) / dt)
        )
        w.wrench.torque.z = max(
            -15.0, min(15.0, -25 * e - 20 * (a - yp) / dt if abs(a - yp) < 1 else 0.0)
        )
        zp, yp = z, a
        pub.publish(w)
        if log is not None:
            log.append((time.time() - t0, x, y))
    push.iz = iz


push.iz = 0.0
t = time.time()
while "m" not in s and time.time() - t < 40:
    rclpy.spin_once(n, timeout_sec=0.1)
if "m" not in s:
    sys.exit("no odometry")
y0 = state()[3]
push(0, 0, 8, y0)
for name, ux, uy in (("forward", 1, 0), ("sideways", 0, 1)):
    for F in (15, 30, 60):
        L = []
        push(F * ux, F * uy, 6, y0, L)
        k = next(i for i, q in enumerate(L) if q[0] > 4.0)
        v = math.dist(L[-1][1:], L[k][1:]) / (L[-1][0] - L[k][0])
        j = next(i for i, q in enumerate(L) if q[0] > 1.0)
        early = math.dist(L[j][1:], L[0][1:])
        print(
            f"{name:8} {F:3} N: {v:.2f} m/s after 5 s, {early * 100:4.1f} cm in the first second",
            flush=True,
        )
        push(-F * ux, -F * uy, 6, y0)
        push(0, 0, 3, y0)
