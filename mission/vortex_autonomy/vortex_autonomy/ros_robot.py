"""The real robot interface: odometry and detections in, waypoint manager out.

python3 -m vortex_autonomy.ros_robot --config config/robosub.yaml --map premap.yaml --ros-args -r __ns:=/nautilus
"""

import argparse
import math
import threading
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose as PoseMsg
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray
from vortex_msgs.action import WaypointManager
from vortex_msgs.msg import LandmarkArray, ReferenceFilterQuat, Waypoint

from .bt import Status
from .geometry import Pose, wrap
from .mission import Mission, load
from .path_reference import SmoothReference
from .viz import markers
from .world import Detection

TOOLS = {"torpedo": "fire_torpedo", "dropper": "drop_marker"}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RosRobot(Node):
    """Detections must come in the odometry's frame."""

    def __init__(self, cfg):
        super().__init__("autonomy")
        self.lock = threading.Lock()
        self.odom, self.ref, self.frames = None, None, []
        self.goal_id, self.state, self.index, self.goal_handle = 0, "idle", 0, None
        self.classes = {
            (c["type"], s): name
            for name, c in cfg["classes"].items()
            for s in c["subtype"]
        }
        self.create_subscription(
            Odometry, "odom", self._on_odom, qos_profile_sensor_data
        )
        self.create_subscription(LandmarkArray, "landmarks", self._on_landmarks, 10)
        self.create_subscription(
            ReferenceFilterQuat,
            "guidance/dp_quat",
            self._on_reference,
            qos_profile_sensor_data,
        )
        self.nav = ActionClient(self, WaypointManager, "waypoint_manager")
        self.legs = []  # the last move asked for, for the markers
        self.viz = self.create_publisher(MarkerArray, "autonomy/markers", 10)
        # motion: path sends the controller a smooth path itself, instead of
        # goals to the waypoint manager and its reference filter
        self.smooth, self.goal, self.since = None, None, None
        if cfg["moves"].get("motion", "waypoints") == "path":
            self.smooth = SmoothReference()
            self.ref_pub = self.create_publisher(
                ReferenceFilterQuat, "guidance/dp_quat", qos_profile_sensor_data
            )
            self.t_ref = self.now()
            self.create_timer(0.02, self._step_reference)
        self.tools = {k: self.create_client(Trigger, v) for k, v in TOOLS.items()}

    # --- interface the mission uses
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self) -> Pose:
        return self.odom[0].with_()

    def reference(self) -> Pose | None:
        """Where the controller is told to be right now, None if not published lately."""
        return (
            self.ref[1]
            if self.ref is not None and self.now() - self.ref[0] < 1.0
            else None
        )

    def poll_detections(self):
        with self.lock:
            f, self.frames = self.frames, []
        return f

    def goto(self, legs, tol, yaw_tol, hold, pass_tol=0.35):
        self.legs = legs
        if self.smooth:
            with self.lock:
                self.smooth.start(legs, self.odom[0])
                self.goal, self.since, self.state = (
                    (legs[-1], tol, yaw_tol, hold),
                    None,
                    "running",
                )
            return
        goal = WaypointManager.Goal()
        for i, p in enumerate(legs):
            last = i == len(legs) - 1
            w = Waypoint()
            w.pose = PoseMsg()
            w.pose.position.x, w.pose.position.y, w.pose.position.z = map(
                float, (p.x, p.y, p.z)
            )
            w.pose.orientation.z, w.pose.orientation.w = (
                math.sin(p.yaw / 2),
                math.cos(p.yaw / 2),
            )
            # legs before the last are not stopped at; the waypoint manager cuts those
            # corners from pass_tol / 0.3 m away
            w.position_tolerance = float(tol if last else pass_tol)
            w.orientation_tolerance = float(yaw_tol if last else 0.35)
            w.hold_time_sec = float(hold if last else 0.0)
            goal.waypoints.append(w)
        self.goal_id += 1
        self.state, self.index = "running", 0
        k = self.goal_id
        self.nav.send_goal_async(
            goal, feedback_callback=lambda f: self._on_feedback(k, f)
        ).add_done_callback(lambda f: self._on_accepted(k, f))

    def nav_state(self):
        return self.state

    def nav_index(self):
        return self.smooth.path.i if self.smooth else self.index

    def cancel(self):
        if self.smooth:
            with self.lock:
                self.smooth.stop()
                self.goal, self.state = None, "idle"
            return
        self.goal_id += 1  # late answers for the old goal are ignored
        self.state = "idle"
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    def actuate(self, name):
        c = self.tools.get(name)
        if c is None or not c.wait_for_service(timeout_sec=1.0):
            return False
        f, end = c.call_async(Trigger.Request()), time.time() + 3.0
        while not f.done() and time.time() < end:
            time.sleep(0.02)
        return f.done() and f.result().success

    def log(self, msg):
        self.get_logger().info(msg)

    # --- callbacks
    def _on_odom(self, m):
        p = m.pose.pose.position
        self.odom = (
            Pose(p.x, p.y, p.z, yaw_of(m.pose.pose.orientation)),
            m.header.frame_id,
        )

    def _on_reference(self, m):
        self.ref = (
            self.now(),
            Pose(
                m.x,
                m.y,
                m.z,
                math.atan2(
                    2 * (m.qw * m.qz + m.qx * m.qy), 1 - 2 * (m.qy**2 + m.qz**2)
                ),
            ),
        )

    def _step_reference(self):
        t, dt = self.now(), self.now() - self.t_ref
        self.t_ref = t
        with self.lock:
            r = self.smooth
            if r.p is None or self.odom is None:
                return
            at = self.odom[0]
            r.step(min(dt, 0.1), np.array([at.x, at.y, at.z]))
            m = ReferenceFilterQuat()
            m.header.stamp, m.header.frame_id = (
                self.get_clock().now().to_msg(),
                self.odom[1],
            )
            m.x, m.y, m.z = map(float, r.p)
            m.qw, m.qz = math.cos(r.yaw / 2), math.sin(r.yaw / 2)
            m.x_dot, m.y_dot, m.z_dot = map(float, r.vel)
            m.yaw_dot = float(r.yaw_vel)
            if self.goal and self.state == "running":
                g, tol, yaw_tol, hold = self.goal
                if (
                    r.path.i == len(r.path.legs) - 1
                    and at.dist(g) < tol
                    and abs(wrap(at.yaw - g.yaw)) < yaw_tol
                ):
                    self.since = self.since or t
                    if t - self.since >= hold:
                        self.state = "succeeded"
                else:
                    self.since = None
        self.ref_pub.publish(m)

    def _on_landmarks(self, m):
        if self.odom is None:
            return
        here, frame = self.odom
        if m.header.frame_id != frame:
            self.get_logger().error(
                f"detections in {m.header.frame_id}, need {frame}",
                throttle_duration_sec=5.0,
            )
            return
        t, out = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, []
        for l in m.landmarks:
            cls = self.classes.get((l.type.value, l.subtype.value))
            if cls is None:
                continue
            q = l.pose.pose.position
            pos = np.array([q.x, q.y, q.z])
            d = pos - np.array([here.x, here.y, here.z])
            r = max(float(np.linalg.norm(d)), 1e-3)
            # error grows with range, most along the line of sight
            sr, sl = 0.05 + 0.06 * r, 0.02 + 0.015 * r
            cov = sl**2 * np.eye(3) + (sr**2 - sl**2) * np.outer(d, d) / r**2
            has_yaw = l.pose.covariance[35] < 10.0
            out.append(
                Detection(
                    cls,
                    t,
                    pos,
                    cov,
                    yaw_of(l.pose.pose.orientation) if has_yaw else None,
                )
            )
        with self.lock:
            self.frames.append((t, out))

    def _on_accepted(self, k, f):
        h = f.result()
        if k != self.goal_id:
            return
        if not h.accepted:
            self.state = "failed"
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(lambda r: self._on_result(k, r))

    def _on_feedback(self, k, f):
        if k == self.goal_id:
            self.index = f.feedback.current_index

    def _on_result(self, k, f):
        if k == self.goal_id:
            self.state = "succeeded" if f.result().result.success else "failed"


def course_map(path):
    """premap.yaml (objects in the start frame) -> the mission's course map."""
    with open(path) as f:
        d = yaml.safe_load(f)
    areas = {}
    for name, o in d["objects"].items():
        _, _, z, w = o["orientation"]
        x, y, depth = o["position"]
        areas[{"bin": "bins"}.get(name, name)] = {
            "x": x,
            "y": y,
            "z": depth,
            "yaw_deg": math.degrees(2 * math.atan2(z, w)),
        }
    return {"start": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}, "areas": areas}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--map")
    ap.add_argument("--tasks", nargs="*", help="only these tasks")
    a, ros = ap.parse_known_args()
    cfg = load(a.config)
    if a.tasks:
        cfg["mission"]["tasks"] = [
            t for t in cfg["mission"]["tasks"] if t["name"] in a.tasks
        ]
    rclpy.init(args=ros)
    robot = RosRobot(cfg)
    spin = threading.Thread(target=rclpy.spin, args=(robot,), daemon=True)
    spin.start()
    while robot.odom is None or not robot.nav.wait_for_server(timeout_sec=0.5):
        robot.get_logger().info(
            "waiting for odometry and the waypoint manager", throttle_duration_sec=5.0
        )
        time.sleep(0.1)
    m = Mission(robot, cfg, course_map(a.map) if a.map else None)
    k = 0
    try:
        while m.step() is Status.RUNNING:
            if k % 5 == 0:
                robot.viz.publish(
                    markers(
                        m.ctx, m.tree, robot.odom[1], robot.get_clock().now().to_msg()
                    )
                )
            k += 1
            time.sleep(0.1)
    finally:
        robot.cancel()
        time.sleep(0.5)
    robot.log(f"mission finished: {m.status.name} {m.ctx.bb.get('results', {})}")
    rclpy.shutdown()
    spin.join(timeout=2.0)


if __name__ == "__main__":
    main()
