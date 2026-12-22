#!/usr/bin/env python3
"""premap_viz.py <premap.yaml>: the surveyed premap as 3D markers in map, for RViz.
Pipes are cylinders, panels and boards boxes, the faint sphere is 3 sigma of the survey.
The vehicle is the TF axes in RViz. Topic: premap_markers (latched).
"""

import sys

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

# class prefix -> (shape, size x y z, rgb)
LOOK = [
    ("slalom_pipe_red", Marker.CYLINDER, (0.08, 0.08, 0.9), (1, 0.1, 0.1)),
    ("slalom_pipe_white", Marker.CYLINDER, (0.08, 0.08, 0.9), (1, 1, 1)),
    ("gate", Marker.CUBE, (0.05, 0.6, 0.6), (1, 0.3, 0.3)),
    ("torpedo_board", Marker.CUBE, (0.05, 0.9, 1.2), (0.2, 0.4, 1)),
    ("torpedo_opening", Marker.SPHERE, (0.15, 0.15, 0.15), (1, 1, 0)),
    ("bin_structure", Marker.CUBE, (0.9, 0.6, 0.3), (0.6, 0.2, 0.8)),
    ("bin", Marker.CUBE, (0.3, 0.3, 0.05), (0.8, 0.5, 1)),
    ("octagon", Marker.CYLINDER, (1.0, 1.0, 0.05), (1, 0.6, 0)),
    ("table", Marker.CUBE, (0.9, 0.9, 0.05), (0.9, 0.5, 0.1)),
    ("path_marker", Marker.CUBE, (1.2, 0.15, 0.02), (1, 0.5, 0)),
]


def look(cls):
    for prefix, shape, size, rgb in LOOK:
        if cls.startswith(prefix):
            return shape, size, rgb
    return Marker.SPHERE, (0.2, 0.2, 0.2), (0.5, 0.5, 0.5)


def main():
    rclpy.init()
    node = Node("premap_viz")
    frame = node.declare_parameter("map_frame", "nautilus/map").value
    base = node.declare_parameter("base_frame", "").value
    data = yaml.safe_load(open(sys.argv[1]))
    out = MarkerArray()

    def marker(ns, i, f, shape, size, rgba, xyz=(0, 0, 0)):
        m = Marker()
        m.header.frame_id = f
        m.ns, m.id, m.type = ns, i, shape
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = map(float, size)
        m.color.r, m.color.g, m.color.b, m.color.a = map(float, rgba)
        out.markers.append(m)
        return m

    for i, l in enumerate(data.get("landmarks") or []):
        shape, size, rgb = look(l["class"])
        p = l["position"]
        marker("premap", i, frame, shape, size, (*rgb, 0.9), p)
        s = max(l.get("sigma", [0.05])[:2])
        marker("sigma", i, frame, Marker.SPHERE, [6 * s] * 3, (*rgb, 0.2), p)
        t = marker(
            "label",
            i,
            frame,
            Marker.TEXT_VIEW_FACING,
            (0.15, 0.15, 0.15),
            (1, 1, 1, 1),
            (p[0], p[1], p[2] - 0.6),
        )
        t.text = f"{l['class']} ({l.get('observations', 0)})"
    if base:
        marker("vehicle", 0, base, Marker.CUBE, (0.9, 0.72, 0.4), (0.1, 1, 0.3, 0.6))
    pub = node.create_publisher(
        MarkerArray,
        "premap_markers",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    pub.publish(out)
    node.get_logger().info(
        f"{len(data.get('landmarks') or [])} surveyed objects on premap_markers"
    )
    rclpy.spin(node)


if __name__ == "__main__":
    main()
