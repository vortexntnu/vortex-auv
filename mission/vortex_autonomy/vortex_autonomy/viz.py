"""What the mission believes and does, as markers for Foxglove or RViz (topic autonomy/markers)."""

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

# class name starts with -> (shape, size, rgb)
LOOK = [
    ("pole_red", Marker.CYLINDER, (0.08, 0.08, 0.9), (1.0, 0.1, 0.1)),
    ("pole_white", Marker.CYLINDER, (0.08, 0.08, 0.9), (1.0, 1.0, 1.0)),
    ("gate", Marker.CUBE, (0.3, 0.3, 0.3), (1.0, 0.4, 0.4)),
    ("bin", Marker.CUBE, (0.3, 0.3, 0.1), (0.7, 0.4, 1.0)),
    ("torpedo_board", Marker.SPHERE, (0.3, 0.3, 0.3), (0.2, 0.4, 1.0)),
    ("torpedo", Marker.SPHERE, (0.13, 0.13, 0.13), (1.0, 1.0, 0.0)),
    ("octagon", Marker.CYLINDER, (0.6, 0.6, 0.05), (1.0, 0.6, 0.0)),
]


def markers(ctx, tree, frame, stamp) -> MarkerArray:
    out = MarkerArray()

    def add(ns, i, kind, size, rgb, xyz=(0.0, 0.0, 0.0), text="", alpha=0.9):
        m = Marker(ns=ns, id=i, type=kind, text=text)
        m.header.frame_id, m.header.stamp = frame, stamp
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = map(float, size)
        m.color.r, m.color.g, m.color.b, m.color.a = *map(float, rgb), alpha
        m.lifetime.sec = 2  # what is no longer believed disappears by itself
        out.markers.append(m)
        return m

    for tr in ctx.world.tracks:
        kind, size, rgb = next(
            (v for k, *v in LOOK if tr.cls.startswith(k)),
            (Marker.SPHERE, (0.2,) * 3, (0.6,) * 3),
        )
        add(
            "object",
            tr.id,
            kind,
            size,
            rgb,
            tr.pos,
            alpha=0.9 if tr.confirmed else 0.25,
        )
        if tr.confirmed:
            add(
                "label",
                tr.id,
                Marker.TEXT_VIEW_FACING,
                (0.0, 0.0, 0.15),
                (1, 1, 1),
                (tr.pos[0], tr.pos[1], tr.pos[2] - 0.6),
                f"{tr.cls} {tr.hits}",
            )

    here = ctx.robot.pose()
    legs = ctx.robot.legs
    if legs:
        line = add("path", 0, Marker.LINE_STRIP, (0.05, 0.0, 0.0), (0.1, 1.0, 0.3))
        line.points = [
            Point(x=float(p.x), y=float(p.y), z=float(p.z))
            for p in (here, *legs[ctx.robot.nav_index() :])
        ]
    if ctx.bb.get("aim"):
        add("aim", 0, Marker.SPHERE, (0.08,) * 3, (1.0, 0.0, 1.0), ctx.bb["aim"][1])
    doing = " > ".join(tree.running_path().split(" > ")[-2:])
    add(
        "doing",
        0,
        Marker.TEXT_VIEW_FACING,
        (0.0, 0.0, 0.25),
        (0.3, 1.0, 1.0),
        (here.x, here.y, here.z - 0.9),
        doing,
    )
    return out
