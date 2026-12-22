"""Task templates: short recipes made of skills.

A template gets its parameters from the mission file (classes, area, tool,
order...). Next year's tasks should mostly be new parameters for these
templates; a new template is only needed for a new kind of interaction.
Class names may contain ``{role}``; it is replaced by the chosen role.
"""

from __future__ import annotations

import math

import numpy as np

from .bt import Action, ForceSuccess, Lazy, Retry, Selector, Sequence, Status
from .geometry import Pose
from .skills import (
    SURFACE,
    Depth,
    Find,
    GoTo,
    Measure,
    PassThrough,
    Spin,
    Turn,
    UseTool,
    WaitUntil,
    facing,
    normal_toward,
    with_role,
)


def R(ctx, s: str) -> str:
    return with_role(ctx, [s])[0]


def Rs(ctx, items) -> list[str]:
    return with_role(ctx, items)


def right_of(n) -> np.ndarray:
    return np.array([-n[1], n[0]])  # NED, z down


# ------------------------------------------------------------------ crossing
def pass_through(name, p):
    """Cross an opening (gate half). p: area, prefer (classes, best first),
    classes (all opening classes, to find any), depth, after,
    width (of one opening, when there are two).
    """

    def pick_track(ctx):
        for c in Rs(ctx, p["prefer"]):
            trs = ctx.world.get(c)
            if trs:
                return trs[0]
        # the wanted one does not show up though another is in view: better through that one
        others = ctx.world.get_any(Rs(ctx, p["classes"]))
        if others:
            t0 = ctx.bb.setdefault(f"{name}_other_seen", ctx.robot.now())
            if ctx.robot.now() - t0 > p.get("role_wait_s", 15.0):
                return others[0]
        return None

    def opening(ctx):
        tr = pick_track(ctx)
        if tr is None:
            return None
        pos, n = tr.pos.copy(), normal_toward(tr, ctx)
        others = [t for t in ctx.world.get_any(Rs(ctx, p["classes"])) if t is not tr]
        if others and "width" in p:
            # the sign need not hang in the middle of its opening, but the divider
            # is halfway between the two signs: half an opening from there
            mid = 0.5 * (tr.pos[:2] + others[0].pos[:2])
            side = np.sign(np.dot(tr.pos[:2] - mid, right_of(n)))
            pos[:2] = mid + right_of(n) * side * p["width"] / 2
        return pos, n

    def note_side(ctx):
        """Which side the divider (between the openings) was on while passing."""
        tr = pick_track(ctx)
        others = [t for t in ctx.world.get_any(Rs(ctx, p["classes"])) if t is not tr]
        side = ctx.cfg["mission"].get("default_divider_side", "right")
        if tr is not None and others:
            n = normal_toward(tr, ctx)
            mid = 0.5 * (tr.pos[:2] + others[0].pos[:2])
            side = "right" if np.dot(mid - tr.pos[:2], right_of(n)) > 0 else "left"
        ctx.bb.setdefault("divider_side", side)  # first crossing (the gate) decides
        ctx.log(f"{name}: divider on the {side}")
        return True

    return Sequence(
        name,
        [
            Find(
                f"{name}: find",
                p["area"],
                p["classes"],
                found=lambda ctx: pick_track(ctx) is not None,
            ),
            Measure(f"{name}: measure", pick_track),
            Action(f"{name}: note side", note_side),
            PassThrough(
                f"{name}: pass",
                opening,
                depth_fn=lambda ctx: p.get("depth", ctx.robot.pose().z),
                after=p.get("after"),
                toward_fn=(lambda ctx: ctx.bb["start"])
                if p.get("toward") == "start"
                else None,
                span=p.get("span_m", 3.0),
            ),
            Action(
                f"{name}: done",
                lambda ctx: ctx.bb.__setitem__(f"{name}_passed", True) or True,
            ),
        ],
    )


def rows(name, p):
    """Pass rows of posts (slalom): each row is a centre post (``centre``)
    with side posts (``side``) left and right. Pass on ``divider_side`` (from
    the gate) so the centre post stays on the same side. p: area, centre,
    side, gap (centre to side post), max_rows, look_ahead_m.
    """

    def side_sign(ctx):
        # centre post on our right -> pass left of it. Either the task says the
        # side, or it is the side the divider was on at the first opening.
        side = p.get("centre_on") or ctx.bb.get("divider_side", "right")
        return -1.0 if side == "right" else 1.0

    def next_row(ctx):
        r = ctx.robot.pose()
        h = np.array(
            [
                math.cos(ctx.bb.get(f"{name}_heading", r.yaw)),
                math.sin(ctx.bb.get(f"{name}_heading", r.yaw)),
            ]
        )
        best = None
        for tr in ctx.world.get(p["centre"]):
            if "passed" in tr.tags:
                continue
            ahead = np.dot(tr.pos[:2] - np.array(r.xy()), h)
            if ahead < -0.3:
                continue
            if best is None or ahead < best[0]:
                best = (ahead, tr)
        return best[1] if best else None

    def current(ctx):
        return _by_id(ctx, ctx.bb.get(f"{name}_cur"))

    def choose(ctx):
        tr = next_row(ctx)
        if tr is not None:
            ctx.bb[f"{name}_cur"] = tr.id
        return tr is not None

    def side_posts(ctx, tr):
        """Side posts about one gap from a centre post."""
        return [
            s
            for s in ctx.world.get(p["side"])
            if abs(np.linalg.norm(s.pos[:2] - tr.pos[:2]) - p["gap"]) < 0.35 * p["gap"]
        ]

    def across(a, b, h):
        """Unit normal of the line a-b, pointing along h."""
        d = a - b
        n = np.array([d[1], -d[0]]) / max(np.linalg.norm(d), 1e-6)
        return n if np.dot(n, h) > 0 else -n

    def whole_row(ctx, tr, h):
        """(normal, [side posts]) when a side post is seen on each side of the
        centre post, on one line with it. The posts alone say which way the row
        faces, however the vehicle came to it.
        """
        near = side_posts(ctx, tr)
        pairs = [
            (np.linalg.norm(a.pos[:2] + b.pos[:2] - 2 * tr.pos[:2]), a, b)
            for i, a in enumerate(near)
            for b in near[i + 1 :]
        ]
        off, a, b = min(pairs, key=lambda q: q[0], default=(math.inf, None, None))
        return (
            (across(a.pos[:2], b.pos[:2], h), [a, b]) if off < 0.4 * p["gap"] else None
        )

    def row_plane(ctx):
        tr = current(ctx)
        if tr is None:
            return None
        yaw = ctx.bb.get(f"{name}_heading", ctx.robot.pose().yaw)
        h = np.array([math.cos(yaw), math.sin(yaw)])
        whole = {
            t.id: w for t in ctx.world.get(p["centre"]) if (w := whole_row(ctx, t, h))
        }
        if tr.id in whole:
            n, sides = whole[tr.id]
        else:
            # the other rows face about the same way; no whole row seen: the way we came
            if whole:
                h = sum(n for n, _ in whole.values())
                h = h / np.linalg.norm(h)
            # a side post nearly straight ahead belongs to the next row
            one = [(across(s.pos[:2], tr.pos[:2], h), s) for s in side_posts(ctx, tr)]
            n, post = max(one, key=lambda q: np.dot(q[0], h), default=(h, None))
            if post is None or np.dot(n, h) < math.cos(math.radians(45)):
                n, sides = h, []
            else:
                sides = [post]
        lat = right_of(n) * side_sign(ctx)
        side_post = [s for s in sides if np.dot(s.pos[:2] - tr.pos[:2], lat) > 0]
        if side_post:
            mid = 0.5 * (
                tr.pos[:2]
                + min(
                    side_post, key=lambda s: np.linalg.norm(s.pos[:2] - tr.pos[:2])
                ).pos[:2]
            )
        else:
            mid = tr.pos[:2] + lat * p["gap"] / 2
        return np.array([mid[0], mid[1], tr.pos[2]]), n

    def start(ctx):
        r = ctx.robot.pose()
        g = ctx.world.area_guess(p["area"])
        ctx.bb[f"{name}_heading"] = facing(r, g) if g and r.dist_xy(g) > 1.0 else r.yaw
        ctx.bb[f"{name}_count"] = 0
        return True

    def passed(ctx):
        tr = current(ctx)
        if tr is not None:
            tr.tags.add("passed")
            _, n = row_plane(ctx) or (None, None)
            ctx.bb[f"{name}_count"] += 1
            if n is not None:
                ctx.bb[f"{name}_heading"] = math.atan2(n[1], n[0])
        at = f" at {tr.pos[0]:.1f}, {tr.pos[1]:.1f}" if tr else ""
        ctx.log(f"{name}: row {ctx.bb[f'{name}_count']} passed, centre post{at}")
        return True

    def ahead_area(ctx):
        # look for the next row straight ahead along the channel
        r = ctx.robot.pose()
        yaw = ctx.bb.get(f"{name}_heading", r.yaw)
        return r.compose(Pose(p["look_ahead_m"], 0, 0, 0)).with_(yaw=yaw)

    def one_row(ctx):
        if ctx.bb[f"{name}_count"] >= p["max_rows"]:
            return None
        first = ctx.bb[f"{name}_count"] == 0
        find = (
            Find(
                f"{name}: find row",
                p["area"],
                [p["centre"]],
                found=lambda c: next_row(c) is not None,
            )
            if first
            else LookAhead(
                f"{name}: next row", ahead_area, found=lambda c: next_row(c) is not None
            )
        )
        return Sequence(
            f"{name}: row",
            [
                find,
                Action(f"{name}: choose row", choose),
                Retry(
                    f"{name}: through row",
                    Sequence(
                        f"{name}: through",
                        ROW_MOVES[p.get("method", "straight")](
                            name, p, current, row_plane
                        ),
                    ),
                    2,
                ),
                Action(f"{name}: mark", passed),
            ],
        )

    return Sequence(
        name,
        [
            Action(f"{name}: start", start),
            RepeatWhile(f"{name}: rows", one_row),
            Action(f"{name}: any row", lambda ctx: ctx.bb[f"{name}_count"] > 0),
        ],
    )


def straight_through(name, p, current, plane):
    """Look at the row, line up in front of the gap, drive straight through."""
    return [
        Measure(
            f"{name}: measure row",
            current,
            seconds=3.0,
            stay_m=p.get("look_from_m", 3.5),
            flow=p.get("flow", True),
        ),
        PassThrough(
            f"{name}: pass row",
            plane,
            depth_fn=lambda c: p.get("depth", c.robot.pose().z),
            before=p.get("before", 1.0),
            after=p.get("after", 0.6),
        ),
    ]


ROW_MOVES = {"straight": straight_through}


class RepeatWhile(Lazy):
    """Builds and runs body_fn(ctx) again and again until it returns None or a
    run fails. Succeeds when stopped by None.
    """

    def update(self, ctx):
        while self.sub is not None:
            s = self.sub.tick(ctx)
            if s is not Status.SUCCESS:
                return s
            self.sub = self.fn(ctx)
        return Status.SUCCESS


def LookAhead(name, pose_fn, found):
    """Short search: look ahead from a point, sweep a little."""
    at = {}  # worked out once: asked again on the way it would keep moving ahead of us

    def plan(ctx):
        at.update(here=ctx.robot.pose(), there=pose_fn(ctx))
        return True

    def look(side, turn):
        return Sequence(
            f"{name}: {side}",
            [
                Turn(f"{name}: turn {side}", lambda c: at["there"].yaw + turn),
                Action(f"{name}: seen?", found),
            ],
        )

    return Selector(
        name,
        [
            Action(f"{name}: seen", found),
            Sequence(
                f"{name}: look",
                [
                    Action(f"{name}: plan", plan),
                    GoTo(
                        f"{name}: ahead",
                        lambda c: [at["here"].with_(yaw=at["there"].yaw), at["there"]],
                        tol=0.5,
                        yaw_tol=0.3,
                        hold=1.0,
                    ),
                    Action(f"{name}: seen?", found),
                ],
            ),
            look("left", -0.6),
            look("right", 0.6),
        ],
    )


# --------------------------------------------------------------- tool tasks
def drop(name, p):
    """Drop markers into containers seen from above, one per container.
    p: area, targets (classes, best first), fallback (classes used when no
    target is left), tool, height (tool above the container), count.
    """

    def free(ctx):
        used = ctx.bb.setdefault(f"{name}_used", set())
        for c in Rs(ctx, p["targets"]) + Rs(ctx, p.get("fallback", [])):
            for tr in ctx.world.get(c):
                if tr.id not in used:
                    return tr
        return None

    def target(ctx):
        """The reserved container, None once a better one is known: its image
        may turn out to be another when seen from close up.
        """
        tr, best = _by_id(ctx, ctx.bb.get(f"{name}_target")), free(ctx)
        order = Rs(ctx, p["targets"]) + Rs(ctx, p.get("fallback", []))
        if tr is None or (
            best is not None and order.index(best.cls) < order.index(tr.cls)
        ):
            return None
        return tr

    def reserve(ctx):
        tr = free(ctx)
        if tr is None:
            return False
        ctx.bb[f"{name}_target"] = tr.id
        return True

    def done(ctx):
        ctx.bb[f"{name}_used"].add(ctx.bb[f"{name}_target"])
        return True

    def all_seen(ctx):
        n = ctx.cfg["areas"][p["area"]].get("count", 1)
        return (
            len(
                ctx.world.get_any(
                    Rs(ctx, p["targets"]) + Rs(ctx, p.get("fallback", []))
                )
            )
            >= n
        )

    def role_seen(ctx):
        # any container will do only when the right one is not among them: all seen, and time to read them
        if any(ctx.world.get(c) for c in Rs(ctx, p["targets"])):
            return True
        if not all_seen(ctx):
            return False
        t0 = ctx.bb.setdefault(f"{name}_all_seen", ctx.robot.now())
        return ctx.robot.now() - t0 > p.get("role_wait_s", 10.0)

    above = lambda ctx, tr: (
        [tr.pos[0], tr.pos[1], tr.pos[2] - p["height"]],
        ctx.robot.pose().yaw,
    )
    known = lambda ctx: free(ctx) is not None
    steps = [
        Selector(
            f"{name}: look",
            [
                Find(
                    f"{name}: find",
                    p["area"],
                    p["targets"] + p.get("fallback", []),
                    found=role_seen,
                ),
                Action(f"{name}: any container", known),
            ],
        )
    ]
    for k in range(1, p.get("count", 2) + 1):
        steps.append(
            ForceSuccess(
                f"{name}: marker {k}",
                Retry(
                    f"{name}: marker {k}",
                    Sequence(
                        f"{name}: marker {k}",
                        [
                            Selector(
                                f"{name}: another {k}",
                                [
                                    Action(
                                        f"{name}: known {k}",
                                        lambda ctx: known(ctx) or all_seen(ctx),
                                    ),
                                    Find(
                                        f"{name}: find {k}",
                                        p["area"],
                                        p["targets"] + p.get("fallback", []),
                                        found=known,
                                    ),
                                ],
                            ),
                            Action(f"{name}: choose {k}", reserve),
                            Measure(f"{name}: measure {k}", target, seconds=4.0),
                            UseTool(f"{name}: drop {k}", target, p["tool"], above),
                            Action(f"{name}: dropped {k}", done),
                        ],
                    ),
                    3,
                ),
            )
        )
    steps.append(
        Action(f"{name}: any dropped", lambda ctx: bool(ctx.bb.get(f"{name}_used")))
    )
    return Sequence(name, steps)


def shoot(name, p):
    """Fire through openings of a flat board in order. p: area, board (class),
    openings (classes in firing order), tool, distance (tool to board).
    """

    def board(ctx):
        trs = ctx.world.get(R(ctx, p["board"]))
        return trs[0] if trs else None

    def opening(k):
        def pick(ctx):
            trs = ctx.world.get(R(ctx, p["openings"][k]))
            return trs[0] if trs else None

        return pick

    def aim(ctx, tr):
        b = board(ctx)
        ref = b if b is not None and b.yaw is not None else tr
        n = normal_toward(ref, ctx)
        xyz = tr.pos.copy()
        xyz[:2] -= n * p["distance"]
        return xyz, math.atan2(n[1], n[0])

    def fired(ctx):
        ctx.bb[f"{name}_fired"] = True
        return True

    steps = [
        Find(
            f"{name}: find",
            p["area"],
            [p["board"]] + list(p["openings"]),
            found=lambda ctx: board(ctx) is not None or opening(0)(ctx) is not None,
        ),
        Measure(
            f"{name}: measure", lambda ctx: board(ctx) or opening(0)(ctx), seconds=5.0
        ),
    ]
    for k in range(len(p["openings"])):
        steps.append(
            ForceSuccess(
                f"{name}: shot {k + 1}",
                Retry(
                    f"{name}: shot {k + 1}",
                    Sequence(
                        f"{name}: shot {k + 1}",
                        [
                            Selector(
                                f"{name}: know opening {k + 1}",
                                [
                                    Action(
                                        f"{name}: known {k + 1}",
                                        lambda ctx, k=k: opening(k)(ctx) is not None,
                                    ),
                                    Sequence(
                                        f"{name}: look again {k + 1}",
                                        [  # from where the whole board is in view
                                            Measure(
                                                f"{name}: board again {k + 1}", board
                                            ),
                                            WaitUntil(
                                                f"{name}: seen {k + 1}",
                                                lambda ctx, k=k: opening(k)(ctx)
                                                is not None,
                                                8.0,
                                            ),
                                        ],
                                    ),
                                ],
                            ),
                            Measure(
                                f"{name}: opening {k + 1}", opening(k), seconds=3.0
                            ),
                            UseTool(
                                f"{name}: fire {k + 1}", opening(k), p["tool"], aim
                            ),
                            Action(f"{name}: fired {k + 1}", fired),
                        ],
                    ),
                    3,
                ),
            )
        )
    steps.append(
        Action(f"{name}: any fired", lambda ctx: ctx.bb.get(f"{name}_fired", False))
    )
    return Sequence(name, steps)


# ------------------------------------------------------------------ surface
def surface(name, p):
    """Surface inside a floating area and score extras there. p: area,
    classes (area marker classes), depth_under, face (image classes by
    preference), spin_turns.
    """

    def centre(ctx):
        g = ctx.world.area_guess(p["area"])
        return g

    def face_image(ctx):
        r = ctx.robot.pose()
        for c in Rs(ctx, p.get("face", [])):
            trs = ctx.world.get(c)
            if trs:
                return facing(r, trs[0].pose)
        return r.yaw

    return Sequence(
        name,
        [
            Find(f"{name}: find", p["area"], p["classes"]),
            Depth(
                f"{name}: below the frame", p["depth_under"]
            ),  # before going in, not on the way
            GoTo(
                f"{name}: under centre",
                lambda ctx: (
                    lambda g: g
                    and Pose(g.x, g.y, p["depth_under"], facing(ctx.robot.pose(), g))
                )(centre(ctx)),
                tol=0.3,
            ),
            ForceSuccess(
                f"{name}: look for images", Turn(f"{name}: face image", face_image)
            ),
            # the normal tolerance would call it done while still under water
            Depth(f"{name}: surface", SURFACE, tol=0.12, hold=2.0),
            ForceSuccess(
                f"{name}: spin",
                Spin(f"{name}: spin", lambda ctx: p.get("spin_turns", 0)),
            ),
            Depth(f"{name}: submerge", p["depth_under"]),
        ],
    )


TEMPLATES = {
    "pass_through": pass_through,
    "rows": rows,
    "drop": drop,
    "shoot": shoot,
    "surface": surface,
}


# what each template needs, and what it may have (check.py)
PARAMS = {
    "pass_through": (
        "area prefer classes",
        "width depth after toward span_m role_wait_s",
    ),
    "rows": (
        "area centre side gap max_rows look_ahead_m",
        "centre_on depth before after look_from_m method",
    ),
    "drop": ("area targets tool height", "fallback count role_wait_s"),
    "shoot": ("area board openings tool distance", ""),
    "surface": ("area classes depth_under", "face spin_turns"),
}


def _by_id(ctx, i):
    return next((tr for tr in ctx.world.tracks if tr.id == i), None)
