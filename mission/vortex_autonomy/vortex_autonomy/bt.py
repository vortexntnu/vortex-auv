"""A small behavior tree core.

Same ideas and names as py_trees (Status, Sequence, Selector, decorators), small
enough to read in one sitting. Every node gets ``ctx`` (robot, world, config,
blackboard) on tick.
"""

from __future__ import annotations

import enum


class Status(enum.Enum):
    RUNNING = "RUNNING"
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"


class Node:
    def __init__(self, name: str):
        self.name = name
        self.status: Status | None = None  # None = not started

    def tick(self, ctx) -> Status:
        if self.status is not Status.RUNNING:
            self.on_start(ctx)
        self.status = self.update(ctx)
        if self.status is not Status.RUNNING:
            self.on_stop(ctx, self.status)
        return self.status

    def halt(self, ctx):
        """Stop a running node (its parent no longer needs it)."""
        if self.status is Status.RUNNING:
            self.on_stop(ctx, None)
        self.status = None

    def on_start(self, ctx):
        pass

    def update(self, ctx) -> Status:
        raise NotImplementedError

    def on_stop(self, ctx, status: Status | None):
        """Status is None when halted from outside."""

    def children(self) -> list[Node]:
        return []

    def running_path(self) -> str:
        """Names from this node down to the deepest running node, for logs."""
        for c in self.children():
            if c.status is Status.RUNNING:
                return f"{self.name} > {c.running_path()}"
        return self.name


class Action(Node):
    """Leaf whose update is a plain function: fn(ctx) -> Status | bool."""

    def __init__(self, name: str, fn):
        super().__init__(name)
        self.fn = fn

    def update(self, ctx):
        r = self.fn(ctx)
        if isinstance(r, Status):
            return r
        return Status.SUCCESS if r else Status.FAILURE


Condition = Action


class _Composite(Node):
    def __init__(self, name: str, kids: list[Node]):
        super().__init__(name)
        self.kids = list(kids)
        self.i = 0

    def children(self):
        return self.kids

    def on_start(self, ctx):
        self.i = 0

    def on_stop(self, ctx, status):
        for k in self.kids:
            k.halt(ctx)


class Sequence(_Composite):
    """Runs children in order (with memory); fails on the first failure."""

    def update(self, ctx):
        while self.i < len(self.kids):
            s = self.kids[self.i].tick(ctx)
            if s is not Status.SUCCESS:
                return s
            self.i += 1
        return Status.SUCCESS


class Selector(_Composite):
    """Tries children in order (with memory); succeeds on the first success."""

    def update(self, ctx):
        while self.i < len(self.kids):
            s = self.kids[self.i].tick(ctx)
            if s is not Status.FAILURE:
                return s
            self.i += 1
        return Status.FAILURE


class Decorator(Node):
    def __init__(self, name: str, child: Node):
        super().__init__(name)
        self.child = child

    def children(self):
        return [self.child]

    def on_stop(self, ctx, status):
        self.child.halt(ctx)


class ForceSuccess(Decorator):
    def update(self, ctx):
        s = self.child.tick(ctx)
        return Status.RUNNING if s is Status.RUNNING else Status.SUCCESS


class Invert(Decorator):
    def update(self, ctx):
        s = self.child.tick(ctx)
        if s is Status.RUNNING:
            return s
        return Status.FAILURE if s is Status.SUCCESS else Status.SUCCESS


class Timeout(Decorator):
    """Fails the child after ``seconds`` (or seconds_fn(ctx), asked again all the time)."""

    def __init__(self, name, child, seconds=None, seconds_fn=None):
        super().__init__(name, child)
        self.seconds, self.seconds_fn = seconds, seconds_fn
        self.t0 = 0.0

    def on_start(self, ctx):
        self.t0 = ctx.robot.now()

    def update(self, ctx):
        if ctx.robot.now() - self.t0 > (
            self.seconds_fn(ctx) if self.seconds_fn else self.seconds
        ):
            ctx.log(f"timeout: {self.name}")
            return Status.FAILURE
        return self.child.tick(ctx)


class Retry(Decorator):
    """Runs the child again after a failure, up to ``attempts`` times in total."""

    def __init__(self, name, child, attempts=2):
        super().__init__(name, child)
        self.attempts, self.n = attempts, 0

    def on_start(self, ctx):
        self.n = 0

    def update(self, ctx):
        s = self.child.tick(ctx)
        if s is Status.FAILURE:
            self.n += 1
            if self.n < self.attempts:
                ctx.log(f"retry {self.n}/{self.attempts - 1}: {self.name}")
                self.child.halt(ctx)
                return Status.RUNNING
        return s


class Wait(Node):
    def __init__(self, name, seconds):
        super().__init__(name)
        self.seconds, self.end = seconds, 0.0

    def on_start(self, ctx):
        self.end = ctx.robot.now() + self.seconds

    def update(self, ctx):
        return Status.SUCCESS if ctx.robot.now() >= self.end else Status.RUNNING


class Lazy(Node):
    """Builds its subtree at start from fn(ctx); for plans that depend on what
    has been seen (e.g. how many slalom rows are left).
    """

    def __init__(self, name, fn):
        super().__init__(name)
        self.fn, self.sub = fn, None

    def children(self):
        return [self.sub] if self.sub else []

    def on_start(self, ctx):
        self.sub = self.fn(ctx)

    def update(self, ctx):
        return self.sub.tick(ctx) if self.sub else Status.FAILURE

    def on_stop(self, ctx, status):
        if self.sub:
            self.sub.halt(ctx)


def render(node: Node, indent: int = 0) -> str:
    """Tree as text, with the last status of each node."""
    mark = {None: " ", Status.RUNNING: "*", Status.SUCCESS: "+", Status.FAILURE: "x"}
    lines = [f"{'  ' * indent}[{mark[node.status]}] {node.name}"]
    for c in node.children():
        lines.append(render(c, indent + 1))
    return "\n".join(lines)
