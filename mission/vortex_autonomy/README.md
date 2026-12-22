# vortex_autonomy

Takes detections and odometry in, sends waypoints and tool triggers out. A
mission is a list of tasks in a YAML file. Each task is a ready-made block; you
say which one, where, and with which objects.

## Make a mission for a new course

You need no code for this. Run everything from this folder.

**1. Draw the course.** Copy `config/example_course.yaml` to `config/my_course.yaml`
and change it. One line per element: x is ahead of the start, y to the right.

```yaml
- {kind: opening, name: gate, at: [4, 0], yaw_deg: 10, widths: [1.5, 1.5], labels: [wrench, red_cross]}
- {kind: rows, name: slalom, at: [13, 2], yaw_deg: -45, rows: 4, gap: 1.4, spacing: 2.3}
```

More examples, none of them RoboSub, are in `config/courses/`. A course whose gate has one
opening has no divider to follow: give its rows `pass: left`, `right` or `any`.

**2. Get a first mission file** written from it:

```bash
python3 -m vortex_autonomy.mock.run --profile config/my_course.yaml --write-config config/my_mission.yaml
```

**3. Change it.** Another order: move the tasks. Skip one: delete it. The tasks
run from the top, and one that fails or runs out of time never stops the next.

**4. Check it.** Finds misspelt names and missing settings, and says what to change:

```bash
python3 -m vortex_autonomy.check config/my_mission.yaml
# ERROR   task bins: no area named 'bin', did you mean 'bins'?
```

**5. Try it**, first one run with a log and a picture, then many:

```bash
python3 -m vortex_autonomy.mock.run --profile config/my_course.yaml --config config/my_mission.yaml --seeds 1 -v --plot run.png
python3 -m vortex_autonomy.mock.run --profile config/my_course.yaml --config config/my_mission.yaml --seeds 0-29 -j 8
```

Each seed has its own noise, drift and map error. Look at `task failures` and
`points lost`, change something, run again.

**6. For the real vehicle**, give every class the `type` and `subtype` the
detector sends (`check` warns about those without), then:

```bash
python3 -m vortex_autonomy.ros_robot --config config/my_mission.yaml --map premap.yaml --ros-args -r __ns:=/nautilus
```

## The blocks

| `template` | Does | Needs |
|---|---|---|
| `pass_through` | goes through an opening: a gate, and home again with `toward: start` | `area prefer classes` |
| `rows` | passes rows of posts, always on the same side of the middle one | `area centre side gap max_rows look_ahead_m` |
| `drop` | finds containers from above, drops one marker in each | `area targets tool height` |
| `shoot` | lines up on a board and fires through its openings in order | `area board openings tool distance` |
| `surface` | comes up inside a floating area and goes down again | `area classes depth_under` |

What else each may have is in `PARAMS` in `tasks.py`. For every task: `budget_s`
(time for the task itself, not the trip), `attempts`, and `final: true` for one
that time is always kept for.

`{role}` in a class name becomes the role in `mission.role`, so changing role is
one line.

## The rest of the mission file

| Part | What it says |
|---|---|
| `vehicle` | size, speed, cameras, where the tools sit. Measure these: 10 cm wrong on the torpedo tube is a miss every time |
| `classes` | what can be seen, how many there are, and how far away to look from |
| `areas` | which classes belong together at one place on the map |
| `mission` | role, time limit, the tasks |

The map only has to be roughly right. Objects are used where they are seen; the
map says where to look first.

## A new block

When no template fits, write a function in `tasks.py` that returns a `Sequence`
of skills from `skills.py`, and add it to `TEMPLATES` and `PARAMS`:

| Skill | Does |
|---|---|
| `Find` | looks for a class, on the map's place first, then around it |
| `Measure` | looks at an object until its position is good |
| `GoTo`, `Depth`, `Turn` | moves, around everything solid that was seen |
| `PassThrough` | lines up in front of a plane and goes straight through |
| `UseTool` | puts a tool on a point and uses it when it points right |

A small example, stop above something and wait
(`Wait` is in `bt.py`, add it to the imports):

```python
def hover(name, p):
    def seen(ctx):
        return next(iter(ctx.world.get(p["over"])), None)

    def above(ctx):
        t = seen(ctx)  # None while it is not seen, the move then fails
        return t and Pose(t.pose.x, t.pose.y, p["depth"], ctx.robot.pose().yaw)

    return Sequence(name, [
        Find(f"{name}: find", p["area"], [p["over"]]),
        Measure(f"{name}: measure", seen),
        GoTo(f"{name}: above", above),
        Wait(f"{name}: wait", p["seconds"]),
    ])
```

A target is a function because it is worked out again every second, from the
latest detections. So work it out from the object, not from where the vehicle is
now: "2 m ahead of me" keeps moving ahead and is never reached.

## Files

| File | What |
|---|---|
| `mission.py` | builds the tree from the mission file, time budgets |
| `tasks.py` | the blocks |
| `skills.py` | what the blocks are made of |
| `world.py` | detections to objects: which is which, where, how sure |
| `route.py` | ways around what is solid |
| `bt.py` | the behavior tree: Sequence, Selector, Retry, Timeout |
| `check.py` | finds mistakes in a mission file |
| `ros_robot.py` | the connection to ROS |
| `mock/` | the simulator, `mock/faults.py` breaks one thing at a time |
| `sim/` | the same mission in Stonefish, courses and tools, see its README |
| `doc/ab_tests.md` | what was tried, what helped, and the numbers |

## Limits

- The mock knows no currents and no controller that overshoots. Try close-up
  tasks in Stonefish, then in the pool.
- The slalom needs to see the middle post of a row, otherwise that row is skipped.
- With the vehicle's reference filter as slow as today (omega 0.1) most of a run
  does not fit in the time.
