# vortex_mission

Does a course of known props: finds them, decides what to do next, and does it. Detections and
odometry go in, waypoints and tool calls come out. There is a mock course to try things on, so
most of the work needs neither ROS nor a simulator.

```
detections -> World     what is out there: one estimate per thing, props put together from them
              Director  what is worth doing now, asked again after every task
              Task      a plain function, reads from top to bottom
              Pilot     the moves a task can use: find, look_at, go, pass, use ...
           -> Robot     the vehicle, or the mock
```

## Set it up

Ubuntu 22.04 with ROS 2 Humble. No simulator and no vehicle needed.

```bash
mkdir -p ~/mission_ws/src && cd ~/mission_ws/src
git clone git@github.com:vortexntnu/vortex-msgs.git
git clone -b rework/mission-props git@github.com:vortexntnu/vortex-auv.git
cd ~/mission_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/vortex-msgs src/vortex-auv/mission/vortex_mission --ignore-src -y
colcon build --packages-up-to vortex_mission --symlink-install
source install/setup.bash
```

In a new terminal, source both again.

## Try it

```bash
ros2 run vortex_mission mock --seeds 3 -v --plot run.svg    # one course, its log and a picture
ros2 run vortex_mission mock --seeds 0-99                   # a hundred, a summary
ros2 run vortex_mission mock --profile random --seeds 0-99  # other sizes, labels and order
ros2 run vortex_mission mock compare --seeds 0-49 base= slow=vehicle.speed=0.2
```

On the vehicle:

```bash
ros2 launch vortex_mission mission.launch.py config:=robosub.yaml map:=premap.yaml
```

It needs `odom`, `landmarks` (in the odometry's frame) and the `waypoint_manager` action, and
calls `fire_torpedo` and `drop_marker`. `mission/markers` shows what it believes and does.

## First things to try

Work in a copy: `cp -r src/vortex-auv/mission/vortex_mission/trees my_trees`.

1. Run seed 3 with `-v --plot run.svg --tree my_trees/fixed_order.xml` and open the picture. Which line in
   the log belongs to which node in the tree?
2. Let it do the torpedoes before the bins. Did it cost points? One seed says little, compare 0-49.
3. Put a node name that does not exist in `my_trees/tasks.xml` and read what it says.
4. Move a prop with `--set mock.moved_m=3`. What does it do differently?
5. Make a step of your own: see `steps()` in `src/tasks.cpp`, `come_up` is a short one to look at.

## A new course

**The same props, laid out differently:** only a new premap, see below. Nothing to build.

**Other props or another competition:** a mission file of your own as well.

1. Copy `config/example_course.yaml` to `my_course.yaml` and draw the course: a line per prop.
2. Let the mock write a first mission file from it:
   `ros2 run vortex_mission mock --profile my_course.yaml --write-config my_mission.yaml`
3. Go through `my_mission.yaml`, see the list below.
4. Try it, a picture first and then many:
   `ros2 run vortex_mission mock --profile my_course.yaml --config my_mission.yaml --seeds 0-29`
5. Make the premap, and give both files to the launch file.

`trees/director.xml` runs any mission file as it is. In `trees/fixed_order.xml` the tasks have to be named
as in yours. Only C++ needs building again, YAML and XML do not.

In the mission file:

- `classes`: what the detector can report. Classes with the same `kind` are the same sort of thing
  with another label, a doubtful label is settled by votes.
- `props`: the shape of each prop, as class -> where it sits. This is what makes it robust: two
  parts seen are enough to know where the third is, and errors of single detections even out. Measure
  them: with a wrong shape it misses, and is sure of itself. `solid` is what to steer clear of, with
  `solid_top` it may be driven over: without it the vehicle once dived into the bins it had just
  dropped markers in. `one_sided` is for what cannot be seen from behind, like a board: it may stand with
  its back to us, so the search looks from the other side as well.
- `tasks`: which function to `run` on which `prop`, points, seconds. The order means nothing.
- `vehicle`: only for another vehicle. Where the cameras and the tools sit, measured.

A misspelt name or a missing setting is reported before the vehicle moves, in the premap as well.

## The premap

Where each prop roughly is, seen from the start: x towards the course, y to the right, z the depth.
Four ways to get one, and all of them make the same file.

**Drive a lap.** Put the vehicle where it will start, facing the course, and start the watcher. It needs
odometry and detections, and sends nothing to the vehicle:

```bash
ros2 run vortex_mission mission --config robosub.yaml --watch --save premap.yaml --ros-args -r __ns:=/nautilus
```

Drive up to every prop by joystick and look at it from two sides, over the bins as well. It prints what
it has (`gate 1/1 slalom 2/3 ...`). Ctrl-C writes the file. When there is a course next to ours it keeps
the props that were driven closest to, so stay out of the other lane.

**Let a run make it.** `save:=premap_new.yaml` writes what a normal mission saw. What it did not see is
copied from the map it was given. After a prop was moved, the next run has it right.

**From a recording.** Any session where the vehicle faced the course at the start will do. Record odometry
and detections, start the watcher as above and play it back, `ros2 bag play <bag> -r 12` goes fast.

About 1 m off is good enough: in the mock it scores the same as an exact map, 2 m costs a tenth.

**By hand**, from a drawing or a tape measure:

```yaml
reference_frame: start
objects:
  gate: {position: [4, 0, 1.0], yaw_deg: 0}
  bin: {position: [9, 3.5, 2.1]}
```

An older file with the same name is kept as `.old`.

**The start.** The map is laid out from where the vehicle is when the mission starts. If it does not face
the course then, as after a coin flip, say where the course is: `course:=left`, `right` or `behind`.

**When a prop has moved.** The map only says where to look first. A prop seen elsewhere on our course is
used where it is seen. Not where the map says: other tasks first, then a wider search. One that has moved
does not drag the others along. Bins are the hardest to find again, only the down camera sees them.

## A new kind of task

When none of the functions in `src/tasks.cpp` (`pass_gate`, `pass_rows`, `drop`, `shoot`,
`surface`) will do, write one. This one looks at a prop from all sides:

```cpp
void inspect(Pilot& p, const TaskConfig& t, Memory&) {
    p.find(t.prop);
    p.look_at([&] { return p.get(t.prop); });
    for (int k = 0; k < 4; ++k) {
        p.go([&] {
            const Pose c = p.get(t.prop).pose;  // where we think it is by now
            const Vec2 n = heading(k * kPi / 2);  // look this way
            const Vec2 at = c.xy() - t.get<double>("radius") * n;
            return Legs{{at.x(), at.y(), c.z, k * kPi / 2}};
        });
        p.wait(1.0);
    }
}
```

Add it to `task_kinds()` with the settings it needs, and use it in the mission file:

```yaml
  buoy: {run: inspect, prop: buoy, points: 500, seconds: 60, radius: 1.5}
```

Good to know:

- Every call returns when it is done and throws `Failed` when it cannot be done. Let it: the
  director tries again later if that is worth it. Catch it only when there is something better to do.
- Moves take a function, not a position. It is called again every second, so the target follows
  what the cameras see. Do not keep a position from before the move.
- `Memory` lasts between tries. Write down what is done there (and `done`, the share of the
  points), then a second try goes on where the first stopped.
- Do not sleep or loop on your own, use `wait` and `wait_for`. The world stands still otherwise.

## With a behaviour tree

The same tasks also run as a tree, from the same steps:

```bash
ros2 run vortex_mission mock --seeds 3 -v --tree trees/director.xml
ros2 launch vortex_mission mission.launch.py config:=... map:=... tree:=trees/director.xml
```

- `trees/tasks.xml`: each task, step by step.
- `trees/director.xml`: the director picks the task, the tree does it. Same run as without a tree.
- `trees/fixed_order.xml`: no director, the order is in the file. It has to suit the course.

A step is a plain function in `src/tasks.cpp` that returns true or false, listed in `steps()` under its
name in the tree. It may wait inside like any task: the tree takes it up again every tick and can halt it
anywhere. `<RunTask/>` runs a whole task function. On the vehicle Groot2 can look on, port 1667.

## How it decides

**What is where.** Each thing gets a small Kalman filter in odom, detections go to the nearest one
of the same kind. Then the shape of each prop is laid over them. An identified prop is kept: a
neighbouring course has the same props, and jumping to them ruins a run.

**Where to look.** A map of how likely the prop is at each spot, from the drawn map. Looking at a spot
and seeing nothing makes it less likely there. The next view is the one with the most chance per second.

**What next.** All orders of the tasks left are tried, counting points times chance minus time. A
task that failed has a lower chance. Something out of reach is left out.

**When to shoot.** It looks until the position is good enough, from as few seconds as will do since
odometry drifts, and acts when the tool would hit. The longer it takes, the less exact it gets.

`doc/tests.md` has what was tried and what it gave.

## Limits

- Without any map it does much worse (`mock --no-map`). Draw one, even a poor one.
- `motion: path` needs a controller that follows velocity. Only tried in simulation.
- The mock is not the pool. Compare with it, do not believe its points.
- Octagon objects (gripper) and opening bins are not done.
