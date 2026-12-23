# The mission in Stonefish

Build this package first, in a new terminal, on top of `WS`: the messages must be the same ones,
or the goals get garbage in them and the vehicle stands still (`run.sh` checks this).

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws_gtsam/install_s/local_setup.bash
colcon build --packages-select vortex_autonomy
```

The runs also need two built workspaces, set `WS` and `SIM_WS` if yours are elsewhere:

| | Default | Has |
|---|---|---|
| `WS` | `~/ros2_ws_gtsam` (`install_s`, change with `INSTALL_DIR`) | controller, reference filter, waypoint manager |
| `SIM_WS` | `~/ros2_ws` | `stonefish_ros2`, `vortex-stonefish-sim` |

The numbers in `doc/ab_tests.md` were made with changes in both that are not on their main
branches yet (launchers, moving models, waypoints passed without stopping, velocity
feedforward). With other versions the results differ or the run does not start.

`c3` and `u1` to `u14` in `courses/` are the RoboSub props moved around. Results go to `out/`, which git ignores.

    ./run.sh <label> c3 none none          # exact detections, no drift
    ./run.sh <label> c3 realistic realistic
    ./run.sh <label> c3 unstable degraded
    python3 report.py <label> c3           # time and standstill per task, rows, contacts, shots

Go up one step at a time: what fails without noise will not work with it.
`FF=1` lets the controller follow the reference's velocity as well (sim only so far).
Run one simulator at a time, two lag. The options are at the top of `run.sh`.

`shot_test.sh` fires from an exact place in front of the torpedo board, to tell
an aiming error from a launcher error.

## Watch it

Every run opens a bridge for Foxglove on `ws://localhost:8765`:

    foxglove-studio "foxglove://open?ds=foxglove-websocket&ds.url=ws%3A%2F%2Flocalhost%3A8765"

Import `autonomy.foxglove.json` once (Layouts, Import from file). It shows what the
mission believes (objects, faint until trusted, with the number of detections),
the way it is about to go (green), what it aims at (pink), the step it is on, both
cameras, and the depth against its reference.

## The vehicle model is a guess

`push_test.sh <drone file>` pushes the vehicle with a constant force and no
controller. `nautilus.scn` needs 60 N for 0.13 m/s (viscous drag 0.15, marked TODO
in the model), so runs with it are slower than its thrust should allow.
`drones/nautilus_lowdrag.scn` is a more plausible guess (0.46 m/s for 60 N), not a
measurement: fit it to a pool recording of straight runs at known thrust. Sideways
numbers of the test are not reliable yet. Use it in a run with

    DRONE_FILE=nautilus_lowdrag.scn ./run.sh ...

## A course of your own in Stonefish

`new_course` builds any course file from `config/courses/` out of boxes and cylinders, and judges the
run afterwards from the true path:

```bash
eval "$(ros2 run vortex_autonomy new_course build ../config/courses/reef.yaml 4 | sed 's/^/export /')"
FF=1 TASKS=" " ./run.sh try $COURSE realistic realistic
ros2 run vortex_autonomy new_course judge ../config/courses/reef.yaml try
```

The number is the seed of the map error. The detector's names are borrowed: the first gate sends the
type of the RoboSub gate, whatever it is called in the file. There are no pool walls.

## Swaying slalom

`python3 sway.py u9 0.15` makes `u9s`, where the slalom swings 0.15 m. The simulator gives a moving model
one solid hull, so its posts do not stop the vehicle. Contacts are still counted.
