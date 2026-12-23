# A/B tests in the mock (2026-12-20)

All of this was measured with the first version, in Python (commit `ff5ad94d`). The C++
version gives the same points, contacts and times: 158 runs were compared one by one on
2026-12-23 (robosub, random and drawn courses, with and without faults). The methods that
lost (other map estimators, other ways through the slalom) were not moved to C++, find them
in that commit.

Paired runs on the same 100 random courses (`mock compare`),
difficulty 1 (normal noise/drift/false hits) and 2 (double). Difference = mean
per-course score difference to the baseline, ± standard error.

| Choice | Baseline | Alternative | diff (d=1) | diff (d=2) | Kept |
|---|---|---|---|---|---|
| Object estimate | Kalman per object | HDBSCAN 15 s clusters | -621 ± 143 | -431 ± 143 | Kalman |
| | | HDBSCAN 30 s clusters | -1316 ± 168 | -1195 ± 184 | |
| | | KDE (25 s half-life, 0.5 m suppression) | -1070 ± 148 | -965 ± 151 | |
| Slalom poles | Kalman | 2D detection heatmap | -120 ± 103 | -300 ± 128 | Kalman |
| Target while moving | followed live | fixed when the move starts | -149 ± 106 | -182 ± 142 | live |
| Before acting | wait until estimate std < 0.12 m | fixed 15 s stabilize | -360 ± 101 (+145 s) | -110 ± 113 | std |
| Confirmation | 3 matches | 1 / 6 matches | -75 / -45 (±110) | -43 / -86 (±130) | 3 (worst case best) |
| Objects per class | capped at max_count | no cap | +10 ± 20 | -123 ± 111 | cap (worst case 2850 vs 1250) |
| Map fit | on | off (σ 1 m / 2 m map error) | mean +140 / +130, worst +1200 / +1400 | | on |
| Detours | shortest clear | right-angle first | no difference | | shortest |

Caveats: the mock was written in this project and the skill thresholds were set
with the Kalman world, which can favour it a little. Fixed per-task offsets vs
offsets derived from geometry cannot be told apart in the mock (its geometry is
exact); that needs pool data.

## Premap source (100 courses, pool 2.0-2.3 m deep)

Survey = a separate run past every task with its own drift and start error
(0.5 m, 8°); its world model becomes the map. Raw survey map error per area:
0.1-0.4 m mean, 1.3 m worst. Baseline: eyeballed map, σ 1 m per area.

| Map | diff (d=1) | worst course | diff (d=2) | worst course |
|---|---|---|---|---|
| eyeball σ 0.5 m | -26 ± 110 | 3850 | -52 ± 134 | 1000 |
| eyeball σ 2 m | -184 ± 119 | 3550 | -321 ± 142 | 2550 |
| survey | +136 ± 115 | 5211 (base 3850) | +46 ± 109 | 1750 (base 1850) |
| survey, double drift | +83 ± 109 | 5227 | +48 ± 137 | 2000 |
| no map | -657 ± 148 | 3350 | -738 ± 148 | 800 |

## Upper bound of drift correction (factor graph / SLAM)

Zero odometry drift is the best any drift correction can do. 100 courses, d=1,
mock drift = 1 % of distance random walk + ~0.4°/min heading bias (DVL grade).

| Variant | diff vs eyeball map |
|---|---|
| survey map | +136 ± 115 |
| survey map, perfect odometry | +132 ± 104 |
| eyeball map, perfect odometry in the run | +53 ± 117 |
| both perfect | +1 ± 116 |

With DVL-grade drift there is nothing for a graph to win. Revisit if pool tests
show much larger drift (DVL dropouts, no DVL).

# Round 2: honest mock (2026-12-21)

The mock was rebuilt before testing more ideas (mock/elements.py):

- Courses are made of generic elements (opening, rows, targets, board, zone).
  `--profile robosub` is the 2026 course; `--profile random` mixes 3-6
  elements of random kinds, counts, sizes, labels and order, with a mission
  file written for each (mission_cfg), so nothing can be tuned to one layout.
- Points follow the 2026 table, including style yaw, role side, objects at
  the octagon. Scores are also given as a share of what the course allows
  (`--share`, per mille), so random courses compare.
- Realism added: a fixed bias per prop (2 % of range, does not average out),
  glare that hides a prop for 3-12 s now and then, DVL loss near the floor
  and walls (10x drift), a floating zone that sways up to 0.35 m, the props of
  a neighbouring course 6+ m beside ours in half the runs, pool walls and
  floor as collisions, and the DP holding the last goal (as the real one).

Baseline, 40 courses: robosub 5931 mean (64 % of possible), random 66 %.
Points lost per run, robosub: board 1545, zone 1320 (objects not attempted),
opening 914 (style not attempted), targets 260, rows 195.

## Tools (torpedo, dropper), 60 courses robosub

Shot error split: estimate 5 cm lateral / 4.5 cm vertical, pointing 3.5 /
2.5 cm. The estimate error is the per-prop bias, which averaging cannot remove.

| Variant | diff | kept? |
|---|---|---|
| aim from fresh close-up detections (last 3 s) | +94 ± 110 | no |
| fire only when the tool is within 2 cm, else after 8 s | +51 ± 121 | no |

Neither helps in the mock because its tool error is the invented bias. Retest
with real detector errors (bags) before deciding.

## Course map fit and the neighbouring course (60 courses, per mille of possible)

Seed 30 (robosub) scored 0: after a coin-flip start facing sideways the first
gate seen was the neighbour's, the map was fitted onto it and the whole run
was done on the wrong course. The old fit also moved the whole map by an
area's full error when only one area was seen (often a rough pinger fix).

New fit: most likely shift + turn given the error model (each area σ 1 m
on its own, start 0.5 m, heading 5°), weighted by how certain each seen area
is. One area moves the map only part of the way.

| Variant | robosub | worst | random | worst |
|---|---|---|---|---|
| old fit | base 677 | 0 | base 673 | 286 |
| new fit | +50 ± 20 | 376 | +9 ± 14 | 325 |
| new fit + map gate | +70 ± 22 | 575 | +9 ± 14 | 325 |
| old fit + map gate | +33 ± 23 | 463 | -28 ± 14 | 212 |

Kept: new fit + map gate (objects beyond area radius + 3σ from the fitted
map are ignored). The gate alone hurts with the old fit, because a wrong fit
then locks the real props out.

## Hitting slalom posts (60 courses robosub / random, seeds 0-59)

Before: 95 post contacts in 60 robosub runs, 61 with nearly perfect perception,
so mostly not noise. Causes found by logging every contact:

1. Row direction: any side post within 1.8 gaps counted as the same row, so a
   post of the next row was often picked and the row was crossed at ~45°.
2. Routing ignored props around the start and end of a move.
3. The view point 2.5 m before a row lies among the posts of the row before.

| Variant | robosub contacts | rows > 0.345 m off centre | random contacts |
|---|---|---|---|
| before | 95 | 14 | 27 |
| A: side posts must fit the gap and lie beside the centre post | 69 | 14 | 17 |
| B: route respects props at start and goal | 91 | 10 | 23 |
| A + B | 24 | 0 | 18 |
| A + C: look at the row from here if closer than 3.5 m | 37 | 12 | 7 |
| A + B + C (kept) | 17 | 1 | 8 |

Score unchanged (contacts cost no points). Unseen courses (seeds 500+):
robosub 74 -> 15 (50 courses), random 18 -> 3 (40 courses).

Tried without effect: tighter corner tolerance (0.35 -> 0.10 / 0.05 m: 95 ->
100 / 107), freezing the crossing within 1 m of the row.

Not covered: the mock has no reference filter or DP controller. Whether those
add sideways error needs the ROS mock, Stonefish or a pool log.

## Real vehicle size and motion, and other ways through the slalom

The mock now uses nautilus's box (0.90 x 0.725 x 0.50 m, `vehicle.size`) for
contacts, and moves like the vehicle: the real reference filter's equations
(third order, speed 0.3 m/s and acceleration 0.15 m/s2 as vector limits),
followed with a 0.8 s lag and a 4 cm tracking error that lasts a few seconds.
`mock.omega` is the filter's speed: 0.8 as in simulation, 0.1 as on the vehicle.
Still missing: a controller that overshoots, currents.

`mock/slalom.py` ran only the start opening and the
rows. Only the driving differs, every method gets the same detections and
world model, so this does not say how a complete other system would do.

| Method (`mock/slalom_methods.py`) | points, 40 courses | runs with contact | time |
|---|---|---|---|
| ours: 1 m before the row, straight through to 0.6 m after | 98 % | 10 % | 77 s |
| pushed away from posts (potential field) | 99 % | 10 % | 80 s |
| stop 2 m before, measure 3 s, freeze the plan near the row | 98 % | 18 % | 92 s |
| 0.4 m before, 0.4 m after | 98 % | 18 % | 85 s |
| before, in and after the row, 2 s stop at each | 98 % | 25 % | 100 s |
| straight to the latest gap estimate, no line-up | 99 % | 45 % | 65 s |
| straight to the midpoint, loose tolerance | 73 % | 30 % | 62 s |
| views from three points, stop 5 s in the gap | 80 % | 48 % | 143 s |
| first row, then straight on without looking | 78 % | 60 % | 64 s |
| views from both sides, stop in the gap | 73 % | 72 % | 135 s |

Unseen courses (seeds 100-159), runs with contact: ours 3 % robosub / 25 %
random, potential field 3 % / 14 %, stop and measure 5 % / 23 %. The potential
field is only better on random courses and stops working with a slow filter
(below), so ours is kept.

Filter speed, ours, 20 courses, with enough time allowed:

| omega | points | contacts | time |
|---|---|---|---|
| 0.1 (vehicle) | 100 % | 5 | 509 s |
| 0.2 | 100 % | 3 | 256 s |
| 0.4 | 100 % | 0 | 128 s |
| 0.8 (simulation) | 100 % | 0 | 75 s |

With omega 0.1 and the normal move timeouts no row was passed at all: a 1 m
move takes 53 s to come within 0.1 m. The filter does not make us hit posts, it
makes us run out of time.

Bug this found: surfacing counted as done 0.25 m early, so the vehicle turned
back 0.18 m under water and scored nothing in the octagon. Fixed (`surface` in
tasks.py): robosub 48 % -> 71 % of the points.

## Against the previous stack, through the real reference filter

`ros_robot.py` connects the mission to odometry, detections and the waypoint
manager. Both stacks ran on the ROS mock simulator (real reference filter with
the simulation settings, omega 0.8, real waypoint manager, same detections,
drift and map), nautilus's size, gate then slalom, 8 courses, one seed each:

| | this package | previous stack |
|---|---|---|
| rows on the same side as the first | 24 of 24 | 19 of 24 |
| contacts | 0 | 0 |
| time to the last row, mean | 86 s | 193 s |

The previous stack crossed the middle row through the wrong gap on 5 of 8
courses: its route takes a detour there with this vehicle's width (it was last
set up for a smaller one). An earlier slalom-only batch is not counted, because
the previous stack relies on having measured the gate; there this package had
3 contacts in 8 runs (2 gate, 1 slalom post) and one row it reported as
passed without crossing it (c6).

Not covered: the other tasks, and a controller that overshoots.

## Fixed limits replaced, and one thing broken at a time

| Was | Now | Why |
|---|---|---|
| a row may be turned at most 40 deg from the way we came | the posts alone give the row's direction (side - centre - side on one line) | on a course with rows turned 51 deg the row was crossed at the wrong angle, 4 of 4 runs |
| a row counted as passed when the move ended | also checked against the row's latest estimate, one more try if not through | the same runs reported a row they never crossed |
| move timeout from distance and speed | a move fails when it gets no closer for `stuck_s` | a slow reference filter failed every move |
| task budgets in seconds | scaled by how fast moves really go (`pace`) | same |
| clearance from a typed-in radius | half the vehicle's diagonal, from `vehicle.size` | contacts 40 -> 8 (robosub), 20 -> 8 (random), 40 courses each, same score |

`mock faults` breaks one thing at a time, 24 robosub
courses. Three weak spots were found and fixed:

| Fault | points before | after | Fix |
|---|---|---|---|
| map 3 m off | 49 % | 62 % | nothing at the map's place: count what was seen elsewhere |
| red pole never seen | 62 % | 70 % | the look-ahead point was worked out again on the way, so it moved ahead of the vehicle until the wall |
| wanted gate half never seen | 61 % | 64 %, no failed gate | go through the half that is seen |

Open: a row whose centre post is never seen is not passed.

An unseen centre post costs few points in this table: the vehicle often drives through
that row on its way out anyway, though the task says it failed.

Torpedo, 40 robosub courses, shots through of 80. Fired from / opening measured
from: 1.2 / 2.0 m 37, 0.8 / 2.0 m 42, 0.6 / 2.0 m 47, 0.6 / 1.3 m 51 (kept).
Waiting for the moment the tube points within 2-4 cm: no gain, removed.

With the vehicle's filter speed (omega 0.1) only about 25 % of the points fit in
900 s, whatever the mission does; 0.4 gives as many points as 0.8.

Percentages above this line include the time bonus and are up to about 10 % too
high; differences between variants stand. From here on they are without it.

## Whole course against the previous stack

ROS mock simulator, real reference filter (omega 0.8), 8 courses, nautilus's
size, same detections, drift and map for both:

| | this, first try | aimed closer | + fires when aimed | previous stack |
|---|---|---|---|---|
| runs | 8 | 16 | 16 | 16 |
| slalom rows on the right side | 24 of 24 | 48 of 48 | 48 of 48 | 45 of 48 |
| markers in the right bin | 16 of 16 | 32 of 32 | 32 of 32 | 32 of 32 |
| torpedoes through | 9 of 16 | 23 of 32 | 29 of 32 | 30 of 32 |
| surfaced in the octagon | 8 | 16 | 16 | 16 |
| home through the gate | 8 | 16 | 16 | 15 |
| light contacts | 15 | 17 | 12 | 3 |
| time | 267 s | 272 s | 294 s | 692 s |

The misses were sway around the goal (4 cm up and down): firing after a fixed
wait takes whatever the sway is then. The own mock did not show this, its
detection error hides it.

Most contacts left were the gate on the way home and the octagon's frame. The
sign on the gate hangs 19 cm from the middle of its opening; now the middle is
worked out from both signs and the opening's width. And the vehicle goes down
before it goes in under the frame, not on the way.

After those two fixes, the same 16 runs: rows 48 of 48, markers 31 of 32,
torpedoes 29 of 32, everything else 16 of 16, contacts 8 (none on the gate),
293 s.

One thing broken at a time, 16 new robosub courses, without the time bonus.
No crash in any run:

| Fault | points | home |
|---|---|---|
| nothing | 66 % | 16 |
| no map | 67 % | 15 |
| map 3 m off | 60 % | 15 |
| 60 % of hits lost | 65 % | 16 |
| blind 20 s a minute | 60 % | 16 |
| red pole / white pole never seen | 65 % / 67 % | 16 |
| gate half / board never seen | 66 % / 67 % | 16 |
| tools fail half of the time | 53 % | 16 |
| drift five times as big | 63 % | 16 |

16 courses are few: differences of a few points are noise. A failed drop or shot
is now tried up to three times.
Same courses with that: tools fail half of the time 53 % -> 65 %, nothing broken 66 % -> 67 %.

## Torpedo

The first runs in Stonefish hit the board with every shot. Shots from exact
places in front of the board show why:
- the torpedo sinks about 1.5 cm in 0.5 m, so low shots hit the edge first,
- the controller settles 1.5 to 2 cm deep and 2 to 3 cm aside of its reference,
- the estimate of the opening kept moving while the vehicle aimed at it.

So the aim (`Aim` in skills.py) looks from where it stands, locks the median,
adds the controller's steady error and the sink (`sink` in the config), and backs
off to try again when it does not get there. The mock now has the real hole
sizes, the sink, the steady error and the cameras' real places.

24 courses, two shots each, through an opening:

| Detection noise | old aim | new aim |
|---|---|---|
| none | 33/48 | 47/48 |
| half | 33/48 | 44/48 |
| normal | 21/48 | 35/48 |
| double | 6/48 | 10/48 |
| double, 40 % lost | 5/48 | 10/48 |

What is left is the error of each hole's own measurement. It does not average
out by looking longer.

## Fewer stops

| 30 courses | time | lost on rows |
|---|---|---|
| stop to measure before every row | 349 s | 20 |
| no stop for anything measured well | 324 s | 100 |
| the same for slalom rows only | 337 s | 20 |

At the gate and the octagon the stop is needed: that is where the second sign is
seen, and without it the vehicle sometimes chose the wrong side.

Tried and dropped: guessing a row from its two white posts when the red one is
never seen. It cost 25 to 125 points on normal courses and won nothing.

## One smooth path instead of waypoint after waypoint (`moves.motion: path`)

The waypoint manager cuts corners by over a metre, which drove the vehicle into a
slalom post. `path_reference.py` moves a point along the whole route at a set speed,
slows for sharp corners and waits for the vehicle, and sends position and velocity to
the controller (needs `velocity_feedforward`). Off by default, tried in simulation only.

| | time | contacts | home |
|---|---|---|---|
| mock, 30 courses, waypoint manager | 321 s | 20 | 30/30 |
| mock, 30 courses, path | 315 s | 7 | 30/30 |

Stonefish, realistic noise, one run on each of six courses: rows 18/18, markers 12/12,
torpedoes 11/12, light touches of the bin stand on two courses, 293-373 s.

A close look at a bin used to let detections without a readable label outvote the
label, so the right bin was refused. They no longer count when the label is decided.
Bins and torpedo now report failure when nothing was dropped or fired.

### Courses never used while developing

The runs above had a map with the exact positions. These four courses were new, with the
drawn map (tasks up to 2 m and 20 degrees off, start turned up to 10 degrees), realistic
noise, one run each, two with the lower-drag vehicle: rows 12/12, markers 8/8, torpedoes
8/8, one light touch of a slalom post, 225-397 s.

Post contacts came from driving on past a gate or row: the next one is only 2 m further.
The smooth path now ends just behind the row, slows down while the vehicle is beside the
line, and a crossing counts as done only when the hull is clear.

With that fix, the whole course (octagon and return too) on four more new courses, same
conditions: rows 12/12, markers 8/8, torpedoes 8/8, surfaced in the octagon 4/4, home
through the gate 4/4, no contacts, 323-638 s.

### Posts that sway (`mock.sway_m`, `mock.sway_s`)

Every slalom post swings around its place in its own direction, period about 8 s.
Mock, 30 courses, smooth path:

| sway to each side | 0 | 0.10 m | 0.20 m | 0.30 m |
|---|---|---|---|---|
| contacts | 4 | 6 | 17 | 43 |
| home | 30/30 | 30/30 | 30/30 | 30/30 |

The world model takes objects as standing still, so it aims for the middle of the swing.
Not in Stonefish yet: it can move bodies, but the landmark sensor only reports fixed and
free ones.

### Following the target while aiming

With the `degraded` position drift the odometry moved 10-13 cm in 25 s, while the aim used
a point locked 5-18 s earlier. The target is now the median of the last `aim_look_s` until
the tool acts. Mock, 30 courses, torpedoes through (contacts):

| | locked | followed |
|---|---|---|
| no extra drift | 41/60 (4) | 48/60 (8) |
| `mock.drift_m_per_sqrt_s=0.015` | 29/60 (9) | 45/60 (11) |

### Swaying slalom in Stonefish

`sim/sway.py` makes the whole slalom swing (all posts together, contacts counted but
the vehicle is not stopped). One run each: 0.15 m, no contact; 0.30 m, all rows on the
right side but several post contacts, down to 0.22 m from the middle post.

### Courses that are not RoboSub

`config/courses/`: harbour, cave, wreck and reef. 8 to 11 lines each, no change to the stack to
run them. In the mock 24 runs each. What they showed, and what was changed for every course:

| Found | Changed | Before | After |
|---|---|---|---|
| A sign that gives no direction was taken to face straight ahead of the start, so an opening at an angle was crossed askew (cave, Stonefish: stuck on the post) | `World.direction`: the sign's own, across the line between the signs, the map's, the way we look | 26 post contacts in cave | 2 |
| The mock gave that direction for free | signs give no direction in the mock | | |
| A move that got stuck gave up and stayed where it was held | it goes 0.8 m back the way it came first | | |
| `drop` settled for the first container it saw, and never looked for a second | looks until the right one, or as many as there should be, are seen | right container in 71/96 runs | 92/96 |

RoboSub courses, 60 runs: share of the points 0.680 before, 0.709 after, 339 s against 326 s.

Stonefish, realistic noise, one run each: harbour, wreck and reef did every task right (torpedoes 6/6,
markers 6/6; wreck touched a gate post on the way home). Cave got stuck in its second gate before the
changes; after them every task but the last: it touched a slalom post and got stuck on a door post
while crossing it on the way home. Reef was drawn after the direction fix and is the unseen one.

## No tool on something it does not see (2026-12-23)

In Stonefish a marker was dropped 61 cm beside a bin: the vehicle aimed at a bin it had
believed in since it came, though the camera saw nothing there. Now an aim without a single
detection fails and the object is forgotten; if it exists it is found again.

The dropper sits 30 cm behind the camera, so from the drop height a bin can be at the very
edge of the picture, and "not seen" said little. So the vehicle now looks from the line-up
point when the target would not be well in view from where the tool is used. This comes from
the camera and tool in the mission file, not from the task.

400 courses of each kind, seeds 200-599, before -> after:

| | markers in | markers missed | torpedoes through | score |
|---|---|---|---|---|
| robosub | 794 -> 794 | 2 -> 2 | 589 -> 589 | -1 ± 5 |
| robosub, double noise | 737 -> 741 | 51 -> 31 | 162 -> 171 | +10 ± 24 |
| random | 687 -> 685 | 0 -> 1 | 601 -> 602 | +9 ± 16 |
| random, double noise | 632 -> 645 | 43 -> 28 | 315 -> 301 | -18 ± 42 |
| robosub, cameras out 20 s a minute | 727 -> 710 | 2 -> 2 | 527 -> 555 | +2 ± 38 |

Tried and dropped: always look from the line-up point (torpedoes 589 -> 533, they need the
near look), and accept a target seen on the way there (33 blind misses left).
