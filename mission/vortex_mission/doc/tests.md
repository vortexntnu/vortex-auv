# What was tried and what it gave

All in the mock, both on the same courses, so the difference is per course. ± is one standard error:
less than about two of them is nothing. "Before" is the behaviour tree package on another branch.
December 2026.

## Against the one before

| Courses | n | Before | Now | Difference |
|---|---|---|---|---|
| RoboSub, seeds not tuned on | 200 | 7393 | 8364 | +971 ± 62 |
| the same, without counting style points | 200 |  |  | +187 ± 61 |
| Random sizes, labels and order, the same | 200 | 5538 | 5491 | -48 ± 42 |
| `courses/cave.yaml` | 40 | 4914 | 5136 | +222 ± 126 |
| `courses/harbour.yaml` | 40 | 8436 | 8718 | +282 ± 132 |
| `courses/reef.yaml` | 40 | 7703 | 7807 | +104 ± 101 |
| `courses/wreck.yaml` | 40 | 9733 | 9995 | +262 ± 103 |

Most of the RoboSub gain is that it spins in the gate, which the other could have learnt too. It is
slower there (409 s against 344 s). The one before does not know the size of the props.
Its mock has a simpler torpedo board (two openings, not four) and nothing under the gate's bar or the
octagon, so if anything it had it easier.

One thing worse at a time, RoboSub, 60 courses, before the changes for moved props below. The last
column leaves style points out:

| | Before | Now | Difference | Without style |
|---|---|---|---|---|
| 60 % of detections lost | 7127 | 8239 | +1112 ± 120 | +358 ± 116 |
| tools fail half the time | 7130 | 8146 | +1015 ± 134 | +224 ± 134 |
| red posts never seen | 7334 | 8105 | +771 ± 139 | -7 ± 137 |
| torpedo board never seen | 7382 | 8274 | +893 ± 131 | +106 ± 130 |
| one gate sign never seen | 7138 | 8043 | +906 ± 152 | +114 ± 150 |
| things sway 20 cm | 7451 | 8428 | +977 ± 105 | +180 ± 106 |
| map 3 m off | 6413 | 7084 | +671 ± 206 | +99 ± 187 |
| blind 20 s of every minute | 7092 | 7395 | +303 ± 189 | -200 ± 162 |
| five times the drift | 6852 | 7160 | +308 ± 212 | -473 ± 211 |
| waypoints instead of the smooth path | 7525 | 8270 | +745 ± 113 | -6 ± 114 |
| reference filter at 0.2 | 6045 | 5798 | -246 ± 186 | -1046 ± 186 |
| reference filter at 0.1 | 2727 | 3460 | +733 ± 79 | -67 ± 79 |
| no map | 6968 | 5491 | -1477 ± 304 | -2187 ± 291 |

Without a map the other one looks a little ahead of where the last task ended, in the order of the file.
The mock lays its courses out in that order, so part of that lead is the mock's.

## When props have moved since the premap was made

80 RoboSub courses not tuned on. The premap is 1 m off to begin with, then on top of that:

| Moved | Before | Now | Difference |
|---|---|---|---|
| nothing | 7285 | 8353 | +1068 ± 87 |
| one prop 1 m | 7352 | 8300 | +948 ± 114 |
| one prop 2 m | 7410 | 8318 | +908 ± 113 |
| one prop 3 m | 7249 | 8274 | +1025 ± 105 |
| one prop 5 m | 7132 | 8019 | +887 ± 129 |
| one prop 8 m | 6805 | 7533 | +728 ± 159 |
| every prop 2 m | 7331 | 8157 | +826 ± 117 |
| every prop 4 m | 6593 | 7273 | +681 ± 178 |
| two swapped (not realistic) | 6082 | 7268 | +1186 ± 210 |

It used to drive past a prop it saw, because the map had it elsewhere. Now what is seen on our course
counts, a prop that is not where the map says is looked for wider and after the other tasks, and a moved
one does not drag the map along. Every prop 4 m off: 6797 -> 7464, two swapped: 5589 -> 7243. Up to 3 m
it made no difference that can be measured, clean courses -51 ± 64.

## Kept

- **Look until the position is good enough**, instead of for 2.5 s: +870 ± 150 with 60 % of detections
  lost, nothing lost otherwise. Always looking for 10 s costs 700 with much drift, so it takes the
  shortest look that will do.
- **Stay with an identified prop.** Before that, one run in 200 jumped to the neighbouring course's
  gate halfway through its own, and scored 0. The worst of the same 200 is now 53 % of the points.
- **First what is in sight, then search**, without a map: 4749 -> 6037 on the same courses.
- **Choosing the order** instead of the order in the file: nothing on a normal course (+35 ± 81),
  +187 ± 85 when tools fail, +119 ± 43 with the reference filter at 0.1.
- **Going through well below the signs.** In Stonefish the first version aimed at the signs, which hang
  right under the top bar, and got stuck in the gate. The mock had no bar, now its signs are in the way
  too: 79 contacts in 40 runs without the setting `under`, none with it.
- **Not looking from the same spot a third time.** In Stonefish it once stared for ten minutes at a
  torpedo board that stood edge on: looking again from where it is takes no time, so that always won.
- **Leaving the octagon at the depth it came in.** In Stonefish it went down for the next task while over
  the table, sat on it and stayed there. The mock has a table now.

- **The real shape of the torpedo board**, four openings, and laying shapes over things in 3D. With a
  two-opening guess the large opening was missed by 5 cm in Stonefish, and matching seen from above mixed
  up the two small ones: 84 of 160 shots through, 137 after. Measure the props: a wrong shape misses
  with confidence.

- **What is seen before the shape**, when the two disagree by more than the noise. With the torpedo board
  measured 5 cm wrong 118 of 160 shots go through instead of 77, with the right shape 143 either way. The
  bins had the same mistake: a guessed flat rectangle, while they hang around a sloping pipeline.

- **Going up before leaving the bins, and round them when deep.** In Stonefish it dropped its markers and
  then dived into the structure on the way to the torpedo board, for five minutes. The mock had nothing
  solid there and props did not stop the vehicle, now they do. 100 new courses:

  | | score | contacts |
  |---|---|---|
  | as on the map | +197 ± 76 | 1.06 -> 0.39 a run |
  | all props moved 2 m | +49 ± 77 | 1.31 -> 0.77 a run |

- **Looking for a board from both sides.** In Stonefish it searched the right place from 2 m away, but the
  board had its back to it, as on half of our Stonefish courses. The mock has one-sided boards now
  (`mock.one_sided`). 80 new courses, together with the change above, against the version without both:
  +838 ± 163, torpedoes done on 79 instead of 53. When boards are seen from both sides: +182 ± 101.
  Random courses +507 ± 129, with no map nothing (-81 ± 153).
- **Remembering where it got stuck** for two minutes, as an obstacle. Part of the same numbers.
- **Saving a prop as it was when most of it was seen.** At the end of a run most slalom rows were
  forgotten: the saved slalom was 2.4 m off and turned the wrong way, now 0.3 m.

**In Stonefish**, tasks done of six, one run each:

| | before | after |
|---|---|---|
| u5, rough map | 4, six contacts | 6 in 664 s, none |
| u5, map saved by a run | 3, six contacts | 6 in 857 s, none |
| u12, rough map | not run | 6 in 709 s, none |

A run on u5 halfway through these changes, without the search from both sides, did only 2.

"Done" means used, not hit: by the simulator's log 5 of the 6 torpedoes in the last three runs went
through, one bounced off the edge of a small opening. The vehicle was 0.2 to 1.5 degrees nose down at
every shot, and the aiming took it for level. It now aims with the real tilt: in the mock, leaning as
much, 14 instead of 26 of about 155 torpedoes missed. Aiming for longer or more exactly made no difference.

Four more runs of gate, slalom and torpedoes in Stonefish with this: 8 of 8 went through, no contacts.
That is too few to say it is better than 5 of 6. They still cross 0.9 to 2.1 cm low, every one of them,
with 3.3 cm of room in a small opening; why is not known.

Corners on the way used to get the heading of the goal, so the vehicle swung round at each one and back
again. They now face the way it drives. Same score (+15 ± 72, +44 ± 42), less turning.

Started with the torpedoes alone, without the gate and slalom first, it drove into the board twice on u12:
the map was off, and it came from behind, where the board is not recognised.

## Behaviour tree or plain functions

80 RoboSub courses, difference to the functions with the director:

| | director.xml | fixed_order.xml |
|---|---|---|
| as it is | 0, the same runs | +5 ± 63 |
| map 3 m off | | +41 ± 178 |
| no map | | -330 ± 169 |
| tools fail half the time | | -96 ± 86 |
| 60 % of detections lost | | +156 ± 75 |
| blind 20 s of every minute | | +261 ± 138 |
| five times the drift | | +120 ± 134 |
| reference filter at 0.2 | | -247 ± 125 |
| reference filter at 0.1 | | -20 ± 14 |

So the tree changes how it is written, not what it scores. The fixed order is the one the mock lays the
course out in. In another order (octagon, bins, torpedo, slalom) it lost 321 ± 104 on 120 courses.

## Dropped

- **Leaving a search when another task looks better**, checked every second in the tree. On 120 fresh
  courses -46 ± 26, map 3 m off -32 ± 84, no map +120 ± 65.

- Keeping clear of props that are on the map but not seen yet: nothing. Tried again when props stop the
  vehicle in the mock: -13 ± 61, props moved +28 ± 61.
- Giving up a search early: up to 1200 points worse when the camera is blind now and then.
- Firing from 0.4 m instead of 0.5 m: nothing, and fewer points for distance.
- Without a map, searching ahead of the vehicle itself: it runs away from its own search.

## Good to know

- With the reference filter at 0.1 spinning takes more than three minutes. `spin: 0` gave
  +218 ± 109 there, `spin: 1` +246 ± 102.
