# Control Subsystem (Final Demo)

Runs on the Arduino. Listens to the Pi's marker messages and follows the
path. It chooses each marker, drives to `STOP_DISTANCE_FT` from it, reads its
arrow, turns toward the next one, and stops at the card with no arrow.

- **Motion controller:** Demo 1's, unchanged
  ([`demo-1/control/README.md`](../../demo-1/control/README.md), "Controller").
- **Camera reading to targets:** Demo 2's, including the latency compensation
  ([`demo-2/control/README.md`](../../demo-2/control/README.md), "From a camera
  reading to targets").
- **New here:** what it takes to do that several times in a row, below.

## Layout

| Path | What it is |
|------|------------|
| `final/final.ino` | **The demo sketch.** `../run.py` compiles and uploads it |
| `tests/marker_echo/marker_echo.ino` | Arduino end of the I2C link on its own: prints every message it receives, decoded, or why it would be dropped |
| `tests/host_sim/run_sim.py` | Compiles `final.ino` for the PC and runs it on random courses against a simulated robot, camera and Pi. No hardware needed |
| `tests/host_sim/course.py` | Makes the random courses, following the rules |
| `tests/host_sim/sim_main.cpp`, `Arduino.h`, `Wire.h` | The simulated robot, camera, Pi and referee, and stand-ins for the Arduino core |

The Pi end of the link test, `send_marker.py`, is in [`../vision/`](../vision/README.md).

## Hardware

The same as Demo 2:

- the motor shield, encoders, pins and signs
  ([`demo-1/control/README.md`](../../demo-1/control/README.md), "Hardware");
- the I2C link to the Pi on A4, A5 and GND;
- the USB cable to the Pi, which carries the go/stop commands and the log.

## Several markers in a row

**Odometry and the path.** Besides ρ and φ, the sketch integrates x and y,
starting from 0 at go. When it reaches a marker it stores two things:

- the marker's position, `visited_x/y`;
- where the robot stopped, `from_x/y`.

**Choosing a marker** (`acceptable()`, in SEARCH and LOOK). A reading
becomes a candidate if the robot was turning slower than 0.3 rad/s when the
picture was taken. A candidate can be chosen if all of these hold:

- it is farther than `STOP_DISTANCE + MIN_ACCEPT_M` from the robot (so not
  the card just reached);
- it is at most `MAX_RANGE_FT` (5.1 ft) from `from_x/y`;
- it is more than `VISITED_M` (0.4 m) from every marker already reached.

The nearest acceptable one in a frame wins.

- **Why "from where it stopped":** the rules' 5 ft promise is about where it
  stopped, and the robot may have moved a little since: the turn, or READ's
  backing up.
- **Why the Pi sends several markers:** the right one can be picked out of a
  frame that also holds the card just left or a farther card.

**Following it** (`associated()`, in FACE, APPROACH and READ). Only readings
within `ASSOC_DEG` (10°) and `ASSOC_M` (0.4 m) of the chosen marker count.
Each one moves the target `MARKER_SMOOTH` (35%) of the way to the new reading,
which averages out the camera's noise. Taking every new reading as it came
let one short reading move the stop point behind where the robot could
brake.

**Per leg** (`startLeg()`), everything about one marker is reset:

- the arrow votes;
- the arrival time;
- the last-seen time;
- the sweep;
- the integrators.

Demo 2 never reset these. On a second marker it would have turned at once,
with the first marker's arrow.

**Deciding at the marker** (`decide()`), once arrived:

| Votes | Then |
|-------|------|
| One side leads by `ARROW_MIN_VOTES` (3) | Turn that way |
| Marker 5 or later, `NONE_MIN_VOTES` (6) "no arrow" and at most 1 left/right | Finish (`reason=final`) |
| Marker `MAX_PATH` (8) | Finish (`reason=max`) |
| First time unsure at this marker | READ: back up `READ_BACKUP_M` (0.25 m) and look again. At the stop point the camera is 0.18 m from the card, too close to see it |
| Still unsure | Turn the way the votes lean, else `DEFAULT_TURN` (left) |

**The turn** is 90° from the heading the robot arrived on, the way the arrow
points. The controller finishes it (within `TURN_DONE_TOL_DEG`, 2°, and
stopped) and holds that heading while the robot looks. That is what the
instructions promise: "the markers will be placed in a pattern such that the
following marker can be found if the robot turns 90 degrees in the direction
indicated by the arrow." On the group's practice course, laid out that way,
the next marker was nearly straight ahead after every turn (Dec 2).

`TURN_TO_PATH = true` is the fallback for a course laid out like the
instructions' figure instead, with the lines from marker to marker at right
angles. It turns toward a point `AIM_LEG_FT` (3.5 ft) from the marker just
reached, at right angles to the line from the previous marker (on the first
leg, to the heading that faced it); those turns are usually 60° to 90°. In
the simulator (Dec 2, 300 courses, 0.16 m half-width, 1.33 ft stop):

| Course layout | 90° turns | `TURN_TO_PATH` |
|---|---|---|
| As the instructions' text says: the next marker 90° from the way the robot came (`--variant turn`, the default) | 94% first tries, 97% within 2 restarts | 48%: hits and skips |
| As the instructions' figure: marker to marker lines at right angles (`--variant marker`) | 46%: skips | 100% |

- **Why 90° turns skip on the figure's layout:** the robot comes from the
  previous stop point, not the previous marker, so its heading is up to
  atan(1 ft / leg) ≈ 27° off the marker line. After a 90° turn the next
  marker can be outside the camera's 26° / 32° view while a later one under
  5 ft is in it, and the robot heads for that one.
- **Why `TURN_TO_PATH` fails on the text's layout:** the next marker is often
  behind the plane of the card just reached, and the robot clips that card.
- **The 6% that fail with 90° turns** are mostly skips: a later marker
  under 5 ft is in view as well as the next one, and the robot takes the
  nearer of the two. The simulated course maker guesses where the robot
  stops (0.7 to 1.4 ft short of each marker), so its "other markers over
  5 ft" can be wrong by a foot from where the robot really stops. Real
  courses are probably kinder.

**LOOK** happens after the turn:

1. Hold the turn's heading and look.
2. If nothing is found, look `SWEEP_DEG` (25°) toward the card just left, then
   25° the other way.
3. Then fall back to a counter-clockwise search. It gives up after
   `FALLBACK_STEPS` (16 steps, 2 turns; the second turn looks twice as long)
   with `reason=lost`.

Every look lasts `CAMERA_LATENCY_MS + LOOK_S`, timed from when the robot is
actually still (turning slower than `STILL_RATE`). Pictures taken while it
was still moving are useless, and the latency means the first still picture
arrives `CAMERA_LATENCY_MS` (0.15 s) after it stops.

**The camera delay** (`CAMERA_LATENCY_MS`, 150 ms) was measured from the run
logs on Dec 2. For each approach, the delay that makes every reading put the
marker in the same place came out at 0.11 to 0.18 s over 18 approaches.
Demo 2's 350 ms placed every marker 11 to 14 cm too close, so the robot
stopped that much short.

**Other changes from Demo 2:**

- **Approach braking:** when a reading puts the marker closer than the robot
  can stop, the target is the braking point minus one step. Demo 2 put it
  exactly on the braking point. That asks the reference for exactly its
  present speed, so it never slowed down, and in the simulator the robot
  drove into the card. Demo 2 got away with it because its home-printed
  markers read long.
- **Driver faults** are forgotten after `FAULT_MEMORY_S` (10 s), so a few
  transient faults over a long run don't leave the motors off.
- **Go and stop:** the sketch waits for `g` on the USB serial port
  (`WAIT_FOR_GO`). Go zeroes the encoders, odometry, history and path, so
  handling the robot before go doesn't matter. `s` stops a run.

## Serial output (115200 baud)

- **Events:** lines starting with `#`, such as `# leg to marker 3`,
  `# within 1.5 ft of marker 3`, `# reached marker 3 ... past stop point 1.9 cm, votes L/R/N 0/12/0`,
  `# turning right -87.3 deg` and `# nothing in view, searching for marker 4`.
- **The end of a run:** `Finished markers=<n> t=<s> reason=final|max|lost|stopped`.
- **Data:** every 30 ms during a run, tab-separated:
  `time stage reached rho_ref rho phi_ref phi VL VR x y markers_in_frame votesL votesR votesN cam_angle cam_dist seen_age`.

## The PC simulator

```
cd tests/host_sim
python3 run_sim.py                          # 100 random courses, up to 2 restarts each
python3 run_sim.py --courses 300 --others 2 # with 2 markers that aren't in the path, just over 5 ft away
python3 run_sim.py --variant marker         # the figure's layout (below)
python3 run_sim.py --seed 17 --show         # one course: the layout and the sketch's event lines
python3 run_sim.py latency=0.45             # a camera slower than the sketch thinks
python3 run_sim.py AIM_LEG_FT=3 SWEEP_DEG=20     # try other constants (the file isn't changed)
python3 run_sim.py --message-test           # final.py's bytes through final.ino's receive code (needs numpy + opencv)
```

**What runs.** The sketch itself, compiled for the PC, against:

- **The robot:** the measured motor model and the PIND encoder handling.
- **The camera** as measured on the robot:
  - 26.1° left and 32.4° right field of view;
  - markers 0.30 m to 2.2 m from the lens (less at an angle);
  - nothing seen while turning faster than 0.3 rad/s;
  - 17 frames/s with 0.15 s of delay;
  - noise, missed frames, and missed or wrong arrows.
- **A referee** for the rules: a marker counts when the center comes within
  1.5 ft of it, and only if it is the next one. Coming within 1.5 ft of a
  later one first is a skip. The robot's outline (0.14 m ahead of the
  center, 0.15 m behind, 0.20 m to each side) touching a card is a hit.

**The courses** (`course.py`). 5 to 8 markers in 15 ft × 15 ft:

- legs of 2 to 4.8 ft;
- by default (`--variant turn`), as the instructions' text says: each next
  marker 90° ± 5° from the way the robot came, measured from where the
  course maker thinks it stops (0.7 to 1.4 ft short of the marker, a
  different guess each time), with each card facing where the robot comes
  from ± 10°;
- `--variant marker`, as the instructions' figure: each turn 90° ± 5° from
  the line from the previous marker, with cards facing the previous
  marker ± 10°;
- only layouts that keep the rules' promises: from the start, no other
  marker within 5.3 ft; after each turn, no other marker in view within
  5.3 ft.

**Results** (Dec 2). These were measured with earlier settings on the
figure's layout (then the default): the path aim (`TURN_TO_PATH`), a 10 cm
backup during each turn, a 1.0 ft stop and a 0.35 s camera delay in both the
sketch and the simulator. The table under "The turn" has results with the
current settings.

| Courses | First try | Within 2 restarts | Notes |
|---------|-----------|-------------------|-------|
| 500, as in the figure | 499 (100%) | 500 | Median 3.7 s per marker, 90% under 5.5 s. The failure was a skip: two markers 2.3 ft apart, so their 1.5 ft circles overlap |
| 300, plus 2 other markers just over 5 ft | 300 | 300 | |
| 300 with 0.45 s camera delay (sketch assumes 0.35) | 90% | 96% | Stops about 10 cm short and clips cards: measure the delay |
| 300 with distances reading 5% short | 92% | 94% | Accepts markers just over 5 ft: check distances on the real cards |
| 300 with half the frames missed, 20% wrong arrows, wheel base ±1 cm or delay jitter doubled | 98–100% | 100% | |
| 300, laid out as the text says (then called `stop`) | 85% | 92% | Hits the card just reached as it drives off |

**Clearance.** Without the backup, the robot drives off past the card it
just reached with little room to spare. The next marker lies along that
card's line, so whether it clears the card depends on how wide the robot is,
which hasn't been measured. Figure-style courses, first tries, by the
simulated robot's half-width (center of the wheels to its widest side):

| `robot_half_width` | First try | Closest to a card |
|--------------------|-----------|-------------------|
| 0.20 m (the simulator's default, a guess) | 65% of 500 | touching |
| 0.18 m | 97% of 300 | touching |
| 0.16 m | 100% of 300 | 1.1 cm (10% of runs within 2.4 cm) |
| 0.14 m | 100% of 300 | 3.1 cm |

On the robot (Dec 2, 6 markers) it didn't touch anything, which suggests
the real half-width is under 0.18 m. **Measure the real robot** (center of
the wheels to its front, back and widest side), set the defaults in
`sim_main.cpp` to match, and run
`python3 run_sim.py robot_front=... robot_back=... robot_half_width=...`.

The simulator can't check wheel slip, the real camera, the lighting or the
real cards; the checklist in [`../README.md`](../README.md) covers those.
