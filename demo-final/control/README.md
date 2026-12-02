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

- **Why "from where it stopped":** the robot backs up 10 cm while it turns,
  and the rules' 5 ft promise is about where it stopped. Measured from the
  backed-up position, a marker just over 5 ft away read as the next one in
  the simulator.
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

**The turn** aims at a point `AIM_LEG_FT` (3.5 ft) from the marker just
reached, at right angles to the line from the previous marker (on the first
leg, to the heading that faced it). On the course in the instructions'
figure, that is where the next marker is.

- **Why not a plain 90°:** that is relative to the heading the robot arrived
  on. That heading is already up to atan(1 ft / leg) ≈ 27° off the marker
  line, because the robot comes from the previous stop point, not the
  previous marker. Two such legs in a row can put the next marker outside the
  camera's 26° / 32° view.
- **The backup:** while turning, the robot also backs up `TURN_BACKUP_M`
  (10 cm), at no cost in time. The next marker lies along the line of the
  card just reached, so the robot drives off past that card's edge, and the
  backup gives it room. More than about 10 cm backs into the card before on
  short legs.

**LOOK** happens after the turn:

1. Coast to a stop with the motors off.
2. Hold and look at the aim.
3. If nothing is found, look `SWEEP_DEG` (25°) toward the card just left, then
   25° the other way.
4. Then fall back to a counter-clockwise search. It gives up after
   `FALLBACK_STEPS` (16 steps, 2 turns; the second turn looks twice as long)
   with `reason=lost`.

Every look lasts `CAMERA_LATENCY_MS + LOOK_S`, timed from when the robot is
actually still (turning slower than `STILL_RATE`). Pictures taken while it
was still moving are useless, and the latency means the first still picture
arrives 0.35 s after it stops.

**Other changes from Demo 2:**

- **Approach braking:** when a reading puts the marker closer than the robot
  can stop, the target is the braking point minus one step. Demo 2 put it
  exactly on the braking point. That asks the reference for exactly its
  present speed, so it never slowed down, and in the simulator the robot
  drove into the card. Demo 2 got away with it because its home-printed
  markers read long.
- **I2C lockups:** if no message has arrived from the Pi for `I2C_SILENT_S`
  (0.5 s), the sketch turns its I2C off and on and prints
  `# no camera messages ... restarted I2C`. The Pi sends a message every
  frame, even with no marker in view, so silence means trouble. On the robot
  (Dec 2) the link locked up 1 to 2 s into two runs, and nothing got through
  until the Arduino was reset, so the robot searched forever while the camera
  could see the marker. The simulator can lock it up on purpose:
  `run_sim.py i2c_lockups=2` does it every 2 s.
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
python3 run_sim.py --variant stop           # a harder layout (below)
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
  - 17 frames/s with 0.35 s of delay;
  - noise, missed frames, and missed or wrong arrows.
- **A referee** for the rules: a marker counts when the center comes within
  1.5 ft of it, and only if it is the next one. Coming within 1.5 ft of a
  later one first is a skip. The robot's outline (0.14 m ahead of the
  center, 0.15 m behind, 0.20 m to each side) touching a card is a hit.

**The courses** (`course.py`). 5 to 8 markers in 15 ft × 15 ft:

- legs of 2 to 4.8 ft;
- each turn 90° ± 5° from the line from the previous marker, with cards
  facing the previous marker ± 10°, as in the instructions' figure;
- only layouts that keep the rules' promises: from the start, no other
  marker within 5.3 ft; after each turn, no other marker in view within
  5.3 ft.

The `stop` variant instead turns 90° from the way the robot came and points
each card at it. The next marker then often sits behind the plane of the
card just reached.

**Results** with the values in the sketch (Dec 2):

| Courses | First try | Within 2 restarts | Notes |
|---------|-----------|-------------------|-------|
| 500, as in the figure | 499 (100%) | 500 | Median 3.7 s per marker, 90% under 5.5 s. The failure was a skip: two markers 2.3 ft apart, so their 1.5 ft circles overlap |
| 300, plus 2 other markers just over 5 ft | 300 | 300 | |
| 300 with 0.45 s camera delay (sketch assumes 0.35) | 90% | 96% | Stops about 10 cm short and clips cards: measure the delay |
| 300 with distances reading 5% short | 92% | 94% | Accepts markers just over 5 ft: check distances on the real cards |
| 300 with half the frames missed, 20% wrong arrows, wheel base ±1 cm or delay jitter doubled | 98–100% | 100% | |
| 300, `stop` variant | 85% | 92% | Hits the card just reached as it drives off |

**Clearance.** In the figure-style courses the robot passes the card just
reached with 0.5 cm at the closest; 10% of runs come within 3 cm. That
depends on the outline above. **Measure the real robot** (center of the
wheels to its front, back and widest side) and run
`python3 run_sim.py robot_front=... robot_back=... robot_half_width=...`.

The simulator can't check wheel slip, the real camera, the lighting or the
real cards; the checklist in [`../README.md`](../README.md) covers those.
