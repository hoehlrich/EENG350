# EENG350 Final Demo

The robot follows a path of 5 to 8 markers laid out in an area about 15 ft
square. Each marker is ArUco marker 0 (6×6 dictionary, 2 in wide) on a card
with an arrow beside it: a green arrow on its left pointing left, or a red
arrow on its right pointing right. The last card has no arrow.

- The robot starts 2 to 5 ft from the first marker, possibly facing away. It
  searches counter-clockwise.
- A marker counts as reached when the robot's center of rotation comes within
  1.5 ft of it. Markers can't be skipped.
- Once the robot has reached a marker and turned 90° the way its arrow points,
  the next marker is less than 5 ft away and every other marker in view is
  more than 5 ft away.
- Scoring is on the share of the path completed, the time per marker and the
  number of restarts. The full rules are in
  `resources/FinalDemoInstructions.pdf`.

## How it works

The Pi looks and the Arduino drives and decides. For every camera frame the
Pi sends the Arduino one message listing up to 3 of the markers in view,
nearest first. Each entry has the angle and distance to the marker and what
is beside it: arrow left, arrow right, no arrow, or not readable. Nothing is
sent back. The Arduino turns each reading into a heading and a distance to
aim for, in its own wheel-encoder coordinates, and runs Demo 1's controller
toward them. That is the same as Demo 2; see `demo-2/`.

New for the final demo:

- **Odometry:** the Arduino keeps x/y odometry and a list of the markers it
  has reached.
- **Choosing the next marker:** it is the nearest marker in view that is
  within 5.1 ft of where the robot stopped and isn't one already reached.
- **Following it:** once one is chosen, readings that don't agree with it
  (within 10° and 0.4 m) are ignored.
- **The turn at each marker** is 90° from the heading the robot arrived on,
  finished by the controller. With `TURN_TO_PATH = true` it instead aims at
  where the next marker is on a course laid out like the instructions'
  figure; see [`control/README.md`](control/README.md) for which to use.

| Stage | Number | What the robot does | Ends when |
|-------|--------|---------------------|-----------|
| wait | 0 | Nothing, motors off | `g` arrives on the USB serial port (`run.py`, Enter) |
| search | 1 | First marker: turns counter-clockwise in 45° steps, looking while still | A marker passes the checks above |
| face | 2 | Turns toward the chosen marker | It is within 5° of straight ahead |
| approach | 3 | Drives at it, steering as new readings arrive, and counts the arrow readings | It is `STOP_DISTANCE_FT` (1.33 ft) from the marker |
| read | 4 | Only if the arrow wasn't read: backs up 0.25 m and looks again | The look is over |
| turn | 5 | Turns 90° in place the way the arrow points | Within 2° and stopped |
| look | 6 | Looks straight ahead, then 25° to each side; if nothing is found, searches counter-clockwise (2 turns at most) | A marker passes the checks |
| done | 7 | Motors off | |

The run ends on a card with no arrow (from the 5th marker on), after the 8th
marker, after two fruitless search turns, or on `s`.

## Organization

- `run.py`: runs the demo from the Pi (see below)
- `vision/`: Pi code. Finds the markers and arrows and sends the messages (see [`vision/README.md`](vision/README.md))
- `control/`: the Arduino sketch, an I2C test sketch, and a PC simulator that runs the sketch on random courses (see [`control/README.md`](control/README.md))
- `resources/`: final demo instructions
- `logs/`: one folder per `run.py` session (not in git)

## The message

The Pi is the I2C master and the Arduino is a slave at address `0x08`, wired
as before:

| Pi | Arduino |
|----|---------|
| GPIO2 SDA (header pin 3) | A4 (SDA) |
| GPIO3 SCL (header pin 5) | A5 (SCL) |
| GND (header pin 6) | GND |

One 22 byte message per camera frame, multi-byte values little-endian:

| Byte | Field | Meaning |
|------|-------|---------|
| 0 | message ID | `0x02` (Demo 2's was `0x01`) |
| 1 | `count` | markers in this frame, 0 to 3 |
| 2 | `seq` | frame counter, wraps at 256 |
| 3–8, 9–14, 15–20 | 3 slots, nearest marker first | `angle_cdeg` int16: camera axis to marker in 0.01°, + = left<br>`distance_mm` uint16: camera to marker along the floor<br>`arrow`: 0 unknown, 1 left, 2 right, 3 none (the card has no arrow)<br>`yaw_deg` int8: how far the card is turned, for logs only |
| 21 | checksum | low byte of the sum of bytes 1 to 20 |

Unused slots are zero. The Arduino drops any message with the wrong length,
ID or checksum. The format is defined in four places, which must change
together:

- `vision/final.py` (`make_message`)
- `control/final/final.ino` (`struct FrameMsg`)
- `control/tests/marker_echo/marker_echo.ino`
- the simulator's packer (`control/tests/host_sim/sim_main.cpp`)

`python3 control/tests/host_sim/run_sim.py --message-test` checks that the
sketch reads what `final.py` packs.

## Running it

On the Pi, in `demo-final/`:

```
python3 run.py --check      # is everything in place?
python3 run.py              # compile + upload the sketch, start the camera
```

Then put the robot on the start and press **Enter** to go. Type `s` + Enter
to stop it, or `q` + Enter to quit.

- **Restarts:** after each run the Arduino is reset automatically, so for a
  restart you just put the robot back and press Enter again. There is no
  re-upload.
- **No re-upload at all:** `--no-upload` skips the upload when the sketch is
  already on the Arduino.
- **What is logged:** everything the Arduino prints goes to
  `logs/<date-time>/run<N>.txt`, every camera frame to `vision.csv`, and the
  vision code's own output to `vision.txt`.
- **What the screen shows:** the `#` event lines and the `Finished` line, for
  example:

```
    # leg to marker 2 t=5.81
    # within 1.5 ft of marker 2 t=7.12
    # reached marker 2 t=7.60 past stop point 2.1 cm, votes L/R/N 0/11/0
    # turning right -87.3 deg, votes L/R/N 0/11/0
    ...
    Finished markers=6 t=24.80 reason=final
```

`run.py` needs pyserial (`pip install pyserial`) and arduino-cli with the
`arduino:avr` core.

**The Pi's I2C clock must be 50 kHz.** `/boot/firmware/config.txt` must have
`dtparam=i2c_arm_baudrate=50000`; it is set on the group's Pi (Dec 2). At
the default 100 kHz the Arduino's I2C locked up a second or two into runs,
and nothing got through until a reset (the robot then searches forever
while the camera can see the marker). At 50 kHz a full run had no lockups.
To check the clock, run
`od -An -tu4 --endian=big /proc/device-tree/soc/i2c@7e804000/clock-frequency`.

## Before the demo (things the simulator can't check)

1. **Fresh battery.** Wheels up, Enter: the robot should start turning
   counter-clockwise (search). `s` to stop it.
2. **The I2C link:** upload `control/tests/marker_echo`, run
   `python3 vision/send_marker.py 5,1.0,R -20,2.1` and check the serial
   monitor. Then re-upload with `run.py`.
3. **Distance on the real cards:** run `python3 vision/final.py` and hold a
   card 3 ft and 5 ft from the lens (tape measure). The distance printed
   should be within about 3%. Markers that read short make the robot accept
   markers just over 5 ft away. If the printed marker isn't 2 in, set
   `MARKER_SIZE` in `final.py`.
4. **No arrow on the real last card:** hold it about 2 ft away. The terminal
   (or the `vision.csv` arrow column) should say `N`. Hold an arrow card the
   same way: it must say `L` or `R` and never `N`. A false `N` from the 5th
   marker on ends the run early.
5. **Stopping distance:** run one marker and measure the center of the
   wheels to the marker. The simulator stops at about 1.24 ft. It must be
   under 1.5 ft for the marker to count.
   - **More than 1.4 ft:** lower `STOP_DISTANCE_FT` (1.33).
   - **Very different from one marker to the next:** the camera delay isn't
     `CAMERA_LATENCY_MS` (150, measured from the logs on Dec 2).
6. **Then a two-marker path, then a full one.**
