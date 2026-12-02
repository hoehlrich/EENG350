# Vision (Final Demo)

`final.py` runs on the Raspberry Pi. For every camera frame it does this:

1. Finds every ArUco marker 0 (`DICT_6X6_50`, 2 in) in the picture.
2. Reads what is beside each one: arrow left, arrow right, no arrow, or not
   readable.
3. Sends the Arduino one 22 byte I2C message with up to 3 of them, nearest
   first.

The format is in [`../README.md`](../README.md#the-message) and must match
`struct FrameMsg` in `control/final/final.ino`.

The detection is Demo 2's `demo2.py`, unchanged except:

- **Every marker is sent,** not just the first one ArUco lists. The Arduino
  decides which one is next.
- **"No arrow" is reported** for the last card.
- **The image is converted to HSV once per frame,** not once per marker.
- **`--log FILE`** writes one CSV line per frame: time, seq, count, sent, then
  per marker the angle, distance, arrow (`L`/`R`/`N`/`?`), yaw, and the green
  and red fill of its two boxes.

For a demo run, don't start it by hand: `../run.py` starts it with a log.

## Files

| Path | What it is |
|------|------------|
| `final.py` | **The whole vision side.** Camera → markers and arrows → message to the Arduino. Settings at the top |
| `send_marker.py` | Sends readings you type instead of camera readings, to test the Arduino on its own. Uses `final.py`'s message code |
| `tests/synthetic_test.py` | Runs `final.py`'s detection on drawn camera frames. Needs no camera or Pi |
| `tests/beacon_left.png`, `tests/beacon_right.png` | The two arrow cards from the Demo 2 handout (the final demo's look the same) |

## How it works

- **Marker:** `solvePnP` on the 4 corners gives the marker center
  `(x, y, z)` in camera coordinates.
  - Angle: `atan2(-x, z)`, positive when the marker is on the left.
  - Distance: `sqrt(x² + z²)`, along the floor.
  - Order: markers are sorted by distance.
- **Arrow:** a box left of the marker is checked for green and a box right of
  it for red (0.65 to 1.55 marker widths out, ±0.30 widths high; on the final
  cards the arrow spans 0.73 to 1.48 widths). Between `MIN_FILL` and
  `MAX_FILL` of a box counts as an arrow.
- **No arrow:** reported only when all of these hold. Otherwise the reading
  is "unknown", as before.
  - both boxes are completely inside the picture;
  - the marker is within `NONE_RANGE_M` (1.2 m);
  - neither box has more than `NONE_MAX_FILL` (3%) green or red.

  A missed arrow must not look like the end of the path. The Arduino also
  wants 6 such readings and at most 1 left/right, and only from the 5th
  marker on.
- **No smoothing:** every frame is sent as measured.

## Requirements

- Python 3 with `opencv-contrib-python`, `numpy` and `smbus2`
- `adafruit-circuitpython-charlcd` for the LCD (optional)
- `camera_calibration.npz` in this folder, at the same 1280x720 resolution
- I2C enabled on the Pi. `i2cdetect -y 1` should show `08`

## Tuning

Run `python3 final.py` with a screen attached. The window shows each marker
with its two boxes and their fill.

| What you see | What to change |
|--------------|----------------|
| A box isn't over the arrow | `ARROW_NEAR`, `ARROW_FAR`, `ARROW_HALF_HEIGHT` |
| The number over the arrow is below 0.2 | Widen the green or red ranges, or lower their saturation (middle number) |
| An arrow card shows `N` | The arrow's color isn't being picked up at all: widen the ranges. This must not happen |
| The last card shows `?` up close | Something green or red in a box (raise `NONE_MAX_FILL` a little), or the card is partly out of the picture |
| Distance off by more than ~3% (tape measure) | The printed marker isn't 2 in: set `MARKER_SIZE` |

## Testing without the robot

```
python3 tests/synthetic_test.py
```

**What it draws:** each card as a camera would see it, on a background with
other red and green things in it:

- the left-arrow card, the right-arrow card, and the last card with no arrow;
- 0.2 to 1.83 m away, 20° to either side, turned up to 30°;
- three frames with two cards in them.

**What it checks:**

- angle within 0.5° and distance within 5%;
- the arrow is read whenever it is in the picture;
- an arrow card is never reported as "no arrow";
- the last card reads "no arrow" when it is close and fully in view, and
  "unknown" otherwise;
- with two cards, both are found, nearest first, each with its own arrow;
- the message bytes.

All 193 cases pass. It says nothing about the real camera or the room's
lights, which is what the tuning is for.

To test the Arduino without the camera:

```
python3 send_marker.py 30,1.5,L             # marker 30 deg left, 1.5 m away, arrow left
python3 send_marker.py 0,0.8,N              # the last card (no arrow)
python3 send_marker.py 5,1.0,R -20,2.1      # two markers in one frame
python3 send_marker.py none                 # a frame with no marker
python3 send_marker.py                      # type readings one per line
```
