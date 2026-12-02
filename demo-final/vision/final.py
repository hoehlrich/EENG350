# EENG 350 SEED Lab - Final Demo (computer vision / Pi side)
#
# Every camera frame: find every ArUco marker 0 (DICT_6X6_50, 2 in wide) in
# the picture and the arrow beside each, then send the Arduino one 22 byte
# message over I2C with up to 3 of them, nearest first. The Arduino
# (control/final/final.ino) does all the driving and all the deciding
# (which marker is next, which way to turn, when the path is over). It
# never replies.
#
# Same detection as Demo 2's demo2.py; what's new is that every marker in
# the picture is sent (the path has 5 to 8 markers, and the Arduino needs to
# tell the next one from the others), and that a card with no arrow (the
# last one in the path) is reported as such.
#
# The message (must match struct FrameMsg in final.ino), little-endian:
#
#     byte 0      message ID    0x02 (sent as the I2C command byte)
#     byte 1      count         markers in this frame, 0 to 3
#     byte 2      seq           frame counter, wraps at 256
#     byte 3-20   3 slots of 6 bytes, nearest marker first, unused slots 0:
#                   angle_cdeg   int16, camera axis to marker, 0.01 deg, + = left
#                   distance_mm  uint16, camera to marker along the floor, mm
#                   arrow        0 unknown, 1 left, 2 right, 3 none (no arrow on the card)
#                   yaw_deg      int8, how far the card is turned (for logs only)
#     byte 21     checksum      low byte of the sum of bytes 1 to 20
#
# Arrow: a card has a green arrow on its LEFT (points left) or a red arrow
# on its RIGHT (points right), or neither (the last card). So we check the
# patch of image just left of the marker for green and just right of it for
# red. "None" is only reported when both patches are completely in the
# picture, the marker is close (NONE_RANGE_M) and neither patch has any
# green or red in it: a missed arrow must not look like the end of the path.
#
# Hardware:
#   USB camera  -> any USB port on the Pi
#   LCD shield  -> Pi I2C, address 0x20 (optional)
#   Arduino     -> Pi I2C (GPIO2 SDA -> A4, GPIO3 SCL -> A5, GND -> GND), 0x08
#
# Needs camera_calibration.npz (from Demo 1) in this folder.
# For a demo run use ../run.py, which also uploads the Arduino sketch and
# starts each run. To run only this: python3 final.py [--log frames.csv]
# Quit: q in the camera window, or Ctrl+C
#
# send_marker.py and tests/synthetic_test.py import the functions below,
# so this file is the only copy of the message format and the detection.

import argparse
import cv2
from cv2 import aruco
import numpy as np
import math
import os
import struct
import time
import threading
import queue

# ----------------------------------------------------
# SETTINGS
# ----------------------------------------------------
MARKER_ID = 0
MARKER_SIZE = 0.0508                # marker black square width [m] (2 in)
FRAME_WIDTH = 1280                  # same resolution as the calibration
FRAME_HEIGHT = 720

ARDUINO_ADDRESS = 0x08
MARKER_MSG_ID = 0x02
MAX_MARKERS = 3                     # markers per message (nearest first)
ARROW_UNKNOWN = 0
ARROW_LEFT = 1
ARROW_RIGHT = 2
ARROW_NONE = 3

# Where the arrow sits, in marker widths from the marker center (on the
# final demo cards the arrow spans 0.73 to 1.48 widths and is 0.48 tall)
ARROW_NEAR = 0.65                   # inner edge of the patch we check
ARROW_FAR = 1.55                    # outer edge
ARROW_HALF_HEIGHT = 0.30            # patch goes this far above and below center

# Colors in OpenCV HSV (hue 0-179). Tune these in the demo room.
GREEN_LOW = (35, 80, 60)
GREEN_HIGH = (90, 255, 255)
RED_LOW_1 = (0, 80, 60)             # red wraps around hue 0, so two ranges
RED_HIGH_1 = (10, 255, 255)
RED_LOW_2 = (170, 80, 60)
RED_HIGH_2 = (179, 255, 255)

MIN_FILL = 0.12                     # fraction of the patch that must be the color
MAX_FILL = 0.70                     # more than this is a wall/shirt, not an arrow

# "No arrow": only this close, and only if neither patch has more than this
# much green or red (an arrow fills about 0.3 of its patch)
NONE_RANGE_M = 1.2
NONE_MAX_FILL = 0.03

SHOW_WINDOW = "DISPLAY" in os.environ   # no window when run over SSH or at boot

# ----------------------------------------------------
# SETUP
# ----------------------------------------------------
HERE = os.path.dirname(os.path.abspath(__file__))

dictionary = aruco.getPredefinedDictionary(aruco.DICT_6X6_50)
detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())

# Marker corners in 3D (marker's own frame), same order ArUco gives them:
# top-left, top-right, bottom-right, bottom-left
h = MARKER_SIZE / 2
marker_points = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]],
                         dtype=np.float64)

ARROW_NAMES = {ARROW_UNKNOWN: "?", ARROW_LEFT: "L", ARROW_RIGHT: "R", ARROW_NONE: "N"}


def open_bus():
    # I2C to the Arduino. If there is no bus (testing on a laptop) keep going.
    try:
        from smbus2 import SMBus
        return SMBus(1)
    except Exception as e:
        print("No I2C bus, messages will not be sent:", e)
        return None

# ----------------------------------------------------
# LCD (optional, runs in its own thread so it never slows the camera)
# ----------------------------------------------------
lcd_queue = queue.Queue(maxsize=1)

def lcd_thread():
    try:
        import board
        import busio
        import adafruit_character_lcd.character_lcd_rgb_i2c as character_lcd
        i2c = busio.I2C(board.SCL, board.SDA)
        lcd = character_lcd.Character_LCD_RGB_I2C(i2c, 16, 2)
        lcd.color = [0, 0, 100]
        lcd.clear()
    except Exception as e:
        print("No LCD:", e)
        return
    while True:
        text = lcd_queue.get()
        try:
            lcd.clear()
            lcd.message = text
        except OSError:
            pass                    # I2C hiccup, try again next time


# ----------------------------------------------------
# FUNCTIONS
# ----------------------------------------------------
def find_markers(gray, camera_matrix, dist_coeffs):
    # Every marker 0 in the picture, nearest first, as a list of
    # (angle_deg, distance_m, yaw_deg, corners)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return []
    found = []
    for i, marker_id in enumerate(ids.flatten()):
        if marker_id != MARKER_ID:
            continue
        c = corners[i][0].astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(marker_points, c, camera_matrix,
                                      dist_coeffs,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        x, y, z = tvec.flatten()            # x right, y down, z out of the lens
        angle = math.degrees(math.atan2(-x, z))   # marker on the left = +
        distance = math.sqrt(x * x + z * z)       # along the floor (no y)
        normal = cv2.Rodrigues(rvec)[0][:, 2]     # the card's normal, camera coordinates
        yaw = math.degrees(math.atan2(normal[0], -normal[2]))   # 0 = card square to the camera
        found.append((angle, distance, yaw, c))
    found.sort(key=lambda m: m[1])
    return found


def color_fraction(hsv, x1, x2, y1, y2, color):
    # Fraction of the box [x1:x2, y1:y2] that is green or red
    x1 = max(0, int(x1))
    x2 = min(hsv.shape[1], int(x2))
    y1 = max(0, int(y1))
    y2 = min(hsv.shape[0], int(y2))
    if x2 <= x1 or y2 <= y1:            # box is off the edge of the picture
        return 0.0
    patch = hsv[y1:y2, x1:x2]
    if color == "green":
        mask = cv2.inRange(patch, GREEN_LOW, GREEN_HIGH)
    else:
        mask = cv2.inRange(patch, RED_LOW_1, RED_HIGH_1) | \
               cv2.inRange(patch, RED_LOW_2, RED_HIGH_2)
    return cv2.countNonZero(mask) / mask.size


def in_picture(hsv, box):
    x1, x2, y1, y2 = box
    return x1 >= 0 and y1 >= 0 and x2 <= hsv.shape[1] and y2 <= hsv.shape[0]


def find_arrow(hsv, c, distance):
    # hsv = the whole frame in HSV, c = marker corners (TL, TR, BR, BL),
    # distance = camera to marker [m]. Returns (arrow, left_box, right_box, green, red)
    cx, cy = c.mean(axis=0)
    width = (np.linalg.norm(c[1] - c[0]) + np.linalg.norm(c[2] - c[3])) / 2
    height = (np.linalg.norm(c[3] - c[0]) + np.linalg.norm(c[2] - c[1])) / 2
    y1 = cy - ARROW_HALF_HEIGHT * height
    y2 = cy + ARROW_HALF_HEIGHT * height
    left_box = (cx - ARROW_FAR * width, cx - ARROW_NEAR * width, y1, y2)
    right_box = (cx + ARROW_NEAR * width, cx + ARROW_FAR * width, y1, y2)

    green = color_fraction(hsv, *left_box, "green")
    red = color_fraction(hsv, *right_box, "red")
    is_left = MIN_FILL <= green <= MAX_FILL
    is_right = MIN_FILL <= red <= MAX_FILL

    if is_left and not is_right:
        arrow = ARROW_LEFT
    elif is_right and not is_left:
        arrow = ARROW_RIGHT
    elif (distance <= NONE_RANGE_M and in_picture(hsv, left_box) and in_picture(hsv, right_box)
          and max(green, red, color_fraction(hsv, *left_box, "red"),
                  color_fraction(hsv, *right_box, "green")) <= NONE_MAX_FILL):
        arrow = ARROW_NONE              # both sides plainly in view and blank
    else:
        arrow = ARROW_UNKNOWN           # neither or both: don't guess
    return arrow, left_box, right_box, green, red


def make_message(markers, seq):
    # Bytes 1 to 21 of the message (byte 0, the ID, is sent as the I2C
    # command byte). markers = [(angle_deg, distance_m, arrow, yaw_deg), ...]
    # nearest first; only the first MAX_MARKERS are sent.
    markers = list(markers)[:MAX_MARKERS]
    payload = struct.pack("<BB", len(markers), seq & 0xFF)
    for angle_deg, distance_m, arrow, yaw_deg in markers:
        angle_cdeg = max(-32768, min(32767, round(angle_deg * 100)))
        distance_mm = max(0, min(65535, round(distance_m * 1000)))
        yaw = max(-127, min(127, round(yaw_deg)))
        payload += struct.pack("<hHBb", angle_cdeg, distance_mm, arrow, yaw)
    payload += bytes(6 * (MAX_MARKERS - len(markers)))
    return list(payload) + [sum(payload) & 0xFF]


last_send_error = ""                    # why the last failed send failed, for the terminal


def send(bus, data):
    # ID byte + 21 data bytes = the 22 bytes final.ino expects
    global last_send_error
    if bus is None:
        return False
    try:
        bus.write_i2c_block_data(ARDUINO_ADDRESS, MARKER_MSG_ID, data)
        return True
    except OSError as e:                # Arduino resetting, unplugged, or its I2C locked up
        last_send_error = str(e)
        return False

# ----------------------------------------------------
# MAIN LOOP
# ----------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Final demo vision: markers to the Arduino over I2C")
    parser.add_argument("--log", help="write one CSV line per frame to this file")
    args = parser.parse_args()

    calibration = np.load(os.path.join(HERE, "camera_calibration.npz"))
    camera_matrix = calibration["camera_matrix"]
    dist_coeffs = calibration["dist_coeffs"]
    bus = open_bus()
    threading.Thread(target=lcd_thread, daemon=True).start()
    log = None
    if args.log:
        log = open(args.log, "w", buffering=1)
        log.write("time,seq,count,sent," + ",".join(
            f"angle{i},dist{i},arrow{i},yaw{i},green{i},red{i}" for i in range(MAX_MARKERS)) + "\n")

    camera = cv2.VideoCapture(0)
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    camera.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    settle_until = time.time() + 0.5
    while time.time() < settle_until:   # let auto exposure settle
        camera.read()
    print("Vision running")

    seq = 0
    frames = 0
    sent = 0
    last_print = time.time()
    last_lcd = 0

    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                print("Camera read failed")
                time.sleep(0.1)
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found = find_markers(gray, camera_matrix, dist_coeffs)[:MAX_MARKERS]
            seen = []                   # (angle, distance, arrow, yaw, corners, boxes, green, red)
            if found:
                hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
                for angle, distance, yaw, corners in found:
                    arrow, left_box, right_box, green, red = find_arrow(hsv, corners, distance)
                    seen.append((angle, distance, arrow, yaw, corners, (left_box, right_box), green, red))

            ok_sent = send(bus, make_message([s[:4] for s in seen], seq))
            sent += ok_sent
            frames += 1
            now = time.time()
            if log:
                cols = [f"{now:.3f}", str(seq), str(len(seen)), str(int(ok_sent))]
                for s in seen:
                    cols += [f"{s[0]:.2f}", f"{s[1]:.3f}", ARROW_NAMES[s[2]], f"{s[3]:.0f}",
                             f"{s[6]:.3f}", f"{s[7]:.3f}"]
                log.write(",".join(cols) + "\n")
            seq = (seq + 1) & 0xFF

            # Terminal, every 2 s
            if now - last_print >= 2:
                fps = frames / (now - last_print)
                text = "  ".join(f"{s[0]:6.2f} deg {s[1]:5.3f} m {ARROW_NAMES[s[2]]}" for s in seen)
                failing = f" (I2C: {last_send_error})" if bus is not None and sent < frames else ""
                print(f"{fps:4.1f} fps  sent {sent}/{frames}{failing}  " + (text or "no marker"))
                frames = 0
                sent = 0
                last_print = now

            # LCD, twice a second: the nearest marker
            if now - last_lcd >= 0.5 and lcd_queue.empty():
                if seen:
                    s = seen[0]
                    text = f"A {s[0]:6.2f} {ARROW_NAMES[s[2]]} n{len(seen)}\nD {s[1]:5.3f} m"
                else:
                    text = "No marker"
                lcd_queue.put(text)
                last_lcd = now

            # Camera window, for tuning
            if SHOW_WINDOW:
                for angle, distance, arrow, yaw, corners, boxes, green, red in seen:
                    aruco.drawDetectedMarkers(frame, [corners.astype(np.float32).reshape(1, 4, 2)])
                    for box, frac, color in ((boxes[0], green, (0, 255, 0)),
                                             (boxes[1], red, (0, 0, 255))):
                        x1, x2, y1, y2 = [int(v) for v in box]
                        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                        cv2.putText(frame, f"{frac:.2f}", (x1, y1 - 5),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                    x, y = corners[0].astype(int)
                    cv2.putText(frame, f"{angle:.1f} deg {distance:.2f} m {ARROW_NAMES[arrow]}",
                                (x, y - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
                cv2.imshow("Final demo", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass

    send(bus, make_message([], seq))    # leave the Arduino on "no marker"
    camera.release()
    cv2.destroyAllWindows()
    if log:
        log.close()


if __name__ == "__main__":
    main()
