#!/usr/bin/env python3
"""EENG350 Final Demo - Check final.py's marker and arrow detection without the camera.

Draws camera frames of cards as a made-up camera would see them, from a
range of distances and angles, with the card turned partly away, on a
cluttered background: the two arrow cards from the handout
(beacon_left.png and beacon_right.png in this folder) and the last card of
the path, which has no arrow (made here from beacon_left.png). Each frame
goes through find_markers() and find_arrow() from final.py, and the answers
are compared with where the card was drawn:

  - angle and distance right
  - an arrow that is in the picture is read correctly
  - an arrow card is NEVER reported as "no arrow" (that would end the run)
  - the card with no arrow is reported as "none" when close and fully in
    view, and as unknown (never left or right) otherwise
  - with two cards in one frame both are found, nearest first, each with
    its own arrow

    python3 synthetic_test.py           run every case, print a table
    python3 synthetic_test.py --save    also save each frame to frames/ to look at

This checks the geometry, the signs, and that the arrow areas are in the
right place. It can't check the real camera: its focus, blur, and how it
sees the printed colors under the room lights. The camera here is
1280x720 with a focal length of 1000 pixels and no lens distortion. It is
not the robot's camera, so camera_calibration.npz is not needed.

Needs opencv-contrib-python and numpy. Runs on any computer.
"""

import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))       # final.py is one folder up
import final                                    # noqa: E402
from final import ARROW_UNKNOWN, ARROW_LEFT, ARROW_RIGHT, ARROW_NONE   # noqa: E402
ARROW_NAMES = {ARROW_UNKNOWN: "?", ARROW_LEFT: "left", ARROW_RIGHT: "right", ARROW_NONE: "none"}

# The made-up camera
WIDTH, HEIGHT = final.FRAME_WIDTH, final.FRAME_HEIGHT
FOCAL = 1000.0
CAMERA_MATRIX = np.array([[FOCAL, 0, WIDTH / 2], [0, FOCAL, HEIGHT / 2], [0, 0, 1]])
NO_DISTORTION = np.zeros(5)

# The card pictures: (file, arrow, marker center x in the picture). Both
# are 660 pixels tall and so is the marker, so 660 pixels = one marker width.
MARKER_PIXELS = 660
CARDS = [("beacon_left.png", ARROW_LEFT, 979), ("beacon_right.png", ARROW_RIGHT, 331),
         ("no arrow", ARROW_NONE, 1030)]
MARGIN = 150            # white paper around the picture [picture pixels]

# What is tried. Distances are camera to marker; the camera is 0.18 m from
# the marker when the robot stops 1 ft away, and 1.52 m is 5 ft.
DISTANCES_M = [0.2, 0.3, 0.6, 0.9, 1.2, 1.5, 1.83]
ANGLES_DEG = [-20, 0, 20]       # marker left (+) or right (-) of the camera axis
YAWS_DEG = [-30, 0, 30]         # card turned about a vertical axis
MARKER_BELOW_M = 0.03           # marker center this far below the camera axis

ANGLE_TOLERANCE_DEG = 0.5
DISTANCE_TOLERANCE = 0.05       # fraction


def card_picture(name):
    """The picture of a card. "no arrow": the marker from beacon_left.png
    with plain white paper on both sides."""
    if name != "no arrow":
        return cv2.imread(os.path.join(HERE, name))
    marker = cv2.imread(os.path.join(HERE, "beacon_left.png"))[:, 979 - 330:979 + 330]
    side = np.full((MARKER_PIXELS, 700, 3), 255, np.uint8)
    return np.hstack([side, marker, side])


def background():
    """A frame with no card: gray wall, brownish floor, two colored
    objects that are not arrows, and noise."""
    rng = np.random.default_rng(0)
    frame = np.full((HEIGHT, WIDTH, 3), (150, 150, 150), np.float32)
    frame[HEIGHT * 2 // 3:] = (70, 110, 160)                # floor (BGR): orange-brown
    cv2.rectangle(frame, (30, 30), (130, 110), (40, 40, 220), -1)       # red thing
    cv2.rectangle(frame, (1150, 30), (1250, 110), (60, 170, 40), -1)    # green thing
    return frame + rng.normal(0, 4, frame.shape)


def draw_frame(picture, marker_x, distance_m, angle_deg, yaw_deg, frame=None):
    """Return the frame the camera would see with the card picture placed
    so its marker center is distance_m away (along the floor), angle_deg to
    the left of the camera axis, and turned yaw_deg. frame: draw onto this
    (not yet blurred) frame instead of the empty background."""
    pixel = final.MARKER_SIZE / MARKER_PIXELS             # meters per picture pixel
    paper = cv2.copyMakeBorder(picture, MARGIN, MARGIN, MARGIN, MARGIN,
                               cv2.BORDER_CONSTANT, value=(255, 255, 255))
    height, width = paper.shape[:2]
    center_u, center_v = marker_x + MARGIN, MARKER_PIXELS / 2 + MARGIN

    # Camera coordinates: X right, Y down, Z out of the lens
    angle, yaw = math.radians(angle_deg), math.radians(yaw_deg)
    center = np.array([-distance_m * math.sin(angle), MARKER_BELOW_M,
                       distance_m * math.cos(angle)])
    across = np.array([math.cos(yaw), 0, math.sin(yaw)])    # along the paper, to its right
    down = np.array([0, 1, 0])

    # Where the paper's four corners land in the frame
    paper_corners = np.float32([[0, 0], [width, 0], [width, height], [0, height]])
    frame_corners = []
    for u, v in paper_corners:
        point = center + (u - center_u) * pixel * across + (v - center_v) * pixel * down
        frame_corners.append((CAMERA_MATRIX @ point / point[2])[:2])
    frame_corners = np.float32(frame_corners)

    # Shrink the paper to about its size in the frame first, so the warp
    # doesn't skip pixels, then warp it into place
    scale = min(1.0, 2 * FOCAL * pixel / distance_m)
    small = cv2.resize(paper, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    warp = cv2.getPerspectiveTransform(np.float32(paper_corners * scale), frame_corners)
    if frame is None:
        frame = background()
    drawn = cv2.warpPerspective(small.astype(np.float32), warp, (WIDTH, HEIGHT))
    covered = cv2.warpPerspective(np.ones(small.shape[:2], np.float32), warp, (WIDTH, HEIGHT))
    return frame * (1 - covered[:, :, None]) + drawn * covered[:, :, None]


def as_camera(frame):
    """Dimmer than a computer drawing, and a little out of focus"""
    frame = cv2.GaussianBlur(frame * 0.8, (0, 0), 0.8)
    return np.clip(frame, 0, 255).astype(np.uint8)


def detect(frame):
    """final.py on one frame: [(angle, distance, arrow, left_box, right_box, green, red), ...]"""
    found = final.find_markers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), CAMERA_MATRIX, NO_DISTORTION)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    result = []
    for angle, distance, _yaw, corners in found:
        arrow, left_box, right_box, green, red = final.find_arrow(hsv, corners, distance)
        result.append((angle, distance, arrow, left_box, right_box, green, red))
    return result


def in_frame(box):
    x1, x2, y1, y2 = box
    return x1 >= 0 and x2 <= WIDTH and y1 >= 0 and y2 <= HEIGHT


def check_one(true_arrow, distance, angle, found):
    """Problems with what was found for one card drawn at distance, angle"""
    found_angle, found_distance, arrow, left_box, right_box = found[:5]
    problems = []
    if abs(found_angle - angle) > ANGLE_TOLERANCE_DEG:
        problems.append("angle")
    if abs(found_distance / distance - 1) > DISTANCE_TOLERANCE:
        problems.append("distance")
    if true_arrow == ARROW_NONE:
        # Close up and fully in view it must say "none"; otherwise unknown, never an arrow
        should_see = found_distance <= final.NONE_RANGE_M and in_frame(left_box) and in_frame(right_box)
        if arrow in (ARROW_LEFT, ARROW_RIGHT) or (should_see and arrow != ARROW_NONE):
            problems.append("arrow")
        note = "" if should_see else " (too far or not all in the picture)"
    else:
        # Close up and off to one side, the arrow can be outside the
        # picture. Then there is nothing to read. Never "none".
        visible = in_frame(left_box if true_arrow == ARROW_LEFT else right_box)
        if arrow == ARROW_NONE or (visible and arrow != true_arrow) or \
                (not visible and arrow not in (true_arrow, ARROW_UNKNOWN)):
            problems.append("arrow")
        note = "" if visible else " (arrow out of the picture)"
    return problems, note


def main():
    save = "--save" in sys.argv
    if save:
        os.makedirs(os.path.join(HERE, "frames"), exist_ok=True)

    print("card    dist(m)  angle  yaw | angle err  dist err  green   red  arrow | result")
    failures = 0
    cases = 0
    for name, true_arrow, marker_x in CARDS:
        picture = card_picture(name)
        for distance in DISTANCES_M:
            for angle in ANGLES_DEG:
                for yaw in YAWS_DEG:
                    frame = as_camera(draw_frame(picture, marker_x, distance, angle, yaw))
                    if save:
                        cv2.imwrite(os.path.join(HERE, "frames", "%s_%.2f_%+d_%+d.png" % (
                            ARROW_NAMES[true_arrow], distance, angle, yaw)), frame)
                    cases += 1
                    label = "%-6s %7.2f  %+5d  %+3d |" % (
                        ARROW_NAMES[true_arrow], distance, angle, yaw)
                    found = detect(frame)
                    if len(found) != 1:
                        failures += 1
                        print(label, ("%d markers found" % len(found)).center(43), "| FAIL")
                        continue
                    problems, note = check_one(true_arrow, distance, angle, found[0])
                    failures += bool(problems)
                    f = found[0]
                    print(label, "%+8.2f  %+7.1f%%  %5.2f %5.2f  %-5s | %s" % (
                        f[0] - angle, 100 * (f[1] / distance - 1), f[5], f[6], ARROW_NAMES[f[2]],
                        "FAIL: " + ", ".join(problems) if problems else "ok" + note))

    # Two cards in one frame: the next marker and one farther away
    print()
    print("two cards in one frame                         | result")
    pairs = [((0, 0.9, -12), (1, 1.6, 10)), ((1, 0.6, 8), (2, 1.7, -15)), ((2, 1.1, 15), (0, 1.8, -5))]
    for (i, d1, a1), (j, d2, a2) in pairs:
        frame = background()
        # Draw the farther one first, so the nearer one is in front
        for k, d, a in sorted([(i, d1, a1), (j, d2, a2)], key=lambda c: -c[1]):
            name, _arrow, marker_x = CARDS[k]
            frame = draw_frame(card_picture(name), marker_x, d, a, 0, frame)
        frame = as_camera(frame)
        if save:
            cv2.imwrite(os.path.join(HERE, "frames", "two_%d_%d.png" % (i, j)), frame)
        cases += 1
        found = detect(frame)
        label = "%-5s %.1f m %+d deg + %-5s %.1f m %+d deg" % (
            ARROW_NAMES[CARDS[i][1]], d1, a1, ARROW_NAMES[CARDS[j][1]], d2, a2)
        problems = []
        if len(found) != 2:
            problems.append("%d markers found" % len(found))
        else:
            for (k, d, a), f in zip([(i, d1, a1), (j, d2, a2)], found):   # nearest first
                problems += check_one(CARDS[k][1], d, a, f)[0]
        failures += bool(problems)
        print("%-46s | %s" % (label, "FAIL: " + ", ".join(problems) if problems else "ok"))

    # The message: what make_message packs is what final.ino reads
    cases += 1
    data = final.make_message([(12.34, 0.987, ARROW_LEFT, -7), (-3.5, 1.5, ARROW_NONE, 20)], 300)
    expected = [2, 300 & 0xFF] + list(np.array([1234], "<i2").tobytes()) + [0xDB, 0x03, 1, 0xF9] + \
        list(np.array([-350], "<i2").tobytes()) + [0xDC, 0x05, 3, 20] + [0] * 6
    expected.append(sum(expected) & 0xFF)
    ok = data == expected and len(data) + 1 == 22
    failures += not ok
    print()
    print("message bytes:", "ok" if ok else "FAIL: %s, expected %s" % (data, expected))

    print("%d of %d cases passed" % (cases - failures, cases))
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
