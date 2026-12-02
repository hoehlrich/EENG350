#!/usr/bin/env python3
"""EENG350 Final Demo - Random courses that follow the rules, for the simulator.

A course is a start pose and 5 to 8 markers in a 15 x 15 ft area (see
demo-final/resources/FinalDemoInstructions.pdf):

  - the start is 2 to 5 ft from marker 1, facing anywhere
  - the next marker is 2 to 4.8 ft away, 90 degrees the way the arrow
    points, with +-5 degrees of placement error. 90 degrees from what
    depends on the variant:
      "turn" (the default): from the way the robot came, measured from where
        it stops, as the instructions say: "the markers will be placed in a
        pattern such that the following marker can be found if the robot
        turns 90 degrees in the direction indicated by the arrow". Whoever
        lays out the course doesn't know exactly where the robot stops, so
        that is taken as 0.7 to 1.4 ft short of the marker, a different
        guess for each marker. Each card faces where the robot comes from
      "marker": from the line from the previous marker (from the start for
        marker 1), as in the figure in the instructions, with each card
        facing the previous marker. The robot stops STOP_FT short
  - cards are turned +-10 degrees from that
  - the last card has no arrow

A course is kept only if, at every point where the rules make a promise,
the promise holds: after each turn, every other marker in view (within
VIEW_DEG of the next one) whose card faces the robot is more than 5 ft
away; at the start, so is every marker but the first, in any direction; the straight paths between stops don't pass within 1.5 ft of a later
marker (that would count as skipping it) or close to any card.

    python3 course.py --seed 4                print a course
    python3 course.py --seed 4 --variant marker --others 2 > course.txt

File format (meters, degrees), read by sim_main.cpp:
    start  x y heading
    marker x y facing L|R|N        the path, in order
    other  x y facing L|R|N        a marker that isn't in the path
"""

import argparse
import math
import random

FT = 0.3048
AREA = 15 * FT
EDGE = 0.3                 # markers at least this far inside the area [m]
STOP_FT = 1.0              # variant "marker": where the robot stops
LAYOUT_STOP_FT = (0.7, 1.4)  # variant "turn": where the course's maker thinks the robot stops
FACING_DEG = 80            # a card counts as visible from within this angle of its front
OTHERS_FT = 5.3            # "every other marker over 5 ft": by this much in these courses
VIEW_DEG = 35              # after a turn, the rules promise nothing else within 5 ft this close
                           # to the direction of the next marker (the camera sees 26 + 32 deg)


def unit(a):
    return math.cos(a), math.sin(a)


def facing(m, px, py):
    """True if the card of marker m faces point (px, py)."""
    to_p = math.atan2(py - m["y"], px - m["x"])
    diff = (to_p - m["facing"] + math.pi) % (2 * math.pi) - math.pi
    return abs(diff) < math.radians(FACING_DEG)


def segment_distance(px, py, ax, ay, bx, by):
    """Distance from point p to the segment a-b."""
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    s = 0 if length2 == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - ax - s * dx, py - ay - s * dy)


def try_course(rng, n, variant):
    """A random course, built one marker at a time. Each marker is placed
    (choosing the previous arrow, the leg length and the placement error)
    so that it is inside the area and not too near the others; None if
    that fails. valid() then checks the whole course."""
    inside = lambda x, y, e: e <= x <= AREA - e and e <= y <= AREA - e
    m1x, m1y = rng.uniform(EDGE, AREA - EDGE), rng.uniform(EDGE, AREA - EDGE)
    for _ in range(50):
        bearing = rng.uniform(-math.pi, math.pi)
        start_d = rng.uniform(2, 5) * FT
        sx, sy = m1x + start_d * math.cos(bearing), m1y + start_d * math.sin(bearing)
        if inside(sx, sy, 0.25):
            break
    else:
        return None
    start = {"x": sx, "y": sy, "heading": rng.uniform(-math.pi, math.pi)}

    def add(markers, stops, px, py, mx, my, fx, fy):
        # (px, py): where the robot comes from. (fx, fy): what the card faces
        approach = math.atan2(my - py, mx - px)
        markers.append({"x": mx, "y": my, "arrow": "N",
                        "facing": math.atan2(fy - my, fx - mx) + math.radians(rng.uniform(-10, 10))})
        stop = STOP_FT if variant == "marker" else rng.uniform(*LAYOUT_STOP_FT)
        stops.append((mx - stop * FT * math.cos(approach), my - stop * FT * math.sin(approach)))

    markers, stops, came_from = [], [], [(sx, sy)]
    add(markers, stops, sx, sy, m1x, m1y, sx, sy)
    for k in range(1, n):
        prev, (stx, sty) = markers[-1], stops[-1]
        if variant == "marker":       # as in the figure: marker to marker lines at right angles
            px, py = (markers[-2]["x"], markers[-2]["y"]) if k >= 2 else (sx, sy)
        else:                         # at right angles to the way the robot came
            px, py = came_from[-1]
        leg = math.atan2(prev["y"] - py, prev["x"] - px)
        for _ in range(30):
            arrow = rng.choice("LR")
            turn = 1 if arrow == "L" else -1
            new_dir = leg + turn * math.pi / 2 + math.radians(rng.uniform(-5, 5))
            length = rng.uniform(2, 4.8) * FT
            bx, by = (prev["x"], prev["y"]) if variant == "marker" else (stx, sty)
            mx, my = bx + length * math.cos(new_dir), by + length * math.sin(new_dir)
            if inside(mx, my, EDGE) and all(math.hypot(m["x"] - mx, m["y"] - my) >= 2 * FT for m in markers):
                break
        else:
            return None
        prev["arrow"] = arrow
        came_from.append((stx, sty))
        if variant == "marker":       # as in the figure: the card faces the previous marker
            add(markers, stops, stx, sty, mx, my, prev["x"], prev["y"])
        else:                         # the card faces where the robot comes from
            add(markers, stops, stx, sty, mx, my, stx, sty)
    return start, markers, stops


def valid(start, markers, stops):
    inside = lambda x, y, e: e <= x <= AREA - e and e <= y <= AREA - e
    if not inside(start["x"], start["y"], 0.25):
        return False
    for m in markers:
        if not inside(m["x"], m["y"], EDGE):
            return False
    for i, a in enumerate(markers):
        for b in markers[i + 1:]:
            if math.hypot(a["x"] - b["x"], a["y"] - b["y"]) < 2 * FT:
                return False
    # The promises of the rules: at the start, the first marker is within
    # 5 ft and every other one farther; after each turn, the next marker is
    # within 5 ft and every other one in view farther ("in view": within
    # VIEW_DEG of the direction to the next marker, card facing the robot)
    poses = [(start["x"], start["y"], 0)] + [(sx, sy, k + 1) for k, (sx, sy) in enumerate(stops[:-1])]
    for px, py, nxt in poses:
        to_next = math.atan2(markers[nxt]["y"] - py, markers[nxt]["x"] - px)
        for j, m in enumerate(markers):
            d = math.hypot(m["x"] - px, m["y"] - py)
            off = abs((math.atan2(m["y"] - py, m["x"] - px) - to_next + math.pi) % (2 * math.pi) - math.pi)
            in_view = nxt == 0 or off < math.radians(VIEW_DEG)
            if j == nxt:
                if d >= 5 * FT:
                    return False
            elif j != nxt - 1 and facing(m, px, py) and in_view and d <= OTHERS_FT * FT:
                return False
    # The paths between stops: no skipping a later marker, no running into a card
    path = [(start["x"], start["y"])] + stops
    for k in range(len(stops)):
        ax, ay = path[k]
        bx, by = path[k + 1]
        for j, m in enumerate(markers):
            d = segment_distance(m["x"], m["y"], ax, ay, bx, by)
            if j > k and d < 1.5 * FT + 0.15:
                return False
            if j not in (k - 1, k) and d < 0.5:      # k - 1: the robot sets off from beside it
                return False
    return True


def add_others(rng, start, markers, stops, count):
    """Markers not in the path, just over 5 ft from where the robot looks."""
    others = []
    poses = [(start["x"], start["y"])] + stops
    for _ in range(count):
        for _attempt in range(500):
            k = rng.randrange(len(poses))
            px, py = poses[k]
            a = rng.uniform(-math.pi, math.pi)
            d = rng.uniform(OTHERS_FT, 6.5) * FT
            m = {"x": px + d * math.cos(a), "y": py + d * math.sin(a),
                 "facing": a + math.pi + math.radians(rng.uniform(-30, 30)), "arrow": rng.choice("LRN")}
            if not (EDGE <= m["x"] <= AREA - EDGE and EDGE <= m["y"] <= AREA - EDGE):
                continue
            ok = all(math.hypot(m["x"] - qx, m["y"] - qy) > OTHERS_FT * FT or not facing(m, qx, qy)
                     for qx, qy in poses)
            ok = ok and all(math.hypot(m["x"] - o["x"], m["y"] - o["y"]) > 2 * FT for o in markers + others)
            path = poses
            ok = ok and all(segment_distance(m["x"], m["y"], *path[i], *path[i + 1]) > 0.6
                            for i in range(len(path) - 1))
            if ok:
                others.append(m)
                break
    return others


def generate(seed, variant="turn", others=0, n=None):
    """A valid course (start, markers, others) for this seed."""
    rng = random.Random(seed)
    while True:
        count = n or rng.randint(5, 8)
        course = try_course(rng, count, variant)
        if course and valid(*course):
            start, markers, stops = course
            return start, markers, add_others(rng, start, markers, stops, others)


def to_text(start, markers, others=()):
    lines = [f"start {start['x']:.3f} {start['y']:.3f} {math.degrees(start['heading']):.1f}"]
    for kind, ms in (("marker", markers), ("other", others)):
        for m in ms:
            lines.append(f"{kind} {m['x']:.3f} {m['y']:.3f} {math.degrees(m['facing']):.1f} {m['arrow']}")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--variant", choices=["turn", "marker"], default="turn")
    parser.add_argument("--others", type=int, default=0, help="markers not in the path")
    parser.add_argument("--markers", type=int, default=None, help="path length (default 5 to 8)")
    args = parser.parse_args()
    print(to_text(*generate(args.seed, args.variant, args.others, args.markers)), end="")


if __name__ == "__main__":
    main()
