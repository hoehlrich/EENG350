# EENG 350 SEED Lab - Final Demo: send marker readings to the Arduino by hand
#
# Stands in for the camera so the Arduino can be tested on its own. Uses
# make_message() and send() from final.py, so the bytes are exactly what
# final.py sends.
#
#   python3 send_marker.py 30,1.5,L             one marker 30 deg left, 1.5 m away, arrow left
#   python3 send_marker.py -10,1.2              10 deg right, 1.2 m, arrow not read
#   python3 send_marker.py 0,0.8,N              a card with no arrow (the end of the path)
#   python3 send_marker.py 5,1.0,R -20,2.1      two markers in the same frame (sent nearest first)
#   python3 send_marker.py none                 a frame with no marker in it
#   python3 send_marker.py                      type readings like the above, q to quit
#
# Angle: degrees from the camera axis, left = positive. Distance: meters.
# Arrow: L, R, N (no arrow) or left out (not read). Each reading is sent
# 5 times, as final.ino wants a few arrow readings before it believes one.
#
# With control/tests/marker_echo on the Arduino it just prints what it got.

import sys
import time

from final import (make_message, send, open_bus, MARKER_MSG_ID,
                   ARROW_UNKNOWN, ARROW_LEFT, ARROW_RIGHT, ARROW_NONE)

BURST = 5           # times each reading is sent
GAP = 0.02          # seconds between them
ARROWS = {"L": ARROW_LEFT, "R": ARROW_RIGHT, "N": ARROW_NONE}


def parse(words):
    # ["30,1.5,L", "-10,2"] -> [(angle, distance, arrow, yaw), ...] nearest
    # first, [] for "none", or None if bad
    if len(words) == 1 and words[0].lower() == "none":
        return []
    markers = []
    for word in words:
        parts = word.split(",")
        if len(parts) not in (2, 3):
            return None
        arrow = ARROW_UNKNOWN
        if len(parts) == 3:
            if parts[2].upper() not in ARROWS:
                return None
            arrow = ARROWS[parts[2].upper()]
        try:
            markers.append((float(parts[0]), float(parts[1]), arrow, 0))
        except ValueError:
            return None
    return sorted(markers, key=lambda m: m[1]) if markers else None


def send_reading(bus, markers, seq):
    data = make_message(markers, seq)
    print("  bytes:", MARKER_MSG_ID, *data)
    taken = 0
    for i in range(BURST):
        taken += send(bus, make_message(markers, seq + i))
        time.sleep(GAP)
    if taken < BURST:
        print(f"  Arduino took only {taken} of {BURST}: check wiring and `i2cdetect -y 1`")


USAGE = "angle,distance[,L|R|N] ... (one per marker), or none"


def main():
    bus = open_bus()
    seq = 0
    if len(sys.argv) > 1:
        markers = parse(sys.argv[1:])
        if markers is None:
            print("Usage: send_marker.py " + USAGE)
            return
        send_reading(bus, markers, seq)
        return
    try:
        while True:
            text = input(USAGE + ", q to quit: ").strip()
            if text.lower() == "q":
                break
            markers = parse(text.split())
            if markers is None:
                print("  expected: " + USAGE)
                continue
            send_reading(bus, markers, seq)
            seq = (seq + BURST) & 0xFF
    except (KeyboardInterrupt, EOFError):
        print()


if __name__ == "__main__":
    main()
