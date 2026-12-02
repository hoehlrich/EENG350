#!/usr/bin/env python3
"""EENG350 Final Demo - Try final.ino on simulated courses, on a PC.

Compiles ../../final/final.ino together with sim_main.cpp (a simulated
robot, camera and Pi on a course of markers, see the top of that file) and
runs it on random courses from course.py. Nothing here touches the Arduino.
It checks the sketch's logic: choosing markers, the arrow votes, the turns,
the looks, stopping distance, finishing. It can't check what only the real
robot knows: wheel slip, the real camera, lighting.

    python3 run_sim.py                          100 random courses
    python3 run_sim.py --courses 300 --variant marker --others 2
    python3 run_sim.py --courses 200 --restarts 0      first tries only
    python3 run_sim.py --seed 17 --show         one course, step by step
    python3 run_sim.py latency=0.45 detect_miss=0.5      a worse camera
    python3 run_sim.py AIM_LEG_FT=3 SWEEP_DEG=20         try other constants
    python3 run_sim.py --seed 17 serial=out.txt trace=path.csv
    python3 run_sim.py --message-test           vision/final.py's bytes through final.ino's receive code

Arguments are NAME=VALUE:
    UPPER CASE  a constant at the top of final.ino, changed for this run only
                (the sketch file itself is not modified)
    lower case  a setting of the simulated robot or camera (the Settings
                list in sim_main.cpp), for example latency=0.25,
                wheel_base=0.36, distance_scale=1.05, arrow_wrong=0.2
    trace=FILE  (one course) save time,x,y,heading every 20 ms as CSV
    serial=FILE (one course) save what the sketch printed to Serial

A run succeeds if the robot reaches every marker in order (center within
1.5 ft), without touching a card or coming within 1.5 ft of a later marker
first ("hit", "skip"), and then stops ("how runs ended" counts how: "final"
is the card with no arrow seen; "max" and "lost" mean it stopped for
another reason, after the last marker if the run succeeded). A failed
run is tried again (--restarts, new camera noise, same course), as a restart
would be on the day.

Needs g++.
"""

import argparse
import concurrent.futures
import os
import re
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

import course as course_gen

HERE = Path(__file__).resolve().parent
SKETCH = HERE / "../../final/final.ino"


def patch_sketch(text, overrides):
    """Return the sketch with `const ... NAME = value;` replaced for each override."""
    for name, value in overrides.items():
        pattern = r"^(\s*const\s+[\w ]+?\b%s(?:\[\d*\])?\s*=\s*)[^;]+;" % re.escape(name)
        text, count = re.subn(pattern, lambda m: m.group(1) + value + ";", text,
                              count=1, flags=re.MULTILINE)
        if count == 0:
            sys.exit(f"no constant named {name} in {SKETCH.name}")
    return text


def build(overrides, build_dir):
    """Compile the (patched) sketch with the simulator. Returns the program."""
    text = patch_sketch(SKETCH.read_text(), overrides)
    sketch_copy = build_dir / "sketch.cpp"
    sketch_copy.write_text(text)
    program = build_dir / "final_sim"
    subprocess.run(["g++", "-O2", "-I", str(HERE), f'-DSKETCH="{sketch_copy}"',
                    str(HERE / "sim_main.cpp"), "-o", str(program)], check=True)
    return program


def run_once(program, course_file, settings):
    """Run one course once. Returns the results as a dict."""
    args = [f"course={course_file}"] + [f"{k}={v}" for k, v in settings.items()]
    output = subprocess.run([str(program)] + args, check=True, capture_output=True, text=True).stdout
    result = dict(item.split("=", 1) for item in output.split())
    result["reached"] = int(result["reached"])
    result["total"] = int(result["total"])
    result["min_clear"] = float(result["min_clear"])
    result["stops"] = [] if result["stops"] == "-" else [float(d) for d in result["stops"].split(",")]
    result["times"] = [] if result["times"] == "-" else [float(t) for t in result["times"].split(",")]
    result["ok"] = result["reached"] == result["total"] and result["end"] not in ("hit", "skip", "timeout")
    return result


def run_course(job):
    """All tries of one course (stops at the first success)."""
    program, build_dir, seed, args, settings = job
    course_file = build_dir / f"course{seed}.txt"
    course_file.write_text(course_gen.to_text(*course_gen.generate(seed, args.variant, args.others)))
    tries = []
    for attempt in range(1 + args.restarts):
        noise_seed = seed * 10 + attempt + 1        # each try gets different camera noise
        tries.append(run_once(program, course_file, dict(settings, seed=noise_seed)))
        if tries[-1]["ok"]:
            break
    return seed, tries


def percentile(values, p):
    values = sorted(values)
    return values[min(len(values) - 1, int(p / 100 * len(values)))]


def sweep(program, build_dir, args, settings):
    seeds = range(args.first_seed, args.first_seed + args.courses)
    jobs = [(program, build_dir, seed, args, settings) for seed in seeds]
    with concurrent.futures.ThreadPoolExecutor(os.cpu_count() or 4) as pool:
        results = sorted(pool.map(run_course, jobs))

    first_ok = sum(tries[0]["ok"] for _, tries in results)
    ever_ok = sum(tries[-1]["ok"] for _, tries in results)
    ends, failures, per_marker, clearances, stops = {}, [], [], [], []
    for seed, tries in results:
        for t in tries:
            ends[t["end"]] = ends.get(t["end"], 0) + 1
            clearances.append(t["min_clear"])
            stops += t["stops"]
            if not t["ok"]:
                failures.append((seed, t))
        good = tries[0]
        if good["ok"]:
            times = [0.0] + good["times"]
            per_marker += [b - a for a, b in zip(times, times[1:])]
    n = len(results)
    print(f"{n} courses ({args.variant} variant, {args.others} other markers each)")
    print(f"  completed on the first try: {first_ok}/{n} ({100 * first_ok / n:.0f}%)")
    print(f"  completed within {args.restarts} restarts: {ever_ok}/{n}")
    print(f"  how runs ended: " + ", ".join(f"{k} {v}" for k, v in sorted(ends.items(), key=lambda e: -e[1])))
    if per_marker:
        print(f"  time per marker (first tries that completed): median {statistics.median(per_marker):.1f} s, "
              f"90% {percentile(per_marker, 90):.1f} s, worst {max(per_marker):.1f} s")
    if stops:
        print(f"  stopped from the marker (center to marker; 1.5 ft = 45.7 cm): {min(stops):.1f} to {max(stops):.1f} cm, "
              f"median {statistics.median(stops):.1f}")
    print(f"  closest to a card: {min(clearances) * 100:.1f} cm (10th percentile "
          f"{percentile(clearances, 10) * 100:.1f} cm)")
    for seed, t in failures[:12]:
        where = f" marker {t['end_marker']} at {float(t['end_time']):.1f} s" if t["end"] in ("hit", "skip") else ""
        print(f"  failed: --seed {seed}: reached {t['reached']}/{t['total']}, end {t['end']}{where}, "
              f"times {','.join(f'{x:.1f}' for x in t['times']) or '-'}")
    if len(failures) > 12:
        print(f"  ... {len(failures) - 12} more failed tries")
    return first_ok == n


def show(program, build_dir, args, settings):
    """One course, with the sketch's event lines."""
    course_file = build_dir / "course.txt"
    text = course_gen.to_text(*course_gen.generate(args.first_seed, args.variant, args.others))
    course_file.write_text(text)
    serial = settings.pop("serial", None) or str(build_dir / "serial.txt")
    settings.setdefault("seed", args.first_seed * 10 + 1)     # the same camera noise as its first try in a sweep
    result = run_once(program, course_file, dict(settings, serial=serial))
    print(text, end="")
    for line in Path(serial).read_text().splitlines():
        words = line.split(" ", 1)
        if len(words) > 1 and (words[1].startswith("#") or words[1].startswith("Finished")):
            print(f"{float(words[0]) - 0.3:7.2f}  {words[1]}")
    if result["end"] in ("hit", "skip"):
        print(f"{result['end']} marker {result['end_marker']} at {float(result['end_time']):.2f} s")
    print(f"reached {result['reached']}/{result['total']}, end {result['end']}, "
          f"times {','.join(f'{x:.1f}' for x in result['times']) or '-'}, "
          f"closest to a card {result['min_clear'] * 100:.1f} cm")
    return result["ok"]


def message_test(program):
    """Pack messages with vision/final.py's make_message and read them with
    final.ino's receiveEvent and readFrame (compiled here). Needs numpy and
    opencv (final.py imports them)."""
    sys.path.insert(0, str(HERE / "../../../vision"))
    import final as vision
    cases = [
        ([], 0),
        ([(12.34, 0.987, vision.ARROW_LEFT, -7)], 1),
        ([(-25.0, 0.45, vision.ARROW_RIGHT, 30), (3.5, 1.5, vision.ARROW_NONE, 0),
          (-0.01, 65.6, vision.ARROW_UNKNOWN, -128)], 255),
        ([(1, 1, 1, 1)] * 5, 300),                          # more than 3: only 3 sent
    ]
    ok = True
    for markers, seq in cases:
        data = [vision.MARKER_MSG_ID] + vision.make_message(markers, seq)
        out = subprocess.run([str(program), "message=" + bytes(data).hex()],
                             capture_output=True, text=True).stdout.split()
        got = dict(item.split("=") for item in out)
        sent = markers[:vision.MAX_MARKERS]
        want = {"count": str(len(sent)), "seq": str(seq & 0xFF)}
        for i in range(vision.MAX_MARKERS):
            if i < len(sent):
                a, d, arrow, yaw = sent[i]
                want[f"m{i}"] = f"{round(a * 100)},{min(65535, round(d * 1000))},{arrow},{max(-127, min(127, yaw))}"
            else:
                want[f"m{i}"] = "0,0,0,0"
        good = got == want
        ok &= good
        print(("ok   " if good else "FAIL ") + " ".join(f"{k}={v}" for k, v in got.items()))
    # Damaged messages must be dropped
    good_bytes = [vision.MARKER_MSG_ID] + vision.make_message([(1, 1, 1, 0)], 7)
    for name, data in [("bad checksum", good_bytes[:-1] + [(good_bytes[-1] + 1) & 0xFF]),
                       ("short", good_bytes[:-1]), ("long", good_bytes + [0]),
                       ("old ID 0x01", [1] + good_bytes[1:])]:
        out = subprocess.run([str(program), "message=" + bytes(data).hex()],
                             capture_output=True, text=True).stdout.strip()
        ok &= out == "dropped"
        print(("ok   " if out == "dropped" else "FAIL ") + f"{name}: {out}")
    return ok


def main():
    parser = argparse.ArgumentParser(usage=__doc__)
    parser.add_argument("--courses", type=int, default=100)
    parser.add_argument("--seed", dest="first_seed", type=int, default=1, help="first course seed")
    parser.add_argument("--variant", choices=["turn", "marker"], default="turn",
                        help="course layout (see course.py): turn = as the instructions' text, marker = as their figure")
    parser.add_argument("--others", type=int, default=0, help="markers not in the path, per course")
    parser.add_argument("--restarts", type=int, default=2)
    parser.add_argument("--show", action="store_true", help="run one course (--seed) and show what happened")
    parser.add_argument("--message-test", action="store_true",
                        help="check that final.ino reads what vision/final.py sends")
    args, rest = parser.parse_known_args()

    overrides, settings = {}, {}
    for arg in rest:
        if "=" not in arg:
            sys.exit(f"don't understand {arg!r} (expected NAME=VALUE)")
        name, value = arg.split("=", 1)
        (overrides if name.isupper() else settings)[name] = value
    if ("trace" in settings or "serial" in settings) and not args.show:
        args.show = True

    with tempfile.TemporaryDirectory() as tmp:
        build_dir = Path(tmp)
        program = build(overrides, build_dir)
        if args.message_test:
            ok = message_test(program)
        else:
            ok = (show if args.show else sweep)(program, build_dir, args, settings)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
