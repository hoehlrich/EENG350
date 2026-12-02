#!/usr/bin/env python3
"""EENG 350 SEED Lab - Final Demo: run the robot from the Pi.

    python3 run.py                upload the sketch, start the camera, then Enter = go
    python3 run.py --no-upload    the sketch is already on the Arduino
    python3 run.py --check        only check that everything is in place

What it does:
  1. Checks: arduino-cli, the Arduino's port, the camera calibration,
     pyserial, and that vision/final.py is a complete Python file.
  2. Compiles control/final/final.ino and uploads it to the Arduino, once.
  3. Starts the vision code (vision/final.py), logging every frame.
  4. Opens the Arduino's USB serial port and waits for "Ready!".
  5. Then, at the prompt:
       Enter   start a run (the robot sends 'g' to the Arduino). The robot
               starts from wherever it is: put it on the start first.
       s       stop the robot now
       q       quit (stops the robot and the camera)
     After each run the Arduino is reset in the background (so every run
     starts clean) and the next Enter starts the next run (a restart).

Everything the Arduino prints is saved, with the Pi's time, in
logs/<date-time>/run<N>.txt (one file per run), next to vision.csv (one
line per camera frame) and vision.txt (what the vision code printed). The
lines starting with # (events: which marker, reached, turning) and the
Finished line are also shown here.

Needs: arduino-cli with the arduino:avr core (unless --no-upload), pyserial
(pip install pyserial), the Arduino on the Pi's USB, the camera.
"""

import argparse
import os
import shutil
import subprocess
import sys
import threading
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
SKETCH = os.path.join(HERE, "control", "final")
VISION = os.path.join(HERE, "vision", "final.py")
CALIBRATION = os.path.join(HERE, "vision", "camera_calibration.npz")
FQBN = "arduino:avr:uno"
BAUD = 115200


def check(args):
    """Everything needed is in place? Prints what is missing. Returns True if all is well."""
    problems = []
    if not args.no_upload and shutil.which("arduino-cli") is None:
        problems.append("arduino-cli is not installed (or use --no-upload if the sketch is already on)")
    if not os.path.exists(args.port):
        problems.append(f"no Arduino at {args.port}: plug it into the Pi's USB (or use --port)")
    if not os.path.isfile(CALIBRATION):
        problems.append(f"missing {CALIBRATION} (copy it from demo-1 or demo-2)")
    if not os.path.isfile(VISION) or os.path.getsize(VISION) < 1000:
        problems.append(f"{VISION} is missing or empty: restore it with git checkout -- vision/final.py")
    else:
        try:
            with open(VISION) as f:
                compile(f.read(), VISION, "exec")
        except SyntaxError as e:
            problems.append(f"{VISION} doesn't compile: line {e.lineno}: {e.msg}")
    try:
        import serial  # noqa: F401
    except ImportError:
        problems.append("pyserial is not installed: pip install pyserial")
    for p in problems:
        print("PROBLEM:", p)
    return not problems


def upload(port, log_dir):
    build = os.path.join(log_dir, "build")
    print("== Compiling control/final/final.ino")
    subprocess.run(["arduino-cli", "compile", "--fqbn", FQBN, "--output-dir", build, SKETCH], check=True)
    print(f"== Uploading to {port}")
    subprocess.run(["arduino-cli", "upload", "--fqbn", FQBN, "-p", port, "--input-dir", build, SKETCH],
                   check=True)


def start_vision(log_dir):
    out = open(os.path.join(log_dir, "vision.txt"), "w")
    process = subprocess.Popen([sys.executable, "-u", VISION, "--log", os.path.join(log_dir, "vision.csv")],
                               stdout=out, stderr=subprocess.STDOUT, cwd=os.path.dirname(VISION))
    for _ in range(50):                 # up to 5 s for the camera to start
        time.sleep(0.1)
        if process.poll() is not None:
            break
        with open(out.name) as f:
            if "Vision running" in f.read():
                return process
    if process.poll() is not None:
        print("Vision code stopped on its own. Its output:")
        with open(out.name) as f:
            print(f.read()[-2000:])
        sys.exit(1)
    return process                      # still starting; it keeps going in the background


class Arduino:
    """The serial connection, a thread that reads and logs every line, and the run state."""

    def __init__(self, port, log_dir):
        import serial
        self.log_dir = log_dir
        self.serial = serial.Serial(port, BAUD, timeout=0.1)     # opening it resets the Uno
        self.lock = threading.Lock()
        self.ready = threading.Event()  # "Ready!" seen since the last reset
        self.running = False            # a run is going
        self.runs = 0
        self.run_file = None
        self.closing = False
        threading.Thread(target=self.read_lines, daemon=True).start()

    def read_lines(self):
        buffer = b""
        while not self.closing:
            try:
                buffer += self.serial.read(256)
            except Exception as e:
                print("Serial port error:", e)
                return
            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                self.line(raw.decode(errors="replace").rstrip("\r"))

    def line(self, text):
        now = time.time()
        with self.lock:
            if self.run_file:
                self.run_file.write(f"{now:.3f} {text}\n")
        if text.startswith("Ready!"):
            self.ready.set()
        elif text.startswith("#") or text.startswith("Finished"):
            if self.running or text.startswith("Finished"):
                print("   ", text)
        if text.startswith("Finished") and self.running:
            self.running = False
            with self.lock:
                if self.run_file:
                    self.run_file.close()
                    self.run_file = None
            print(f"== Run {self.runs} over. Log: {os.path.join(self.log_dir, f'run{self.runs}.txt')}")
            print("   Getting the Arduino ready for the next run...")
            self.ready.clear()
            threading.Thread(target=self.reset, daemon=True).start()

    def reset(self):
        """Reset the Uno (pulse DTR, as the serial monitor does) and wait for Ready!"""
        self.serial.dtr = False
        time.sleep(0.1)
        self.serial.reset_input_buffer()
        self.serial.dtr = True
        if self.ready.wait(5):
            print("   Ready: Enter to start run", self.runs + 1)
        else:
            print("   The Arduino didn't say Ready! after a reset: check the USB cable")

    def go(self):
        if self.running:
            print("A run is going (s to stop it)")
            return
        if not self.ready.is_set():
            print("Waiting for the Arduino...")
            if not self.ready.wait(6):
                print("The Arduino isn't ready (no Ready!): check the USB cable, then try again")
                return
        self.runs += 1
        with self.lock:
            self.run_file = open(os.path.join(self.log_dir, f"run{self.runs}.txt"), "w")
        self.running = True
        self.serial.write(b"g")
        print(f"== Run {self.runs}: go")

    def stop(self):
        self.serial.write(b"s")

    def close(self):
        self.stop()
        time.sleep(0.2)
        self.closing = True
        with self.lock:
            if self.run_file:
                self.run_file.close()
                self.run_file = None
        self.serial.close()


def main():
    parser = argparse.ArgumentParser(description="Run the final demo robot from the Pi.")
    parser.add_argument("--port", default=os.environ.get("PORT", "/dev/ttyACM0"), help="the Arduino's serial port")
    parser.add_argument("--no-upload", action="store_true", help="don't compile and upload the sketch")
    parser.add_argument("--check", action="store_true", help="only check that everything is in place")
    args = parser.parse_args()

    if not check(args):
        sys.exit(1)
    if args.check:
        print("Everything is in place.")
        return

    log_dir = os.path.join(HERE, "logs", datetime.now().strftime("%Y-%m-%d_%H-%M-%S"))
    os.makedirs(log_dir)
    if not args.no_upload:
        upload(args.port, log_dir)
    print("== Starting vision")
    vision = start_vision(log_dir)
    print("== Opening the Arduino's serial port")
    arduino = Arduino(args.port, log_dir)
    try:
        if not arduino.ready.wait(8):
            print("The Arduino didn't say Ready!: is final.ino on it? (run without --no-upload)")
            return
        print(f"== Ready. Logs in {log_dir}")
        print("   Enter = go, s = stop, q = quit")
        while True:
            command = input().strip().lower()
            if vision.poll() is not None:
                print("WARNING: the vision code has stopped, see vision.txt in the log folder")
            if command == "":
                arduino.go()
            elif command == "s":
                arduino.stop()
            elif command == "q":
                break
            else:
                print("Enter = go, s = stop, q = quit")
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        arduino.close()
        vision.terminate()
        try:
            vision.wait(3)
        except subprocess.TimeoutExpired:
            vision.kill()


if __name__ == "__main__":
    main()
