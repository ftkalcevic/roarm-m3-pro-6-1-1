#!/usr/bin/env python3
"""Read-only check of a RoArm-M3 over USB serial.

Sends only {"T":105} (feedback request) and prints the reply.
It sends no motion or torque commands.

Usage: python3 02_read_feedback.py [/dev/ttyUSB0] [count]
"""
import json
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
COUNT = int(sys.argv[2]) if len(sys.argv) > 2 else 3

# Feedback key -> joint name. Kept as data so the custom extra roll joint can be added later.
JOINT_KEYS = {"b": "base", "s": "shoulder", "e": "elbow", "er": "elb_roll", "t": "wrist", "r": "roll", "g": "gripper"}
LOAD_KEYS = {"tB": "base", "tS": "shoulder", "tE": "elbow", "tER": "elb_roll", "tT": "wrist", "tR": "roll", "tG": "gripper"}

ser = serial.Serial()
ser.port = PORT
ser.baudrate = 921600  # 115200 for firmware before 2026-12-11
ser.timeout = 0.2
# Set DTR/RTS low before opening, to reduce the chance of resetting the ESP32
# (a reset makes the arm drive to its power-on pose).
ser.dtr = False
ser.rts = False
ser.open()

def drain(seconds):
    end = time.time() + seconds
    lines = []
    while time.time() < end:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if line:
            lines.append(line)
    return lines

for line in drain(8.0):  # opening the port resets the ESP32; wait for boot
    print(f"[unsolicited] {line}")

for i in range(COUNT):
    ser.write(b'{"T":105}\n')
    for line in drain(0.5):
        try:
            fb = json.loads(line)
        except json.JSONDecodeError:
            print(f"[raw] {line}")
            continue
        if fb.get("T") != 1051:
            print(f"[other] {line}")
            continue
        print(f"--- feedback {i + 1} ---")
        print(f"  xyz (mm): {fb.get('x'):.1f} {fb.get('y'):.1f} {fb.get('z'):.1f}   tit: {fb.get('tit')}")
        for k, name in JOINT_KEYS.items():
            if k in fb:
                print(f"  {name:9s} {fb[k]: .4f} rad  {fb[k] * 57.29578: 8.2f} deg")
        print("  load:   " + "  ".join(f"{n}={fb[k]}" for k, n in LOAD_KEYS.items() if k in fb))
        torq = {k[9:]: v for k, v in fb.items() if k.startswith("torswitch")}
        print(f"  torque: {torq}")
        if "v" in fb:
            print(f"  supply: {fb['v'] / 100:.2f} V")
        extra = set(fb) - set(JOINT_KEYS) - set(LOAD_KEYS) - {"T", "x", "y", "z", "tit", "v"} - {f"torswitch{c}" for c in "BSETRG"}
        if extra:
            print(f"  unknown keys: {sorted(extra)}  <- maybe the extra joint")
    time.sleep(0.2)

ser.close()
