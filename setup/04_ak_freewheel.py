#!/usr/bin/env python3
"""Set a CubeMars AK motor (servo mode) to zero torque and display its position.

The motor can then be turned by hand. Ctrl-C to quit (the motor stays at zero torque).

Usage: 04_ak_freewheel.py [motor_id] [iface]     defaults: 104 can0
"""
import socket, struct, sys, time

MID = int(sys.argv[1], 0) if len(sys.argv) > 1 else 104
IFACE = sys.argv[2] if len(sys.argv) > 2 else "can0"
EFF = socket.CAN_EFF_FLAG
CURRENT_MODE = 1          # servo-mode current loop
STATUS_ID = 0x2900 | MID  # servo-mode status frame

s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
s.bind((IFACE,))
s.settimeout(0.05)


def zero_torque():
    data = struct.pack(">i", 0).ljust(8, b"\0")
    s.send(struct.pack("=IB3x8s", ((CURRENT_MODE << 8) | MID) | EFF, 4, data))


print(f"Motor {MID} on {IFACE}: zero torque. Turn by hand; Ctrl-C to quit.")
last_cmd = 0.0
last_rx = time.time()
try:
    while True:
        now = time.time()
        if now - last_cmd > 0.1:          # refresh the zero-current command at 10 Hz
            zero_torque()
            last_cmd = now
        try:
            cid, dlc, data = struct.unpack("=IB3x8s", s.recv(16))
        except socket.timeout:
            if now - last_rx > 1.0:
                print("\rno status from motor...                              ", end="", flush=True)
            continue
        if not (cid & EFF) or (cid & 0x1FFFFFFF) != STATUS_ID:
            continue
        last_rx = now
        pos, spd, cur = struct.unpack(">hhh", data[:6])
        temp, err = struct.unpack("b", data[6:7])[0], data[7]
        print(f"\rpos {pos * 0.1:8.1f} deg (raw {pos:6d} 0x{pos & 0xFFFF:04X})   speed {spd * 10 / 14 / 36 * 6:7.1f} deg/s   "
              f"cur {cur * 0.01:5.2f} A   temp {temp} C   err {err}  ", end="", flush=True)
except KeyboardInterrupt:
    zero_torque()
    print("\nstopped (motor left at zero torque)")
