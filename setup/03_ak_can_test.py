#!/usr/bin/env python3
"""CubeMars AK-series (e.g. AK45-36) CAN test over SocketCAN, stdlib only.

Usage:
  03_ak_can_test.py listen [secs]            passive dump, decode servo-mode status
  03_ak_can_test.py scan                     MIT 'enter motor mode' (zero gains/torque) to IDs 1..0x7F
  03_ak_can_test.py mit_status ID            enter MIT mode with zero gains, print status, exit mode
  03_ak_can_test.py mit_spin ID VEL [secs]   MIT velocity spin (rad/s, kd only), then stop + exit
  03_ak_can_test.py servo_rpm ID ERPM [secs] servo-mode RPM spin, then stop
  03_ak_can_test.py servo_current ID A [secs]
  03_ak_can_test.py servo_pos ID DEG [ERPM] [ACC]   pos-speed loop to output DEG, wait, release
"""
import socket, struct, sys, time

IFACE = "can0"
EFF = socket.CAN_EFF_FLAG  # 0x80000000

# AK45-36 MIT limits (CubeMars manual)
P_MIN, P_MAX = -12.5, 12.5
V_MIN, V_MAX = -50.0, 50.0
T_MIN, T_MAX = -18.0, 18.0
KP_MAX, KD_MAX = 500.0, 5.0


def open_bus():
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((IFACE,))
    s.settimeout(0.05)
    return s


def send(s, can_id, data, ext=False):
    cid = (can_id | EFF) if ext else can_id
    s.send(struct.pack("=IB3x8s", cid, len(data), bytes(data).ljust(8, b"\0")))


def recv(s):
    try:
        f = s.recv(16)
    except socket.timeout:
        return None
    cid, dlc, data = struct.unpack("=IB3x8s", f)
    ext = bool(cid & EFF)
    return cid & (0x1FFFFFFF if ext else 0x7FF), ext, data[:dlc]


def f2u(x, lo, hi, bits):
    x = min(max(x, lo), hi)
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))


def u2f(u, lo, hi, bits):
    return u * (hi - lo) / ((1 << bits) - 1) + lo


def decode(cid, ext, d):
    if ext and len(d) >= 8:  # servo-mode status, id 0x29xx
        pos, spd, cur = struct.unpack(">hhh", d[:6])
        return (f"SERVO id={cid & 0xFF} pos={pos*0.1:.1f}deg erpm={spd*10} "
                f"cur={cur*0.01:.2f}A temp={struct.unpack('b', d[6:7])[0]}C err={d[7]}")
    if not ext and len(d) >= 6:  # MIT reply
        p = u2f((d[1] << 8) | d[2], P_MIN, P_MAX, 16)
        v = u2f((d[3] << 4) | (d[4] >> 4), V_MIN, V_MAX, 12)
        t = u2f(((d[4] & 0xF) << 8) | d[5], T_MIN, T_MAX, 12)
        extra = f" temp={d[6]-40 if len(d)>6 else '?'}C err={d[7] if len(d)>7 else '?'}"
        return f"MIT id={d[0]} p={p:.3f}rad v={v:.2f}rad/s t={t:.2f}Nm{extra}"
    return ""


def dump(s, secs, quiet=False):
    end, n = time.time() + secs, 0
    while time.time() < end:
        r = recv(s)
        if r:
            n += 1
            cid, ext, d = r
            if not quiet or n <= 20:
                print(f"{'EXT' if ext else 'STD'} 0x{cid:X} [{len(d)}] {d.hex(' ')}  {decode(*r)}")
    return n


def mit_cmd(s, mid, p=0.0, v=0.0, kp=0.0, kd=0.0, t=0.0):
    pi, vi = f2u(p, P_MIN, P_MAX, 16), f2u(v, V_MIN, V_MAX, 12)
    kpi, kdi = f2u(kp, 0, KP_MAX, 12), f2u(kd, 0, KD_MAX, 12)
    ti = f2u(t, T_MIN, T_MAX, 12)
    send(s, mid, [pi >> 8, pi & 0xFF, vi >> 4, ((vi & 0xF) << 4) | (kpi >> 8),
                  kpi & 0xFF, kdi >> 4, ((kdi & 0xF) << 4) | (ti >> 8), ti & 0xFF])


MIT_ENTER = [0xFF] * 7 + [0xFC]
MIT_EXIT = [0xFF] * 7 + [0xFD]


def main():
    a = sys.argv[1:]
    if not a:
        print(__doc__); return
    s = open_bus()
    cmd = a[0]
    if cmd == "listen":
        n = dump(s, float(a[1]) if len(a) > 1 else 3)
        print(f"{n} frames")
    elif cmd == "scan":
        for mid in range(1, 0x80):
            send(s, mid, MIT_ENTER)
            r = None
            t_end = time.time() + 0.02
            while time.time() < t_end:
                r = recv(s)
                if r:
                    print(f"reply to 0x{mid:X}: 0x{r[0]:X} {r[2].hex(' ')}  {decode(*r)}")
                    send(s, mid, MIT_EXIT)
                    break
        print("scan done")
    elif cmd == "mit_status":
        mid = int(a[1], 0)
        send(s, mid, MIT_ENTER); dump(s, 0.1)
        for _ in range(5):
            mit_cmd(s, mid); dump(s, 0.05)
        send(s, mid, MIT_EXIT); dump(s, 0.1)
    elif cmd == "mit_spin":
        mid, vel = int(a[1], 0), float(a[2])
        secs = float(a[3]) if len(a) > 3 else 2
        send(s, mid, MIT_ENTER); dump(s, 0.05, True)
        end = time.time() + secs
        last = None
        while time.time() < end:
            mit_cmd(s, mid, v=vel, kd=1.0)
            r = recv(s)
            if r: last = r
            time.sleep(0.01)
        print("during spin:", decode(*last) if last else "no reply")
        for _ in range(50):
            mit_cmd(s, mid, v=0.0, kd=1.0); time.sleep(0.01)
        send(s, mid, MIT_EXIT); dump(s, 0.1, True)
        print("stopped, exited motor mode")
    elif cmd == "servo_pos":
        mid, tgt = int(a[1], 0), float(a[2])
        erpm = float(a[3]) if len(a) > 3 else 1000
        acc = float(a[4]) if len(a) > 4 else 2000
        t0, done, last = time.time(), None, None
        while time.time() - t0 < 15:
            send(s, (6 << 8) | mid, struct.pack(">ihh", int(tgt * 10000), int(erpm / 10), int(acc / 10)), ext=True)
            r = recv(s)
            if r and r[1] and r[0] == 0x2900 | mid:
                last = r
                pos, spd = struct.unpack(">hh", r[2][:4])
                if abs(pos * 0.1 - tgt) < 0.3 and spd == 0:
                    done = done or time.time()
                    if time.time() - done > 0.5:
                        break
                else:
                    done = None
            time.sleep(0.01)
        print(f"after {time.time()-t0:.2f}s:", decode(*last) if last else "no reply")
        for _ in range(30):
            send(s, (1 << 8) | mid, struct.pack(">i", 0), ext=True); time.sleep(0.01)
        print("released (current 0)")
    elif cmd in ("servo_rpm", "servo_current"):
        mid, val = int(a[1], 0), float(a[2])
        secs = float(a[3]) if len(a) > 3 else 2
        mode, scale = (3, 1) if cmd == "servo_rpm" else (1, 1000)
        end, last = time.time() + secs, None
        while time.time() < end:
            send(s, (mode << 8) | mid, struct.pack(">i", int(val * scale)), ext=True)
            r = recv(s)
            if r: last = r
            time.sleep(0.01)
        print("during:", decode(*last) if last else "no reply")
        for _ in range(30):
            send(s, (1 << 8) | mid, struct.pack(">i", 0), ext=True); time.sleep(0.01)
        print("stopped (current 0)")


if __name__ == "__main__":
    main()
